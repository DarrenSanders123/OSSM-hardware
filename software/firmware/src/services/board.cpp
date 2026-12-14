#include "services/serialIdentity.h"
#include "board.h"

#include "services/forceLimit.h"
#include "services/motor.h"
#include "services/ossmHat.h"
#include "services/motorSafety.h"
#include "utils/analog.h"

#include <mutex>

#include "knob_filter.h"
#include <Preferences.h>

bool USE_LATENCY_COMPENSATION = false;
// Without a knob, a BLE speed is absolute rather than capped by the knob.
bool USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;

float readSpeedKnobPercent() {
    if (!Pins::Remote::hasSpeedKnob) return 0.0f;
    return getAnalogAveragePercent(SampleOnPin{Pins::Remote::speedPotPin, 50});
}

float pollSpeedKnobPercent() {
    if (!Pins::Remote::hasSpeedKnob) return 0.0f;
    // One screen loop polls at a time; two overlap for a pass when a page
    // hands over to the next.
    static std::mutex knobMutex;
    static knob_filter::MovingAverage knob;
    static uint32_t polledAtMs = 0;
    std::lock_guard<std::mutex> lock(knobMutex);
    const uint32_t now = millis();
    // After a pause the old samples say nothing: fill the whole window.
    const bool fresh = !knob.full() || now - polledAtMs > 100;
    if (fresh) knob.reset();
    const int samples = fresh ? knob_filter::MovingAverage::capacity : 4;
    for (int sample = 0; sample < samples; ++sample)
        knob.push(static_cast<uint16_t>(analogRead(Pins::Remote::speedPotPin)));
    polledAtMs = now;
    return knob.percent();
}

// Opening an NVS namespace read-only fails with
// "[E][Preferences.cpp:50] begin(): nvs_open failed: NOT_FOUND" until
// something has been written to it. On a fresh (or erased) device that error
// is logged on every boot and on every device-name / WiFi-status read.
// Opening each namespace read-write once creates it, so later read-only
// opens succeed and fall back to their defaults quietly.
static void ensureNvsNamespaces() {
    static const char *const namespaces[] = {"UserConfig", "wifi", "fw-prov",
                                             "radble"};
    for (const char *name : namespaces) {
        Preferences preferences;
        if (preferences.begin(name, false)) {
            preferences.end();
        } else {
            ESP_LOGW("BOARD", "Could not create NVS namespace '%s'", name);
        }
    }
}

void initBoard(bool waitForDisableHold) {
    configureSerialIdentityUsb();
    Serial.begin(115200);
    ensureNvsNamespaces();
    startSerialIdentity();

    pinMode(Pins::Remote::encoderSwitch,
            INPUT_PULLDOWN);  // Rotary Encoder Pushbutton

#if OSSM_HAT_SERIAL_BACKEND
    digitalWrite(Pins::Hat::direction, LOW);
    pinMode(Pins::Hat::direction, OUTPUT);
    pinMode(Pins::Hat::rx, INPUT);
    pinMode(Pins::Hat::tx, INPUT);
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
#endif
    pinMode(Pins::Driver::motorEnablePin, OUTPUT);
    pinMode(Pins::Wifi::resetPin, INPUT_PULLDOWN);
    if (Pins::Remote::hasSpeedKnob) {
        pinMode(Pins::Remote::speedPotPin, INPUT);
        adcAttachPin(Pins::Remote::speedPotPin);
    }

    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);  // allows us to read almost full 3.3V range
    initStepper();
    motor::begin();
    initMotorSafety();
    forceLimit::begin();
    // A HAT owns IO2/IO22/IO33; otherwise the expansion pins are outputs.
    const int expansionPins[] = {Pins::GPIO::pin1, Pins::GPIO::pin2,
                                 Pins::GPIO::pin3, Pins::GPIO::pin4};
    for (int pin : expansionPins) {
        if (!motor::reservesPin(pin)) pinMode(pin, OUTPUT);
    }
    initEncoder();
    initLED();
    // Last: the HAT search started above has been running meanwhile.
    if (waitForDisableHold) finishStepperDisableHold();
}
