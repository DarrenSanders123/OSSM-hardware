#include "forceLimit.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <esp_timer.h>
#include <nvs.h>

#include "constants/Config.h"
#include "drive_cap_logic.h"
#include "force_gauge_logic.h"
#include "force_limit_logic.h"
#include "ossm/state/settings.h"
#include "services/motor.h"
#include "services/motorFeedback.h"
#include "services/motorMotion.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/stepper.h"

namespace forceLimit {
namespace {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
force_limit::Limiter limiter;
// millis() of the yield nobody has taken yet, 0 for none (a yield at
// exactly 0 ms is stored as 1).
std::atomic<uint32_t> yieldAtMs{0};
std::atomic<bool> restartPending{false};
std::atomic<float> scale{1.0f};
std::atomic<float> lastAmps{0.0f};
// Highest reading since the play screen last asked (see takePeakPercent).
std::atomic<float> peakAmps{0.0f};
std::atomic<bool> extendingNow{false};
// Top speed in steps per second: a larger step between two samples is the
// counter being set, not travel.
force_limit::TravelDirection travel{
    60, static_cast<uint32_t>(Config::Driver::maxSpeedMmPerSecond * Config::Driver::stepsPerMM)};
std::atomic<bool> started{false};
esp_timer_handle_t timer = nullptr;
// The force gauge's level. Only the reading timer touches the meter;
// everyone else reads gaugeAmps.
force_gauge::Meter gauge;
std::atomic<float> gaugeAmps{0.0f};
// What the readings are judged against (force_limit_logic.h): the part of a
// reading above what free travel draws at the carriage's recent speed.
force_limit::RecentSpeed recentSpeed;
// For the settings scale while the cap is in control: the running floor and
// the settled supply voltage, as the cap controller sees them.
std::atomic<float> floorPercentNow{NAN};
std::atomic<float> supplyVoltsNow{NAN};

// Enforcement in the motor (drive_cap_logic.h). Only the reading timer
// touches the controller; everything else goes through these.
std::atomic<bool> inMotor{false};        // the cap is in control now
std::atomic<bool> yieldIsHold{false};    // the stored yield came from a hold
std::atomic<bool> takenIsHold{false};    // ...and so did the one last taken
std::atomic<uint32_t> drawnBrakeAtMs{0};
// A taken yield is followed by the mode's brake, whose steep ramp is not
// something the pattern asks the motor for. millis() of the yield last
// taken, 0 for none.
std::atomic<uint32_t> yieldTakenAtMs{0};
constexpr uint32_t brakeWindowMs = 450;
std::atomic<bool> pressingNow{false};
std::atomic<float> lagNow{0.0f};
std::atomic<uint32_t> holdCount{0};
#if OSSM_HAT_SERIAL_BACKEND
drive_cap::Controller capController;
// The servo's own cap (register 0x18), 0 until it was read.
std::atomic<uint16_t> capOriginal{0};
// The cap may be lowered: the servo's own value is on record for a restart.
std::atomic<bool> capArmed{false};
// A lowered cap may have outlived a restart, or was requested in this boot:
// homing puts the servo's own value back first.
std::atomic<bool> capRestoreOwed{false};
// Homing is waiting for the servo's own cap: ask for it, whatever else.
std::atomic<bool> capRelease{false};
// Play has ended: the servo's own cap goes back once the carriage is free.
std::atomic<bool> capResting{false};
// What NVS holds: the servo's own cap as last recorded, 0 for none.
std::atomic<uint16_t> capStored{0};
std::atomic<bool> capBootChecked{false};

constexpr const char *capNamespace = "ossmHat";
constexpr const char *capKey = "outputCap";

uint16_t readStoredCap() {
    nvs_handle_t handle;
    if (nvs_open(capNamespace, NVS_READONLY, &handle) != ESP_OK) return 0;
    uint16_t value = 0;
    if (nvs_get_u16(handle, capKey, &value) != ESP_OK) value = 0;
    nvs_close(handle);
    return value;
}

bool writeStoredCap(uint16_t value) {
    nvs_handle_t handle;
    if (nvs_open(capNamespace, NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool stored = nvs_set_u16(handle, capKey, value) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return stored;
}

bool capValueUsable(uint16_t value) {
    // A servo set to less than a tenth of its output is not one to cap.
    return value >= 100 && value <= drive_cap::maximumRegister + 9;
}

// Once the servo's cap has been read: what its own value is. The register
// may still hold a cap this firmware wrote before a restart the motor stayed
// powered through (drive_cap::originalAtBoot).
void learnCapOriginal(const OssmHatOutputCap &bus) {
    if (capOriginal.load() != 0 || bus.known == 0 || bus.writes != 0) return;
    const uint16_t original = drive_cap::originalAtBoot(capStored.load(), bus.known);
    if (!capValueUsable(original)) return;
    capOriginal = original;
    if (original > bus.known) capRestoreOwed = true;
}

// At a play mode's entry, from its own task: record the servo's own cap so a
// restart can put it back, then allow lowering it. One flash write per
// machine, and one more whenever the servo's own value changes.
void armCap() {
    if (capArmed.load()) return;
    const OssmHatOutputCap bus = getOssmHatOutputCap();
    const uint16_t original = capOriginal.load();
    if (!bus.possible || original == 0) return;
    if (capStored.load() != original) {
        if (!writeStoredCap(original)) return;
        capStored = original;
    }
    capRestoreOwed = true;
    capResting = false;
    capArmed = true;
}

uint16_t capOriginalNow() { return capOriginal.load(); }
const drive_cap::Model &capModel() { return capController.model(); }

uint32_t capSampleAgeMs(uint32_t baudRate) {
    // A telemetry reply is 25 bytes; its reading is that old on arrival.
    if (baudRate < 1200) return 0;
    return 25U * 10U * 1000U / baudRate + 1U;
}
#endif

struct Reading {
    uint32_t sequence = 0;
    float amps = NAN;
    float speedMmS = NAN;
    float volts = NAN;
};

constexpr float mmPerRevolution = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

bool readHat(Reading &out) {
#if OSSM_HAT_SERIAL_BACKEND
    OssmHatTelemetry sample;
    if (!readOssmHatTelemetry(sample)) return false;
    out.sequence = sample.sequence;
    out.amps = sample.currentAmps;
    out.speedMmS = sample.speedRpm / 60.0f * mmPerRevolution;
    out.volts = sample.voltageVolts;
#else
    const auto sample = ossm_hat::telemetry();
    out.sequence = sample.sampledMs;
    out.amps = sample.currentAmps;
    out.speedMmS = sample.speedRpm / 60.0f * mmPerRevolution;
    out.volts = sample.voltage;
#endif
    return true;
}

// The shared step counter, read from the esp_timer task. A STEP/DIR machine
// reads the pulse generator directly. The motion axis's own
// getCurrentPosition() may select the serial backend on its first call, so
// it is used only once that selection has been made. There it also folds the
// newest HAT sample into the axis's position estimate, as every other caller
// does; watch() keeps it out of homing, where that estimate is re-referenced.
bool carriageCounter(int32_t &position) {
    if (motorMotionSerialLatched()) {
        if (stepper == nullptr) return false;
        position = stepper->getCurrentPosition();
        return true;
    }
    FastAccelStepper *pulse = getMotorPulseStepper();
    if (pulse == nullptr) return false;
    position = pulse->getCurrentPosition();
    return true;
}

// The ceiling for the part of a reading that free travel does not explain,
// where the limit is enforced from the readings. NAN when the limit is off.
float ceilingNow() {
    return force_limit::ceilingAmps(settings.force, Config::Hat::forceLimitMinimumAmps,
                                    Config::Hat::forceLimitMaximumAmps);
}

// The setting as the share of the range it asks for; NAN when off.
float limitShareNow() {
    return force_limit::enabled(settings.force) ? force_limit::shareOfPercent(settings.force) : NAN;
}

// Where a reading (already less free travel) sits on the setting's own 0-100
// scale. While the servo's cap is in control, that is the setting at which a
// held carriage would draw it; elsewhere, the setting whose ceiling it meets.
int percentOnScale(float amps) {
#if OSSM_HAT_SERIAL_BACKEND
    const uint16_t original = capOriginalNow();
    if (inMotor.load() && original != 0)
        return force_limit::percentOfShare(drive_cap::shareOfAmps(
            capModel(), amps, original / 10.0f, supplyVoltsNow.load(), floorPercentNow.load()));
#endif
    return force_limit::percentOfAmps(amps, Config::Hat::forceLimitMinimumAmps,
                                      Config::Hat::forceLimitMaximumAmps);
}

// One reading every 5 ms, from the shared esp_timer task: no task or stack of
// its own, because internal RAM is what this firmware runs short of. Nothing
// here blocks or allocates.
void watch(void *) {
    if (!motor::hasHat()) {
        scale = 1.0f;
        yieldAtMs = 0;
        gauge.reset();
        gaugeAmps = 0.0f;
        return;
    }
    const float ceiling = ceilingNow();
    const uint32_t now = millis();
    // Only an extending stroke is cut short. The step counter says which way
    // the carriage is going; extension counts up in the Stroke Engine frame.
    // No direction, and so no yield, while homing owns the counter, or when a
    // mode entry moved the counter into its other frame during this read.
    int32_t position = 0;
    bool extending = false;
    bool haveCounter = false;
    const StepperFrame frame = stepperFrame;
    if (motorHomingSessionActive() || !carriageCounter(position) || stepperFrame != frame) {
        travel.reset();
    } else {
        haveCounter = true;
        travel.sample(position, frame == StepperFrame::StrokeEngine, now);
        extending = travel.extending();
    }
    extendingNow = extending;
    const bool restarting = restartPending.exchange(false);
    bool holding = false;
#if OSSM_HAT_SERIAL_BACKEND
    {
        const OssmHatOutputCap bus = getOssmHatOutputCap();
        learnCapOriginal(bus);
        const uint16_t original = capOriginal.load();
        const bool homing = motorHomingSessionActive();
        const bool counter = !homing && haveCounter;
        // Along the extension axis: the Stroke Engine frame counts it up.
        const float axis = frame == StepperFrame::StrokeEngine ? 1.0f : -1.0f;
        drive_cap::Controller::Input in;
        in.nowMs = now;
        in.counterValid = counter;
        in.commandedMm = axis * static_cast<float>(position) / Config::Driver::stepsPerMM;
        in.extending = extending;
        in.limitShare = limitShareNow();
        in.resting = capResting.load();
        in.original = original;
        FastAccelStepper *pulse = motorMotionSerialLatched() ? nullptr : getMotorPulseStepper();
        const uint32_t takenAt = yieldTakenAtMs.load();
        const bool braking = takenAt != 0 && now - takenAt < brakeWindowMs;
        if (counter && pulse != nullptr && pulse->isRampGeneratorActive() && !braking) {
            in.planned = true;
            in.plannedSpeedMmS = pulse->getSpeedInMilliHz() / 1000.0f / Config::Driver::stepsPerMM;
            in.plannedAccelMmS2 = pulse->getAcceleration() / Config::Driver::stepsPerMM;
            in.remainingMm = static_cast<float>(pulse->targetPos() - position) / Config::Driver::stepsPerMM;
            in.targetMm = axis * static_cast<float>(pulse->targetPos()) / Config::Driver::stepsPerMM;
        }
        MotorPositionSample measured;
        if (counter && readMotorPositionSample(measured) && stepperFrame == frame) {
            in.sampleValid = true;
            in.sequence = measured.sequence;
            in.sampledAtMs = measured.sampledAtMs;
            in.sampleAgeMs = capSampleAgeMs(bus.baudRate);
            in.measuredMm = axis * measured.positionMm;
            in.volts = measured.voltageVolts;
        }
        if (restarting) capController.reset();
        const auto out = capController.tick(in);
        floorPercentNow = capController.floorPercent();
        supplyVoltsNow = capController.supplyVolts();
        pressingNow = out.pressing;
        lagNow = out.lagMm;
        holdCount = capController.holds();
        const bool armed = capArmed.load() && original != 0;
        // Without a reading of where the carriage is, a held carriage cannot
        // be told from a free one: the servo keeps its own cap and the
        // current reading does the limiting.
        const bool control = armed && !homing && bus.possible && in.sampleValid;
        if (capRelease.load() && original != 0) requestOssmHatOutputCap(original, true);
        else if (!armed) requestOssmHatOutputCap(0, false);
        else if (homing) requestOssmHatOutputCap(original, false);
        else if (control && out.cap != 0) requestOssmHatOutputCap(out.cap, out.urgent);
        // Otherwise the last request stands. A cap is never raised because
        // the readings stopped: the carriage may be held against something.
        // Play is over and the servo has its own cap again: nothing is
        // requested until a play mode arms the cap.
        if (in.resting && armed && !out.pressing && bus.known >= original) {
            capArmed = false;
            capRestoreOwed = false;
            capResting = false;
        }
        holding = control && !in.resting && !bus.unreliable && std::isfinite(ceiling);
        inMotor = holding;
        if (holding && out.holdYield) {
            yieldIsHold = true;
            yieldAtMs = now ? now : 1;
        }
        if (holding && out.brakeYield) drawnBrakeAtMs = now ? now : 1;
    }
#endif
    Reading reading;
    const bool fresh = readHat(reading);
    // What free travel draws at the carriage's recent speed is not load. A
    // carriage that cannot keep up with a short fast stroke draws what the
    // commanded speed costs, so the faster of the two is looked up.
    float commandedMmS = 0;
    if (FastAccelStepper *pulse = motorMotionSerialLatched() ? nullptr : getMotorPulseStepper())
        commandedMmS = pulse->getCurrentSpeedInMilliHz() / 1000.0f / Config::Driver::stepsPerMM;
    const float load =
        fresh ? force_limit::aboveFreeTravel(
                    reading.amps,
                    recentSpeed.update(force_limit::travelSpeedMmS(reading.speedMmS, commandedMmS), now),
                    reading.volts)
              : NAN;
    gaugeAmps = gauge.update(load, now);
    bool yield = false;
    portENTER_CRITICAL(&mux);
    if (restarting) limiter.reset();
    // In the motor, the cap bounds the push and the hold above ends the
    // stroke; the current reading only keeps watch over the readings.
    if (fresh) yield = limiter.sample(reading.sequence, now, load, ceiling, extending && !holding);
    limiter.tick(now, ceiling);
    const float next = limiter.speedScale();
    portEXIT_CRITICAL(&mux);
    scale = next;
    if (fresh) {
        lastAmps = reading.amps;
        if (std::isfinite(load) && load > peakAmps.load()) peakAmps = load;
    }
    // The mode that owns the motor takes the yield from its own task.
    if (yield) {
        yieldIsHold = false;
        yieldAtMs = now ? now : 1;
    }
}

}  // namespace

void begin() {
    // Created at boot, while the heap is still unfragmented: a small block
    // allocated later can split the large one that TLS and the pairing
    // worker need. It only runs once a HAT answers.
    if (timer != nullptr) return;
    esp_timer_create_args_t arguments = {};
    arguments.callback = watch;
    arguments.dispatch_method = ESP_TIMER_TASK;
    arguments.name = "forceLimit";
    if (esp_timer_create(&arguments, &timer) != ESP_OK) {
        timer = nullptr;
        ESP_LOGE("ForceLimit", "Could not create the force limit timer");
    }
#if OSSM_HAT_SERIAL_BACKEND
    if (!capBootChecked.exchange(true)) capStored = readStoredCap();
#endif
}

bool available() {
    if (timer == nullptr || !motor::hasHat()) return false;
    // The readings start the first time a HAT answers, so a machine without
    // one never runs the timer.
    if (!started.exchange(true) && esp_timer_start_periodic(timer, 5000) != ESP_OK) {
        started = false;
        ESP_LOGE("ForceLimit", "Could not start the force limit readings");
    }
    return started.load();
}

bool active() { return available() && std::isfinite(ceilingNow()); }

float speedScale() { return available() ? scale.load() : 1.0f; }

bool takeYield() {
    // A yield belongs to the stroke that was running when the ceiling was
    // passed. A mode that was paused then must not end a later stroke with it.
    const uint32_t at = yieldAtMs.exchange(0);
    // The stroke may have finished between the reading and this call: a
    // retraction that has already begun is left alone.
    const uint32_t now = millis();
    if (!force_limit::yieldUsable(at, now, extendingNow.load())) return false;
    takenIsHold = yieldIsHold.load();
    yieldTakenAtMs = now ? now : 1;
    return true;
}

bool yieldWaits() { return takenIsHold.load(); }

bool takeDrawnYield() {
    if (!inMotor.load()) return takeYield();
    const uint32_t at = drawnBrakeAtMs.exchange(0);
    return at != 0 && force_limit::yieldCurrent(at, millis());
}

bool releaseDriveCap(uint32_t timeoutMs) {
#if OSSM_HAT_SERIAL_BACKEND
    // Nothing was lowered in this boot, and this board never recorded a cap
    // to lower: homing starts at once.
    if (!capArmed.load() && !capRestoreOwed.load() && capStored.load() == 0) return true;
    // The readings learn the servo's own cap; make sure they run.
    available();
    const uint32_t start = millis();
    bool released = false;
    for (;;) {
        const OssmHatBusMode mode = getOssmHatBusMode();
        // No HAT, another master on the bus, or a drive in serial control:
        // this board never lowered the cap there and cannot write it.
        if (mode != OssmHatBusMode::StepDir) {
            released = true;
            break;
        }
        const OssmHatOutputCap bus = getOssmHatOutputCap();
        const uint16_t original = capOriginal.load();
        if (original != 0 && bus.known >= original) {
            released = true;
            break;
        }
        // A servo whose own cap is too low to work with is never capped.
        if (original == 0 && bus.known != 0 && bus.writes == 0 &&
            !capValueUsable(drive_cap::originalAtBoot(capStored.load(), bus.known))) {
            released = true;
            break;
        }
        // watch() sends the request, so nothing else can replace it.
        capRelease = true;
        if (millis() - start >= timeoutMs) {
            ESP_LOGE("ForceLimit", "The servo's output cap could not be put back (%u of %u)",
                     static_cast<unsigned>(bus.known), static_cast<unsigned>(original));
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (released) {
        // Nothing is requested again until a play mode arms the cap.
        capArmed = false;
        capRestoreOwed = false;
    }
    capRelease = false;
    return released;
#else
    (void)timeoutMs;
    return true;
#endif
}

int takePeakPercent() {
    if (!available()) return 0;
    return percentOnScale(peakAmps.exchange(0.0f));
}

void endStroke(uint64_t owner, bool (*validator)(uint64_t)) {
    if (stepper == nullptr) return;
    const uint32_t start = millis();
    force_limit::endStroke(*stepper,
        static_cast<uint32_t>(Config::Driver::maxAcceleration * (1_mm)), owner, validator, [&] {
            vTaskDelay(1);
            return millis() - start < 400 && (validator == nullptr || validator(owner));
        });
}

int loadPercent() {
    if (!available()) return 0;
    return percentOnScale(gaugeAmps.load());
}

void rest() {
#if OSSM_HAT_SERIAL_BACKEND
    if (capArmed.load()) capResting = true;
#endif
}

void restart() {
#if OSSM_HAT_SERIAL_BACKEND
    armCap();
#endif
    restartPending = true;
    yieldAtMs = 0;
    drawnBrakeAtMs = 0;
    scale = 1.0f;
}

Status status() {
    Status out;
    out.available = available();
    out.percent = force_limit::clampPercent(settings.force);
    float ceiling = ceilingNow();
#if OSSM_HAT_SERIAL_BACKEND
    // While the servo's cap is in control, the ceiling is what a carriage
    // held at that cap draws.
    const uint16_t original = capOriginal.load();
    const float share = limitShareNow();
    if (inMotor.load() && original != 0 && std::isfinite(share)) {
        ceiling = drive_cap::heldAmps(
            capModel(), drive_cap::settingPercent(capModel(), share, original / 10.0f, supplyVoltsNow.load(),
                                                  floorPercentNow.load()));
    }
#endif
    out.ceilingAmps = std::isfinite(ceiling) ? ceiling : 0;
    out.amps = lastAmps.load();
    out.speedScale = speedScale();
    portENTER_CRITICAL(&mux);
    out.yields = limiter.trips();
    out.stale = limiter.stale();
    portEXIT_CRITICAL(&mux);
    out.inMotor = inMotor.load();
    out.pressing = pressingNow.load();
    out.lagMm = lagNow.load();
    out.holds = holdCount.load();
#if OSSM_HAT_SERIAL_BACKEND
    const OssmHatOutputCap bus = getOssmHatOutputCap();
    out.capPercent = bus.known / 10.0f;
    out.ownCapPercent = capOriginal.load() / 10.0f;
    {
        const float floor = floorPercentNow.load();
        out.floorPercent = out.inMotor && std::isfinite(floor) ? floor : 0.0f;
    }
    out.capWrites = bus.writes;
    out.capFailures = bus.failures;
#endif
    return out;
}

}  // namespace forceLimit
