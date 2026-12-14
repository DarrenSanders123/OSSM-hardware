#include "motorFeedback.h"

#include "services/ossmHat.h"

#if OSSM_HAT_SERIAL_BACKEND

#include <Arduino.h>
#include <cmath>

#include "constants/Config.h"
#include "home_reference_logic.h"
#include "motor_feedback_logic.h"
#include "services/ossmHat.h"
#include "services/stepper.h"
#include "services/motorSafety.h"

namespace {

constexpr uint32_t stoppedSampleWaitMs = 300;
constexpr float keepoutMm = Config::Advanced::strokeZeroOffsetMm;
constexpr float millimetersPerRevolution =
    Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

struct Reference {
    bool polarityKnown = false;
    int8_t encoderToNativeSign = 0;
    uint32_t polarityContinuity = 0;
    // The encoder count at home and whether it still stands
    // (home_reference_logic.h).
    home_reference::Anchor home;
    bool passStarted = false;
    int32_t passEncoder = 0;
    int32_t passCommand = 0;
    uint32_t passContinuity = 0;
};

Reference reference;
portMUX_TYPE referenceMux = portMUX_INITIALIZER_UNLOCKED;

// The servo has stopped answering. An anchor that stood is lost, and the
// loss is remembered for whoever decides whether the machine is still homed.
void loseHome() {
    portENTER_CRITICAL(&referenceMux);
    reference.home.observe(false, 0);
    portEXIT_CRITICAL(&referenceMux);
}

bool readFreshTelemetry(OssmHatTelemetry &sample) {
    if (ossmHatDetected() && readOssmHatTelemetry(sample)) return true;
    // A disconnected/restarted motor may have a different encoder origin.
    // Never revive its previous home anchor merely because replies resume.
    loseHome();
    return false;
}

enum class StoppedSample { Fresh, SettledHome };

bool captureStoppedSample(OssmHatTelemetry &sample, int32_t &command,
                          StoppedSample mode = StoppedSample::Fresh) {
    if (!ossmHatDetected() || stepper == nullptr || stepper->isRunning() ||
        stepperFrame != StepperFrame::Native)
        return false;

    command = stepper->getCurrentPosition();
    const uint32_t started = millis();
    motor_feedback_logic::StationaryEncoderWindow window;
    uint32_t continuity = 0;
    while (static_cast<uint32_t>(millis() - started) < stoppedSampleWaitMs) {
        if (stepper->isRunning() || stepper->getCurrentPosition() != command ||
            stepperFrame != StepperFrame::Native)
            return false;
        if (readOssmHatTelemetry(sample)) {
            const uint32_t sinceStopped = sample.updatedAtMs - started;
            if (sinceStopped != 0 && sinceStopped < 0x80000000U) {
                if (mode == StoppedSample::Fresh) return true;
                if (sample.continuity != continuity) {
                    window.reset();
                    continuity = sample.continuity;
                }
                // The final STEP can precede shaft rest. Anchor home after
                // at least 60 ms inside half a native step of encoder travel.
                constexpr double halfStepCounts =
                    motor_feedback_logic::encoderCountsPerRevolution / (2.0 * Config::Driver::motorStepPerRevolution);
                if (window.update(sample.sequence, sample.updatedAtMs, sample.positionCounts, halfStepCounts, 60))
                    return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}

bool measuredPositionMm(float &position, OssmHatTelemetry *reading = nullptr) {
    OssmHatTelemetry sample;
    if (!readFreshTelemetry(sample)) return false;
    if (reading != nullptr) *reading = sample;

    portENTER_CRITICAL(&referenceMux);
    // The service observes every frame, including outages entirely between
    // two low-rate BLE/MQTT reads. Such an outage can reset the motor's
    // absolute counter, so an anchor of another continuity is given up.
    const bool stands = reference.home.observe(true, sample.continuity);
    const Reference saved = reference;
    portEXIT_CRITICAL(&referenceMux);
    if (!stands || !saved.polarityKnown) return false;

    const double nativeMm = motor_feedback_logic::nativePositionMm(
        sample.positionCounts, saved.home.encoder(), saved.encoderToNativeSign,
        millimetersPerRevolution);
    position = static_cast<float>(motor_feedback_logic::positionInFrameMm(
        nativeMm, stepperFrame == StepperFrame::StrokeEngine, keepoutMm));
    return std::isfinite(position);
}

}  // namespace

float getMotorPositionMm() {
    float measured;
    if (measuredPositionMm(measured)) return measured;
    return stepper == nullptr ? 0.0f
                             : static_cast<float>(stepper->getCurrentPosition()) /
                                   Config::Driver::stepsPerMM;
}

bool motorPositionUsesRs485() {
    float measured;
    return measuredPositionMm(measured);
}

bool motorHomeReferenceLost() {
    // Look at the newest reading first: nothing else may have since the gap.
    float measured;
    (void)measuredPositionMm(measured);
    portENTER_CRITICAL(&referenceMux);
    const bool lost = reference.home.lost();
    portEXIT_CRITICAL(&referenceMux);
    return lost;
}

bool readMotorPositionSample(MotorPositionSample &out) {
    OssmHatTelemetry sample;
    if (!measuredPositionMm(out.positionMm, &sample)) return false;
    out.voltageVolts = sample.voltageVolts;
    out.sampledAtMs = sample.updatedAtMs;
    out.sequence = sample.sequence;
    return true;
}

bool readMotorCurrentAmps(float &amps) {
    OssmHatTelemetry sample;
    if (!readFreshTelemetry(sample) || !std::isfinite(sample.currentAmps) ||
        sample.currentAmps < 0)
        return false;
    amps = sample.currentAmps;
    return true;
}

bool readMotorVoltageVolts(float &volts) {
    OssmHatTelemetry sample;
    if (!readFreshTelemetry(sample) || !std::isfinite(sample.voltageVolts) ||
        sample.voltageVolts < 0)
        return false;
    volts = sample.voltageVolts;
    return true;
}

bool beginMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    if (!commitMotorHomingState(ticket, [] {
        portENTER_CRITICAL(&referenceMux);
        reference.home.clear();
        reference.passStarted = false;
        portEXIT_CRITICAL(&referenceMux);
        return true;
    })) return false;
    OssmHatTelemetry sample;
    int32_t command;
    if (!captureStoppedSample(sample, command)) return false;
    // Capture waits for a new physical sample. Publish only if its original
    // request still owns homing after that wait (including Stop -> new Home).
    return commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        reference.passEncoder = sample.positionCounts;
        reference.passCommand = command;
        reference.passContinuity = sample.continuity;
        reference.passStarted = true;
        portEXIT_CRITICAL(&referenceMux);
        return true;
    });
}

bool finishMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    Reference start;
    if (!commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        start = reference;
        reference.passStarted = false;
        portEXIT_CRITICAL(&referenceMux);
        return true;
    }) || !start.passStarted) return false;
    OssmHatTelemetry sample;
    int32_t command;
    if (!captureStoppedSample(sample, command)) return false;
    if (sample.continuity != start.passContinuity) {
        commitMotorHomingState(ticket, [] {
            portENTER_CRITICAL(&referenceMux);
            reference.polarityKnown = false;
            reference.home.clear();
            portEXIT_CRITICAL(&referenceMux);
            return true;
        });
        return false;
    }
    const int8_t learned = motor_feedback_logic::learnNativePolarity(
        start.passEncoder, sample.positionCounts, start.passCommand, command,
        Config::Driver::motorStepPerRevolution,
        5.0 * Config::Driver::stepsPerMM);
    if (learned == 0) return false;
    return commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        const bool consistent = !reference.polarityKnown ||
            reference.encoderToNativeSign == learned;
        reference.polarityKnown = consistent;
        reference.encoderToNativeSign = consistent ? learned : 0;
        reference.polarityContinuity = consistent ? sample.continuity : 0;
        reference.home.clear();
        portEXIT_CRITICAL(&referenceMux);
        return consistent;
    });
}

bool rebaseMotorFeedbackAtHome(homing_session::Ticket ticket) {
    if (!commitMotorHomingState(ticket, [] {
        portENTER_CRITICAL(&referenceMux);
        reference.home.clear();
        portEXIT_CRITICAL(&referenceMux);
        return true;
    })) return false;
    OssmHatTelemetry sample;
    int32_t command;
    if (!captureStoppedSample(sample, command, StoppedSample::SettledHome) || command != 0) return false;
    return commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        if (reference.polarityKnown && reference.polarityContinuity == sample.continuity)
            reference.home.set(sample.positionCounts, sample.continuity);
        else
            reference.home.clear();
        const bool valid = reference.home.known();
        portEXIT_CRITICAL(&referenceMux);
        return valid;
    });
}

#else
#include <cmath>
#include "services/motor.h"
#include "services/motorSafety.h"

// ALT retains the existing telemetry reader and STEP/DIR coordinate model.
float getMotorPositionMm() { return motor::getPositionMm(); }
bool motorPositionUsesRs485() { return motor::hasHat(); }
// This board has no measured home: it follows the command counter.
bool motorHomeReferenceLost() { return false; }
// The ALT board reads its HAT but never writes to the drive.
bool readMotorPositionSample(MotorPositionSample &) { return false; }
bool readMotorCurrentAmps(float &amps) {
    if (!motor::hasHat()) return false;
    amps = motor::getCurrent();
    return std::isfinite(amps) && amps >= 0;
}
bool readMotorVoltageVolts(float &volts) {
    if (!motor::hasHat()) return false;
    volts = motor::getVoltage();
    return std::isfinite(volts) && volts >= 0;
}
bool beginMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}
bool finishMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}
bool rebaseMotorFeedbackAtHome(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}
#endif
