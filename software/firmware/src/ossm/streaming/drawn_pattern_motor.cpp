#include "drawn_pattern_motor.h"
#include <cmath>

#include "constants/Config.h"
#include "ossm/state/calibration.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/state/settings.h"
#include "services/communication/queue.h"
#include "services/motorMotion.h"
#include "services/ossmHat.h"
#include "services/motorSafety.h"
#include "services/stepper.h"
#include "streaming_logic.h"

namespace streaming::pattern_motor {
uint32_t now() { return millis(); }
bool current(uint64_t revision) { return motorSafetyEventCurrent(revision); }

static bool withinPercent(float value) {
    return std::isfinite(value) && value >= 0 && value <= 100;
}

void setSensation(uint8_t value) { play_controls::setRemoteControl(PlayControls::SENSATION, value); }

State read(uint64_t revision, bool annotated) {
    State state;
    if (stepper == nullptr || !calibration.isHomed || stepperFrame != StepperFrame::Native ||
        !current(revision) || !motorSafetyCanEnableOutputs()) return state;
    const auto s = settings.speed, a = settings.sensation;
    const auto stroke = settings.stroke, depth = settings.depth;
    const auto rail = calibration.measuredStrokeSteps;
    if (!withinPercent(s) || !withinPercent(a) || !withinPercent(stroke) || !withinPercent(depth) ||
        !std::isfinite(rail) || rail <= 0 || rail > Config::Driver::maxStrokeSteps) return state;
    const auto span = streaming_logic::calculateMaxStroke(stroke, depth, rail);
    const auto offset = streaming_logic::calculateDepthOffset(rail, span, depth);
    state.from = -offset - span;
    state.to = -offset;
    state.nominalSpeed = Config::Driver::maxSpeedMmPerSecond * Config::Driver::stepsPerMM;
    state.fullSpeed = state.nominalSpeed;
    state.speedPercent = s;
    state.sensationControlsMotion = annotated;
    state.sensationPercent = a;
    state.strokePercent = stroke;
    state.depthPercent = depth;
    state.rail = rail;
    state.fraction = s / 100.0;
    state.strength = a / 100.0;
    state.stepsPerMm = Config::Driver::stepsPerMM;
    state.acceleration =
        baseAcceleration(Config::Driver::maxAcceleration * Config::Driver::stepsPerMM);
    state.serial = motorMotionUsesSerial();
    if (state.serial) {
        const auto caps = getOssmHatPositionStatus();
        const double stepsPerRpm = Config::Driver::motorStepPerRevolution / 60.0;
        // Serial samples may move at most one millimetre per 20 ms update.
        state.fullSpeed = std::min({state.fullSpeed, caps.maximumSpeedRpm * stepsPerRpm,
                                    state.stepsPerMm * 50.});
        state.acceleration = std::min(state.acceleration, caps.accelerationRpmPerSec * stepsPerRpm);
    }
    state.speed = state.fullSpeed * state.fraction;
    state.ready = true;
    return state;
}

void readFiniteState(State &state, bool checkQueue) {
    state.moving = stepper->isRunning();
    // Entry completion consumes the position only after the move stops.
    if (!state.moving) state.position = stepper->getCurrentPosition();
    if (checkQueue) state.queued = !targetQueue.empty();
}

bool configureEntry(uint64_t revision, const State &caps) {
    return runMotorPatternCommand(revision, [&] {
        stepper->setSpeedInHz(static_cast<uint32_t>(std::max(1., caps.speed)));
        stepper->setAcceleration(static_cast<int32_t>(caps.acceleration));
        return true;
    });
}
FrameResult submit(int32_t target, uint64_t revision, bool serial, uint16_t crossing, unsigned followingHolds) {
    FrameResult result{Frame::Rejected, "guard"};
    const uint32_t start = micros();
    uint32_t gateUs = 0;
    if (!runMotorPatternCommand(revision, [&] {
        gateUs = micros() - start;
        result = submitPatternFrame(target, revision, serial, crossing, followingHolds);
        return true;
    })) return {Frame::Rejected, "guard", 0, drawn_pattern::FrameTiming::Unknown, micros() - start};
    result.commandGateUs = gateUs;
    return result;
}
void submitPrepared(drawn_pattern::PulseBatch &batch, drawn_pattern::PreparedPulses::Target first,
                    const drawn_pattern::PreparedPulses &next, uint64_t revision,
                    const State &caps, bool (*mayContinue)()) {
    const uint32_t start = micros();
    uint32_t gateUs = 0;
    const bool authorized = runMotorPatternCommand(revision, [&] {
        gateUs = micros() - start;
        const auto stillRequested = [&] {
            return mayContinue() && !motorHomingSessionActive() &&
                   calibration.isHomed && stepperFrame == StepperFrame::Native &&
                   calibration.measuredStrokeSteps == caps.rail && settings.speed == caps.speedPercent &&
                   (!caps.sensationControlsMotion || settings.sensation == caps.sensationPercent) &&
                   settings.stroke == caps.strokePercent &&
                   settings.depth == caps.depthPercent;
        };
        // A command may have waited for another motor operation to release
        // this lock. Revalidate user intent at admission and at every seam.
        if (stillRequested()) {
            batch.submit(first, next, [&](auto target) {
                // Each write checks the current owner, live guard, backend and
                // actual remaining peripheral time and queue slots.
                // The burst itself admits the next write. Only combine true
                // waits within this one hardware command.
                return submitPatternFrame(target.position, revision, false, target.crossing,
                                          target.followingHolds, false);
            }, stillRequested, patternServiceMicros, now);
        } else {
            batch.controlsChanged = true;
        }
        return true;
    });
    if (!authorized) {
        // The safety owner can revoke before this lock or during the final
        // append. Its immediate physical cut supersedes the whole session.
        batch.revoke(patternServiceMicros());
    }
    batch.attempts[0].result.commandGateUs = authorized ? gateUs : micros() - start;
}
bool pulseClockRunning() {
    auto *pulse = getMotorPulseStepper();
    return pulse && pulse->isQueueRunning();
}
Park park(uint64_t revision, int32_t target, bool draining) {
    Park result = Park::Failed;
    if (!runMotorPatternCommand(revision, [&] {
        result = parkPatternMotion(revision, target, draining);
        return true;
    })) return Park::Failed;
    return result;
}
void stop(uint64_t revision) {
    stopPatternMotion(revision);
}
}
