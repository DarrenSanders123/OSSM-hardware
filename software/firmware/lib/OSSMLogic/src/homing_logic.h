#pragma once

#include <cmath>
#include <cstdint>
#include <algorithm>

// Pure logic extracted from src/ossm/homing/homing.cpp.
// No hardware dependencies — testable on native platform.

namespace homing_logic {

/// Check if measured current exceeds the sensorless homing threshold.
/// homing.cpp lines 98-99
inline bool isCurrentOverLimit(float currentReading, float offset,
                               float threshold) {
    return (currentReading - offset) > threshold;
}

enum class SeekResult { Seeking, Contact, TravelEnded, TimedOut };

// Legacy ADC homing only recognizes contact during a live seek. Current that
// rises after the last step cannot establish an end-stop position.
inline SeekResult evaluateSensorlessSeek(bool timedOut, bool running,
                                         float currentRise, float threshold) {
    if (timedOut) return SeekResult::TimedOut;
    if (!running) return SeekResult::TravelEnded;
    if (isCurrentOverLimit(currentRise, 0, threshold)) return SeekResult::Contact;
    return SeekResult::Seeking;
}

/// Calculate the measured stroke from the stepper's current position,
/// clamped to the maximum physical stroke.
/// homing.cpp lines 116-118
inline float calculateMeasuredStroke(int32_t currentPosition,
                                     float maxStrokeSteps) {
    return std::min(static_cast<float>(std::abs(currentPosition)),
                    maxStrokeSteps);
}

// The first pass returns along its measured travel to set up the second
// seek. After the final pass, zero is the retracted, backed-off reference.
// Negative logical positions extend from that reference into calibrated travel.
inline int32_t calculatePostHomingPosition(int16_t sign, float measuredStrokeSteps,
                                           float extensionMm, float stepsPerMm) {
    if (!std::isfinite(measuredStrokeSteps) || measuredStrokeSteps <= 0) return 0;
    if (sign < 0) return static_cast<int32_t>(measuredStrokeSteps);
    if (!std::isfinite(extensionMm) || extensionMm <= 0 ||
        !std::isfinite(stepsPerMm) || stepsPerMm <= 0) return 0;
    const float extensionSteps = std::min(measuredStrokeSteps, extensionMm * stepsPerMm);
    return -static_cast<int32_t>(extensionSteps);
}

// A servo that was left pressing on something goes on pressing after the
// processor restarts: it keeps its STEP target, enable pin or not. A homing
// pass that starts like that reads the press as an end stop on its first
// sample. Before a pass, take the servo's target back to where the carriage
// stands, then seek. The contact thresholds are not involved.
//
// How far the target lies beyond the carriage is the drive's following error
// (registers 0x0C and 0x0D), which says exactly how far to go and which way.
// The reading of the current cannot: a 57AIM30 that has pressed for a few
// seconds halves its own output (register 0x18 went from 560 to 280 and a
// 3.9 A press read 0.86 A), puts it back the moment it is written or the
// carriage moves, and at full output reads the same however deep the target
// lies. Stepping by the current's rise and fall took the restored output for
// "wrong way", went 20 mm deeper into the stop, and let the pass start on the
// halved reading (Test Rig Thailand, 2026-12-11).
struct UnloadTuning {
    // At rest above this, the servo is pushing on something or carrying a
    // load. A 57AIM30 reads 0.004 A free.
    float loadedAmps = 0.3f;
    // A following error at rest above this: the target is somewhere the
    // carriage cannot get to. Free it read 0.01 mm, on a stop 0.8 mm.
    float pressedMm = 0.2f;
    // Past the carriage's own place, so that a stop it had squeezed lets
    // go of it (the rear stop gave about 0.4 mm under a full push).
    float clearanceMm = 1.0f;
    // The furthest the target is taken back. The drive counts one
    // revolution of error, 40 mm.
    float limitMm = 45.0f;
    // After that, while the current still reads loaded: further away in
    // steps of this size, this far at most.
    float stepMm = 0.5f;
    float relaxLimitMm = 5.0f;
    uint8_t maxCorrections = 3;
};

// The drive's following error in encoder counts: registers 0x0C (low word)
// and 0x0D (high word), the target's place minus the carriage's. Read on the
// Test Rig Thailand 57AIM30 it was 7 at rest, -428 and +444 while a homing
// pass moved at 25 mm/s each way, and 17050 with the target 20.8 mm inside
// the rear stop.
constexpr uint8_t followingErrorRegister = 0x0C;
inline int32_t followingErrorCounts(uint16_t lowWord, uint16_t highWord) {
    return static_cast<int32_t>((static_cast<uint32_t>(highWord) << 16) | lowWord);
}

// Ask loaded() with a reading at rest first: a free carriage needs nothing
// more. Otherwise feed next() the current and the following error, both read
// at rest; do what it answers; feed it the readings taken once the move has
// settled. Offsets are native millimetres from where the STEP target stood at
// first. The following error is the target's place minus the carriage's, in
// millimetres, positive where the encoder counts up. Native pulses count the
// encoder up on the machines measured; a machine that has it the other way
// round shows it in the first correction (the error grows by what was meant
// to cancel it) and the second one goes the right way.
class RestUnload {
  public:
    enum class Action : uint8_t { Proceed, Move, Fail };
    struct Step {
        Action action;
        float offsetMm;
    };

    // contactAmps is the pass's own end-stop threshold. A load that stays
    // after the target is back at the carriage but that reads below it
    // cannot be taken for a stop, so the pass may start.
    explicit RestUnload(float contactAmps, UnloadTuning tuning = {})
        : contactAmps_(contactAmps), tuning_(tuning) {}

    bool loaded(float currentAmps) const {
        return !(currentAmps <= tuning_.loadedAmps);
    }
    // False once only the current is read (the steps after a correction).
    bool needsError() const { return phase_ == Phase::Correcting; }

    Step next(float currentAmps, float errorMm) {
        if (phase_ == Phase::Finished) return {result_, offsetMm_};
        if (!std::isfinite(currentAmps) || !validTuning()) return finish(Action::Fail);
        if (phase_ == Phase::Relaxing) return relax(currentAmps);
        if (!std::isfinite(errorMm)) return finish(Action::Fail);
        if (corrections_ > 0 && std::fabs(lastMoveMm_) > 0) {
            // What the last move did to the error tells which way native
            // steps count on this machine.
            const float gain = (errorMm - lastErrorMm_) / lastMoveMm_;
            if (gain < -0.5f) polarity_ = -polarity_;
        }
        if (std::fabs(errorMm) <= tuning_.pressedMm) {
            // The target is where the carriage is. Never pressed: a steady
            // load, or nothing. Pressed until now: see that the stop has let
            // go of it.
            if (corrections_ == 0) return finish(Action::Proceed);
            phase_ = Phase::Relaxing;
            return relax(currentAmps);
        }
        if (corrections_ >= tuning_.maxCorrections) return finish(Action::Fail);
        // The carriage's own place, and a little past it.
        const float away = errorMm > 0 ? -1.0f : 1.0f;
        const float move = static_cast<float>(polarity_) *
                           (-errorMm + away * tuning_.clearanceMm);
        if (std::fabs(offsetMm_ + move) > tuning_.limitMm) return finish(Action::Fail);
        ++corrections_;
        lastErrorMm_ = errorMm;
        lastMoveMm_ = move;
        awayNative_ = move > 0 ? 1 : -1;
        offsetMm_ += move;
        return {Action::Move, offsetMm_};
    }

    // True once it has asked for a move: the servo was pressing at rest.
    bool wasPressed() const { return corrections_ > 0; }
    // Where the target stands (or was last sent), from where it stood.
    float offsetMm() const { return offsetMm_; }

  private:
    enum class Phase : uint8_t { Correcting, Relaxing, Finished };

    bool validTuning() const {
        return std::isfinite(contactAmps_) && tuning_.loadedAmps >= 0 &&
               tuning_.pressedMm > 0 && tuning_.clearanceMm >= 0 &&
               tuning_.limitMm > tuning_.clearanceMm && tuning_.stepMm > 0 &&
               tuning_.relaxLimitMm >= 0 && tuning_.maxCorrections > 0;
    }
    Step relax(float currentAmps) {
        if (currentAmps <= tuning_.loadedAmps) return finish(Action::Proceed);
        if (relaxedMm_ + tuning_.stepMm > tuning_.relaxLimitMm + 1e-4f ||
            std::fabs(offsetMm_) + tuning_.stepMm > tuning_.limitMm)
            return finish(currentAmps < contactAmps_ ? Action::Proceed : Action::Fail);
        relaxedMm_ += tuning_.stepMm;
        offsetMm_ += static_cast<float>(awayNative_) * tuning_.stepMm;
        return {Action::Move, offsetMm_};
    }
    Step finish(Action result) {
        phase_ = Phase::Finished;
        result_ = result;
        return {result_, offsetMm_};
    }

    float contactAmps_;
    UnloadTuning tuning_;
    Phase phase_ = Phase::Correcting;
    Action result_ = Action::Proceed;
    int8_t polarity_ = 1;
    int8_t awayNative_ = 0;
    uint8_t corrections_ = 0;
    float offsetMm_ = 0;
    float lastErrorMm_ = 0;
    float lastMoveMm_ = 0;
    float relaxedMm_ = 0;
};

/// Check if homing has exceeded the timeout.
/// homing.cpp line 81
inline bool isHomingTimedOut(uint32_t elapsedMs, uint32_t timeoutMs) {
    return elapsedMs > timeoutMs;
}

/// Check if the measured stroke is too short for safe operation.
/// homing.cpp lines 147-148 (homing::isStrokeTooShort)
inline bool isStrokeTooShortLogic(float measuredStrokeSteps,
                                  float minStrokeLengthMm) {
    return measuredStrokeSteps <= minStrokeLengthMm;
}

}  // namespace homing_logic
