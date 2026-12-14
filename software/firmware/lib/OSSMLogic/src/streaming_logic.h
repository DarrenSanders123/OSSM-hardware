#pragma once

#include <cmath>
#include <cstdint>
#include <algorithm>

// Shared by the firmware and native streaming tests.

namespace streaming_logic {

inline int waypointDirection(int delta, int previous) {
    return delta == 0 ? previous : (delta > 0 ? 1 : -1);
}

/// Compute max stroke in steps from user percentages and calibration.
inline int32_t calculateMaxStroke(float strokePct, float depthPct,
                                  float measuredStrokeSteps) {
    return std::abs(
        (strokePct / 100.0f) * (depthPct / 100.0f) * measuredStrokeSteps);
}

/// Compute depth offset in steps.
inline int32_t calculateDepthOffset(float measuredStrokeSteps,
                                    int32_t maxStroke, float depthPct) {
    return measuredStrokeSteps * (depthPct / 100.0f) - maxStroke;
}

/// Scale a BLE position percentage (0-100) into a native-frame stepper target
/// (services/stepper.h: extension is negative counts). A percentage outside
/// 0-100 is taken as the nearer end.
///
inline int32_t scaleStreamPosition(int posPercent, int32_t maxStroke,
                                   int32_t depth) {
    posPercent = std::min(std::max(posPercent, 0), 100);
    return -(1 - (static_cast<float>(posPercent) / 100.0f)) * maxStroke - depth;
}

/// Keep a streamed target inside the homed travel. Homing leaves the counter
/// at 0, the retracted end, and the calibrated rail extends from there to
/// -measuredStrokeSteps (native frame: extension is negative counts). Without
/// a measured travel the only target inside it is 0.
inline int32_t clampToHomedTravel(int32_t target, float measuredStrokeSteps) {
    int32_t deepest = 0;
    if (std::isfinite(measuredStrokeSteps)) {
        const double travel = std::fabs(static_cast<double>(measuredStrokeSteps));
        deepest = travel >= static_cast<double>(INT32_MAX)
                      ? -INT32_MAX
                      : -static_cast<int32_t>(travel);
    }
    return std::max(deepest, std::min(target, int32_t{0}));
}

/// Result of motion profile planning.
struct MotionProfile {
    uint32_t speed;
    uint32_t acceleration;
    int32_t distance;         // adjusted if physically impossible
    int32_t targetPosition;   // adjusted if distance was clamped
};

/// Plan a triangular/trapezoidal motion profile for a streaming move.
///
/// Given a distance to travel, available time, and machine limits,
/// computes the required speed and acceleration for a smooth move.
/// If the requested distance exceeds what's physically possible,
/// it clamps the distance and adjusts the target position.
inline MotionProfile planMotion(int32_t currentPosition,
                                int32_t targetPosition, float timeSeconds,
                                uint32_t maxSpeed, uint32_t maxAccel,
                                int32_t stepsPerMm = 1) {
    const int32_t requestedDistance = std::abs(targetPosition - currentPosition);
    if (requestedDistance <= 1 || timeSeconds <= 0.01f || maxSpeed == 0 || maxAccel == 0) {
        return {0, 0, 0, currentPosition};
    }

    // Clamp distance to what's physically achievable
    const float halfTime = timeSeconds / 2.0f;
    const int32_t maxDistance = std::min(maxAccel * halfTime * halfTime,
                                        maxSpeed * timeSeconds);
    int32_t distance = requestedDistance;
    if (requestedDistance > maxDistance) {
        // Leave the existing 2 mm margin on shortened moves. A move that
        // cannot cover the margin holds its position.
        distance = maxDistance - 2 * stepsPerMm;
        if (distance <= 1) return {0, 0, 0, currentPosition};
        targetPosition = currentPosition + (targetPosition > currentPosition ? distance : -distance);
    }

    // Triangular profile: speed = 2 * distance / time
    uint32_t requiredSpeed = (2.0f * distance) / timeSeconds;
    requiredSpeed = std::max(requiredSpeed, 100u);
    requiredSpeed = std::min(requiredSpeed, maxSpeed);

    // Proportion of move at max speed (trapezoid vs triangle)
    float vt = requiredSpeed * timeSeconds;
    float proportion = std::max(-((2.0f * distance - 2.0f * vt) / vt), 0.01f);

    // Acceleration to create the triangle/trapezoid
    uint32_t requiredAccel =
        requiredSpeed / (timeSeconds * proportion / 2.0f);
    requiredAccel = std::max(requiredAccel, 100u);
    requiredAccel = std::min(requiredAccel, maxAccel);

    return {requiredSpeed, requiredAccel, distance, targetPosition};
}

/// After the force limit ends a streamed move, the stream may not push the
/// carriage deeper until it has asked for a retraction. Stroke Engine and
/// Simple Penetration have a retraction to go on to. A stream only has the
/// sender's next point, and that point is often deeper still: without this
/// the carriage would go back into the load at the set speed every time the
/// limiter re-arms. Native frame: extension is negative counts.
class ExtensionHold {
  public:
    void yielded() { held_ = true; }
    void clear() { held_ = false; }
    bool held() const { return held_; }

    /// Whether the move from `current` to `requested` may run. While held,
    /// only a request at least `releaseSteps` behind the carriage runs: that
    /// is the retraction, and it ends the hold. Anything deeper, or a nudge
    /// too small to be a retraction, leaves the carriage where it stopped.
    bool allows(int32_t current, int32_t requested, int32_t releaseSteps) {
        if (!held_) return true;
        const int64_t back = static_cast<int64_t>(requested) - current;
        if (back < std::max<int32_t>(releaseSteps, 1)) return false;
        held_ = false;
        return true;
    }

  private:
    bool held_ = false;
};

}  // namespace streaming_logic
