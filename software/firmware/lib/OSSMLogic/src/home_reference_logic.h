#pragma once

#include <cstdint>

// The measured home of a machine with an OSSM HAT: the servo's encoder count
// at the homed position, taken when a homing run ends. Every measured
// position is that count's distance from the newest reading.
//
// The servo's counter starts again when its power is cycled, and the servo
// forgets its STEP target with it, so the anchor and the step count both stop
// describing where the carriage is. The firmware cannot ask the servo whether
// it restarted. What it can see is the telemetry continuity (OssmHatTelemetry):
// a number that changes whenever no valid reading arrived for longer than the
// freshness window (250 ms, about ten polls in a row). One lost reply is asked
// for again within 40 ms and changes nothing.
//
// The rule: the anchor stands while the servo's readings are fresh and of the
// continuity it was taken in. The first reading that is stale or of another
// continuity ends it, and the loss is remembered until the next homing run
// starts. A machine that was homed on that anchor must home again before a
// mode starts (dropsHome); a pattern that is already running is left to end
// the way it would have.
namespace home_reference {

class Anchor {
  public:
    // A homing pass takes over: nothing is known and nothing is owed.
    void clear() {
        known_ = false;
        lost_ = false;
    }

    void set(int32_t encoder, uint32_t continuity) {
        encoder_ = encoder;
        continuity_ = continuity;
        known_ = continuity != 0;
        lost_ = false;
    }

    // The servo's newest reading: `fresh` is false when it has not answered
    // inside the freshness window. Returns whether the anchor stands.
    bool observe(bool fresh, uint32_t continuity) {
        if (!known_) return false;
        if (fresh && continuity == continuity_) return true;
        known_ = false;
        lost_ = true;
        return false;
    }

    bool known() const { return known_; }
    // An anchor stood and ended outside a homing run.
    bool lost() const { return lost_; }
    int32_t encoder() const { return encoder_; }
    uint32_t continuity() const { return continuity_; }

  private:
    bool known_ = false;
    bool lost_ = false;
    int32_t encoder_ = 0;
    uint32_t continuity_ = 0;
};

// True when a homed machine must give up its home now: its measured
// reference is gone and no pattern is running. While one runs the home is
// kept, so the pattern is not cut off in mid-stroke; the check where the next
// mode starts drops it then.
inline bool dropsHome(bool homed, bool referenceLost, bool playing) {
    return homed && referenceLost && !playing;
}

}  // namespace home_reference
