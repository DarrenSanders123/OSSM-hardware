#pragma once

#include <cmath>
#include <cstdint>

#include "force_limit_logic.h"

// The force gauge a remote draws for a machine with an OSSM HAT: the live
// reading on the Force Limit's own scale. Pure logic, no hardware. See
// force_limit_logic.h for what the reading is (the drive's supply current)
// and how the ceiling follows the setting.
namespace force_gauge {

// The setting whose ceiling a reading would just meet, 0-100: the inverse of
// force_limit::ceilingAmps. A reading at the ceiling of a 30 % limit reads
// 30, so the gauge and the Force Limit share one scale and meet where the
// machine backs off. The sign of the reading is ignored. 0 for a reading
// that is not a number or an invalid range.
inline int percent(float amps, float minimumAmps, float maximumAmps) {
    return force_limit::percentOfAmps(amps, minimumAmps, maximumAmps);
}

// The highest recent reading. A remote hears from the machine a few times a
// second and the load of a stroke peaks for less than that, so the newest
// reading alone would miss most peaks. The level jumps up with a reading,
// stays for holdMs, then falls at fallPerSecond amps until the readings
// catch it. Without readings it falls to zero. Any number of readers may
// look at the level; none of them resets it.
class Meter {
  public:
    explicit Meter(uint32_t holdMs = 300, float fallPerSecond = 2.0f)
        : holdMs_(holdMs), fallPerSecond_(fallPerSecond) {}

    void reset() {
        level_ = 0;
        started_ = false;
    }

    // `amps` is the newest reading, NAN when there is none this time.
    float update(float amps, uint32_t nowMs) {
        const uint32_t elapsed = started_ ? nowMs - lastMs_ : 0;
        started_ = true;
        lastMs_ = nowMs;
        if (nowMs - peakAtMs_ > holdMs_) {
            level_ -= fallPerSecond_ * elapsed / 1000.0f;
            if (level_ < 0) level_ = 0;
        }
        const float size = std::fabs(amps);
        if (std::isfinite(size) && size >= level_) {
            level_ = size;
            peakAtMs_ = nowMs;
        }
        return level_;
    }

    float level() const { return level_; }

  private:
    uint32_t holdMs_;
    float fallPerSecond_;
    float level_ = 0;
    bool started_ = false;
    uint32_t lastMs_ = 0;
    uint32_t peakAtMs_ = 0;
};

}  // namespace force_gauge
