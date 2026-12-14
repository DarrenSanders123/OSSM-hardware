#pragma once

#include <cstdint>

// The speed knob is a potentiometer on an ADC pin. Its reading is the average
// of the last `capacity` samples, as before, but the samples arrive a few at a
// time from a loop that keeps running, instead of one blocking 50 ms read:
// the screen loop used to stop for that long on every pass. Pure logic.
namespace knob_filter {

class MovingAverage {
  public:
    static constexpr int capacity = 48;

    void reset() {
        count_ = 0;
        next_ = 0;
        sum_ = 0;
    }

    void push(uint16_t raw) {
        if (count_ == capacity) sum_ -= samples_[next_];
        else ++count_;
        samples_[next_] = raw;
        sum_ += raw;
        next_ = (next_ + 1) % capacity;
    }

    bool full() const { return count_ == capacity; }

    // Percent of the 12-bit range, like getAnalogAveragePercent().
    float percent() const {
        if (count_ == 0) return 0.0f;
        return 100.0f * (static_cast<float>(sum_) / static_cast<float>(count_)) / 4096.0f;
    }

  private:
    uint16_t samples_[capacity] = {};
    uint8_t count_ = 0;
    uint8_t next_ = 0;
    uint32_t sum_ = 0;
};

// The knob takes the speed back from Bluetooth when it is turned down by more
// than `threshold` percent. That used to compare two readings about 150 ms
// apart; the loop now runs every few milliseconds, so the reference reading
// is only replaced every `windowMs`.
class TurnDetector {
  public:
    explicit TurnDetector(float threshold = 2.0f, uint32_t windowMs = 150)
        : threshold_(threshold), windowMs_(windowMs) {}

    void reset(float percent, uint32_t nowMs) {
        reference_ = percent;
        referenceAtMs_ = nowMs;
    }

    // True when the knob moved more than the threshold within the window.
    bool turned(float percent, uint32_t nowMs) {
        const float moved = percent > reference_ ? percent - reference_ : reference_ - percent;
        const bool result = moved > threshold_;
        if (result || nowMs - referenceAtMs_ >= windowMs_) reset(percent, nowMs);
        return result;
    }

  private:
    float threshold_;
    uint32_t windowMs_;
    float reference_ = 0;
    uint32_t referenceAtMs_ = 0;
};

}  // namespace knob_filter
