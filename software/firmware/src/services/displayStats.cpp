#include "displayStats.h"

#ifdef VERSIONDEV
#include <Arduino.h>
#include <Wire.h>
#include <atomic>

namespace displayStats {
namespace {
std::atomic<uint32_t> loops{0}, draws{0}, tilesSent{0}, drawUs{0}, drawUsMax{0};
std::atomic<uint32_t> lastLoopMs{0}, gapMsMax{0};
uint32_t reportedAt = 0;

void raise(std::atomic<uint32_t> &maximum, uint32_t value) {
    uint32_t seen = maximum.load();
    while (value > seen && !maximum.compare_exchange_weak(seen, value)) {}
}
}  // namespace

void loop() {
    const uint32_t now = millis();
    const uint32_t last = lastLoopMs.exchange(now);
    // A new screen starts its own loop: do not count the hand-over as a gap.
    if (last != 0 && now - last < 5000) raise(gapMsMax, now - last);
    ++loops;
}

void draw(uint32_t microseconds, uint32_t tiles) {
    ++draws;
    tilesSent += tiles;
    drawUs += microseconds;
    raise(drawUsMax, microseconds);
}

void report() {
    const uint32_t now = millis();
    if (now - reportedAt < 1000) return;
    reportedAt = now;
    const uint32_t loopCount = loops.exchange(0), drawCount = draws.exchange(0);
    const uint32_t tiles = tilesSent.exchange(0), total = drawUs.exchange(0);
    const uint32_t longest = drawUsMax.exchange(0), gap = gapMsMax.exchange(0);
    if (loopCount == 0 && drawCount == 0) return;
    Serial.printf("DISPLAY_RATE loop=%lu draw=%lu tiles=%lu draw_us_avg=%lu draw_us_max=%lu gap_ms_max=%lu i2c=%lu\n",
                  static_cast<unsigned long>(loopCount), static_cast<unsigned long>(drawCount),
                  static_cast<unsigned long>(tiles),
                  static_cast<unsigned long>(drawCount ? total / drawCount : 0),
                  static_cast<unsigned long>(longest), static_cast<unsigned long>(gap),
                  static_cast<unsigned long>(Wire.getClock()));
}
}  // namespace displayStats
#endif
