#pragma once

#include <cstdint>

// Development builds report how often the screen loops run and what each
// screen update costs, once a second on USB serial:
//
//   DISPLAY_RATE loop=118 draw=61 tiles=244 draw_us_avg=1830 draw_us_max=5120 gap_ms_max=9 i2c=400000
//
// loop        screen-loop iterations (how often the knobs are read)
// draw        screen updates that reached the panel
// tiles       8x8 tiles sent (a whole screen is 128)
// draw_us_*   time on the I2C bus per update
// gap_ms_max  longest pause between two loop iterations (a freeze shows here)
//
// Staging and production builds compile this away.
namespace displayStats {
#ifdef VERSIONDEV
void loop();
void draw(uint32_t microseconds, uint32_t tiles);
// Prints the line when a second has passed. Call outside the display mutex.
void report();
#else
inline void loop() {}
inline void draw(uint32_t, uint32_t) {}
inline void report() {}
#endif
}  // namespace displayStats
