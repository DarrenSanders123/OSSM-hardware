#pragma once

#include <cstdint>
#include <cstring>

// The OLED keeps its own copy of the picture. Sending only the 8x8 tiles that
// differ from what it already shows turns most screen updates into a few
// milliseconds on the I2C bus instead of a whole 1024-byte frame (about 30 ms
// at 400 kHz). Pure logic, no hardware.
//
// U8g2's full buffer for a 128x64 SSD1306 is eight rows of 128 bytes; every
// byte is one pixel column of a row, so a tile is eight consecutive bytes.
namespace display_diff {

constexpr int tileColumns = 16;
constexpr int tileRows = 8;
constexpr int tileBytes = 8;
constexpr int rowBytes = tileColumns * tileBytes;
constexpr int frameBytes = rowBytes * tileRows;
constexpr int maxSpans = 6;

struct Span {
    uint8_t column = 0;  // first tile
    uint8_t count = 0;   // tiles
};

// Runs of changed tiles in one 128-byte row. A run costs two extra I2C
// transactions to address, about what two tiles of data cost, so runs with
// fewer than `joinGap` unchanged tiles between them are sent as one.
inline int changedSpans(const uint8_t *shown, const uint8_t *next, Span *spans,
                        int joinGap = 2) {
    int found = 0;
    int unchanged = joinGap;  // tiles since the last changed one
    for (int column = 0; column < tileColumns; ++column) {
        const int offset = column * tileBytes;
        if (memcmp(shown + offset, next + offset, tileBytes) == 0) {
            if (unchanged < tileColumns) ++unchanged;
            continue;
        }
        if (found > 0 && (unchanged < joinGap || found == maxSpans)) {
            Span &last = spans[found - 1];
            last.count = static_cast<uint8_t>(column - last.column + 1);
        } else {
            spans[found].column = static_cast<uint8_t>(column);
            spans[found].count = 1;
            ++found;
        }
        unchanged = 0;
    }
    return found;
}

}  // namespace display_diff
