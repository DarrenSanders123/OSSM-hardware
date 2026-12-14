#pragma once

#include <cstdint>

// Fleshy Thrust Sync position decoding. Shared by the firmware and the native
// FTS decode tests.

namespace fts_logic {

/// The protocol's position byte runs from 0 to 180.
constexpr uint8_t kMaxPositionByte = 180;

/// Decode a position byte into the 0-100 percent the streaming queue takes
/// (byte / 1.8, truncated). A byte above 180 is outside the protocol: it is
/// refused, so the caller drops the write instead of streaming a position
/// past 100 %.
inline bool decodePosition(uint8_t positionByte, uint8_t &percent) {
    if (positionByte > kMaxPositionByte) return false;
    percent = static_cast<uint8_t>(positionByte / 1.8);
    return true;
}

}  // namespace fts_logic
