#pragma once

// The factory device ID that R&D Ops burns into the user eFuse, as described
// in rad-app's apps/lab/EFUSE_DEVICE_ID.md. The record is 8 bytes: tag 0xD1,
// the 48-bit ID big-endian, then the CRC-8 (polynomial 0x07, initial value
// 0x00) of bytes 0-6. Operators see the ID as 1234-5678-9ABC.
//
// Pure and allocation-free, so native tests cover every decision. The OSSM,
// DTT, LKBX and RADR firmware carry the same copy of this file.
#include <cstddef>
#include <cstdint>

namespace factoryId {

constexpr size_t RECORD_BYTES = 8;
constexpr uint8_t RECORD_TAG = 0xD1;
// "1234-5678-9ABC" and its terminator; every state word is shorter.
constexpr size_t TEXT_CAPACITY = 15;

enum class State : uint8_t {
    Valid,       // tag and CRC match, and the ID is not zero
    Empty,       // all eight bytes are zero: no ID has been burned
    Foreign,     // anything else; R&D Ops never overwrites it
    Unreadable,  // not readable as data (ESP32 3/4 coding, or a refused read)
};

// What reports print for a board without a valid ID. A valid ID is the only
// text with dashes, so it can never be mistaken for one of these.
inline const char* stateText(State state) {
    switch (state) {
        case State::Empty:
            return "none";
        case State::Foreign:
            return "foreign";
        case State::Valid:
        case State::Unreadable:
            break;
    }
    return "unreadable";
}

inline uint8_t crc8(const uint8_t* bytes, size_t length) {
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        crc = static_cast<uint8_t>(crc ^ bytes[i]);
        for (unsigned bit = 0; bit < 8U; ++bit) {
            const bool high = (crc & 0x80U) != 0U;
            crc = static_cast<uint8_t>(crc << 1U);
            if (high) crc = static_cast<uint8_t>(crc ^ 0x07U);
        }
    }
    return crc;
}

struct Reading {
    uint64_t id;               // the 48-bit ID; zero unless the state is Valid
    char text[TEXT_CAPACITY];  // what serial reports print as "factory_id"
    State state;
};

inline void copyText(char (&output)[TEXT_CAPACITY], const char* text) {
    size_t i = 0;
    for (; text[i] != '\0' && i + 1 < TEXT_CAPACITY; ++i) output[i] = text[i];
    output[i] = '\0';
}

// Twelve upper-case hex digits in groups of four: 1234-5678-9ABC.
inline void formatId(uint64_t id, char (&output)[TEXT_CAPACITY]) {
    size_t at = 0;
    for (unsigned digit = 12; digit-- > 0;) {
        const unsigned nibble = static_cast<unsigned>((id >> (digit * 4U)) & 0xFU);
        output[at++] = static_cast<char>(nibble < 10U ? '0' + nibble : 'A' + (nibble - 10U));
        if (digit == 8U || digit == 4U) output[at++] = '-';
    }
    output[at] = '\0';
}

// readOk is false when the eFuse API refused the read; the bytes are then
// ignored. Otherwise record holds the 8 bytes in eFuse bit order (byte 0 is
// the lowest byte of the first little-endian eFuse word).
inline Reading decode(bool readOk, const uint8_t (&record)[RECORD_BYTES]) {
    Reading reading{};
    reading.id = 0;
    if (!readOk) {
        reading.state = State::Unreadable;
    } else {
        bool empty = true;
        for (const uint8_t byte : record) empty = empty && byte == 0U;
        uint64_t id = 0;
        for (size_t i = 1; i <= 6; ++i) id = (id << 8U) | record[i];
        if (empty) {
            reading.state = State::Empty;
        } else if (record[0] == RECORD_TAG && record[7] == crc8(record, 7) && id != 0U) {
            reading.state = State::Valid;
            reading.id = id;
        } else {
            reading.state = State::Foreign;
        }
    }
    if (reading.state == State::Valid) {
        formatId(reading.id, reading.text);
    } else {
        copyText(reading.text, stateText(reading.state));
    }
    return reading;
}

}  // namespace factoryId
