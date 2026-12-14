#ifndef UI_QR_CAPACITY_H
#define UI_QR_CAPACITY_H

#include <cstddef>
#include <cstdint>

namespace ui {
    namespace qr {

        // The QR library (ricmoo/QRCode) encodes into a symbol of the version
        // it is given and does not check that the text fits. The ui encodes
        // at error correction level low (ecc 0), so text is checked against
        // that version's capacity first.
        constexpr uint8_t MAX_VERSION = 10;

        // Data codewords at error correction level low, versions 1 to 10
        // (QR code specification; the same numbers as the library's tables).
        constexpr uint16_t DATA_CODEWORDS_LOW[MAX_VERSION] = {
            19, 34, 55, 80, 108, 136, 156, 194, 232, 274,
        };

        // The most bytes of text a symbol of `version` holds at error
        // correction level low, counted in byte mode: a 4-bit mode indicator,
        // a character count of 8 bits (versions 1 to 9) or 16 bits (10 and
        // up), and 8 bits per byte. Text the library encodes as numeric or
        // alphanumeric needs fewer bits, so this bounds any text. Versions
        // outside 1 to 10 hold nothing here.
        constexpr std::size_t byteCapacityLow(uint8_t version) {
            if (version < 1 || version > MAX_VERSION) return 0;
            const std::size_t countBits = version < 10 ? 8 : 16;
            return (DATA_CODEWORDS_LOW[version - 1] * 8u - 4u - countBits) / 8u;
        }

        // Whether `text` fits a symbol of `version` at error correction
        // level low. Reads no further than one byte past the capacity. False
        // for a version outside 1 to 10.
        inline bool fitsLow(const char* text, uint8_t version) {
            const std::size_t capacity = byteCapacityLow(version);
            if (text == nullptr || capacity == 0) return false;
            std::size_t length = 0;
            while (length <= capacity && text[length] != '\0') ++length;
            return length <= capacity;
        }

    }  // namespace qr
}  // namespace ui

#endif  // UI_QR_CAPACITY_H
