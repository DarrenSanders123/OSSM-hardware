#pragma once

#include <cstddef>

// Checks on what the dashboard sends back for the pairing page. Pure logic,
// testable on the native platform.
namespace pairing_logic {

// The dashboard issues 6-character codes of capital letters and digits. The
// code is shown on the pairing page, put into the pairing QR code's URL and
// forwarded in the Bluetooth state, so anything else is refused.
constexpr std::size_t MIN_PAIRING_CODE_LENGTH = 4;
constexpr std::size_t MAX_PAIRING_CODE_LENGTH = 12;

inline bool isPairingCodeCharacter(const char character) {
    return (character >= 'A' && character <= 'Z') ||
           (character >= '0' && character <= '9');
}

// 4 to 12 characters of [A-Z0-9]. A null pointer (no code, or a code that is
// not a string) is not valid.
inline bool isValidPairingCode(const char *code) {
    if (code == nullptr) return false;
    std::size_t length = 0;
    for (; code[length] != '\0'; ++length) {
        if (length == MAX_PAIRING_CODE_LENGTH) return false;
        if (!isPairingCodeCharacter(code[length])) return false;
    }
    return length >= MIN_PAIRING_CODE_LENGTH;
}

}  // namespace pairing_logic
