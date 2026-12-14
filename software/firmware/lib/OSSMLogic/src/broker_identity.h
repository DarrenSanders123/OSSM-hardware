#pragma once

#include <cstddef>
#include <cstdint>

// How an OSSM names itself to the dashboard and the broker.
//
// Each OSSM keeps a random secret of its own in NVS and sends it with every
// sign-in; the dashboard binds it at the first sign-in that carries it. A
// signed-in OSSM is given a broker login of its own, which it uses as its
// MQTT username and client id, and it publishes under ossm/<login>. An OSSM
// without one keeps the build's broker login and ossm/<MAC>.
//
// Formats are the dashboard's: rad-app apps/web/src/lib/lockbox-device/
// identity.ts (secret) and packages/supabase/scripts/
// generate-lockbox-emqx-pool.mjs (login and password).
namespace broker_identity {

constexpr size_t kSecretBytes = 32;
// base64url of kSecretBytes, without padding.
constexpr size_t kSecretChars = 43;
// "ossm-" and a lowercase UUID.
constexpr size_t kLoginChars = 41;
constexpr size_t kPasswordMinChars = 16;
constexpr size_t kPasswordMaxChars = 64;
// Refusals of the OSSM's own login, in a row, before a boot goes back to the
// build's login: a login handed out before the broker knew it must not keep
// the OSSM off the broker.
constexpr uint8_t kRefusalsBeforeBuildLogin = 3;

inline bool isUrlSafe(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
           c == '-' || c == '_';
}

inline bool isLowerHex(char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); }

// Length of a string of url-safe characters, or SIZE_MAX if it holds any
// other character or runs past `limit` characters.
inline size_t urlSafeLength(const char *text, size_t limit) {
    if (text == nullptr) return SIZE_MAX;
    size_t length = 0;
    for (; text[length] != '\0'; length++) {
        if (length >= limit || !isUrlSafe(text[length])) return SIZE_MAX;
    }
    return length;
}

// base64url without padding: 32 bytes become 43 characters and a terminator.
inline void encodeSecret(const uint8_t (&bytes)[kSecretBytes], char (&out)[kSecretChars + 1]) {
    static const char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    size_t o = 0;
    size_t i = 0;
    for (; i + 3 <= kSecretBytes; i += 3) {
        const uint32_t n = (uint32_t(bytes[i]) << 16) | (uint32_t(bytes[i + 1]) << 8) | bytes[i + 2];
        out[o++] = alphabet[(n >> 18) & 63];
        out[o++] = alphabet[(n >> 12) & 63];
        out[o++] = alphabet[(n >> 6) & 63];
        out[o++] = alphabet[n & 63];
    }
    // 32 = 30 + 2: the last two bytes make three characters.
    const uint32_t n = (uint32_t(bytes[i]) << 16) | (uint32_t(bytes[i + 1]) << 8);
    out[o++] = alphabet[(n >> 18) & 63];
    out[o++] = alphabet[(n >> 12) & 63];
    out[o++] = alphabet[(n >> 6) & 63];
    out[o] = '\0';
}

inline bool isSecret(const char *text) { return urlSafeLength(text, kSecretChars) == kSecretChars; }

// "ossm-xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx", lowercase hex.
inline bool isLoginName(const char *text) {
    if (text == nullptr) return false;
    static const char prefix[] = "ossm-";
    for (size_t i = 0; i < 5; i++) {
        if (text[i] != prefix[i]) return false;
    }
    for (size_t i = 5; i < kLoginChars; i++) {
        const size_t at = i - 5;  // position in the UUID
        const bool dash = at == 8 || at == 13 || at == 18 || at == 23;
        if (dash ? text[i] != '-' : !isLowerHex(text[i])) return false;
    }
    return text[kLoginChars] == '\0';
}

inline bool isLoginPassword(const char *text) {
    const size_t length = urlSafeLength(text, kPasswordMaxChars);
    return length != SIZE_MAX && length >= kPasswordMinChars;
}

// MQTT 3.1.1 CONNACK codes that refuse the login itself: 4 (bad user name or
// password) and 5 (not authorized).
inline bool refusesLogin(int connectReturnCode) {
    return connectReturnCode == 4 || connectReturnCode == 5;
}

// Whether the next broker connection uses the OSSM's own login: it has one,
// and the broker has not refused it kRefusalsBeforeBuildLogin times in a row
// on this boot.
inline bool useOwnLogin(bool haveOwnLogin, uint8_t ownRefusals) {
    return haveOwnLogin && ownRefusals < kRefusalsBeforeBuildLogin;
}

// Refusals counted after a connection attempt. Only the own login's refusals
// count; a session with it clears them, and so does a new login (the caller
// resets to 0). Saturates.
inline uint8_t refusalsAfter(uint8_t ownRefusals, bool usedOwnLogin, bool connected,
                             int connectReturnCode) {
    if (!usedOwnLogin) return ownRefusals;
    if (connected) return 0;
    if (!refusesLogin(connectReturnCode)) return ownRefusals;
    return ownRefusals == UINT8_MAX ? ownRefusals : uint8_t(ownRefusals + 1);
}

}  // namespace broker_identity
