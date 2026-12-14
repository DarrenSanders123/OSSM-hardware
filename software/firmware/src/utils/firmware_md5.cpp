#include "firmware_md5.h"

#include <Preferences.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>

#include "FirmwareProvenance.h"

namespace {
String cachedMd5;
String cachedSha256;
bool cached = false;

constexpr char store[] = "imageHash";

bool hexOfLength(const String &text, size_t length) {
    if (text.length() != length) return false;
    for (size_t i = 0; i < length; ++i)
        if (!isxdigit(static_cast<unsigned char>(text[i]))) return false;
    return true;
}

// The ELF file's SHA-256 from the app description, then the image header as
// it is in flash (a flashing tool can rewrite the header's flash settings, and
// with them both hashes, without changing the program). Empty when the build
// left the digest blank or the header cannot be read: then nothing is stored.
String imageIdentity() {
    const esp_app_desc_t *description = esp_ota_get_app_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    uint8_t header[24];
    if (description == nullptr || running == nullptr ||
        esp_partition_read(running, 0, header, sizeof(header)) != ESP_OK)
        return {};
    static constexpr char digits[] = "0123456789abcdef";
    String identity;
    identity.reserve(2 * (sizeof(description->app_elf_sha256) + sizeof(header)));
    bool any = false;
    for (const uint8_t byte : description->app_elf_sha256) {
        any = any || byte != 0;
        identity += digits[byte >> 4];
        identity += digits[byte & 0x0f];
    }
    for (const uint8_t byte : header) {
        identity += digits[byte >> 4];
        identity += digits[byte & 0x0f];
    }
    return any ? identity : String();
}
}  // namespace

bool loadStoredImageHashes() {
    if (cached) return true;
    const String identity = imageIdentity();
    if (identity.length() == 0) return false;
    String md5;
    String sha256;
    Preferences prefs;
    if (prefs.begin(store, true)) {
        if (prefs.getString("image", "") == identity) {
            md5 = prefs.getString("md5", "");
            sha256 = prefs.getString("sha256", "");
        }
        prefs.end();
    }
    if (!hexOfLength(md5, 32) || !hexOfLength(sha256, 64)) return false;
    cachedMd5 = md5;
    cachedSha256 = sha256;
    cached = true;
    ESP_LOGW("MD5", "Sketch MD5 from store: %s", cachedMd5.c_str());
    return true;
}

bool imageHashesReady() { return cached; }

void cacheSketchMd5() {
    if (cached) return;
    if (loadStoredImageHashes()) return;
    cached = true;
    const uint32_t startedAt = millis();
    const String identity = imageIdentity();
    cachedMd5 = ESP.getSketchMD5();
    cachedSha256 = firmware::provenance::runningImageSha256().c_str();
    ESP_LOGW("MD5", "Sketch MD5 cached: %s (hashed in %lu ms)", cachedMd5.c_str(),
             static_cast<unsigned long>(millis() - startedAt));
    if (identity.length() == 0 || !hexOfLength(cachedMd5, 32) ||
        !hexOfLength(cachedSha256, 64))
        return;
    Preferences prefs;
    if (prefs.begin(store, false)) {
        // The identity goes in last: a write that is cut short leaves an
        // entry that does not match and is hashed again.
        prefs.remove("image");
        prefs.putString("md5", cachedMd5);
        prefs.putString("sha256", cachedSha256);
        prefs.putString("image", identity);
        prefs.end();
    }
}

const String &sketchMd5() {
    if (!cached) cacheSketchMd5();  // fallback, boot path missed
    return cachedMd5;
}

const String &runningImageSha256Hex() {
    if (!cached) cacheSketchMd5();
    return cachedSha256;
}
