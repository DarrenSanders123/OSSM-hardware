#include "factoryId.h"

#include "factoryIdRecord.h"

#ifdef ESP_PLATFORM
#include <esp_efuse.h>
#include <sdkconfig.h>
#endif

namespace {
// Written once from setup(), before any reporting task reads it (24 bytes).
factoryId::Reading reading{};
bool loaded = false;

bool readRecord(uint8_t (&record)[factoryId::RECORD_BYTES]) {
#if defined(ESP_PLATFORM) && CONFIG_IDF_TARGET_ESP32
    // DTT and OSSM: BLOCK3 words 6-7 (bits 192-255). They hold data only with
    // coding scheme NONE; under 3/4 coding the API refuses the range and logs
    // an error, so do not ask.
    return esp_efuse_get_coding_scheme(EFUSE_BLK3) == EFUSE_CODING_SCHEME_NONE &&
           esp_efuse_read_block(EFUSE_BLK3, record, 192, 64) == ESP_OK;
#elif defined(ESP_PLATFORM) && CONFIG_IDF_TARGET_ESP32S3
    // LKBX and RADR: BLOCK_USR_DATA (BLOCK3) words 0-1 (bits 0-63).
    return esp_efuse_read_block(EFUSE_BLK3, record, 0, 64) == ESP_OK;
#elif defined(ESP_PLATFORM)
#error "No factory ID location is defined for this chip"
#else
    (void)record;
    return false;
#endif
}
}  // namespace

void loadFactoryId() {
    if (loaded) return;
    uint8_t record[factoryId::RECORD_BYTES] = {};
    const bool readOk = readRecord(record);
    reading = factoryId::decode(readOk, record);
    loaded = true;
}

const char* factoryIdText() {
    loadFactoryId();
    return reading.text;
}
