#include "display.h"
#include "capturedDisplay.h"
#include "displayStats.h"

#include <atomic>
#include <esp_log.h>

#include "display_diff.h"

SemaphoreHandle_t displayMutex = nullptr;
static auto TAG = "DISPLAY";

static auto ROTATION = U8G2_R0;

U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(ROTATION, Pins::Display::oledReset,
                                            Pins::Remote::displayClock,
                                            Pins::Remote::displayData);

namespace {
// What the panel holds. Compared with U8g2's buffer on every flush.
uint8_t shown[display_diff::frameBytes];
bool shownKnown = false;
int scrubRow = 0;
void (*overlay)() = nullptr;
std::atomic<uint32_t> screenClaim{0};

void sendRow(int row, const display_diff::Span &span) {
    display.updateDisplayArea(span.column, row, span.count, 1);
    const int offset = row * display_diff::rowBytes + span.column * display_diff::tileBytes;
    memcpy(shown + offset, display.getBufferPtr() + offset,
           span.count * display_diff::tileBytes);
}
}  // namespace

void initDisplay() {
    ESP_LOGI(TAG, "Initializing display...");
    if (displayMutex == nullptr) {
        displayMutex = xSemaphoreCreateMutex();
        if (displayMutex == nullptr) {
            ESP_LOGE(TAG, "Failed to create display mutex");
        }
    }
    display.begin();
    display.setI2CAddress(0x3C << 1);  // 0x3C is common for 128x64 OLEDs
    display.setPowerSave(0);
    display.setContrast(255);
    display.clearBuffer();
    display.sendBuffer();
    memset(shown, 0, sizeof(shown));
    shownKnown = true;
#ifdef VERSIONDEV
    startScreenCaptureConsole();
#endif

    ESP_LOGI(TAG, "Display initialization complete.");

#ifdef LOG_SCREEN_STATE
    startScreenLogTask();
#endif
}

void setDisplayOverlay(void (*draw)()) { overlay = draw; }

void flushDisplay() {
    if (overlay != nullptr) overlay();
    display.setMaxClipWindow();
    const uint32_t started = micros();
    const uint8_t *buffer = display.getBufferPtr();
    uint32_t tiles = 0;
    for (int row = 0; row < display_diff::tileRows; ++row) {
        const int offset = row * display_diff::rowBytes;
        display_diff::Span spans[display_diff::maxSpans];
        int count = 1;
        if (shownKnown) {
            count = display_diff::changedSpans(shown + offset, buffer + offset, spans);
        } else {
            spans[0].column = 0;
            spans[0].count = display_diff::tileColumns;
        }
        for (int index = 0; index < count; ++index) {
            sendRow(row, spans[index]);
            tiles += spans[index].count;
        }
    }
    shownKnown = true;
    if (tiles > 0) displayStats::draw(micros() - started, tiles);
}

void refreshPage(bool, bool) { flushDisplay(); }

void scrubDisplay() {
    if (!shownKnown) return;
    display.setMaxClipWindow();
    // The panel's copy, not the buffer: a page may be half drawn.
    const int offset = scrubRow * display_diff::rowBytes;
    uint8_t *buffer = display.getBufferPtr();
    uint8_t held[display_diff::rowBytes];
    memcpy(held, buffer + offset, sizeof(held));
    memcpy(buffer + offset, shown + offset, sizeof(held));
    display.updateDisplayArea(0, scrubRow, display_diff::tileColumns, 1);
    memcpy(buffer + offset, held, sizeof(held));
    scrubRow = (scrubRow + 1) % display_diff::tileRows;
}

uint32_t claimScreen() { return ++screenClaim; }

bool ownsScreen(uint32_t claim) { return screenClaim.load() == claim; }

bool beginPage(uint32_t waitMs) {
    claimScreen();
    return displayMutex != nullptr &&
           xSemaphoreTake(displayMutex, pdMS_TO_TICKS(waitMs)) == pdTRUE;
}

void endPage() {
    flushDisplay();
    xSemaphoreGive(displayMutex);
}
