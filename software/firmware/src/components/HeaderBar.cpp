#include "HeaderBar.h"

#include <WiFi.h>
#include <atomic>
#include <esp_log.h>
#include <services/board.h>

#include "constants/LogTags.h"
#include "services/communication/nimble.h"
#include "services/displayStats.h"
#include "services/led.h"
#include "services/motor.h"
#include "ui.h"

TaskHandle_t headerBarTaskHandle = nullptr;
bool showHeaderIcons = true;

namespace {
// What the icons last showed. The header task refreshes these; the overlay
// draws from them, so a screen update never calls into the radio stacks.
std::atomic<WifiStatus> shownWifi{WifiStatus::DISCONNECTED};
std::atomic<BleStatus> shownBle{BleStatus::DISCONNECTED};
std::atomic<bool> shownHat{false};

ui::WifiStatus toUi(WifiStatus status) {
    switch (status) {
        case WifiStatus::CONNECTED:  return ui::WifiStatus::CONNECTED;
        case WifiStatus::CONNECTING: return ui::WifiStatus::CONNECTING;
        case WifiStatus::ERROR:      return ui::WifiStatus::ERROR;
        default:                     return ui::WifiStatus::DISCONNECTED;
    }
}

ui::BleStatus toUi(BleStatus status) {
    switch (status) {
        case BleStatus::CONNECTED:   return ui::BleStatus::CONNECTED;
        case BleStatus::CONNECTING:  return ui::BleStatus::CONNECTING;
        case BleStatus::ADVERTISING: return ui::BleStatus::ADVERTISING;
        case BleStatus::ERROR:       return ui::BleStatus::ERROR;
        default:                     return ui::BleStatus::DISCONNECTED;
    }
}

// Runs inside flushDisplay(), with the display mutex held, after the page
// has drawn itself.
void drawIconsOverPage() {
    if (!showHeaderIcons) return;
    ui::HeaderIconsData icons{toUi(shownWifi.load()), toUi(shownBle.load()),
                              shownHat.load()};
    ui::drawHeaderIcons(display.getU8g2(), icons);
}

// True when an icon would look different now.
bool readStatuses() {
    const WifiStatus wifi = getWifiStatus();
    const BleStatus ble = getBleStatus();
    const bool hat = motor::hasHat();
    const bool changed = shownWifi.exchange(wifi) != wifi;
    const bool bleChanged = shownBle.exchange(ble) != ble;
    const bool hatChanged = shownHat.exchange(hat) != hat;
    return changed || bleChanged || hatChanged;
}
}  // namespace

WifiStatus getWifiStatus() {
    wl_status_t wifiStatus = WiFiClass::status();

    switch (wifiStatus) {
        case WL_CONNECTED:
            return WifiStatus::CONNECTED;
        case WL_IDLE_STATUS:
            return WifiStatus::CONNECTING;
        case WL_NO_SSID_AVAIL:
        case WL_CONNECT_FAILED:
        case WL_DISCONNECTED:
        default:
            return WifiStatus::DISCONNECTED;
    }
}

BleStatus getBleStatus() {
    if (pServer == nullptr) {
        return BleStatus::DISCONNECTED;
    }

    if (pServer->getConnectedCount() > 0) {
        return BleStatus::CONNECTED;
    }

    // getAdvertising() returns the advertiser object, never null: ask it.
    if (pServer->getAdvertising()->isAdvertising()) {
        return BleStatus::ADVERTISING;
    }

    return BleStatus::DISCONNECTED;
}

[[noreturn]] void headerBarTask(void* pvParameters) {
    vTaskDelay(1000 / portTICK_PERIOD_MS);

    ESP_LOGI(HEADERBAR_TAG, "Header bar task started");

    bool lastShowState = !showHeaderIcons;
    uint32_t scrubbedAt = millis();

    while (true) {
        displayStats::report();
        const bool show = showHeaderIcons;
        const bool statusChanged = readStatuses();
        const bool shownChanged = show != lastShowState;
        lastShowState = show;

        updateLEDForMachineStatus();

        // A page that hides the icons redraws the corner itself.
        const bool redraw = show && (statusChanged || shownChanged);
        const bool scrub = millis() - scrubbedAt >= 250;
        if (redraw || scrub) {
            if (xSemaphoreTake(displayMutex, 100) == pdTRUE) {
                if (redraw) flushDisplay();
                if (scrub) {
                    scrubDisplay();
                    scrubbedAt = millis();
                }
                xSemaphoreGive(displayMutex);
            } else if (redraw) {
                // Try again on the next pass.
                lastShowState = !show;
                ESP_LOGW(HEADERBAR_TAG, "Failed to acquire display mutex");
            }
        }

        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void initHeaderBar() {
    ESP_LOGI(HEADERBAR_TAG, "Initializing header bar task");

    setDisplayOverlay(drawIconsOverPage);

    BaseType_t result =
        xTaskCreatePinnedToCore(headerBarTask, "headerBar",
                                4 * configMINIMAL_STACK_SIZE,
                                nullptr,
                                tskIDLE_PRIORITY + 1,
                                &headerBarTaskHandle,
                                0);

    if (result != pdPASS) {
        ESP_LOGE(HEADERBAR_TAG, "Failed to create header bar task");
    } else {
        ESP_LOGI(HEADERBAR_TAG, "Header bar task created successfully");
    }
}
