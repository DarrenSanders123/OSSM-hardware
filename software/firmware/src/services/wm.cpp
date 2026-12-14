#include "wm.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include "WiFi.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include <atomic>
#include <esp_timer.h>

#include "wifi_keeper.h"

WiFiManager wm;
Preferences wifiPrefs;

// Asks the station to connect again when nobody else does (wifi_keeper.h).
namespace {
constexpr uint32_t keeperTickMs = 10000;
constexpr uint32_t keeperFirstWaitMs = 30000;
constexpr uint32_t keeperLongestWaitMs = 300000;

std::atomic<uint32_t> lastStationEventMs{0};
std::atomic<bool> attemptRunning{false};
std::atomic<bool> retryRunning{false};
std::atomic<bool> credentialsChanged{false};
wifi_keeper::Keeper keeper(keeperFirstWaitMs, keeperLongestWaitMs);

// On a short task of its own: the tick runs on the esp_timer task, which has
// no stack to spare for the Wi-Fi calls.
void wifiRetryTask(void*) {
    wifi_config_t stored = {};
    // Only a plain station with stored credentials: the setup portal runs an
    // access point of its own and is left alone.
    // Not one that is associated and waiting for its address either: the
    // address client asks again by itself, and a new association would only
    // start that wait over.
    wifi_ap_record_t accessPoint = {};
    if (WiFi.getMode() == WIFI_MODE_STA && WiFi.status() != WL_CONNECTED && !attemptRunning.load() &&
        esp_wifi_get_config(WIFI_IF_STA, &stored) == ESP_OK && stored.sta.ssid[0] != 0 &&
        esp_wifi_sta_get_ap_info(&accessPoint) != ESP_OK) {
        lastStationEventMs = millis();
        WiFi.disconnect();
        WiFi.begin();
        ESP_LOGW("WM", "Wi-Fi was not being retried: asked to connect again (task stack left=%u)",
                 (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    }
    retryRunning = false;
    vTaskDelete(nullptr);
}

void keeperTick(void*) {
    if (credentialsChanged.exchange(false)) keeper.fresh();
    if (!keeper.due(WiFi.status() == WL_CONNECTED, attemptRunning.load(), lastStationEventMs.load(),
                    millis()))
        return;
    if (retryRunning.exchange(true)) return;
    if (xTaskCreate(wifiRetryTask, "wifiRetry", 4 * configMINIMAL_STACK_SIZE, nullptr, 1, nullptr) !=
        pdPASS) {
        retryRunning = false;
    }
}

void startKeeper() {
    WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) { lastStationEventMs = millis(); },
                 ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    static esp_timer_handle_t timer = nullptr;
    esp_timer_create_args_t args = {};
    args.callback = &keeperTick;
    args.name = "wifiKeeper";
    if (timer == nullptr && esp_timer_create(&args, &timer) == ESP_OK) {
        esp_timer_start_periodic(timer, static_cast<uint64_t>(keeperTickMs) * 1000);
    }
}
}  // namespace

void initWM() {
    WiFi.useStaticBuffers(false);
    esp_wifi_set_ps(WIFI_PS_MAX_MODEM);

    wm.setSaveConfigCallback([]() {
        ESP_LOGI("WM", "WiFi credentials saved to NVS");
    });

#if defined(WIFI_SSID) && defined(WIFI_PASSWORD)
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#else
    WiFi.begin();
#endif
    lastStationEventMs = millis();
    startKeeper();

    ESP_LOGI("WM", "WiFi initialization complete, status: %d", WiFi.status());
}

bool setWiFiCredentials(const String& ssid, const String& password) {
    // Open preferences in read/write mode
    if (!wifiPrefs.begin("wifi", false)) {
        ESP_LOGE("WM", "Failed to open preferences for writing");
        return false;
    }

    // Save credentials to NVS
    wifiPrefs.putString("ssid", ssid);
    wifiPrefs.putString("password", password);
    wifiPrefs.end();
    credentialsChanged = true;

    ESP_LOGI("WM", "WiFi credentials saved to NVS");
    return true;
}

bool connectWiFi() {
    // Read credentials from NVS
    if (!wifiPrefs.begin("wifi", true)) {
        ESP_LOGE("WM", "Failed to open preferences for reading");
        return false;
    }

    String ssid =
        wifiPrefs.isKey("ssid") ? wifiPrefs.getString("ssid", "") : String("");
    String password = wifiPrefs.isKey("password")
                          ? wifiPrefs.getString("password", "")
                          : String("");
    wifiPrefs.end();

    if (ssid.length() == 0) {
        ESP_LOGW("WM", "No SSID found in NVS");
        return false;
    }

    ESP_LOGI("WM", "Attempting to connect to WiFi: %s", ssid.c_str());

    // The keeper stays out of an attempt that is running, and counts its
    // wait from the attempt's end.
    struct Attempt {
        Attempt() { attemptRunning = true; }
        ~Attempt() {
            lastStationEventMs = millis();
            attemptRunning = false;
        }
    } attempt;

    // Disconnect if already connected
    if (WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect();
        delay(100);
    }

    // Begin connection
    WiFi.begin(ssid.c_str(), password.c_str());

    // Wait for connection (timeout after 10 seconds)
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        attempts++;
        ESP_LOGD("WM", "Connecting... attempt %d/20", attempts);
    }

    if (WiFi.status() == WL_CONNECTED) {
        ESP_LOGI("WM", "Connected to WiFi. IP: %s", WiFi.localIP().toString().c_str());
        return true;
    } else {
        ESP_LOGW("WM", "Failed to connect to WiFi. Status: %d", WiFi.status());
        return false;
    }
}

#if defined(RAD_HIL_VARIANT)
void wifiLeaveForTest() {
    // Reason 8 (ASSOC_LEAVE): the core takes it for a wish and does not
    // connect again. The credentials stay stored.
    const esp_err_t result = esp_wifi_disconnect();
    Serial.printf("RAD_WIFI leave result=%d\n", static_cast<int>(result));
}
#endif

// Read over Bluetooth (wifi.hpp). Setup needs only whether the station is
// connected; the network's name, the address and the signal stay on the
// machine.
String getWiFiStatus() {
    JsonDocument doc;
    doc["connected"] = WiFi.status() == WL_CONNECTED;

    String output;
    serializeJson(doc, output);
    return output;
}
