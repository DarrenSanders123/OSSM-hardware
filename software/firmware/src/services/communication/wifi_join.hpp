#ifndef OSSM_COMMUNICATION_WIFI_JOIN_HPP
#define OSSM_COMMUNICATION_WIFI_JOIN_HPP

#include <NimBLECharacteristic.h>
#include <WiFi.h>
#include <esp_heap_caps.h>

#include <atomic>
#include <string>

#include "Arduino.h"
#include "ossm/OSSM.h"
#include "ossm/pages/pairing.h"
#include "remote_request.h"
#include "services/wm.h"
#include "wifi_window.h"

// What the two Bluetooth Wi-Fi writes share: the legacy Wi-Fi characteristic
// (`set:wifi:`, wifi.hpp) and the pairing characteristic (`9;`, pairing.hpp).
// Their callbacks run on the NimBLE host task.

// Whether a Bluetooth write may change the Wi-Fi network now
// (lib/OSSMLogic/src/wifi_window.h). Asked before anything is saved.
inline wifi_window::Verdict bleWifiWriteVerdict() {
    String state;
    OSSM::writeStateName(state);
    const std::string name(state.c_str());
    return wifi_window::decide(WiFi.status() == WL_CONNECTED,
                               pages::isOssmPaired(),
                               wifi_window::isSetupPage(name),
                               remote_request::isPlayMode(name));
}

// One connect attempt at a time, from either characteristic.
inline std::atomic<bool> bleWifiJoinRunning{false};

// connectWiFi() waits up to 10 s for the station, so it runs here and not on
// the host task. `answerTo` is the characteristic whose value takes the
// outcome, or nullptr to leave every characteristic alone.
inline void bleWifiJoinTask(void *pvParameters) {
    auto *answerTo = static_cast<NimBLECharacteristic *>(pvParameters);
    const bool connected = connectWiFi();
    if (connected) {
        ESP_LOGI("BLE_WIFI", "WiFi connected");
    } else {
        ESP_LOGW("BLE_WIFI", "WiFi connection failed");
    }
    if (answerTo != nullptr) {
        answerTo->setValue(connected ? "ok:wifi:connected"
                                     : "fail:wifi:connection_failed");
    }
    bleWifiJoinRunning = false;
    vTaskDelete(nullptr);
}

// Saves the credentials and starts the connect task. Call only after
// bleWifiWriteVerdict() allowed the write. Answers on `answer`:
// "ok:wifi:connecting" (set before the task exists), "fail:wifi:busy" while
// another attempt runs (nothing saved), "fail:wifi:save_failed", or
// "fail:wifi:connection_failed" when the task cannot be created. With
// `taskAnswers` the task sets the outcome on `answer` too.
inline void startBleWifiJoin(const String &ssid, const String &password,
                             NimBLECharacteristic *answer, bool taskAnswers) {
    if (bleWifiJoinRunning.exchange(true)) {
        ESP_LOGW("BLE_WIFI", "WiFi connect already in progress");
        answer->setValue("fail:wifi:busy");
        return;
    }
    if (!setWiFiCredentials(ssid, password)) {
        bleWifiJoinRunning = false;
        answer->setValue("fail:wifi:save_failed");
        return;
    }
    answer->setValue("ok:wifi:connecting");
    // One look only: the host task must not wait for internal RAM.
    if (xTaskCreate(bleWifiJoinTask, "wifiConnect",
                    4 * configMINIMAL_STACK_SIZE,
                    taskAnswers ? answer : nullptr, 1, nullptr) != pdPASS) {
        ESP_LOGE("BLE_WIFI",
                 "Could not create wifiConnect: internal free=%u largest=%u",
                 static_cast<unsigned>(heap_caps_get_free_size(
                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(
                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        bleWifiJoinRunning = false;
        answer->setValue("fail:wifi:connection_failed");
    }
}

#endif  // OSSM_COMMUNICATION_WIFI_JOIN_HPP
