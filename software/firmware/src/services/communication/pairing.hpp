#ifndef OSSM_COMMUNICATION_PAIRING_HPP
#define OSSM_COMMUNICATION_PAIRING_HPP

#include <NimBLECharacteristic.h>
#include <NimBLEService.h>
#include "ble_pairing.h"
#include <NimBLEUUID.h>
#include <WiFi.h>

#include "constants/Version.h"
#include "services/wm.h"
#include "utils/firmware_md5.h"
#include "wifi_join.hpp"

/**
 * Pairing characteristic — used by the RAD dashboard BLE one-click pairing
 * flow. Mirrors the Lockbox pairing protocol so the dashboard can reuse the
 * same useBLE hook with a different config.
 *
 * Read:  "MAC;chip;wifiConnected;md5;version"
 *        wifiConnected: "1" = connected, "0" = not connected
 *
 * Write: "9;ssid;password"  — provisions WiFi credentials
 *        Returns "ok:wifi:connecting" immediately; poll the read characteristic
 *        for wifiConnected=1, or read back "ok:wifi:connected" /
 *        "fail:wifi:connection_failed" once the task completes.
 *        Refused with "fail:wifi:locked" or "fail:wifi:busy_motion" outside
 *        the setup window (lib/OSSMLogic/src/wifi_window.h); nothing is saved.
 */

class PairingCallbacks : public NimBLECharacteristicCallbacks {
    void onRead(NimBLECharacteristic* pCharacteristic,
                NimBLEConnInfo& connInfo) override {
        uint8_t wifiConnected = (WiFi.status() == WL_CONNECTED) ? 1 : 0;
        String info = WiFi.macAddress() + ";" + ESP.getChipModel() + ";" +
                      String(wifiConnected) + ";" + sketchMd5() + ";" +
                      String(VERSION);
        pCharacteristic->setValue(info);
        ESP_LOGD("PAIRING_CHAR", "Read: %s", info.c_str());
    }

    void onWrite(NimBLECharacteristic* pCharacteristic,
                 NimBLEConnInfo& connInfo) override {
        std::string value = pCharacteristic->getValue();
        String cmd = String(value.c_str());

        // Expected format: "9;ssid;password"
        if (!cmd.startsWith("9;")) {
            ESP_LOGW("PAIRING_CHAR", "Unknown pairing command");
            pCharacteristic->setValue("fail:unknown_command");
            return;
        }

        // Before anything is saved (wifi_join.hpp).
        if (const char* refusal = wifi_window::refusal(bleWifiWriteVerdict())) {
            ESP_LOGW("PAIRING_CHAR", "WiFi provisioning refused: %s", refusal);
            pCharacteristic->setValue(refusal);
            return;
        }

        String rest = cmd.substring(2);
        int sep = rest.indexOf(';');
        if (sep == -1) {
            ESP_LOGW("PAIRING_CHAR", "Invalid format — missing separator");
            pCharacteristic->setValue("fail:invalid_format");
            return;
        }

        String ssid = rest.substring(0, sep);
        String password = rest.substring(sep + 1);

        // Same limits as the Wi-Fi config characteristic (802.11: SSID up
        // to 32 bytes, WPA passphrase 8..63; empty for an open network).
        if (ssid.length() == 0 || ssid.length() > 32) {
            pCharacteristic->setValue("fail:invalid_ssid");
            return;
        }
        if (password.length() != 0 &&
            (password.length() < 8 || password.length() > 63)) {
            pCharacteristic->setValue("fail:invalid_password");
            return;
        }

        ESP_LOGI("PAIRING_CHAR", "WiFi provisioning: ssid='%s'", ssid.c_str());

        // Return immediately so the NimBLE host task is not blocked.
        // The connect task updates the characteristic value when done.
        startBleWifiJoin(ssid, password, pCharacteristic, true);
    }
} inline pairingCallbacks;

inline NimBLECharacteristic* initPairingCharacteristic(NimBLEService* pService,
                                                 NimBLEUUID uuid) {
    NimBLECharacteristic* pPairingChar = pService->createCharacteristic(
        uuid, ble_pairing::protect(NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE));
    pPairingChar->setCallbacks(&pairingCallbacks);
    return pPairingChar;
}

#endif  // OSSM_COMMUNICATION_PAIRING_HPP
