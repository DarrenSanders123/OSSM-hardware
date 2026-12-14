#ifndef OSSM_HEADERBAR_H
#define OSSM_HEADERBAR_H

#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "services/display.h"

enum class BleStatus {
    DISCONNECTED = 0,
    CONNECTING = 1,
    CONNECTED = 2,
    ADVERTISING = 3,
    ERROR = 4
};

enum class WifiStatus {
    DISCONNECTED = 0,
    CONNECTING = 1,
    CONNECTED = 2,
    ERROR = 3
};

WifiStatus getWifiStatus();
BleStatus getBleStatus();

[[noreturn]] void headerBarTask(void* pvParameters);
void initHeaderBar();

extern TaskHandle_t headerBarTaskHandle;
// A page sets this before it draws: the Wi-Fi, Bluetooth and HAT icons are
// drawn over the top right corner of every screen update while it is true.
extern bool showHeaderIcons;

#endif  // OSSM_HEADERBAR_H
