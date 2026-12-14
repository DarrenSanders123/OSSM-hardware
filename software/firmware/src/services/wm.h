#ifndef OSSM_WM_H
#define OSSM_WM_H

#include "WiFiManager.h"
#include "Arduino.h"

extern WiFiManager wm;

void initWM();
bool setWiFiCredentials(const String& ssid, const String& password);
bool connectWiFi();
String getWiFiStatus();
#if defined(RAD_HIL_VARIANT)
// Staging builds only, for the Test Rig (serial `wifileave`): leaves the
// access point the way a disconnect the Wi-Fi core does not retry does, so
// the keeper's request can be watched on a machine.
void wifiLeaveForTest();
#endif

#endif  // OSSM_WM_H
