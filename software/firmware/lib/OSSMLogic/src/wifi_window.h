#pragma once

#include <string>

// When a Bluetooth write may change the machine's Wi-Fi network: the legacy
// Wi-Fi characteristic (`set:wifi:<ssid>|<password>`) and the pairing
// characteristic (`9;<ssid>;<password>`) both ask here before they save
// anything.
//
// A machine that is not on Wi-Fi, or not yet paired to a dashboard account,
// is still being set up and takes new credentials. Once it is online and
// paired, new credentials are taken only while its Wi-Fi or pairing page is
// on the screen, a page somebody opened on the machine. Never while a play
// mode runs: joining a network takes the radio away for seconds.
namespace wifi_window {

enum class Verdict {
    Allow,         // save the credentials and connect
    LockedOnline,  // online and paired, no setup page on the screen
    BusyMotion,    // a play mode runs
};

// isPaired is the dashboard's last known answer; pass false while it is not
// known.
inline Verdict decide(bool wifiConnected, bool isPaired, bool setupPageShown,
                      bool motionRunning) {
    if (motionRunning) return Verdict::BusyMotion;
    if (!wifiConnected || !isPaired || setupPageShown) return Verdict::Allow;
    return Verdict::LockedOnline;
}

// The Wi-Fi setup page and the pairing page, by state machine state name
// (src/ossm/state/machine.h), the steps that lead into them included.
inline bool isSetupPage(const std::string &state) {
    return state == "wifi" || state == "wifi.idle" || state == "pairing" ||
           state == "pairing.idle" || state == "pairing.wifi" ||
           state == "pairing.wifi.idle";
}

// The characteristic's answer for a refusal; nullptr for Allow.
inline const char *refusal(Verdict verdict) {
    switch (verdict) {
        case Verdict::LockedOnline:
            return "fail:wifi:locked";
        case Verdict::BusyMotion:
            return "fail:wifi:busy_motion";
        case Verdict::Allow:
            break;
    }
    return nullptr;
}

}  // namespace wifi_window
