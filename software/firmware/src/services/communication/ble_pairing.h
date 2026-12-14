#ifndef OSSM_COMMUNICATION_BLE_PAIRING_H
#define OSSM_COMMUNICATION_BLE_PAIRING_H

#include <RadBle.h>

#include <cstdint>

// Bluetooth passkey pairing (RAD BLE Security::Paired), off by default.
//
// Every build is open: a phone, computer or remote can use the OSSM over
// Bluetooth without pairing, and the menu has no Bluetooth Pairing or Forget
// Bluetooth entries. Build with -D OSSM_BLE_PAIRING=1 to require pairing:
// then a client can use the OSSM only after it paired by typing the six-digit
// code the OSSM shows. The code is offered only while a pairing window is
// open, and the window opens only from a press on the OSSM's own button (main
// menu, "Bluetooth Pairing"). Pairings are kept (bonded) until "Forget
// Bluetooth". OSSM ALT boards have no button or screen to pair with, so they
// are always open.
#ifndef OSSM_BLE_PAIRING
#define OSSM_BLE_PAIRING 0
#endif

#if OSSM_BLE_PAIRING && defined(OSSM_ALT)
#error "OSSM ALT boards have no button or screen to pair with"
#endif

// The library's serial code log prints every code. These builds print one
// only for a window opened from the USB console (see openWindowFromConsole).
#ifdef RADBLE_LOG_PASSKEY
#error "Do not define RADBLE_LOG_PASSKEY for the OSSM"
#endif

namespace ble_pairing {

constexpr bool required() { return OSSM_BLE_PAIRING != 0; }

constexpr radble::Security security() {
    return required() ? radble::Security::Paired : radble::Security::Open;
}

// Properties for the OSSM's own characteristics (legacy service and FTS):
// with pairing on, reads, writes and subscriptions need a paired link.
inline uint16_t protect(uint16_t properties) {
    return radble::protectedProperties(properties, security());
}

// Handed to RAD BLE (Config::pairing). They run on the NimBLE host task or
// the RAD BLE task and only record what the pages show.
radble::PairingCallbacks callbacks();

// True on the task that runs the OSSM's own button (main.cpp). State machine
// presses from a remote (input.emit, menu requests, MQTT) run elsewhere.
bool onButtonTask();

enum class PairPhase : uint8_t {
    Unavailable,  // the window could not be opened
    Waiting,      // open, no client has asked yet
    Code,         // a client is pairing: show the code
    Paired,
    Failed,       // the last attempt failed; the window stays open
    Closed,       // the window closed without a pairing
};

enum class ForgetPhase : uint8_t {
    Confirm,
    Forgetting,
    Forgotten,
    Failed,
};

struct View {
    PairPhase pair;
    ForgetPhase forget;
    uint32_t code;
    // Changes whenever anything above does.
    uint32_t revision;
};

View view();
int pairingCount();

// "Bluetooth Pairing" page. Opens the window only when called on the button
// task; returns whether it is open.
bool openWindowFromButton();
void closeWindow();

// "Forget Bluetooth" page. A long press on the OSSM's own button asks for the
// forget; the page's task carries it out (it writes flash, which the button
// task's stack is not sized for).
void showForgetConfirm();
bool requestForgetFromButton();
// On the forget page's task: removes every pairing and ends the current
// links, which still hold their keys until they disconnect. True when a
// request was carried out.
bool serviceForget();

#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
// Staging and development builds only (never production): `blepair` on the
// USB console opens the window and prints the code on that console, so a
// Test Rig PC can pair without a person at the OSSM.
void openWindowFromConsole();
#endif

}  // namespace ble_pairing

#endif  // OSSM_COMMUNICATION_BLE_PAIRING_H
