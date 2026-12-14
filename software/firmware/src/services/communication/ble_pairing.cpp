#include "ble_pairing.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

#include <atomic>

#include "rad_ble.h"
#include "services/tasks.h"

namespace ble_pairing {
namespace {

std::atomic<uint8_t> pairPhase{static_cast<uint8_t>(PairPhase::Closed)};
std::atomic<uint8_t> forgetPhase{static_cast<uint8_t>(ForgetPhase::Confirm)};
std::atomic<uint32_t> shownCode{0};
std::atomic<uint32_t> revision{0};
std::atomic<bool> forgetRequested{false};
// The open window came from the USB console: its code goes to the console.
std::atomic<bool> consoleWindow{false};

void setPair(PairPhase phase) {
    pairPhase.store(static_cast<uint8_t>(phase));
    revision.fetch_add(1);
}

void setForget(ForgetPhase phase) {
    forgetPhase.store(static_cast<uint8_t>(phase));
    revision.fetch_add(1);
}

// RAD BLE callbacks: NimBLE host task or RAD BLE task. Record only.
void showPasskey(uint32_t passkey, void*) {
    shownCode.store(passkey);
    setPair(PairPhase::Code);
#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
    if (consoleWindow.load())
        Serial.printf("RAD_BLE_PASSKEY %06lu\n", static_cast<unsigned long>(passkey));
#endif
}

void pairingFinished(bool paired, void*) {
    shownCode.store(0);
    setPair(paired ? PairPhase::Paired : PairPhase::Failed);
}

void windowChanged(bool open, void*) {
    if (open) {
        setPair(PairPhase::Waiting);
        return;
    }
    consoleWindow.store(false);
    shownCode.store(0);
    // A pairing closes the window right after reporting it: keep "Paired".
    uint8_t current = pairPhase.load();
    while (current != static_cast<uint8_t>(PairPhase::Paired) &&
           !pairPhase.compare_exchange_weak(current, static_cast<uint8_t>(PairPhase::Closed))) {
    }
    revision.fetch_add(1);
}

}  // namespace

radble::PairingCallbacks callbacks() {
    return {showPasskey, pairingFinished, windowChanged};
}

bool onButtonTask() {
    return Tasks::buttonTaskH != nullptr && xTaskGetCurrentTaskHandle() == Tasks::buttonTaskH;
}

View view() {
    return {static_cast<PairPhase>(pairPhase.load()), static_cast<ForgetPhase>(forgetPhase.load()),
            shownCode.load(), revision.load()};
}

int pairingCount() { return required() ? radBleServer.pairingCount() : 0; }

bool openWindowFromButton() {
    if (!required() || !onButtonTask()) {
        setPair(PairPhase::Unavailable);
        return false;
    }
    consoleWindow.store(false);
    shownCode.store(0);
    if (!radBleServer.openPairingWindow()) {
        setPair(PairPhase::Unavailable);
        return false;
    }
    return true;
}

void closeWindow() {
    if (required()) radBleServer.closePairingWindow();
}

void showForgetConfirm() {
    forgetRequested.store(false);
    setForget(ForgetPhase::Confirm);
}

bool requestForgetFromButton() {
    if (!required() || !onButtonTask()) return false;
    if (static_cast<ForgetPhase>(forgetPhase.load()) != ForgetPhase::Confirm) return false;
    forgetRequested.store(true);
    setForget(ForgetPhase::Forgetting);
    return true;
}

bool serviceForget() {
    if (!forgetRequested.exchange(false)) return false;
    radBleServer.closePairingWindow();
    const bool removed = radBleServer.forgetAllPairings();
    if (removed) {
        // A link that paired before keeps its keys until it disconnects.
        NimBLEServer* server = NimBLEDevice::getServer();
        if (server != nullptr)
            for (const uint16_t connection : server->getPeerDevices()) server->disconnect(connection);
    }
    setForget(removed ? ForgetPhase::Forgotten : ForgetPhase::Failed);
    return true;
}

#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
namespace {
constexpr bool sameText(const char* a, const char* b) {
    return *a == *b && (*a == '\0' || sameText(a + 1, b + 1));
}
}  // namespace
#ifdef FIRMWARE_TRACK
static_assert(!sameText(FIRMWARE_TRACK, "main"),
              "The console pairing command is for staging and development builds only");
#endif

void openWindowFromConsole() {
    if (!required()) {
        Serial.println("RAD_BLE_PAIRING off");
        return;
    }
    consoleWindow.store(true);
    shownCode.store(0);
    if (!radBleServer.openPairingWindow()) {
        consoleWindow.store(false);
        Serial.println("RAD_BLE_PAIRING unavailable");
        return;
    }
    Serial.printf("RAD_BLE_PAIRING open pairings=%d\n", radBleServer.pairingCount());
}
#endif

}  // namespace ble_pairing
