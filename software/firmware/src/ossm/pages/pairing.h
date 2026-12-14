#ifndef OSSM_PAGES_PAIRING_H
#define OSSM_PAGES_PAIRING_H

namespace pages {

void checkPairing();
void drawPairingSuccess();
bool isOssmPaired();
// Schedules the background pairing-status check and, after its first round,
// MQTT. Call once the boot homing run is over.
void startPairingStatusCheck();
// True once the first pairing-status round after boot has finished, was
// skipped, or is no longer waited for. MQTT is brought up at that moment
// (requestMqttStart in services/communication/mqtt.cpp).
bool pairingStatusFirstRoundSettled();
void drawPairingFailed();

}  // namespace pages

#endif  // OSSM_PAGES_PAIRING_H
