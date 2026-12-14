#include "bluetooth.h"

#include "ossm/pages/bluetooth.h"
#include "services/communication/ble_pairing.h"

bool ossmPressedOnDevice() { return ble_pairing::onButtonTask(); }

void ossmOpenBluetoothPairing() { ble_pairing::openWindowFromButton(); }

void ossmCloseBluetoothPairing() { ble_pairing::closeWindow(); }

void ossmDrawBluetoothPairing() { pages::drawBluetoothPairing(); }

void ossmDrawForgetBluetooth() {
    ble_pairing::showForgetConfirm();
    pages::drawForgetBluetooth();
}

void ossmForgetBluetooth() { ble_pairing::requestForgetFromButton(); }
