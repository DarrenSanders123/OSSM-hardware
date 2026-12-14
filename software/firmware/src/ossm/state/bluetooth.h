#ifndef OSSM_STATE_BLUETOOTH_H
#define OSSM_STATE_BLUETOOTH_H

// Bluetooth pairing pages (services/communication/ble_pairing.h). Their menu
// entries answer only a press on the OSSM's own button: a remote's press
// (input.emit, a menu request, MQTT) runs on another task and is ignored.

bool ossmPressedOnDevice();
void ossmOpenBluetoothPairing();
void ossmCloseBluetoothPairing();
void ossmDrawBluetoothPairing();
void ossmDrawForgetBluetooth();
void ossmForgetBluetooth();

namespace guards {
    constexpr auto pressedOnDevice = []() { return ossmPressedOnDevice(); };
}  // namespace guards

namespace actions {
    constexpr auto openBluetoothPairing = []() { ossmOpenBluetoothPairing(); };
    constexpr auto closeBluetoothPairing = []() { ossmCloseBluetoothPairing(); };
    constexpr auto drawBluetoothPairing = []() { ossmDrawBluetoothPairing(); };
    constexpr auto drawForgetBluetooth = []() { ossmDrawForgetBluetooth(); };
    constexpr auto forgetBluetooth = []() { ossmForgetBluetooth(); };
}  // namespace actions

#endif  // OSSM_STATE_BLUETOOTH_H
