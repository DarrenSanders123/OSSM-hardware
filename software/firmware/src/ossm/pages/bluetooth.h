#ifndef OSSM_PAGES_BLUETOOTH_H
#define OSSM_PAGES_BLUETOOTH_H

namespace pages {

// "Bluetooth Pairing": opens the pairing window (a press on the OSSM's own
// button only) and shows its code and result until the page is left.
void drawBluetoothPairing();

// "Forget Bluetooth": asks for a long press, then removes every pairing.
void drawForgetBluetooth();

}  // namespace pages

#endif  // OSSM_PAGES_BLUETOOTH_H
