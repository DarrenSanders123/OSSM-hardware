#pragma once

// Pure predicate logic extracted from src/ossm/state/guards.cpp.
// No hardware dependencies — testable on native platform.

namespace guard_logic {

/// Check if the speed knob is in a safe position for preflight.
/// guards.cpp lines 18-20 (ossmIsPreflightSafe)
inline bool isPreflightSafeLogic(float potReading,
                                 float deadZonePercentage) {
    return potReading < deadZonePercentage;
}

/// A mode started by a Bluetooth command starts at Bluetooth speed 0 when the
/// controller has told the machine the knob is not the speed limit. The knob
/// then sets nothing, so the start does not wait for it to be turned down.
inline bool startsUnderBluetoothSpeed(bool startedOverBluetooth, bool knobIsSpeedLimit) {
    return startedOverBluetooth && !knobIsSpeedLimit;
}

inline bool isPreflightSafeLogic(float potReading, float deadZonePercentage,
                                 bool startsUnderBluetoothSpeed) {
    return startsUnderBluetoothSpeed || isPreflightSafeLogic(potReading, deadZonePercentage);
}

/// The wired remote's knob takes the speed back after a Bluetooth controller
/// has gone. The machine brings the speed that controller left down to zero
/// and holds it there; without this the knob would do nothing until the mode
/// was left and entered again. The knob has to be at zero first, so the speed
/// only rises as it is turned up from there.
inline bool knobTakesSpeedBack(bool controllerConnected, bool hasRemoteSpeed, float remoteSpeed,
                               float knobPercent, float deadZonePercentage) {
    return !controllerConnected && hasRemoteSpeed && remoteSpeed <= 0 &&
           knobPercent < deadZonePercentage;
}

/// Check if the device is NOT homed.
/// guards.cpp lines 14-15 (ossmIsNotHomed)
inline bool isNotHomedLogic(bool isHomed) { return !isHomed; }

}  // namespace guard_logic
