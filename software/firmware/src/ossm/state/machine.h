#ifndef OSSM_STATE_MACHINE_H
#define OSSM_STATE_MACHINE_H

#include "ossm/streaming/drawn_pattern.h"
#include "boost/sml.hpp"

#include "ossm/menu/menu.h"
#include "actions.h"
#include "guards.h"
#include "bluetooth.h"
#include "../Events.h"
#include "../streaming/saved_pattern.h"
#include "../../utils/update.h"

namespace sml = boost::sml;

struct OSSMStateMachine {
    auto operator()() const {
        using namespace sml;
        using namespace actions;
        using namespace guards;

        return make_transition_table(
        // clang-format off
            "idle"_s + event<InspectBoot> = "menu"_s,
            "idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "menu.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "homing"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "homing.forward"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "homing.backward"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "simplePenetration"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "simplePenetration.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "simplePenetration.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "streaming"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "streaming.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "streaming.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine.pattern"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.failed"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.success.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.wifi.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (stopWifiPortal, setNotHomed) = "error"_s,
            "update.checking"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.available"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.installing"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.failed"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "wifi.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (stopWifiPortal, setNotHomed) = "error"_s,
            "help.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "blePairing.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (closeBluetoothPairing, setNotHomed) = "error"_s,
            "bleForget.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "error.idle"_s + event<MotorSafetyReviewed> / setNotHomed = "menu"_s,
            "error.help"_s + event<MotorSafetyReviewed> / setNotHomed = "menu"_s,
#ifdef AJ_DEVELOPMENT_HARDWARE
            *"idle"_s + done = "menu"_s,
#else
            *"idle"_s + done / drawHello = "homing"_s,
#endif

            "homing"_s / (drawHoming, startHoming) = "homing.forward"_s,
            "homing.forward"_s [homingStartupFailed] / emergencyStop = "error"_s,
            "homing.forward"_s + error / emergencyStop = "error"_s,
            "homing.forward"_s + event<HomingFailed>[currentHomeFailure] / (setHomingError, emergencyStop) = "error"_s,
            // No ReturnToMenu here: a menu request (a remote, its link dropping)
            // never cancels homing. Only the stops below do.
            "homing.forward"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.forward"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.forward"_s + event<HomingPassDone>[forwardHomeDone] / startSecondHoming = "homing.backward"_s,
            "homing.backward"_s [homingStartupFailed] / emergencyStop = "error"_s,
            "homing.backward"_s + error / emergencyStop = "error"_s,
            "homing.backward"_s + event<HomingFailed>[currentHomeFailure] / (setHomingError, emergencyStop) = "error"_s,
            "homing.backward"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.backward"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.backward"_s + event<HomingPassDone>[backwardHomeDone && (isStrokeTooShort)] / emergencyStop = "error"_s,
            // Completion always returns to a menu. A subsequent mode needs an
            // explicit request; stale completion cannot trigger automatic Home.
            "homing.backward"_s + event<HomingPassDone>[backwardHomeDone] / setHomed = "menu"_s,

            "menu"_s / (drawMenu, clearRemoteMenuAction) = "menu.idle"_s,
            "savedPatterns.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "menu.idle"_s + event<streaming::SelectPattern> / [](const streaming::SelectPattern &request) { streaming::selectPatternInMenu(request); },
            "menu.idle"_s + buttonPress[isOption(Menu::SavedPatterns)] / [] { menu::drawSavedPatterns(); } = "savedPatterns.idle"_s,
            "savedPatterns.idle"_s + event<menu::WiredPatternChoice>[([] { return menu::confirmSavedPattern(); })] = "menu"_s,
            "savedPatterns.idle"_s + buttonPress = "menu"_s,
            "savedPatterns.idle"_s + longPress = "menu"_s,
            "savedPatterns.idle"_s + returnToMenu = "menu"_s,
            "savedPatterns.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "menu.idle"_s + event<streaming::SavePattern> / [](const streaming::SavePattern &request) { streaming::storePatternInMenu(request); },
            "menu.idle"_s + buttonPress[(isOption(Menu::SimplePenetration))] = "simplePenetration"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::StrokeEngine))] = "strokeEngine"_s,
            // Warm Up Mode is Stroke Engine with a force ceiling: same states.
            "menu.idle"_s + buttonPress[(isOption(Menu::WarmUp)) && hasForceLimit] / armWarmUp = "strokeEngine"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Streaming))] = "streaming"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Pairing)) && isOnline] = "pairing"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Pairing)) && !isOnline && isRemoteMenuAction] / (setNetworkError("wifi"), drawPairingFailed) = "pairing.failed"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Pairing)) && !isOnline] = "pairing.wifi"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::UpdateOSSM))] = "update"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::WiFiSetup))] = "wifi"_s,
            // Bluetooth pairing opens only from the OSSM's own button.
            "menu.idle"_s + buttonPress[isOption(Menu::BluetoothPairing) && pressedOnDevice] = "blePairing"_s,
            "menu.idle"_s + buttonPress[isOption(Menu::ForgetBluetooth) && pressedOnDevice] = "bleForget"_s,
            "menu.idle"_s + buttonPress[isOption(Menu::Help)] = "help"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Restart))] = "restart"_s,
            "menu.idle"_s + home / setNotHomed = "homing"_s,

            "simplePenetration"_s [isNotHomed] = "homing"_s,
            "simplePenetration"_s [isPreflightSafe] / (resetSettingsSimplePen, drawPlayControls, startSimplePenetration) = "simplePenetration.idle"_s,
            "simplePenetration"_s / drawPreflight = "simplePenetration.preflight"_s,
            "simplePenetration.preflight"_s + done / (resetSettingsSimplePen, drawPlayControls, startSimplePenetration) = "simplePenetration.idle"_s,
            "simplePenetration.preflight"_s + longPress = "menu"_s,
            "simplePenetration.preflight"_s + returnToMenu = "menu"_s,
            "simplePenetration.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "simplePenetration.preflight"_s + home / setNotHomed = "homing"_s,
            "simplePenetration.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "simplePenetration.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "simplePenetration.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "simplePenetration.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,

            "strokeEngine"_s [isNotHomed] = "homing"_s,
            "strokeEngine"_s [isPreflightSafe] / (resetSettingsStrokeEngine, drawPlayControls, startStrokeEngine) = "strokeEngine.idle"_s,
            "strokeEngine"_s / drawPreflight = "strokeEngine.preflight"_s,
            "strokeEngine.preflight"_s + done / (resetSettingsStrokeEngine, drawPlayControls, startStrokeEngine) = "strokeEngine.idle"_s,
            "strokeEngine.preflight"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + buttonPress / incrementControlStrokeEngine = "strokeEngine.idle"_s,
            "strokeEngine.idle"_s + doublePress / drawPatternControls = "strokeEngine.pattern"_s,
            "strokeEngine.pattern"_s + buttonPress / drawPlayControls = "strokeEngine.idle"_s,
            "strokeEngine.pattern"_s + doublePress / drawPlayControls = "strokeEngine.idle"_s,
            "strokeEngine.pattern"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "strokeEngine.pattern"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "strokeEngine.preflight"_s + event<ReturnToMenu> = "menu"_s,
            "strokeEngine.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "strokeEngine.preflight"_s + home / setNotHomed = "homing"_s,
            "strokeEngine.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.pattern"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "strokeEngine.pattern"_s + home / (emergencyStop, setNotHomed) = "homing"_s,

            "streaming"_s [isNotHomed] = "homing"_s,
            "streaming"_s [isPreflightSafe] / (resetSettingsStreaming, drawPlayControls, startStreaming) = "streaming.idle"_s,
            "streaming"_s / drawPreflight = "streaming.preflight"_s,
            "streaming.preflight"_s + done / (resetSettingsStreaming, drawPlayControls, startStreaming) = "streaming.idle"_s,
            "streaming.preflight"_s + longPress = "menu"_s,
            "streaming.idle"_s + event<streaming::PatternReferenceLost>[([](const streaming::PatternReferenceLost &event) { return streaming::patternOwnerCurrent(event); })] / emergencyStop = "menu"_s,
            "streaming.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "streaming.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "streaming.idle"_s + buttonPress / incrementControlStreaming = "streaming.idle"_s,
            "streaming.preflight"_s + returnToMenu = "menu"_s,
            "streaming.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "streaming.preflight"_s + home / setNotHomed = "homing"_s,
            "streaming.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "streaming.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,

            "pairing"_s / checkPairing = "pairing.idle"_s,
            "pairing.idle"_s + done = "pairing.success"_s,
            "pairing.idle"_s + buttonPress = "menu"_s,
            "pairing.idle"_s + longPress = "menu"_s,
            "pairing.idle"_s + error / drawPairingFailed = "pairing.failed"_s,
            "pairing.idle"_s + returnToMenu = "menu"_s,
            "pairing.failed"_s + buttonPress = "menu"_s,
            "pairing.failed"_s + longPress = "menu"_s,
            "pairing.failed"_s + returnToMenu = "menu"_s,

            "pairing.success"_s / drawPairingSuccess = "pairing.success.idle"_s,
            "pairing.success.idle"_s + buttonPress = "menu"_s,
            "pairing.success.idle"_s + longPress = "menu"_s,
            "pairing.success.idle"_s + returnToMenu = "menu"_s,

            "pairing.wifi"_s / drawWiFi = "pairing.wifi.idle"_s,
            "pairing.wifi.idle"_s + done = "pairing"_s,
            "pairing.wifi.idle"_s + buttonPress = "menu"_s,
            "pairing.wifi.idle"_s + longPress = "menu"_s,
            "pairing.wifi.idle"_s + returnToMenu / stopWifiPortal = "menu"_s,

            "update"_s [isOnline] / (drawUpdate, startUpdate) = "update.checking"_s,
            "update"_s [isRemoteMenuAction] / (setNetworkError("wifi"), drawUpdateFailed) = "update.failed"_s,
            "update"_s = "wifi"_s,
            "update.checking"_s + updateUnavailable / drawNoUpdate = "update.idle"_s,
            "update.checking"_s + updateAvailable / drawUpdateAvailable = "update.available"_s,
            "update.checking"_s + updateFailed / drawUpdateFailed = "update.failed"_s,
            "update.available"_s + buttonPress / (drawUpdating, startInstall) = "update.installing"_s,
            "update.available"_s + longPress = "menu"_s,
            "update.available"_s + returnToMenu = "menu"_s,
            "update.installing"_s + updateFailed / drawUpdateFailed = "update.failed"_s,
            "update.idle"_s + buttonPress = "menu"_s,
            "update.idle"_s + returnToMenu = "menu"_s,
            "update.failed"_s + buttonPress = "menu"_s,
            "update.failed"_s + returnToMenu = "menu"_s,

            "wifi"_s / drawWiFi = "wifi.idle"_s,
            "wifi.idle"_s + done / stopWifiPortal = "menu"_s,
            "wifi.idle"_s + buttonPress / stopWifiPortal = "menu"_s,
            "wifi.idle"_s + longPress / resetWiFi = "restart"_s,
            "wifi.idle"_s + returnToMenu / stopWifiPortal = "menu"_s,

            "blePairing"_s / (openBluetoothPairing, drawBluetoothPairing) = "blePairing.idle"_s,
            "blePairing.idle"_s + buttonPress / closeBluetoothPairing = "menu"_s,
            "blePairing.idle"_s + longPress / closeBluetoothPairing = "menu"_s,
            "blePairing.idle"_s + returnToMenu / closeBluetoothPairing = "menu"_s,

            "bleForget"_s / drawForgetBluetooth = "bleForget.idle"_s,
            "bleForget.idle"_s + longPress[pressedOnDevice] / forgetBluetooth,
            "bleForget.idle"_s + buttonPress = "menu"_s,
            "bleForget.idle"_s + returnToMenu = "menu"_s,

            "help"_s / drawHelp = "help.idle"_s,
            "help.idle"_s + buttonPress = "menu"_s,
            "help.idle"_s + returnToMenu = "menu"_s,

            "error"_s / drawError = "error.idle"_s,
            "error.idle"_s + buttonPress / drawHelp = "error.help"_s,
            "error.help"_s + buttonPress / restart = X,

            "restart"_s / restart = X);

        // clang-format on
    }
};

#endif  // OSSM_STATE_MACHINE_H
