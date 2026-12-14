#include "nimble.h"

#include <ArduinoJson.h>
#include <constants/LogTags.h>
#include <services/board.h>
#include <services/tasks.h>

#include <atomic>
#include <mutex>
#include <queue>

#include "command.hpp"
#include "command/commands.hpp"
#include "config.hpp"
#include "gpio.hpp"
#include "advertising_watch.h"
#include "ble_pairing.h"
#include "fts_logic.h"
#include "motion_link.h"
#include "mqtt.h"
#include "disconnect_speed.h"
#include "ossm/state/ble.h"
#include "services/feedbackTiming.h"
#include "services/motorSafety.h"
#include "services/radHil.h"
#include "ossm/OSSM.h"
#include "pairing.hpp"
#include "patterns.hpp"
#include "rad_ble.h"
#include "rename.hpp"
#include "services/led.h"
#include "state.hpp"
#include "wifi.hpp"

// Define the global variables
NimBLEServer* pServer = nullptr;

NimBLECharacteristic* pStateCharacteristic = nullptr;
NimBLECharacteristic* pSpeedKnobConfigCharacteristic = nullptr;
NimBLECharacteristic* pLatencyCompensationConfigCharacteristic = nullptr;
NimBLECharacteristic* pCommandCharacteristic = nullptr;

// Host task, queued legacy dispatch and RAD BLE actions share this ownership boundary.
static std::mutex motionOwnerLock;
static motion_link::Owner motionOwner;
static motion_link::DisconnectSpeed disconnectSpeed;
// A lost controller's drawn pattern brakes first; the BLE loop returns to the
// menu once it has ended. Any new motion command cancels that return.
static std::atomic<bool> menuAfterDrawnBrake{false};

static bool clearQueuedSpeeds() {
    bool lastWasZero = false;
    messageQueue.removeIf([&](const String &command) {
        if (!command.startsWith("set:speed:")) return false;
        lastWasZero = commandFromString(command).value == 0;
        return true;
    });
    return lastWasZero;
}

static void noteCommandLocked(uint16_t connection, const std::string &command) {
    // A legacy setting edit brakes a moving drawn pattern like a Stop. A
    // mode or stream command still takes the motor at once.
    const bool setting = command.rfind("set:", 0) == 0;
    const bool window = command.rfind("set:stroke:", 0) == 0 || command.rfind("set:depth:", 0) == 0;
    if (!motionOwner.takeCommand(connection, command, [&] {
            if (setting) streaming::brakeDrawnPattern(window ? "window_changed" : "stop");
            else streaming::cancelDrawnPattern();
        })) return;
    disconnectSpeed.cancel();
    menuAfterDrawnBrake = false;
}

void noteBleMotionCommand(uint16_t connection, const std::string &command) {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    if (motionOwner.owner() != connection && motion_link::isMotionCommand(command)) clearQueuedSpeeds();
    noteCommandLocked(connection, command);
}

bool enqueueLegacyBleCommand(uint16_t connection, const std::string &command) {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    // A rejected overflow does not take ownership or alter queued speed.
    if (command != "go:menu" && messageQueue.size() >= MessageQueue::capacity) return false;
    if (motionOwner.owner() != connection && motion_link::isMotionCommand(command)) clearQueuedSpeeds();
    const String value(command.c_str());
    if (!messageQueue.push(value)) {
        if (command != "go:menu") return false;
        messageQueue.replaceAll(value);
    }
    noteCommandLocked(connection, command);
    return true;
}

static bool runNextLegacyCommand() {
    String command;
    {
        std::lock_guard<std::mutex> guard(motionOwnerLock);
        if (!messageQueue.pop(command)) return false;
        if (command.startsWith("set:speed:")) {
            // Same validated legacy parser and setter as OSSM::ble_click;
            // never run an SML action while holding this ownership lock.
            const auto parsed = commandFromString(command);
            if (parsed.command == Commands::setSpeed) writeBleSpeed(parsed.value, true);
            return true;
        }
    }
    ossm->ble_click(command);
    return true;
}

streaming::PatternStart startBlePattern(uint16_t connection, const char *samples,
                                       size_t length, uint32_t periodMs, drawn_pattern::SampleFormat format,
                                       std::unique_ptr<drawn_pattern::Modifiers> modifiers) {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    // A request already in the server task may race a disconnect.
    if (!pServer || connection == motion_link::kNoConnection ||
        ble_gap_conn_find(connection, nullptr) != 0)
        return streaming::PatternStart::NotReady;
    const auto result = streaming::startOwnedDrawnPattern(samples, length, periodMs,
                                  getMotorSafetyStatus().controlRevision, false, format, std::move(modifiers));
    if (result == streaming::PatternStart::Accepted) {
        motionOwner.onMotionCommand(connection);
        clearQueuedSpeeds();
        disconnectSpeed.cancel();
        menuAfterDrawnBrake = false;
    }
    return result;
}

bool setLeasedBleSpeed(uint16_t connection, float value, bool selectBleSource) {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    if (!pServer || connection == motion_link::kNoConnection ||
        ble_gap_conn_find(connection, nullptr) != 0) return false;
    if (!streaming::applyLeasedBleSpeed(motionOwner, connection, value, selectBleSource)) return false;
    clearQueuedSpeeds();
    disconnectSpeed.cancel();
    menuAfterDrawnBrake = false;
    return true;
}

bool setLeasedBleSensation(uint16_t connection, uint8_t value) {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    if (!pServer || connection == motion_link::kNoConnection ||
        ble_gap_conn_find(connection, nullptr) != 0) return false;
    const bool changesOwner = motionOwner.owner() != connection;
    if (!streaming::applyLeasedBleSensation(motionOwner, connection, value)) return false;
    if (changesOwner) clearQueuedSpeeds();
    disconnectSpeed.cancel();
    menuAfterDrawnBrake = false;
    return true;
}

bool renewBlePattern(uint16_t connection) {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    return connection != motion_link::kNoConnection && motionOwner.owner() == connection &&
           streaming::renewDrawnPattern(getMotorSafetyStatus().controlRevision);
}

// Frees the memory a connected client holds so a TLS job can run. The client
// reconnects once advertising is back (bleResumeAfterTls).
static volatile bool bleHeldForTls = false;
void restartAdvertisingWithCurrentName();
void bleReleaseForTls() {
    if (pServer == nullptr) return;
    bleHeldForTls = true;  // the disconnect callback must not advertise again
    NimBLEDevice::getAdvertising()->stop();
    for (uint16_t handle : pServer->getPeerDevices()) {
        pServer->disconnect(handle);
    }
    for (int i = 0; i < 30 && pServer->getConnectedCount() > 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(300));
}

void bleResumeAfterTls() {
    if (pServer == nullptr) return;
    bleHeldForTls = false;
    restartAdvertisingWithCurrentName();
}

void restartAdvertisingWithCurrentName() {
    const std::string deviceName = getDeviceName();
    NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
    advertising->stop();
    advertising->clearData();
    advertising->enableScanResponse(true);
    advertising->setName(deviceName);
    advertising->addServiceUUID(SERVICE_UUID);
    advertising->addServiceUUID(DEVICE_INFO_SERVICE_UUID);
#ifdef PRETEND_TO_BE_FLESHY_THRUST_SYNC
    advertising->addServiceUUID("0000ffe0-0000-1000-8000-00805f9b34fb");
#endif
    NimBLEDevice::setDeviceName(deviceName);
    ESP_LOGI(NIMBLE_TAG, "Advertising as: %s", deviceName.c_str());
    advertising->start();
}

// True once the RAD BLE task runs. From then on that task is the only writer
// of the state value: it stores the full state for readers four times a
// second (readSnapshotHandler in rad_ble.cpp).
static std::atomic<bool> radBleStoresState{false};

class StateCallbacks : public NimBLECharacteristicCallbacks {
    // A long read arrives as several ATT requests, each of which calls
    // onRead. Rebuilding the value on every one of them hands the reader
    // chunks from different versions (seen as corrupted JSON on the RADR).
    // Keep the value stable for the duration of one long read.
    uint32_t lastBuildMs = 0;

    // Runs on the Bluetooth host task. It must not touch the value while the
    // RAD BLE task stores it: NimBLEAttValue takes its lock only around the
    // copy, not around the length and capacity it works out first, so two
    // writers overrun the buffer or free it twice.
    // Rebuilding the value here as well did that during a burst of reads: a
    // heap block header was overwritten with state text and the processor
    // restarted (Test Rig Canada, 2026-12-09).
    void onRead(NimBLECharacteristic* characteristic, NimBLEConnInfo&) override {
        if (!ossm || radBleStoresState.load()) return;
        const uint32_t now = millis();
        if (lastBuildMs != 0 && now - lastBuildMs < 300) return;
        lastBuildMs = now;
        // RADR needs full legacy state on reads; retain shared BLE metadata.
        JsonDocument value, current;
        const auto stored = characteristic->getValue();
        deserializeJson(value, stored.data(), stored.size());
        if (deserializeJson(current, ossm->getCurrentState())) return;
        for (JsonPairConst field : current.as<JsonObjectConst>())
            value[field.key()] = field.value();
        String payload;
        serializeJson(value, payload);
        characteristic->setValue(payload);
    }
    void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo& connection,
                     uint16_t value) override {
        radBleServer.onStateSubscribe(connection.getConnHandle(), value);
    }
} stateCallbacks;

/** Handler class for server actions */
class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
        feedbackTimingMilestone(feedback_timing::Milestone::BleConnected);
        radHilBleConnected(true);
        mqttCentralLinked(true);
        ESP_LOGI(NIMBLE_TAG, "Client connected: %s",
                 connInfo.getAddress().toString().c_str());
        ESP_LOGI(NIMBLE_TAG, "Connection count: %d",
                 pServer->getConnectedCount());

        // Set BLE connection status to true
        if (ossm) {
            ossm->setBLEConnectionStatus(true);
        }
        radBleServer.onConnect(connInfo.getConnHandle());
        // Reconnection by itself does not claim motion or end a shutdown.
    }

    void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo,
                      int reason) override {
        ESP_LOGI(NIMBLE_TAG, "Client disconnected: %s, reason: %d",
                 connInfo.getAddress().toString().c_str(), reason);
        ESP_LOGI(NIMBLE_TAG, "Connection count: %d",
                 pServer->getConnectedCount());

        const int remaining = pServer->getConnectedCount();
        radHilBleConnected(remaining != 0);
        mqttCentralLinked(remaining != 0);
        bool stopMotion, drawnBraking = false;
        {
            std::lock_guard<std::mutex> guard(motionOwnerLock);
            stopMotion = motionOwner.onDisconnect(connInfo.getConnHandle(),
                                                  remaining);
            if (stopMotion) {
                const bool pendingZero = clearQueuedSpeeds();
                if (pendingZero) writeBleSpeed(0, true);
                drawnBraking = streaming::cancelRemoteDrawnPattern();
                if (ossm && disconnectSpeed.start(millis(), ossm->getSpeed(), settings.speedBLE)) {
                    writeBleSpeed(0, true);
                }
            }
        }

        // Set BLE connection status to false when no connections remain
        if (ossm && remaining == 0) {
            ossm->setBLEConnectionStatus(false);
        }
        // Stop when the last link went, or when the link that last drove
        // motion went while another central (RAD App, dashboard) stays.
        if (ossm && stopMotion) {
            if (remaining > 0)
                ESP_LOGW(NIMBLE_TAG,
                         "Motion owner disconnected (%d links remain); stopping",
                         remaining);
            // A moving drawn pattern brakes along its drawing first (never a
            // hard stop); the BLE loop then returns to the menu. A homing
            // run is not the link's motion: go:menu leaves it running
            // (remote_request::menuRequest), so a remote that drops while
            // the OSSM boots no longer makes it home twice.
            if (drawnBraking) menuAfterDrawnBrake = true;
            else ossm->ble_click("go:menu");
        }
        radBleServer.onDisconnect(connInfo.getConnHandle());

        // Restart advertising when client disconnects
        if (remaining == 0 && !bleHeldForTls) {
            ESP_LOGI(NIMBLE_TAG,
                     "No connections remaining, restarting advertising");
            restartAdvertisingWithCurrentName();
        }
    }

    void onMTUChange(uint16_t MTU, NimBLEConnInfo& connInfo) override {
        ESP_LOGD(NIMBLE_TAG, "MTU changed to: %d for connection: %s", MTU,
                 connInfo.getAddress().toString().c_str());
    }

    // Bluetooth pairing (ble_pairing.h): RAD BLE decides each step.
    uint32_t onPassKeyDisplay() override { return radBleServer.onPassKeyDisplay(); }

    void onConfirmPassKey(NimBLEConnInfo& connInfo, uint32_t pin) override {
        radBleServer.onConfirmPassKey(connInfo, pin);
    }

    void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
        radBleServer.onAuthenticationComplete(connInfo);
    }
} serverCallbacks;

#ifdef PRETEND_TO_BE_FLESHY_THRUST_SYNC
class FTSCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pCharacteristic,
                 NimBLEConnInfo& connInfo) override {
        std::string value = pCharacteristic->getValue();

        // Expected format: [position, timeHigh, timeLow]
        // position: uint8 (0-180), convert to 100; above 180 is dropped
        // time: uint16 big-endian (MSB first)
        if (value.length() >= 3) {
            uint8_t position = 0;
            if (!fts_logic::decodePosition(static_cast<uint8_t>(value[0]), position)) {
                ESP_LOGW("NIMBLE", "FTS write - Position byte %u above 180, dropped",
                         static_cast<unsigned>(static_cast<uint8_t>(value[0])));
                return;
            }
            uint16_t time = (static_cast<uint8_t>(value[1]) << 8) |
                            static_cast<uint8_t>(value[2]);

            ESP_LOGI("NIMBLE", "FTS Command - Position: %d, Time: %d ms", position, time);
            noteBleMotionCommand(connInfo.getConnHandle(), "stream:");
            targetQueue.push({position, time, std::chrono::steady_clock::now()},
                             true);

        } else {
            ESP_LOGW("NIMBLE", "FTS write - Invalid data length: %d bytes",
                     value.length());
        }
    }

    void onRead(NimBLECharacteristic* pCharacteristic,
                NimBLEConnInfo& connInfo) override {
        Serial.println("FTS read callback");
        std::string value = pCharacteristic->getValue();
        String ftsValue = String(value.c_str());
        pCharacteristic->setValue(ftsValue);
        // Print everything that comes to this
        Serial.print("FTS read: ");
        Serial.println(ftsValue);
        ESP_LOGD(NIMBLE_TAG, "FTS read: %s", ftsValue.c_str());
    }

    /** Peer subscribed to notifications/indications */
    void onSubscribe(NimBLECharacteristic* pCharacteristic,
                     NimBLEConnInfo& connInfo, uint16_t subValue) override {
        std::string str = "Client ID: ";
        str += connInfo.getConnHandle();
        str += " Address: ";
        str += connInfo.getAddress().toString();
        if (subValue == 0) {
            str += " Unsubscribed to ";
        } else if (subValue == 1) {
            str += " Subscribed to notifications for ";
        } else if (subValue == 2) {
            str += " Subscribed to indications for ";
        } else if (subValue == 3) {
            str += " Subscribed to notifications and indications for ";
        }
        str += std::string(pCharacteristic->getUUID());
        ESP_LOGV("NIMBLE", "%s", str.c_str());
    }

} ftsCallbacks;
#endif

// One step of the 2 s ease-out of the BLE speed after a motion link dropped
// (the first second waits). Ends by setting speed 0.
static void stepLostConnectionRamp() {
    std::lock_guard<std::mutex> guard(motionOwnerLock);
    const auto next = disconnectSpeed.next(millis(), settings.speedBLE);
    if (next) writeBleSpeed(*next, true);
}

// Starts advertising again when it has been off for 1.5 s with no link, then
// every 3 s while that lasts.
static advertising_watch::Watch advertisingWatch(1500, 3000);

void nimbleLoop(void* pvParameters) {
    NimBLEServer* pServer = (NimBLEServer*)pvParameters;
    /** Loop here and send notifications to connected peers */

    String lastState, fingerprint;
    int lastConnCount = 0;
    uint32_t lastMessageTime = 0, lastStatusCheck = 0;
    uint32_t lastRampStepMs = 0;
    while (true) {
        // Ramp the BLE speed down after the link that drove motion dropped.
        // This also runs while other centrals stay connected (see
        // ServerCallbacks::onDisconnect); a new motion command cancels it.
        const bool ramping = disconnectSpeed.active();
        if (ramping && millis() - lastRampStepMs >= 50) {
            lastRampStepMs = millis();
            stepLostConnectionRamp();
        }
        if (menuAfterDrawnBrake.load() && !streaming::drawnPatternActive()) {
            bool deferred = true;
            {
                std::lock_guard<std::mutex> guard(motionOwnerLock);
                deferred = menuAfterDrawnBrake.exchange(false);
            }
            if (deferred && ossm) ossm->ble_click("go:menu");
        }

        // With no central connected the OSSM must be advertising. The check
        // that stood here tested NimBLEServer::getAdvertising(), which
        // returns the advertiser object and is never null, so it never ran:
        // an OSSM whose advertising had stopped (a failed start, or a
        // connection attempt that was never established) stayed invisible
        // until it was restarted (Test Rig Thailand, 2026-12-09).
        const int currentConnCount = pServer->getConnectedCount();
        if (advertisingWatch.due(currentConnCount,
                                 NimBLEDevice::getAdvertising()->isAdvertising(), millis())) {
            // The advertising data is already set; only the start is needed.
            const bool started = NimBLEDevice::startAdvertising();
            ESP_LOGW(NIMBLE_TAG,
                     "No link and not advertising: start %u %s (loop stack left=%u)",
                     (unsigned)advertisingWatch.starts(), started ? "ok" : "failed",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr));
        }
        if (currentConnCount == 0) {
            lastConnCount = 0;

            vTaskDelay(pdMS_TO_TICKS(disconnectSpeed.active() ? 50 : 200));
            continue;
        }

        // Clear last state when connection count changes
        if (currentConnCount != lastConnCount) {
            lastState = "";
            lastConnCount = currentConnCount;
        }

        // Cached when the service is created, before this task is started.
        if (!pStateCharacteristic) {
            lastState = "";
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        // Commands and disconnect handling retain their per-tick service.
        bool handledCommand = false;
        while (runNextLegacyCommand()) {
            handledCommand = true;

            // Trigger LED communication pulse for command processing
            pulseForCommunication();

            vTaskDelay(1);
        }

        const uint32_t currentTime = millis();
        if (!handledCommand && lastState.length() && currentTime - lastStatusCheck < 20) {
            vTaskDelay(1);
            continue;
        }
        lastStatusCheck = currentTime;
        ossm->writeStateFingerprint(fingerprint);
        const bool stateChanged = fingerprint != lastState;
        if (stateChanged) {
            lastState = fingerprint;
            String currentState = ossm->getCurrentState();
            ESP_LOGD(NIMBLE_TAG, "State changed to: %s", currentState.c_str());
            radBleServer.publishStateNotification(currentState);
        }
        if (stateChanged || currentTime - lastMessageTime > 1000) {
            lastMessageTime = currentTime;
            pulseForCommunication();
        }
        vTaskDelay(1);
    }
}

void initNimble() {
    /** Initialize NimBLE and set the device name */
    NimBLEDevice::init(getDeviceName());
    NimBLEDevice::setMTU(512);

    NimBLEDevice::setSecurityAuth(false, false, false);
    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(&serverCallbacks);

    // Create Service
    NimBLEService* pService = pServer->createService(SERVICE_UUID);

    pCommandCharacteristic =
        initCommandCharacteristic(pService, NimBLEUUID(CHARACTERISTIC_UUID));

    pSpeedKnobConfigCharacteristic = initSpeedKnobConfigCharacteristic(
        pService, NimBLEUUID(CHARACTERISTIC_SPEED_KNOB_CONFIG_UUID));

    pLatencyCompensationConfigCharacteristic = initLatencyCompensationConfigCharacteristic(
        pService, NimBLEUUID(CHARACTERISTIC_LATENCY_COMPENSATION_CONFIG_UUID));

    initWiFiConfigCharacteristic(pService,
                                 NimBLEUUID(CHARACTERISTIC_WIFI_CONFIG_UUID));

    initRenameConfigCharacteristic(pService,
                                 NimBLEUUID(CHARACTERISTIC_RENAME_CONFIG_UUID));

    pStateCharacteristic = initStateCharacteristic(
        pService, NimBLEUUID(CHARACTERISTIC_STATE_UUID));
    pStateCharacteristic->setCallbacks(&stateCallbacks);

    initPatternsCharacteristic(pService,
                               NimBLEUUID(CHARACTERISTIC_PATTERNS_UUID));
    initPatternDataCharacteristic(
        pService, NimBLEUUID(CHARACTERISTIC_GET_PATTERN_DATA_UUID));

    // GPIO write/read characteristic
    initGPIOCharacteristic(pService, NimBLEUUID(CHARACTERISTIC_GPIO_UUID));

    // Pairing characteristic — BLE one-click pairing from the dashboard
    initPairingCharacteristic(pService,
                              NimBLEUUID(CHARACTERISTIC_PAIRING_UUID));

    // Add Device Information Service
    NimBLEService* pDeviceInfoService =
        pServer->createService(DEVICE_INFO_SERVICE_UUID);

    // Add Manufacturer Name characteristic
    NimBLECharacteristic* pManufacturerName =
        pDeviceInfoService->createCharacteristic(MANUFACTURER_NAME_UUID,
                                                 NIMBLE_PROPERTY::READ);
    static const char manufacturer[] PROGMEM = "Research And Desire";
    pManufacturerName->setValue(String(FPSTR(manufacturer)));

    // Add System ID characteristic
    NimBLECharacteristic* pSystemId = pDeviceInfoService->createCharacteristic(
        SYSTEM_ID_UUID, NIMBLE_PROPERTY::READ);
    uint8_t systemId[] = {0x88, 0x1A, 0x14, 0xFF, 0xFE, 0x34, 0x29, 0x63};
    pSystemId->setValue(systemId, 8);

    if (initRadBle(pServer)) {
        radBleStoresState = true;
    } else {
        // Without its task nothing refreshes the state value; onRead does.
        ESP_LOGE(NIMBLE_TAG, "Universal RAD BLE service failed to initialize");
    }

    // NimBLE 2 starts every registered service when advertising begins.

#ifdef PRETEND_TO_BE_FLESHY_THRUST_SYNC
    // if this is true, then we'll start a service for the FTS
    NimBLEService* pFTS = pServer->createService(
        NimBLEUUID("0000ffe0-0000-1000-8000-00805f9b34fb"));
    NimBLECharacteristic* pFTSCharacteristic = pFTS->createCharacteristic(
        NimBLEUUID("0000ffe1-0000-1000-8000-00805f9b34fb"),
        ble_pairing::protect(NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
                             NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::INDICATE |
                             NIMBLE_PROPERTY::WRITE_NR));
    pFTSCharacteristic->setCallbacks(&ftsCallbacks);
    pFTS->start();
#endif

    // // Configure advertising parameters for better reliability
    // pAdvertising->setMinInterval(0x20);  // 20ms minimum interval
    // pAdvertising->setMaxInterval(0x40);  // 40ms maximum interval

    restartAdvertisingWithCurrentName();

    xTaskCreatePinnedToCore(
        nimbleLoop, "nimbleLoop", 5 * configMINIMAL_STACK_SIZE, pServer,
        Tasks::bleLoopPriority, nullptr, Tasks::stepperCore);
}
