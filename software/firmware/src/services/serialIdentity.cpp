#include "serialIdentity.h"
#if defined(ARDUINO) && !defined(PIO_UNIT_TESTING)
#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <esp_heap_caps.h>
#include "ossm/streaming/drawn_pattern.h"
#include "constants/Version.h"
#include "serialIdentityProtocol.h"
#include "services/factoryId.h"
#include "services/fleet/fleet.h"
#include "services/feedbackTiming.h"
#include "services/ossmHat.h"
#include "services/ossmHatMode.h"
#include "services/wm.h"
#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
#include "services/communication/ble_pairing.h"
#endif
#include "services/ossmHealth.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include <ArduinoJson.h>
#include <serialIdentityBuild.h>
#if ARDUINO_USB_CDC_ON_BOOT && !ARDUINO_USB_MODE
#include <USB.h>
#endif
#ifndef FIRMWARE_BUILD_SHA
#define FIRMWARE_BUILD_SHA "unknown"
#endif
#ifndef FIRMWARE_TRACK
#define FIRMWARE_TRACK "development"
#endif

namespace {
TaskHandle_t identityTask = nullptr;
// ESP-IDF task stack sizes and high-water marks are in bytes.
#ifdef VERSIONDEV
constexpr uint32_t consoleStackBytes = 6656; // Includes development screen encoding.
std::atomic<void (*)(const char*)> developmentCommand{nullptr};
std::atomic<void (*)()> developmentPoll{nullptr};
#elif defined(FLEET_SERVER)
constexpr uint32_t consoleStackBytes = 6656;  // includes the setup commands
#else
constexpr uint32_t consoleStackBytes = 3584;
#endif

void announce() {
    char deviceId[13];
    serialIdentityDeviceId(deviceId);
    const serialIdentity::Info info{RAD_ID_PRODUCT, RAD_ID_MODEL, VERSION, FIRMWARE_TRACK,
        FIRMWARE_BUILD_SHA, deviceId, RAD_ID_FLASH_BYTES, RAD_ID_PSRAM_BYTES,
        ESP.getFlashChipSize(), ESP.getPsramSize(), factoryIdText()};
    char frame[640];
    const size_t size = serialIdentity::format(frame, sizeof(frame), info);
    if (size) Serial.write(reinterpret_cast<const uint8_t*>(frame), size);
}

// Collect each snapshot and serialize in separate frames. The 640-byte output
// buffer must not share a call chain with the HAT and motor safety readers.
[[gnu::noinline]] void appendHatTelemetry(JsonDocument &doc) {
    const auto status = getOssmHatStatus();
    doc["detected"] = status.detected;
    doc["fresh"] = status.fresh;
    doc["passive"] = status.passive;
    doc["baudRate"] = status.baudRate;
    doc["ageMs"] = status.ageMs;
    doc["sampleRateHz"] = status.sampleRateHz;
    doc["positionSource"] = motorPositionUsesRs485() ? "rs485" : "stepper";
    OssmHatTelemetry sample;
    if (readOssmHatTelemetry(sample)) {
        doc["encoderCounts"] = sample.positionCounts;
        doc["currentAmps"] = sample.currentAmps;
        doc["voltageVolts"] = sample.voltageVolts;
        doc["alarm"] = sample.alarm;
    }
}

[[gnu::noinline]] void appendHatPresence(JsonDocument &doc) {
    const auto report = getOssmHatPresence();
    doc["installed"] = ossm_hat_presence::installedName(report.presence);
    if (const char *bus = ossm_hat_presence::busName(report.bus)) doc["busMode"] = bus;
}

[[gnu::noinline]] void appendHatSafety(JsonDocument &doc) {
    const auto safety = getMotorSafetyStatus();
    doc["guardReady"] = safety.ready;
    doc["guardArmed"] = safety.armed;
    doc["guardLatched"] = safety.latched;
    doc["guardFault"] = safety.fault;
    doc["outputDisabled"] = safety.outputDisableVerified;
    doc["externalGuard"] = getMotorSerialSafetyStatus().externalGuard;
    // The serial setting in effect for this boot.
    doc["mode"] = ossm_hat_mode::name(ossmHatBootMode());
}

[[gnu::noinline]] void writeHatFrame(const JsonDocument &doc) {
    char frame[640] = "RAD_HAT ";
    const size_t size = serializeJson(doc, frame + 8, sizeof(frame) - 10);
    frame[size + 8] = '\n';
    Serial.write(reinterpret_cast<const uint8_t *>(frame), size + 9);
}

[[gnu::noinline]] void announceHat() {
    JsonDocument doc;
    appendHatPresence(doc);
    appendHatTelemetry(doc);
    appendHatSafety(doc);
    writeHatFrame(doc);
}

#if OSSM_HAT_SERIAL_BACKEND
void announceDriveConfig() {
    OssmHatDriveConfig config;
    if (!readOssmHatDriveConfig(config)) {
        Serial.print("RAD_DRIVE_CONFIG unavailable\n");
        return;
    }
    char hex[sizeof(config.frame) * 2 + 1];
    constexpr char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < sizeof(config.frame); ++i) {
        hex[2*i] = digits[config.frame[i] >> 4];
        hex[2*i+1] = digits[config.frame[i] & 15];
    }
    hex[sizeof(hex)-1] = '\0';
    Serial.printf("RAD_DRIVE_CONFIG %lu %s\n", static_cast<unsigned long>(config.observedAtMs), hex);
}
#endif

void announcePatternRate(uint32_t sequence) {
    streaming::PatternRateStamp stamp{};
    if (!streaming::drawnPatternRateStamp(sequence, stamp)) {
        Serial.printf("RAD_PATTERN_RATE unavailable %lu\n", static_cast<unsigned long>(sequence));
        return;
    }
    Serial.printf("RAD_PATTERN_RATE %lu %lld %u\n", static_cast<unsigned long>(stamp.sequence),
                  std::llround(stamp.goalRateHz * 1.e9), stamp.rawHandoff);
}
void announcePatternTime(uint32_t sequence) {
    streaming::PatternRateStamp stamp{};
    if (!streaming::drawnPatternRateStamp(sequence, stamp)) {
        Serial.printf("RAD_PATTERN_TIME unavailable %lu\n", static_cast<unsigned long>(sequence));
        return;
    }
    Serial.printf("RAD_PATTERN_TIME %lu %lu %lu %lld %lld %lld %u %u %u %u\n",
                  static_cast<unsigned long>(stamp.sequence), static_cast<unsigned long>(stamp.atMs),
                  static_cast<unsigned long>(stamp.periodMs), std::llround(stamp.phase * 1e9),
                  std::llround(stamp.rateHz * 1e6), std::llround(stamp.phaseAcceleration * 1e6),
                  unsigned(stamp.leadBoundMs), unsigned(stamp.first), unsigned(stamp.serial), unsigned(stamp.leadKnown));
}

void announcePatternFeel(uint32_t sequence) {
    streaming::PatternRateStamp stamp{};
    if (!streaming::drawnPatternRateStamp(sequence, stamp)) {
        Serial.printf("RAD_PATTERN_FEEL unavailable %lu\n", static_cast<unsigned long>(sequence));
        return;
    }
    Serial.printf("RAD_PATTERN_FEEL %lu %lu %lld %lld %lld %lld %lu\n",
                  static_cast<unsigned long>(stamp.sequence), static_cast<unsigned long>(stamp.atMs),
                  std::llround(stamp.requestedStrength * 1e5), std::llround(stamp.gain * 1e6),
                  std::llround(stamp.targetGain * 1e6), std::llround(stamp.carrier * 1e9),
                  static_cast<unsigned long>(stamp.frameIndex));
}

// Keep stopped-work snapshots off the ordinary console and HAT call paths.
[[gnu::noinline]] void announcePatternWork() {
    streaming::PatternWork work;
    if (!streaming::stoppedPatternWork(work)) {
        Serial.println("RAD_PATTERN_WORK unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_WORK %lu %lu %lu %lu %lu\n",
                  static_cast<unsigned long>(work.frames), static_cast<unsigned long>(work.retries),
                  static_cast<unsigned long>(work.maxPlanUs), static_cast<unsigned long>(work.maxSubmitUs),
                  static_cast<unsigned long>(work.maxRenewLockUs));
}

[[gnu::noinline]] void announcePatternBuffer() {
    streaming::PatternWork work;
    if (!streaming::stoppedPatternWork(work)) {
        Serial.println("RAD_PATTERN_BUFFER unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_BUFFER %u %u %u %u %u %llu %u\n", unsigned(work.lastQueuedUs),
                  unsigned(work.minRunningUs), unsigned(work.maxQueuedUs),
                  unsigned(work.immediateTurns), unsigned(work.lowWaterYields),
                  static_cast<unsigned long long>(work.movingPlanTotalUs), unsigned(work.maxMovingPlanUs));
}

[[gnu::noinline]] void announcePatternGap() {
    streaming::PatternFeedGap gap;
    if (!streaming::stoppedPatternFeedGap(gap)) {
        Serial.println("RAD_PATTERN_GAP unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_GAP %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
                  unsigned(gap.frame), unsigned(gap.queuedUs), unsigned(gap.elapsedUs),
                  unsigned(gap.serviceTurns), unsigned(gap.emptyReads), unsigned(gap.firstEmptyUs),
                  unsigned(gap.lastEmptyUs), unsigned(gap.fullRetries), unsigned(gap.lastFullUs),
                  unsigned(gap.otherRetries), unsigned(gap.assistAttempts),
                  unsigned(gap.assistPublished), unsigned(gap.assistMaxUs));
}

[[gnu::noinline]] void announcePatternRetry() {
    streaming::PatternFeedGap gap;
    if (!streaming::stoppedPatternFeedGap(gap)) {
        Serial.println("RAD_PATTERN_RETRY unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_RETRY %u %u %d %u %u\n", unsigned(gap.previousQueuedUs),
                  unsigned(gap.previousAppendIntervalUs), int(gap.lastOtherDriverCode),
                  unsigned(gap.lastOtherOffsetUs), unsigned(gap.combinedHoldFrames));
}

[[gnu::noinline]] void announcePatternPause() {
    streaming::PatternWork work;
    if (!streaming::stoppedPatternWork(work)) {
        Serial.println("RAD_PATTERN_PAUSE unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_PAUSE %u %u %u %u\n", unsigned(work.pauseComputed),
                  unsigned(work.pauseAdopted), unsigned(work.pauseChanges), unsigned(work.pauseMaxUs));
}

[[gnu::noinline]] void announcePatternPlanner() {
    streaming::PatternWork work;
    if (!streaming::stoppedPatternWork(work)) {
        Serial.println("RAD_PATTERN_PLANNER unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_PLANNER %u %u %u %u %u\n", unsigned(work.prepared),
                  unsigned(work.discarded), unsigned(work.emptyTurns), unsigned(work.maxPrepared),
                  unsigned(work.plannerStackFree));
}

// Read-only at any time: internal RAM and drawn-pattern planner lifetimes.
[[gnu::noinline]] void announceHeap() {
    constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    const auto available = heap_caps_get_free_size(internal);
    const auto largest = heap_caps_get_largest_free_block(internal);
    const auto minimum = heap_caps_get_minimum_free_size(internal);
    const auto planners = streaming::drawnPatternPlannerLifetime();
    Serial.printf("RAD_HEAP %u %u %u %u %u %u %u\n", unsigned(available), unsigned(largest), unsigned(minimum),
                  unsigned(planners.created - planners.destroyed), unsigned(planners.created),
                  unsigned(planners.destroyed), unsigned(planners.workersStarted - planners.workersExited));
}

[[gnu::noinline]] void announcePatternSchedule(uint32_t argument) {
    streaming::PatternWork work;
    if (argument > 1 || !streaming::stoppedPatternWork(work)) {
        Serial.println("RAD_PATTERN_SCHED unavailable");
        return;
    }
    const auto &turn = argument == 0 ? work.lastService : work.longestService;
    Serial.printf("RAD_PATTERN_SCHED %u %u %u %u %u %u %u %u %u\n",
                  unsigned(argument), unsigned(turn.atMs), unsigned(turn.frame),
                  unsigned(turn.offUs), unsigned(turn.outerUs), unsigned(turn.mailboxUs),
                  unsigned(turn.readUs), unsigned(turn.commandGateUs), unsigned(turn.serviceUs));
}

[[gnu::noinline]] void announcePatternCost() {
    streaming::PatternWork work;
    if (!streaming::stoppedPatternWork(work)) {
        Serial.println("RAD_PATTERN_COST unavailable");
        return;
    }
    Serial.printf("RAD_PATTERN_COST %lu %lu %llu %lu %lu %llu %lu %lu\n",
                  static_cast<unsigned long>(work.plans), static_cast<unsigned long>(work.movingPlans),
                  static_cast<unsigned long long>(work.planTotalUs), static_cast<unsigned long>(work.planOver2ms),
                  static_cast<unsigned long>(work.submissions), static_cast<unsigned long long>(work.submitTotalUs),
                  static_cast<unsigned long>(work.submitOver2ms), static_cast<unsigned long>(work.rawStartSequence));
}

// One readable line whenever the board finishes looking for a HAT, or later
// finds one, so the boot log (and the web flasher's Logs & Console) says
// whether a HAT is installed without sending a command.
[[gnu::noinline]] void announceHatPresenceChange(ossm_hat_presence::Presence &announced) {
    using ossm_hat_presence::Presence;
    // Detection is latched and off is fixed for the boot: nothing left to say.
    if (announced == Presence::Installed || announced == Presence::Off) return;
    const auto report = getOssmHatPresence();
    if (report.presence == announced) return;
    announced = report.presence;
    char line[128];
    const size_t size = ossm_hat_presence::formatLine(line, sizeof(line), report);
    if (size) Serial.write(reinterpret_cast<const uint8_t *>(line), size);
}

// `hat off` / `hat auto`: stored for the next boot, answered with one line.
void setHatMode(ossm_hat_mode::Mode mode) {
    const char* error = nullptr;
    // Flash writes stall the armed ESP32 motor guard's observer, so the
    // setting is not stored while that guard is armed.
    if (getMotorSafetyStatus().armed) error = "motor_armed";
    else if (!storeOssmHatMode(mode)) error = "storage";
    char frame[96];
    const size_t size = ossm_hat_mode::formatReply(
        frame, sizeof(frame), error ? ossmHatStoredMode() : mode, error);
    if (size) Serial.write(reinterpret_cast<const uint8_t*>(frame), size);
}

void console(void*) {
    // Never wait for a USB host or block application setup on a serial cable.
    vTaskDelay(pdMS_TO_TICKS(1000));
    announce();
    uint32_t lastAnnouncement = millis();
    serialIdentity::CommandBuffer parser;
    ossm_hat_mode::Mode hatMode = ossm_hat_mode::Mode::Auto;
    auto hatPresence = ossm_hat_presence::Presence::Checking;
    for (;;) {
        // Bound serial flood work so application tasks still get scheduled.
        for (int count = 0; count < 128 && Serial.available(); ++count) {
            const int character = Serial.read();
            fleetSerialFeed(character);  // no-op unless built as the fleet environment
            const char* command = parser.push(character);
            if (!command) continue;
            uint32_t argument;
            if (strcmp(command, "info") == 0 || strcmp(command, "identity") == 0) {
                if (millis() - lastAnnouncement >= 250) {
                    announce();
                    lastAnnouncement = millis();
                }
            }
            else if (serialIdentity::unsignedArgument(command, "clock", argument)) {
                const auto sampledAt = millis();
                Serial.printf("RAD_CLOCK %lu %lu\n", static_cast<unsigned long>(argument),
                              static_cast<unsigned long>(sampledAt));
            }
            else if (serialIdentity::unsignedArgument(command, "patterntime", argument)) announcePatternTime(argument);
            else if (serialIdentity::unsignedArgument(command, "patternrate", argument)) announcePatternRate(argument);
            else if (serialIdentity::unsignedArgument(command, "patternfeel", argument))
                announcePatternFeel(argument);
            else if (strcmp(command, "patternwork") == 0) announcePatternWork();
            else if (serialIdentity::unsignedArgument(command, "patternsched", argument))
                announcePatternSchedule(argument);
            else if (strcmp(command, "patternpause") == 0) announcePatternPause();
            else if (strcmp(command, "patternplanner") == 0) announcePatternPlanner();
            else if (strcmp(command, "patterngap") == 0) announcePatternGap();
            else if (strcmp(command, "patternretry") == 0) announcePatternRetry();
            else if (strcmp(command, "patternbuffer") == 0) announcePatternBuffer();
            else if (strcmp(command, "patterncost") == 0) announcePatternCost();
            else if (strcmp(command, "patternheap") == 0) announceHeap();
            else if (strcmp(command, "identitystack") == 0) {
                Serial.printf("RAD_ID_STACK %lu %lu\n", static_cast<unsigned long>(consoleStackBytes),
                              static_cast<unsigned long>(uxTaskGetStackHighWaterMark(nullptr)));
            }
            else if (strcmp(command, "hat") == 0) announceHat();
            else if (strcmp(command, "feedback") == 0) feedbackTimingReportNow();
#if OSSM_HAT_SERIAL_BACKEND
            else if (strcmp(command, "driveconfig") == 0) announceDriveConfig();
#endif
#if defined(RAD_HIL_VARIANT)
            else if (strcmp(command, "wifileave") == 0) wifiLeaveForTest();
#endif
#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
            // Test Rig pairing: opens the Bluetooth pairing window and
            // prints its code here (never in production builds).
            else if (strcmp(command, "blepair") == 0) ble_pairing::openWindowFromConsole();
#endif
            else if (ossm_hat_mode::parseCommand(command, hatMode)) setHatMode(hatMode);
#ifdef VERSIONDEV
            else if (const auto handler = developmentCommand.load()) handler(command);
#endif
        }
#ifdef VERSIONDEV
        if (const auto poll = developmentPoll.load()) poll();
#endif
        ossmHealthHeartbeat();
        announceHatPresenceChange(hatPresence);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
}

void serialIdentityDeviceId(char (&deviceId)[13]) {
    const uint64_t mac = ESP.getEfuseMac();
    snprintf(deviceId, sizeof(deviceId), "%02X%02X%02X%02X%02X%02X",
             unsigned(mac & 255), unsigned((mac >> 8) & 255), unsigned((mac >> 16) & 255),
             unsigned((mac >> 24) & 255), unsigned((mac >> 32) & 255), unsigned((mac >> 40) & 255));
}

void configureSerialIdentityUsb() {
#if ARDUINO_USB_CDC_ON_BOOT && !ARDUINO_USB_MODE
    // Only TinyUSB descriptors are programmable. Keep VID/PID, serial number,
    // and the existing USB transport unchanged for reconnects and flashing.
    USB.productName(RAD_ID_MODEL);
    USB.manufacturerName("Research + Desire");
#elif ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE && !defined(VERSIONDEV) && !defined(RAD_HIL_VARIANT)
    // Production HWCDC also needs room for the complete identity record.
    Serial.setTxBufferSize(1024);
    Serial.setTxTimeoutMs(1000);
#endif
}

void startSerialIdentity() {
    if (identityTask) return;
    // Read the eFuse record here, in setup(), before any report needs it.
    loadFactoryId();
    if (xTaskCreate(console, "serialIdentity", consoleStackBytes, nullptr, 1, &identityTask) != pdPASS)
        Serial.println("RAD_ID_ERROR console_task");
}

#ifdef VERSIONDEV
void setSerialDevelopmentHandler(void (*command)(const char*), void (*poll)()) {
    developmentPoll.store(poll);
    developmentCommand.store(command);
}
#endif
#else
void serialIdentityDeviceId(char (&deviceId)[13]) { deviceId[0] = '\0'; }
void configureSerialIdentityUsb() {}
void startSerialIdentity() {}
#ifdef VERSIONDEV
void setSerialDevelopmentHandler(void (*)(const char*), void (*)()) {}
#endif
#endif
