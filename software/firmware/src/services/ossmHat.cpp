#include "ossmHat.h"

#if OSSM_HAT_SERIAL_BACKEND

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>
#include <hal/uart_ll.h>
#include <soc/uart_struct.h>

#include "constants/Pins.h"
#include "feedbackTiming.h"
#include "tasks.h"
#include "ossmHatMode.h"
#include "ossmHatProtocol.hpp"
#include "ossmHatPositionProtocol.hpp"
#include "ossmHatTxAudit.hpp"
#include "ossmHatEmergencyInternal.h"
#include "uart_drain.h"
#include "ossmHatEmergencyLogic.hpp"
#include "shared_bus_logic.h"
#include "motor_supply.h"
#include "drive_cap_logic.h"
#include "hat_discovery_logic.h"
#include <Preferences.h>

namespace {

constexpr const char *tag = "OSSM_HAT";
constexpr uint32_t bauds[] = {115200, 19200, 9600, 38400};
constexpr size_t baudCount = sizeof(bauds) / sizeof(bauds[0]);
constexpr uint32_t listenSlotMs = 700;
constexpr uint32_t quietBeforeProbeMs = 1000;
constexpr uint32_t probeSlotMs = 1500;
constexpr uint32_t pollIntervalMs = 20;
constexpr uint32_t reconnectAfterMs = 2000;
// The AIM answers a register write within a few milliseconds. A cap write
// that waited as long as a telemetry read would cost four readings.
constexpr uint32_t capReplyTimeoutMs = 40;

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
// A stalled reader must not prevent the safety task from recording its last
// progress. These counters are diagnostic only and do not authorize motion.
std::atomic<uint32_t> rxPollAt{0}, rxByteAt{0}, rxPublishAt{0};
std::atomic<uint32_t> rxBytesSinceSample{0}, rxCrcSinceSample{0};
OssmHatStatus publishedStatus;
OssmHatTelemetry publishedSample;
OssmHatControlSnapshot publishedControls;
OssmHatDriveConfig publishedDriveConfig;
std::atomic<bool> driveConfigReadAsked{false};
// Whether this board has had a HAT before (read once, before the reader starts).
bool hatExpectedAtBoot = false;
OssmHatStopStatus publishedStop;
bool pendingStop = false;
bool stopInFlight = false;
bool initialized = false;
// `hat off` keeps TX/RX/DE away from the expansion-pin users (BLE GPIO writes
// could otherwise raise DE) while the transmitter stays off.
bool reservedWhileOff = false;
// Initialization returned without looking for a HAT (off, disabled build or
// a conflicting display pinout). Written and read under stateMux.
bool lookupSkipped = false;
ossm_hat::PositionQueue positionQueue;
OssmHatPositionValidator positionValidator = nullptr;
ossm_hat::LatePositionReply latePositionReply;
ossm_hat::TxAudit txAudit;
OssmHatEmergencyCause requestedProcedure = OssmHatEmergencyCause::None;
bool procedureBusy = false;
bool restoreRequested = false;
// The Force Limit's output cap. Any task leaves a request under stateMux;
// only the reader sends it, between two telemetry reads.
uint16_t capWanted = 0;
bool capUrgent = false;
OssmHatOutputCap publishedCap;
// Reader only: the echo of a cap write whose exchange had already given up.
drive_cap::LateEcho lateCapEcho;

bool lateCapEchoByte(uint8_t byte, uint32_t now) {
    return lateCapEcho.push(byte, now, AimFrame::crc16);
}

size_t ownerWrite(const uint8_t *frame, size_t length) {
    if (!ossm_hat_emergency::ordinaryTxAllowed()) return 0;
    const size_t accepted = Serial2.write(frame, length);
    const uint32_t at = millis();
    portENTER_CRITICAL(&stateMux);
    txAudit.accepted(frame, length, accepted, at);
    portEXIT_CRITICAL(&stateMux);
    return accepted;
}

// Shared snapshot checks are performed before calling the external validator;
// no HAT lock is held while the guard/facade inspects its own authorization.
bool positionConditions(uint64_t session, bool motion, bool requireEnabled,
                        const int32_t *hold = nullptr) {
    if (session == 0) return false;
    portENTER_CRITICAL(&stateMux);
    const auto sample = publishedSample;
    const auto controls = publishedControls;
    const auto status = publishedStatus;
    const auto validator = positionValidator;
    const bool permitted = initialized && !pendingStop && !publishedStop.requested &&
        !stopInFlight && !procedureBusy && ossm_hat_emergency::ordinaryTxAllowed();
    portEXIT_CRITICAL(&stateMux);
    const uint32_t now = millis();
    if (!permitted || validator == nullptr || status.passive ||
        status.baudRate != 115200 || status.sampleRateHz < 30 ||
        status.sampleWindowMs < 500 || !ossm_hat::fresh(sample, now) ||
        static_cast<uint32_t>(now - sample.updatedAtMs) > 100 ||
        !ossm_hat::controlsFresh(controls, sample, now) || controls.modbusEnable != 1 ||
        !std::isfinite(sample.currentAmps) || sample.currentAmps < 0 ||
        !std::isfinite(sample.voltageVolts) ||
        !motor_supply::healthy(sample.voltageVolts) ||
        (sample.alarm != 0 && sample.alarm != 0x10)) return false;
    if (requireEnabled && (controls.outputEnable & 1U) == 0) return false;
    if (!motion && ((controls.outputEnable & 1U) != 0 || sample.currentAmps >= 0.5f))
        return false;
    if (hold != nullptr) {
        const int64_t delta = static_cast<int64_t>(*hold) - sample.positionCounts;
        // The caller proves physical stationarity; additionally refuse an old
        // hold target more than0.25mm from the current physical encoder.
        if (delta < -204 || delta > 204) return false;
    }
    return validator(session, motion);
}

bool positionActionPermitted(const ossm_hat::PositionAction &action) {
    portENTER_CRITICAL(&stateMux);
    const bool current = positionQueue.current(action);
    portEXIT_CRITICAL(&stateMux);
    if (!current || static_cast<uint32_t>(millis() - action.queuedAtMs) > action.maximumAgeMs)
        return false;
    const int32_t *hold = (action.kind == ossm_hat::PositionActionKind::Hold ||
        action.kind == ossm_hat::PositionActionKind::Enable ||
        action.kind == ossm_hat::PositionActionKind::VerifyEnable) ?
        &action.targetCounts : nullptr;
    return positionConditions(action.session, action.motion(),
        action.kind == ossm_hat::PositionActionKind::Target, hold);
}

// At most one committed owner exchange. It checks epoch/stop authorization
// throughout every wait and immediately before TX. No retry can repeat a
// cancelled or expired command. A frame committed before Stop can finish;
// the priority stop/readback, never a GPIO level, acknowledges serial stop.
bool positionExchange(const ossm_hat::PositionAction &action,
                      ossm_hat::Decoder &observer, bool &externalMaster,
                      uint8_t *response, size_t &received, bool &transmitted) {
    uint32_t quietAt = micros();
    const uint32_t quietStarted = millis();
    while (static_cast<uint32_t>(micros() - quietAt) < 1500) {
        if (!positionActionPermitted(action)) return false;
        while (Serial2.available()) {
            const int byte = Serial2.read();
            const bool lateCap = byte >= 0 && lateCapEchoByte(static_cast<uint8_t>(byte), millis());
            const bool lateOwn = lateCap || (byte >= 0 && latePositionReply.push(
                static_cast<uint8_t>(byte), millis()));
            if (byte >= 0 && (observer.push(static_cast<uint8_t>(byte), millis()) &
                             ossm_hat::Decoder::ExternalRequest) && !lateOwn) {
                externalMaster = true;
                return false;
            }
            quietAt = micros();
        }
        if (static_cast<uint32_t>(millis() - quietStarted) >= 10) return false;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!positionActionPermitted(action)) return false;
    portENTER_CRITICAL(&stateMux);
    const bool obsolete = !positionQueue.current(action) || positionQueue.superseded(action);
    portEXIT_CRITICAL(&stateMux);
    if (obsolete) return false;
    if (action.kind == ossm_hat::PositionActionKind::Enable &&
        !ossmHatEmergencyMarkOutputPossible()) return false;
    if (action.readsControls()) observer.expectRead(ossm_hat::motorId, 0, 4, millis());
    transmitted = true;
    const size_t accepted = ownerWrite(action.frame, action.frameLength);
    if (!latePositionReply.expect(action, accepted, millis())) {
        // Any attempted short write faults this intent and queues priority
        // disable. It must never claim a response window or replay motion.
        Serial2.flush();
        return false;
    }
    Serial2.flush();
    received = 0;
    const uint32_t started = millis();
    while (static_cast<uint32_t>(millis() - started) < 20) {
        if (!positionActionPermitted(action)) return false;
        while (Serial2.available() && received < 80) {
            const int byte = Serial2.read();
            if (byte < 0) break;
            response[received++] = static_cast<uint8_t>(byte);
            latePositionReply.push(static_cast<uint8_t>(byte), millis());
            const auto parsed = AimFrame::parseReply(response, received, ossm_hat::motorId,
                                                     action.function, action.replyLength);
            const auto events = observer.push(static_cast<uint8_t>(byte), millis());
            if (parsed.status == AimFrame::Status::Ok &&
                action.function == AimFrame::fcMoveAbsolute) {
                portENTER_CRITICAL(&stateMux);
                positionQueue.recordVendorReply(action, response, received, millis());
                portEXIT_CRITICAL(&stateMux);
            }
            // FC06 echoes and FC7B responses otherwise look like external
            // requests to the passive parser. Only this expected CRC-valid
            // response is consumed as the current owner's acknowledgement.
            const bool ownReply = ossm_hat::ownedPositionReply(action, response, received);
            if ((events & ossm_hat::Decoder::ExternalRequest) && !ownReply) {
                externalMaster = true;
                return false;
            }
            if (parsed.status == AimFrame::Status::Ok) {
                latePositionReply.clear();
                return true;
            }
            if (parsed.status == AimFrame::Status::Exception ||
                parsed.status == AimFrame::Status::BadCrc) return false;
        }
        if (received == 80) return false;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

// Used only by the UART owner for a latched emergency stop. Ordinary
// telemetry never writes a register. All exchanges are bounded and validated;
// GPIO ENA/pulses must already be disabled by the independent guard.
// The output cap write uses the same exchange with a shorter reply wait;
// `echoedValue` then receives the value the drive answered with, which is the
// register's current value when the write was not applied.
bool stopExchange(const uint8_t *request, size_t length, uint8_t function,
                  size_t replyLength, ossm_hat::Decoder &observer,
                  bool &externalMaster, uint16_t *controlWords = nullptr,
                  uint32_t replyWaitMs = ossm_hat::replyTimeoutMs,
                  uint16_t *echoedValue = nullptr) {
    uint32_t quietAt = micros();
    const uint32_t quietStarted = millis();
    while (static_cast<uint32_t>(micros() - quietAt) < 3000) {
        while (Serial2.available()) {
            const int byte = Serial2.read();
            const bool lateCap = byte >= 0 && lateCapEchoByte(static_cast<uint8_t>(byte), millis());
            const bool lateOwn = lateCap || (byte >= 0 && latePositionReply.push(
                static_cast<uint8_t>(byte), millis()));
            if (byte >= 0 &&
                (observer.push(static_cast<uint8_t>(byte), millis()) &
                 ossm_hat::Decoder::ExternalRequest) && !lateOwn) {
                // A valid request outside an expected response means another
                // master (or an ambiguous late echo). GPIO is already off;
                // refuse to compete for the bus, even for a secondary stop.
                externalMaster = true;
                return false;
            }
            quietAt = micros();
        }
        if (static_cast<uint32_t>(millis() - quietStarted) >= 50) return false;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    ownerWrite(request, length);
    Serial2.flush();
    uint8_t response[80] = {};
    size_t received = 0;
    const uint32_t started = millis();
    while (static_cast<uint32_t>(millis() - started) < replyWaitMs) {
        while (Serial2.available() && received < sizeof(response)) {
            const int byte = Serial2.read();
            if (byte < 0) break;
            response[received++] = static_cast<uint8_t>(byte);
            const bool lateCap = lateCapEchoByte(static_cast<uint8_t>(byte), millis());
            const bool lateOwn = latePositionReply.push(static_cast<uint8_t>(byte), millis()) || lateCap;
            const uint8_t observed = observer.push(static_cast<uint8_t>(byte), millis());
            const auto partial = AimFrame::parseReply(
                response, received, ossm_hat::motorId, function, replyLength);
            // FC06 replies echo their request's address, function and
            // register. The AIM answers a write it does not apply (register 1
            // while in STEP/DIR mode) with the register's current value, so
            // only those four bytes identify our own reply in this window.
            // Whether the write took effect is checked separately below.
            const bool ownEcho = function == AimFrame::fcWriteSingle &&
                partial.status == AimFrame::Status::Ok &&
                std::memcmp(response + partial.offset, request, 4) == 0;
            if ((observed & ossm_hat::Decoder::ExternalRequest) && !ownEcho && !lateOwn) {
                externalMaster = true;
                return false;
            }
            if (lateOwn && partial.status != AimFrame::Status::Ok) {
                // The preempted transaction's late frame is complete. Start
                // the current stop's reply buffer after it, not before it.
                received = 0;
                continue;
            }
            if (partial.status == AimFrame::Status::Ok) break;
        }
        const auto parsed = AimFrame::parseReply(
            response, received, ossm_hat::motorId, function, replyLength);
        if (parsed.status == AimFrame::Status::Ok) {
            const uint8_t *frame = response + parsed.offset;
            if (function == AimFrame::fcWriteSingle) {
                if (echoedValue) *echoedValue = AimFrame::be16(frame + 4);
                return std::memcmp(frame, request, 6) == 0;
            }
            if (controlWords) {
                controlWords[0] = AimFrame::be16(frame + 3);
                controlWords[1] = AimFrame::be16(frame + 5);
            }
            return true;
        }
        if (!ossm_hat::stopReplyCanContinue(parsed.status, received,
                                           latePositionReply, millis()) ||
            received == sizeof(response))
            return false;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

OssmHatStopStatus stopAndVerify(OssmHatStopStatus result, bool &externalMaster) {
    // Keep ownership parsing across all exchanges so a fragmented external
    // request cannot disappear at a transaction boundary.
    ossm_hat::Decoder observer;
    uint8_t request[8];
    // Output-off is safe to request without changing control modes. Never
    // select mode1 as a stop: that could expose an old serial target/output
    // setting on a mode0 device before the following disable arrived.
    ossm_hat::buildSerialOutputDisable(request);
    stopExchange(request, sizeof(request), AimFrame::fcWriteSingle, 8,
                  observer, externalMaster);
    uint16_t words[2] = {UINT16_MAX, UINT16_MAX};
    bool readBack = false;
    if (!externalMaster) {
        AimFrame::buildRead(request, ossm_hat::motorId, 0, 2);
        readBack = stopExchange(request, sizeof(request),
                                AimFrame::fcReadHolding, 9, observer,
                                externalMaster, words);
    }
    result.modbusEnable = words[0];
    result.driveOutputEnable = words[1];
    // Register1 also carries status bits. As in the reviewed host takeover,
    // bit0 is the serial-mode output enable; unrelated status bits may remain.
    result.verified = readBack && ossm_hat::serialOutputDisabled(words[0], words[1]);
    result.passiveBlocked = externalMaster;
    result.complete = true;
    result.completedAtMs = millis();
    ESP_LOGE(tag, "Guard RS485 output disable %s (control=%u output=%u)",
             result.verified ? "verified" : "UNVERIFIED", words[0], words[1]);
    return result;
}

bool startUart(uint32_t baud) {
    // Atomic admission, not a check followed by an unprotected remap. Enable
    // admission and reconfiguration cannot both acquire this route state.
    if (!ossm_hat_emergency::beginConfiguration()) return false;
    Serial2.end();
    pinMode(Pins::Hat::direction, OUTPUT);
    digitalWrite(Pins::Hat::direction, LOW);
    Serial2.setRxBufferSize(512);
    Serial2.begin(baud, SERIAL_8N1, Pins::Hat::rx, Pins::Hat::tx);
    // Deliver bytes during long 9600-baud replies as well as at RX idle;
    // otherwise a whole slow reply could arrive after the resync timeout.
    Serial2.setRxFIFOFull(1);
    Serial2.setRxTimeout(2);
    // Establish inactive RTS before attaching the physical DE pad.
    const bool mode = Serial2.setMode(UART_MODE_RS485_HALF_DUPLEX);
    const bool pins = Serial2.setPins(Pins::Hat::rx, Pins::Hat::tx, -1,
                                      Pins::Hat::direction);
    gpio_pullup_en(static_cast<gpio_num_t>(Pins::Hat::rx));
    if (!pins || !mode) {
        Serial2.end();
        digitalWrite(Pins::Hat::direction, LOW);
        ESP_LOGE(tag, "UART2 RS485 setup failed");
        ossm_hat_emergency::endConfiguration();
        return false;
    }
    ossm_hat_emergency::endConfiguration();
    return true;
}

void reader(void *) {
    using feedback_timing::ReaderPoint;
    using feedback_timing::Stage;
    feedbackTimingReaderStarted();
    // Install both raw IRQs on this pinned core, with UART1 clean before the
    // ordinary UART2 driver is initialized. No UART1 default pins are attached.
    ossm_hat_emergency::installHardware();
    OssmHatDriveConfig driveConfig;
    ossm_hat::Decoder decoder(&driveConfig);
    ossm_hat::SampleRate sampleRate;
    OssmHatStatus status;
#ifdef OSSM_HAT_LISTEN_ONLY
    // Required on a shared safety bus: RTU has no multi-master arbitration.
    // This mode cannot transmit, even before the PC's first request is heard.
    status.passive = true;
#endif
    size_t baudIndex = 0;
    bool listeningSweep = true;
    bool lockedBaud = false;
    bool attempted = false;
    bool awaiting = false;
    bool awaitingControls = false;  // the outstanding poll is the full read
    // How long the pending read may wait for its reply.
    uint32_t replyWaitMs = ossm_hat::replyTimeoutMs;
    uint32_t slotAt = millis();
    uint32_t lastByteAt = slotAt;
    uint32_t lastRxStamp = 0, bytesSinceSample = 0, crcAtSample = 0;
    uint32_t lastFrameAt = slotAt;
    uint32_t lastPollAt = slotAt;
    uint32_t lastControlPollAt = 0;
    bool controlsPolled = false;
    uint32_t requestAt = slotAt;
    status.baudRate = bauds[baudIndex];
    bool uartReady = startUart(status.baudRate);
    // The search at start-up: quick on a silent bus (hat_discovery_logic.h).
    hat_discovery::BootSearch bootSearch(hatExpectedAtBoot);
    const uint32_t searchStartedAt = slotAt;

    auto advanceBaud = [&]() {
        baudIndex = (baudIndex + 1) % baudCount;
        if (baudIndex == 0) {
            if (listeningSweep) {
                listeningSweep = false;
                bootSearch.listeningDone();
                if (status.passive) status.discoveryComplete = true;
            } else if (!bootSearch.sweepEndsSearch(millis() - searchStartedAt)) {
                // A servo powered up with the board may not answer yet:
                // probe every baud rate again.
            } else {
                if (!status.discoveryComplete)
                    ESP_LOGW(tag, "No HAT found %lu ms into the search%s",
                             static_cast<unsigned long>(millis() - searchStartedAt),
                             bootSearch.quick() ? " (silent bus)" : "");
                status.discoveryComplete = true;
                bootSearch.finished();
                listeningSweep = true;
            }
        }
        status.baudRate = bauds[baudIndex];
        decoder.reset();
        uartReady = startUart(status.baudRate);
        slotAt = millis();
        lastByteAt = slotAt;
        awaiting = false;
        attempted = false;
        controlsPolled = false;
    };

    ESP_LOGI(tag, "Discovering AIM telemetry on TX=%d RX=%d DE=%d%s",
             Pins::Hat::tx, Pins::Hat::rx, Pins::Hat::direction,
             status.passive ? " (receive only)" : "");

    OssmHatEmergencyCause procedure = OssmHatEmergencyCause::None;
    bool sawIsolation = false;
    bool restoredTransport = false;
    bool backupAwaiting = false;
    uint32_t procedureAt = 0, backupRequestAt = 0, backupPollAt = 0;
    uint8_t echoWindow[8] = {};
    size_t echoUsed = 0;
    uint32_t publishedSequence = 0;
    // Output cap (register 0x18): the value the drive holds, as last read
    // in the once-a-second full read or confirmed by a write's echo.
    drive_cap::Writer capWriter;
    uint16_t capKnown = 0;
    uint32_t capFailures = 0;
    uint32_t capConfirmedAt = 0;

    auto publishDecoder = [&]() {
        const uint32_t at = millis();
        status.fresh = ossm_hat::fresh(decoder.sample(), at);
        status.ageMs = decoder.sample().sequence ? at-decoder.sample().updatedAtMs:UINT32_MAX;
        status.validFrames=decoder.validFrames(); status.crcErrors=decoder.crcErrors();
        sampleRate.read(at,status.sampleRateHz,status.sampleWindowMs,status.sampleCount);
        status.startupReady=status.fresh && status.sampleRateHz>=30 && status.sampleWindowMs>=500;
        portENTER_CRITICAL(&stateMux);
        publishedSample=decoder.sample(); publishedControls=decoder.controls(); publishedStatus=status;
        if (driveConfig.continuity != publishedDriveConfig.continuity ||
            driveConfig.observedAtMs != publishedDriveConfig.observedAtMs) {
            publishedDriveConfig = driveConfig;
        }
        portEXIT_CRITICAL(&stateMux);
        if (decoder.sample().sequence != publishedSequence) {
            publishedSequence = decoder.sample().sequence;
            if (publishedSequence != 0) feedbackTimingMark(Stage::Published, at);
        }
        rxBytesSinceSample.store(bytesSinceSample, std::memory_order_relaxed);
        rxCrcSinceSample.store(decoder.crcErrors() - crcAtSample, std::memory_order_relaxed);
        rxPublishAt.store(at, std::memory_order_relaxed);
        ossm_hat_emergency::ownerLease(lockedBaud && !status.passive && status.baudRate==115200);
        ossm_hat_emergency::observe(decoder.sample(),decoder.controls());
    };

    auto emergencyService = [&]() -> bool {
        auto emergency=getOssmHatEmergencyStatus();
        portENTER_CRITICAL(&stateMux);
        const auto requested=requestedProcedure;
        const bool restore=restoreRequested;
        const bool noCommand=!positionQueue.status().pending && !stopInFlight && !pendingStop;
        portEXIT_CRITICAL(&stateMux);

        if (procedure==OssmHatEmergencyCause::None && requested!=OssmHatEmergencyCause::None &&
            !awaiting && noCommand && !emergency.isolated) {
            procedure=requested; procedureAt=millis();
            // This acknowledged checkpoint is after all ordinary exchanges
            // returned, outside every driver/state lock. No normal command
            // may be admitted while procedureBusy is set.
            ossm_hat_emergency::ownerParked(true);
            if (!ossm_hat_emergency::beginTest(procedure)) ossm_hat_emergency::failed();
            else if (procedure==OssmHatEmergencyCause::CacheOffPreflight)
                ossm_hat_emergency::cacheOffWindow();
            emergency=getOssmHatEmergencyStatus();
        }

        if (emergency.isolated) {
            if (!sawIsolation) {
                sawIsolation=true; restoredTransport=false;
                decoder.reset(); awaiting=false; backupAwaiting=false; echoUsed=0;
                ossm_hat_emergency::ownerParked(true);
                latePositionReply.clear();
                if (!ossm_hat_emergency::expected(emergency.cause)) {
                    portENTER_CRITICAL(&stateMux);
                    positionQueue.cancel(OssmHatPositionFault::Cancelled);
                    pendingStop=false;
                    portEXIT_CRITICAL(&stateMux);
                }
            }
            uint8_t bytes[128];
            const size_t count=ossm_hat_emergency::receive(bytes,sizeof(bytes));
            for (size_t i=0;i<count;++i) {
                if (!emergency.echoVerified) {
                    if (echoUsed==sizeof(echoWindow)) {
                        std::memmove(echoWindow,echoWindow+1,sizeof(echoWindow)-1);
                        --echoUsed;
                    }
                    echoWindow[echoUsed++]=bytes[i];
                    static const uint8_t expectedEcho[8]={1,6,0,1,0,0,0xD8,0x0A};
                    if (emergency.txDone && echoUsed==sizeof(expectedEcho) &&
                        std::memcmp(echoWindow,expectedEcho,sizeof(expectedEcho))==0) {
                        ossm_hat_emergency::acknowledgeEcho(millis());
                        emergency=getOssmHatEmergencyStatus();
                        decoder.reset();
                    }
                } else {
                    const uint8_t events=decoder.push(bytes[i],millis());
                    if (events&ossm_hat::Decoder::ExternalRequest) {
                        status.passive=true; ossm_hat_emergency::failed();
                    }
                    if (events&ossm_hat::Decoder::Telemetry) {
                        sampleRate.accepted(millis()); backupAwaiting=false;
                        lastFrameAt=millis();
                    }
                }
            }
            emergency=getOssmHatEmergencyStatus();
            if (emergency.rxOverflows || ossm_hat_emergency::protocolFailed()) {
                ossm_hat_emergency::failed();
            } else if (emergency.echoVerified) {
                if (backupAwaiting && millis()-backupRequestAt>=100) {
                    backupAwaiting=false; decoder.reset(); ossm_hat_emergency::failed();
                }
                if (!backupAwaiting && millis()-backupPollAt>=20 &&
                    ossm_hat_emergency::readFullRegisters()) {
                    decoder.reset(); decoder.expectRead(1,0,26,millis());
                    backupAwaiting=true; backupRequestAt=backupPollAt=millis();
                }
            }
            publishDecoder();
            emergency=getOssmHatEmergencyStatus();
            if (emergency.offVerified) {
                portENTER_CRITICAL(&stateMux);
                pendingStop=false; stopInFlight=false;
                publishedStop.requested=publishedStop.complete=publishedStop.verified=true;
                publishedStop.modbusEnable=1; publishedStop.driveOutputEnable=0;
                publishedStop.completedAtMs=emergency.offAtMs;
                portEXIT_CRITICAL(&stateMux);
            }
            const bool preflight=procedure==OssmHatEmergencyCause::OffOnlyPreflight ||
                procedure==OssmHatEmergencyCause::CacheOffPreflight;
            if ((restore || preflight) && !backupAwaiting && emergency.quietVerified &&
                !emergency.failed && !status.passive) {
                if (!ossm_hat_emergency::beginRestore()) {
                    ossm_hat_emergency::failed(); return true;
                }
                // Every old session, queued target and retained reply loses
                // authority before deleting any driver state. GPIO DE is
                // already held constant LOW through detach/reset/reattach.
                portENTER_CRITICAL(&stateMux);
                positionQueue.cancel(OssmHatPositionFault::Cancelled);
                latePositionReply.clear(); pendingStop=false; stopInFlight=false;
                publishedControls.valid=false; publishedSample.sequence=0;
                portEXIT_CRITICAL(&stateMux);
                const uint32_t drainAt=millis();
                while (!uart_ll_is_tx_idle(&UART2) && millis()-drainAt<20)
                    vTaskDelay(pdMS_TO_TICKS(1));
                if (!uart_ll_is_tx_idle(&UART2)) {
                    ossm_hat_emergency::failed(); return true;
                }
                Serial2.end(); // parked owner, no outstanding HAL users
                if (!ossm_hat_emergency::resetUnderConstantFence() ||
                    !startUart(115200) || !ossm_hat_emergency::finishRestore()) {
                    ossm_hat_emergency::failed(); return true;
                }
                decoder.restartContinuity(); sampleRate=ossm_hat::SampleRate{};
                controlsPolled=false; awaiting=false; lastByteAt=lastPollAt=millis();
                status.baudRate=115200; uartReady=lockedBaud=true;
                restoredTransport=true;
            }
            return true;
        }
        if (restoredTransport && emergency.restored) {
            portENTER_CRITICAL(&stateMux);
            requestedProcedure=OssmHatEmergencyCause::None;
            procedureBusy=false; restoreRequested=false;
            publishedStop={};
            portEXIT_CRITICAL(&stateMux);
            procedure=OssmHatEmergencyCause::None; sawIsolation=false; restoredTransport=false;
        }
        if (emergency.failed) return true;
        if (procedure!=OssmHatEmergencyCause::None && !restoredTransport) {
            if (millis()-procedureAt>2000) ossm_hat_emergency::failed();
            return true;
        }
        return false;
    };

    for (;;) {
        const uint32_t loopAt = millis();
        feedbackTimingMark(Stage::ReaderLoop, loopAt);
        rxPollAt.store(loopAt, std::memory_order_relaxed);
        feedbackTimingPoint(ReaderPoint::Emergency);
        if (emergencyService()) {
            feedbackTimingPoint(ReaderPoint::Sleeping);
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        feedbackTimingPoint(ReaderPoint::StopService);
        uint32_t now = millis();
        portENTER_CRITICAL(&stateMux);
        const OssmHatStopStatus stopRequest = publishedStop;
        const bool performStop = ossm_hat::deferredStopReady(pendingStop, now,
            stopRequest.requestedAtMs, status.passive, uartReady, lockedBaud, status.detected);
        if (performStop) { pendingStop = false; stopInFlight = true; }
        portEXIT_CRITICAL(&stateMux);
        if (performStop) {
            const bool stepDirNow = status.stepDirDrive &&
                ossm_hat::controlsFresh(decoder.controls(), decoder.sample(), now) &&
                decoder.controls().modbusEnable == 0;
            decoder.invalidateControls();
            OssmHatStopStatus stopped = stopRequest;
            if (stopped.attempts != UINT16_MAX) ++stopped.attempts;
            if (stepDirNow && !status.passive) {
                // The drive answers register1=0 with its unchanged value in
                // STEP/DIR control, so the write can never verify. ENA is
                // already HIGH; that is the stop for STEP/DIR motion.
                stopped.stepDirControl = true;
                stopped.modbusEnable = 0;
                stopped.complete = true;
                stopped.completedAtMs = millis();
                ESP_LOGW(tag, "Drive in STEP/DIR control; RS485 output-off not sent, GPIO stop applies");
            } else if (status.passive || !uartReady || !lockedBaud || !status.detected) {
                stopped.passiveBlocked = status.passive;
                stopped.complete = true;
                stopped.completedAtMs = millis();
                ESP_LOGE(tag, "Guard RS485 stop unavailable%s; GPIO stop must remain latched",
                         status.passive ? " on passive/shared bus" : "");
            } else {
                bool externalMaster = false;
                stopped = stopAndVerify(stopped, externalMaster);
                if (externalMaster) {
                    status.passive = true;
                    ESP_LOGE(tag, "External/ambiguous RS485 master during stop; receive only");
                }
            }
            if (!stopped.verified && !stopped.stepDirControl && !stopped.hadFailure) {
                stopped.hadFailure = true;
                stopped.firstFailureAtMs = stopped.completedAtMs;
                stopped.firstFailureMode = stopped.modbusEnable;
                stopped.firstFailureOutput = stopped.driveOutputEnable;
            }
            if (stopped.modbusEnable != UINT16_MAX &&
                stopped.driveOutputEnable != UINT16_MAX)
                decoder.acceptControlReadback(stopped.modbusEnable,
                                              stopped.driveOutputEnable,
                                              stopped.completedAtMs);
            portENTER_CRITICAL(&stateMux);
            publishedStop = stopped;
            publishedControls = decoder.controls();
            stopInFlight = false;
            portEXIT_CRITICAL(&stateMux);
            decoder.reset();
            awaiting = false;
            lastByteAt = millis();
        }

        feedbackTimingPoint(ReaderPoint::Reading);
        // A truncated/noisy frame cannot poison the next transaction forever.
        // The AIM's normal request/reply turnaround is far below 20 ms.
        if (static_cast<uint32_t>(now - lastByteAt) > 20 &&
            !awaiting && Serial2.available()) {
            decoder.reset();
        }
        // Whole chunks, never one byte per call: with the driver's ring full,
        // each read call can wait a tick (see uart_drain.h). One bounded pass.
        // Each byte still reaches the same parser and interlocks in order.
        uint8_t received[uart_drain::kChunkBytes];
        auto consume = [&](const uint8_t *chunk, size_t count) {
            now = millis();
            lastByteAt = now;
            if (count != 0) bootSearch.heardByte();
            for (size_t i = 0; i < count; ++i) {
                const uint8_t byte = chunk[i];
                const bool lateCap = lateCapEchoByte(byte, now);
                const bool lateOwn = latePositionReply.push(byte, now) || lateCap;
                const uint8_t events = decoder.push(byte, now);
                ++bytesSinceSample;
                // The full read carries the drive's own output cap.
                if ((events & ossm_hat::Decoder::Controls) && driveConfig.continuity != 0 &&
                    driveConfig.observedAtMs == now)
                    capKnown = AimFrame::be16(driveConfig.frame + 3 + 2 * drive_cap::outputCapRegister);
                if (events & ossm_hat::Decoder::Telemetry) {
                    bytesSinceSample = 0;
                    crcAtSample = decoder.crcErrors();
                }
                if (events & ossm_hat::Decoder::ExternalRequest)
                    feedbackTimingMark(Stage::RequestSeen, now);
                if ((events & ossm_hat::Decoder::ExternalRequest) && !lateOwn) {
                    if (!status.passive) {
                        ESP_LOGI(tag, "External RS485 master detected; receive only until reboot");
                    }
                    status.passive = true;
                    bootSearch.finished();
                    lockedBaud = true;
                    lastFrameAt = now;
                    portENTER_CRITICAL(&stateMux);
                    const auto motion = positionQueue.status();
                    const bool hadPositionOwner = motion.requested && !motion.faulted;
                    if (hadPositionOwner) positionQueue.cancel(OssmHatPositionFault::SharedBus);
                    portEXIT_CRITICAL(&stateMux);
                    if (hadPositionOwner) requestOssmHatEmergencyStop();
                }
                if (events & ossm_hat::Decoder::Telemetry) {
                    feedbackTimingMark(Stage::FrameAccepted, now);
                    if (!status.detected) {
                        // Polled discovery reads registers 0..25, so the reply
                        // that detects the HAT also carries the control mode.
                        status.stepDirDrive = !status.passive &&
                            (events & ossm_hat::Decoder::Controls) &&
                            decoder.controls().modbusEnable == 0;
                        ESP_LOGW(tag, "HAT AIM telemetry detected at %lu baud (%s)%s, %lu ms into the search%s",
                                 static_cast<unsigned long>(status.baudRate),
                                 status.passive ? "passive" : "polled",
                                 status.stepDirDrive ? "; drive in STEP/DIR control" : "",
                                 static_cast<unsigned long>(now - searchStartedAt),
                                 bootSearch.quick() ? " (silent bus)" : "");
                    }
                    bootSearch.finished();
                    status.detected = true;
                    status.discoveryComplete = true;
                    lockedBaud = true;
                    lastFrameAt = now;
                    awaiting = false;
                    sampleRate.accepted(now);
                }
            }
            // At most once per millisecond, including inside a long drain.
            if (now != lastRxStamp) {
                lastRxStamp = now;
                rxByteAt.store(now, std::memory_order_relaxed);
                rxBytesSinceSample.store(bytesSinceSample, std::memory_order_relaxed);
                rxCrcSinceSample.store(decoder.crcErrors() - crcAtSample, std::memory_order_relaxed);
            }
        };
        const size_t drained = !uartReady ? 0 : uart_drain::pass(
            [] { return Serial2.available(); },
            [](uint8_t *buffer, size_t capacity) { return Serial2.read(buffer, capacity); },
            consume, received);
        if (drained != 0) {
            feedbackTimingMark(Stage::UartBytes, lastByteAt);
            feedbackTimingDrained(drained);
        }

        feedbackTimingPoint(ReaderPoint::Reconnecting);
        now = millis();
        // A boot stop can fail before power/link is restored. Only the safe
        // output-off/readback sequence may reassert automatically, at most
        // once per second on a fresh sole-master link. Retain its first
        // failure and original request; no position/enable retry is allowed.
        const bool retryLinkReady = uartReady && lockedBaud && status.detected &&
            !status.passive && !awaiting && ossm_hat::fresh(decoder.sample(), now) &&
            static_cast<uint32_t>(now - decoder.sample().updatedAtMs) <= 100;
        portENTER_CRITICAL(&stateMux);
        if (!pendingStop && !stopInFlight &&
            ossm_hat::retrySerialStopNeeded(publishedStop, now, retryLinkReady)) {
            pendingStop = true;
            publishedStop.complete = false;
        }
        portEXIT_CRITICAL(&stateMux);
        if (awaiting && static_cast<uint32_t>(now - requestAt) >= replyWaitMs) {
            awaiting = false;
            decoder.reset();
            controlsPolled = ossm_hat::controlsPolledAfterLostReply(controlsPolled, awaitingControls);
            awaitingControls = false;
        }

        if (lockedBaud && ossm_hat_emergency::configurationAllowed() &&
            static_cast<uint32_t>(now - lastFrameAt) >=
                              reconnectAfterMs) {
            // Keep a detected HAT latched across disconnects. Consumers see
            // stale telemetry, while the background reader searches again.
            lockedBaud = false;
            listeningSweep = true;
            baudIndex = baudCount - 1;
            advanceBaud();
        } else if (!lockedBaud && ossm_hat_emergency::configurationAllowed()) {
            const uint32_t slotAge = now - slotAt;
            if ((listeningSweep || status.passive) &&
                slotAge >= (status.passive ? listenSlotMs : bootSearch.listenSlotMs(listenSlotMs))) {
                advanceBaud();
            } else if (!listeningSweep && !status.passive) {
                if (slotAge >= probeSlotMs ||
                    (attempted && !awaiting)) {
                    advanceBaud();
                }
            }
        }

        feedbackTimingPoint(ReaderPoint::Polling);
        now = millis();
        // Full physical telemetry has priority over every ordinary position
        // transaction. Setup/enable are split into individual operations so
        // they cannot monopolize the bus or invent a configured sample rate.
        if (uartReady && lockedBaud && !status.passive && !awaiting && !procedureBusy &&
            static_cast<uint32_t>(now - lastPollAt) < pollIntervalMs) {
            ossm_hat::PositionAction action;
            portENTER_CRITICAL(&stateMux);
            const bool taken = positionQueue.take(now, action);
            const bool expired = positionQueue.status().faulted &&
                positionQueue.status().fault == OssmHatPositionFault::Expired;
            portEXIT_CRITICAL(&stateMux);
            if (taken) {
                uint8_t response[80] = {};
                size_t received = 0;
                bool externalMaster = false;
                bool transmitted = false;
                const bool success = positionExchange(action, decoder, externalMaster,
                                                       response, received, transmitted);
                portENTER_CRITICAL(&stateMux);
                if (positionQueue.current(action)) {
                    if (success) positionQueue.complete(action, response, received, millis());
                    else if (!transmitted && positionQueue.superseded(action)) positionQueue.abandon(action);
                    else positionQueue.cancel(externalMaster ? OssmHatPositionFault::SharedBus :
                                               OssmHatPositionFault::Protocol);
                }
                const bool failed = positionQueue.status().faulted;
                portEXIT_CRITICAL(&stateMux);
                if (externalMaster) status.passive = true;
                if (failed) requestOssmHatEmergencyStop();
                lastByteAt = millis();
                decoder.reset();
            } else if (expired) requestOssmHatEmergencyStop();
        }

        now = millis();
        // The Force Limit's output cap: one RAM register write between two
        // telemetry reads, only as the bus's one master with the drive on
        // STEP/DIR, and never while a stop or a serial procedure has the bus.
        {
            portENTER_CRITICAL(&stateMux);
            const uint16_t wanted = capWanted;
            const bool urgent = capUrgent;
            const bool busy = pendingStop || stopInFlight || procedureBusy;
            portEXIT_CRITICAL(&stateMux);
            const bool capPossible = uartReady && lockedBaud && status.detected &&
                !status.passive && status.stepDirDrive && capKnown != 0 &&
                ossm_hat::controlsFresh(decoder.controls(), decoder.sample(), now) &&
                decoder.controls().modbusEnable == 0;
            if (capPossible && !busy && !awaiting && wanted >= drive_cap::minimumRegister &&
                wanted <= drive_cap::maximumRegister + 9 &&
                static_cast<uint32_t>(now - lastByteAt) >= 3U &&
                capWriter.due(wanted, capKnown, urgent, now)) {
                uint8_t request[8];
                AimFrame::buildWriteSingle(request, ossm_hat::motorId,
                                           drive_cap::outputCapRegister, wanted);
                bool externalMaster = false;
                uint16_t echoed = 0;
                const bool confirmed = stopExchange(request, sizeof(request),
                    AimFrame::fcWriteSingle, 8, decoder, externalMaster, nullptr,
                    capReplyTimeoutMs, &echoed);
                const uint32_t done = millis();
                capWriter.attempted(confirmed, done);
                if (confirmed) {
                    capKnown = wanted;
                    capConfirmedAt = done;
                } else {
                    if (capFailures != UINT32_MAX) ++capFailures;
                    // Answered with another value: that is what it holds.
                    if (echoed >= drive_cap::minimumRegister) capKnown = echoed;
                    // Not answered in time: its echo may still arrive, and
                    // must not be taken for another master's write.
                    else if (!externalMaster) lateCapEcho.expect(request, done);
                }
                if (externalMaster && !status.passive) {
                    status.passive = true;
                    ESP_LOGE(tag, "External/ambiguous RS485 master during an output cap write; receive only");
                }
                decoder.reset();
                awaiting = false;
                lastByteAt = now = millis();
            }
            portENTER_CRITICAL(&stateMux);
            publishedCap.possible = capPossible && !status.passive;
            publishedCap.unreliable = capWriter.unreliable();
            publishedCap.known = capKnown;
            publishedCap.wanted = capWanted;
            publishedCap.writes = capWriter.writes();
            publishedCap.failures = capFailures;
            publishedCap.confirmedAtMs = capConfirmedAt;
            publishedCap.baudRate = status.baudRate;
            portEXIT_CRITICAL(&stateMux);
        }

        // Read-only standalone polling is allowed only after a complete
        // receive-only baud sweep and a long quiet bus. Once any external
        // master is observed this branch is permanently unavailable.
        portENTER_CRITICAL(&stateMux);
        const bool serviceableStop = pendingStop && lockedBaud && status.detected;
        portEXIT_CRITICAL(&stateMux);
        const bool standalonePoll = uartReady && !status.passive && !serviceableStop &&
            !listeningSweep && !awaiting &&
            (lockedBaud || !attempted) &&
            static_cast<uint32_t>(now - lastPollAt) >= pollIntervalMs &&
            static_cast<uint32_t>(now - lastByteAt) >=
                (lockedBaud ? 3U : bootSearch.quietBeforeProbeMs(quietBeforeProbeMs));
        if (standalonePoll) {
            uint8_t request[8];
            portENTER_CRITICAL(&stateMux);
            const bool positionRequested = positionQueue.status().requested;
            portEXIT_CRITICAL(&stateMux);
            // Once a serial position session has been requested, retain full
            // controls in every existing telemetry transaction, even after
            // cancellation/fault while final disabled quiet is being proven.
            const bool fullReadAsked =
                driveConfigReadAsked.exchange(false, std::memory_order_relaxed);
            const bool includeControls = getOssmHatEmergencyStatus().available || fullReadAsked ||
                ossm_hat::fullControlPoll(positionRequested, controlsPolled, now, lastControlPollAt);
            const uint16_t firstRegister = includeControls ? 0 : ossm_hat::telemetryStart;
            const uint16_t registerCount = includeControls ? 26 : ossm_hat::telemetryCount;
            const size_t length = AimFrame::buildRead(
                request, ossm_hat::motorId, firstRegister, registerCount);
            decoder.reset();
            decoder.expectRead(ossm_hat::motorId, firstRegister, registerCount, now);
            if (includeControls) {
                controlsPolled = true;
                lastControlPollAt = now;
            }
            awaitingControls = includeControls;
            awaiting = true;
            attempted = true;
            // A lost reply is asked for again well inside the 100 ms a reading
            // stays usable. While the baud rate is still being searched for,
            // the full wait applies.
            replyWaitMs = lockedBaud ? ossm_hat::pollReplyWaitMs(status.baudRate, registerCount)
                                     : ossm_hat::replyTimeoutMs;
            requestAt = now;
            lastPollAt = now;
            ownerWrite(request, length);
            Serial2.flush();
            // As bus master the request is this reader's own.
            feedbackTimingMark(Stage::RequestSeen, millis());
        }

        feedbackTimingPoint(ReaderPoint::Publishing);
        publishDecoder();
        feedbackTimingPoint(ReaderPoint::Sleeping);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

}  // namespace

void initOssmHat() {
    if (initialized) return;
#ifdef OSSM_HAT_DISABLED
    portENTER_CRITICAL(&stateMux);
    publishedStatus.discoveryComplete = true;
    lookupSkipped = true;
    portEXIT_CRITICAL(&stateMux);
    return;
#endif
    if (ossmHatOff()) {
        // Serial `hat off`, as OSSM_HAT_DISABLED: no reader task, so nothing
        // is ever sent on the RS-485 bus; discovery completes with nothing
        // detected and homing uses the board's current sensor.
        digitalWrite(Pins::Hat::direction, LOW);
        pinMode(Pins::Hat::direction, OUTPUT);
        reservedWhileOff = true;
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        lookupSkipped = true;
        portEXIT_CRITICAL(&stateMux);
        ESP_LOGW(tag, "HAT off (serial setting): RS485 unused; send hat auto to restore");
        return;
    }
    if (Pins::Hat::tx == Pins::Remote::displayClock ||
        Pins::Hat::rx == Pins::Remote::displayClock) {
        ESP_LOGW(tag, "HAT UART conflicts with this development display pinout");
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        lookupSkipped = true;
        portEXIT_CRITICAL(&stateMux);
        return;
    }
    // Hold the transmitter off from the first initialization instruction.
    pinMode(Pins::Hat::direction, OUTPUT);
    digitalWrite(Pins::Hat::direction, LOW);
    {
        // The motor guard stores this the first time a HAT is seen
        // (motorSafety.cpp); it is never cleared.
        Preferences prefs;
        if (prefs.begin("motorGuard", true)) {
            hatExpectedAtBoot = prefs.getBool("requireHat", false);
            prefs.end();
        }
    }
    initialized = true;
    if (xTaskCreatePinnedToCore(reader, "ossmHat", 4096, nullptr,
                              Tasks::hatReaderPriority, nullptr, Tasks::stepperCore) != pdPASS) {
        ESP_LOGE(tag, "Cannot create HAT reader task");
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        portEXIT_CRITICAL(&stateMux);
    }
}

bool ossmHatDetected() {
    portENTER_CRITICAL(&stateMux);
    const bool detected = publishedStatus.detected;
    portEXIT_CRITICAL(&stateMux);
    return detected;
}

ossm_hat_presence::Report getOssmHatPresence() {
    using namespace ossm_hat_presence;
    portENTER_CRITICAL(&stateMux);
    const bool skipped = lookupSkipped;
    const bool checked = publishedStatus.discoveryComplete;
    const bool detected = publishedStatus.detected;
    const bool passive = publishedStatus.passive;
    const bool stepDir = publishedStatus.stepDirDrive;
    const uint32_t baudRate = publishedStatus.baudRate;
    portEXIT_CRITICAL(&stateMux);
    Report report;
    report.presence = classify(skipped || ossmHatOff(), checked, detected);
    if (report.presence == Presence::Installed) {
        report.bus = passive ? Bus::ReceiveOnly : stepDir ? Bus::StepDir : Bus::Serial;
        report.baudRate = baudRate;
    }
    return report;
}

OssmHatBusMode getOssmHatBusMode() {
    portENTER_CRITICAL(&stateMux);
    const bool detected = publishedStatus.detected;
    const bool passive = publishedStatus.passive;
    const bool stepDir = publishedStatus.stepDirDrive;
    portEXIT_CRITICAL(&stateMux);
    if (!detected) return OssmHatBusMode::Undetected;
    if (passive) return OssmHatBusMode::ReceiveOnly;
    return stepDir ? OssmHatBusMode::StepDir : OssmHatBusMode::Master;
}

shared_bus::Observation getOssmHatSharedBusObservation() {
    shared_bus::Observation seen;
    portENTER_CRITICAL(&stateMux);
    seen.hatDetected = publishedStatus.detected;
    seen.receiveOnly = publishedStatus.passive;
    seen.stepDirDrive = publishedStatus.stepDirDrive;
    const auto sample = publishedSample;
    const auto control = publishedControls;
    portEXIT_CRITICAL(&stateMux);
    const uint32_t now = millis();
    seen.telemetryFresh = ossm_hat::fresh(sample, now);
    seen.controlsFresh = ossm_hat::controlsFresh(control, sample, now);
    seen.modbusEnable = control.modbusEnable;
    return seen;
}

bool readOssmHatTelemetry(OssmHatTelemetry &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    return ossm_hat::fresh(out, millis());
}

OssmHatRxProgress getOssmHatRxProgress() {
    return {rxPollAt.load(std::memory_order_relaxed), rxByteAt.load(std::memory_order_relaxed),
            rxPublishAt.load(std::memory_order_relaxed), rxBytesSinceSample.load(std::memory_order_relaxed),
            rxCrcSinceSample.load(std::memory_order_relaxed)};
}

OssmHatStatus getOssmHatStatus() {
    portENTER_CRITICAL(&stateMux);
    OssmHatStatus status = publishedStatus;
    const OssmHatTelemetry sample = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    status.fresh = ossm_hat::fresh(sample, millis());
    status.ageMs = sample.sequence
                       ? static_cast<uint32_t>(millis() - sample.updatedAtMs)
                       : UINT32_MAX;
    status.startupReady = status.fresh && status.sampleRateHz >= 30.0f &&
                          status.sampleWindowMs >= 500;
    return status;
}

bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedControls;
    const OssmHatTelemetry sample = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    const uint32_t now = millis();
    out.valid = ossm_hat::controlsFresh(out, sample, now);
    return out.valid;
}

void requestOssmHatDriveConfigRead() {
    driveConfigReadAsked.store(true, std::memory_order_relaxed);
}

bool readOssmHatDriveConfig(OssmHatDriveConfig &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedDriveConfig;
    const auto sample = publishedSample;
    const auto controls = publishedControls;
    portEXIT_CRITICAL(&stateMux);
    return ossm_hat::controlsFresh(controls, sample, millis()) &&
           out.continuity == controls.continuity && out.observedAtMs == controls.updatedAtMs;
}

void requestOssmHatEmergencyStop() {
    ossmHatEmergencyStopRequested();
    OssmHatStopStatus requested;
    requested.requested = true;
    requested.requestedAtMs = millis();
    portENTER_CRITICAL(&stateMux);
    positionQueue.cancel();
    // Until an explicit reviewed clear, repeated high-rate enforcement must
    // neither queue another exchange nor erase a verified completion result.
    // The owner alone may safely reassert an unverified output-off after
    // link restoration, retaining original/first-failure diagnostics.
    if (publishedStop.requested) {
        portEXIT_CRITICAL(&stateMux);
        return;
    }
    publishedStop = requested;
    publishedControls.valid = false;
    pendingStop = true;
    portEXIT_CRITICAL(&stateMux);
}

OssmHatStopStatus getOssmHatEmergencyStopStatus() {
    portENTER_CRITICAL(&stateMux);
    const OssmHatStopStatus status = publishedStop;
    portEXIT_CRITICAL(&stateMux);
    return status;
}

bool clearOssmHatStopAfterReview() {
    if (digitalRead(Pins::Driver::motorEnablePin) != HIGH) return false;
    portENTER_CRITICAL(&stateMux);
    if (pendingStop || stopInFlight || (positionQueue.status().requested &&
                                   !positionQueue.status().faulted)) {
        portEXIT_CRITICAL(&stateMux);
        return false;
    }
    publishedStop = {};
    portEXIT_CRITICAL(&stateMux);
    return true;
}

bool ossmHatOwnsPin(int pin) {
    return (initialized || reservedWhileOff) &&
           (pin == Pins::Hat::tx || pin == Pins::Hat::rx || pin == Pins::Hat::direction);
}

void setOssmHatPositionValidator(OssmHatPositionValidator validator) {
    portENTER_CRITICAL(&stateMux);
    positionValidator = validator;
    portEXIT_CRITICAL(&stateMux);
    if (validator == nullptr) cancelOssmHatPositionControl();
}

bool requestOssmHatPreparePositionControl(uint64_t session, int32_t holdCounts,
                                        uint16_t rpm, uint16_t acceleration) {
    if (!ossm_hat::validPositionLimits(rpm, acceleration) ||
        !positionConditions(session, false, false, &holdCounts)) return false;
    portENTER_CRITICAL(&stateMux);
    const bool accepted = !publishedStop.requested && !publishedStatus.passive &&
        positionQueue.prepare(session, holdCounts, rpm, acceleration, millis());
    portEXIT_CRITICAL(&stateMux);
    return accepted;
}

bool requestOssmHatEnablePositionControl(uint64_t session) {
    const auto prepared = getOssmHatPositionStatus();
    if (prepared.session != session || !prepared.prepared ||
        !positionConditions(session, true, false, &prepared.acknowledgedTargetCounts)) return false;
    portENTER_CRITICAL(&stateMux);
    const bool accepted = !publishedStop.requested && positionQueue.enable(session, millis());
    portEXIT_CRITICAL(&stateMux);
    return accepted;
}

bool queueOssmHatPositionTarget(uint64_t session, uint32_t requestId,
                               int32_t targetCounts, uint16_t rpm,
                               uint16_t acceleration, uint32_t maximumAgeMs) {
    if (!positionConditions(session, true, true)) return false;
    portENTER_CRITICAL(&stateMux);
    const bool accepted = !publishedStop.requested && positionQueue.queue(
        session, requestId, targetCounts, rpm, acceleration, millis(), maximumAgeMs);
    portEXIT_CRITICAL(&stateMux);
    return accepted;
}

OssmHatPositionStatus getOssmHatPositionStatus() {
    portENTER_CRITICAL(&stateMux);
    const auto status = positionQueue.status();
    portEXIT_CRITICAL(&stateMux);
    return status;
}

void cancelOssmHatPositionControl() {
    requestOssmHatEmergencyStop();
}

OssmHatTxAudit getOssmHatTxAudit() {
    portENTER_CRITICAL(&stateMux);
    const auto audit = txAudit.snapshot();
    portEXIT_CRITICAL(&stateMux);
    return audit;
}

OssmHatOutputCap getOssmHatOutputCap() {
    portENTER_CRITICAL(&stateMux);
    const auto cap = publishedCap;
    portEXIT_CRITICAL(&stateMux);
    return cap;
}

void requestOssmHatOutputCap(uint16_t value, bool urgent) {
    portENTER_CRITICAL(&stateMux);
    capWanted = value;
    capUrgent = urgent;
    portEXIT_CRITICAL(&stateMux);
}

namespace {
bool queueEmergencyProcedure(OssmHatEmergencyCause cause) {
    const auto raw=getOssmHatEmergencyStatus();
    if (!raw.available || !raw.irqInstalled || raw.isolated || raw.failed || raw.restoring ||
        ossm_hat_emergency::restoreVetoed())
        return false;
    const bool qualification=cause==OssmHatEmergencyCause::Qualification;
    if (qualification ? (!raw.offOnlyPassed || !raw.cacheOffPassed ||
                         raw.qualificationPassed || !raw.outputMayBeOn)
                      : (raw.outputMayBeOn || !raw.quietVerified)) return false;
    if (cause==OssmHatEmergencyCause::OffOnlyPreflight && raw.offOnlyPassed) return false;
    if (cause==OssmHatEmergencyCause::CacheOffPreflight &&
        (!raw.offOnlyPassed || raw.cacheOffPassed)) return false;
    const uint32_t now=millis();
    portENTER_CRITICAL(&stateMux);
    const bool accepted=initialized && !procedureBusy && !pendingStop && !stopInFlight &&
        !positionQueue.status().pending && !publishedStatus.passive &&
        publishedStatus.startupReady && publishedStatus.baudRate==115200 &&
        publishedSample.sequence && now-publishedSample.updatedAtMs<=40 &&
        publishedControls.valid && publishedControls.continuity==publishedSample.continuity &&
        publishedControls.updatedAtMs==publishedSample.updatedAtMs &&
        publishedControls.modbusEnable==1 &&
        (((publishedControls.outputEnable&1)!=0)==qualification) &&
        (publishedSample.alarm==0 || publishedSample.alarm==0x10) && publishedSample.currentAmps>=0 &&
        publishedSample.currentAmps<0.5f;
    if (accepted) { requestedProcedure=cause; procedureBusy=true; restoreRequested=false; }
    portEXIT_CRITICAL(&stateMux);
    return accepted;
}
}

bool requestOssmHatEmergencyPreflight(bool cacheOff) {
    if (digitalRead(Pins::Driver::motorEnablePin)!=HIGH) return false;
    return queueEmergencyProcedure(cacheOff ? OssmHatEmergencyCause::CacheOffPreflight:
                                            OssmHatEmergencyCause::OffOnlyPreflight);
}

bool requestOssmHatTimerQualification() {
    return queueEmergencyProcedure(OssmHatEmergencyCause::Qualification);
}

bool requestOssmHatQualificationRestore() {
    const auto raw=getOssmHatEmergencyStatus();
    if (raw.cause!=OssmHatEmergencyCause::Qualification || !raw.isolated ||
        !raw.ownerParked || !raw.echoVerified || !raw.offVerified ||
        !raw.quietVerified || raw.failed || raw.outputMayBeOn) return false;
    portENTER_CRITICAL(&stateMux);
    const bool accepted=procedureBusy && requestedProcedure==OssmHatEmergencyCause::Qualification;
    if (accepted) restoreRequested=true;
    portEXIT_CRITICAL(&stateMux);
    return accepted;
}

#endif  // OSSM_HAT_SERIAL_BACKEND
