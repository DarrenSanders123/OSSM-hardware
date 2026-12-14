#pragma once

#include <cstdint>

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

// The independently qualified serial-position backend uses classic ESP32
// peripherals. The S3 ALT board retains its existing read-only HAT + STEP/DIR.
#if defined(CONFIG_IDF_TARGET_ESP32) && !defined(OSSM_ALT)
#define OSSM_HAT_SERIAL_BACKEND 1
#else
#define OSSM_HAT_SERIAL_BACKEND 0
#endif
#include "ossmHatEmergency.h"
#include "ossmHatPresence.h"

// A single CRC-checked AIM read of 0x0E..0x17 (or a larger encompassing
// block). Encoder counts are 32768/revolution; STEP/DIR gear is unrelated.
struct OssmHatTelemetry {
    int32_t positionCounts = 0;
    float currentAmps = 0;
    float voltageVolts = 0;
    float speedRpm = 0;
    float temperatureC = 0;
    float outputPercent = 0;
    uint16_t alarm = 0;
    uint32_t updatedAtMs = 0;
    uint32_t sequence = 0;
    // Changes after any telemetry gap longer than freshness. Position
    // references must bind to this epoch even if no getter observed the gap.
    uint32_t continuity = 0;
};

struct OssmHatStatus {
    bool serialCapable = OSSM_HAT_SERIAL_BACKEND;
    // Detection is latched after a complete valid sample. A disconnected HAT
    // must never silently select the legacy sensors during a motion session.
    bool detected = false;
    bool fresh = false;
    bool passive = false;
    // Latched at detection: this board is the only RS-485 master and the
    // drive reported STEP/DIR control (register 0 == 0). Motion then stays on
    // STEP/DIR with this board's own polling as the feedback monitor.
    bool stepDirDrive = false;
    bool discoveryComplete = false;
    uint32_t baudRate = 0;
    uint32_t ageMs = UINT32_MAX;
    uint32_t validFrames = 0;
    uint32_t crcErrors = 0;
    // Measured accepted coherent samples over the last second. Readiness
    // requires at least a half-second observation, not an instantaneous rate.
    float sampleRateHz = 0;
    uint32_t sampleWindowMs = 0;
    uint16_t sampleCount = 0;
    bool startupReady = false;
};

struct OssmHatStopStatus {
    bool requested = false;
    bool complete = false;
    bool verified = false;
    bool passiveBlocked = false;
    // Not sent: the drive was in STEP/DIR control, where it ignores the
    // serial output-off. GPIO ENA is the stop for STEP/DIR motion.
    bool stepDirControl = false;
    uint16_t modbusEnable = UINT16_MAX;
    uint16_t driveOutputEnable = UINT16_MAX;
    uint32_t requestedAtMs = 0;
    uint32_t completedAtMs = 0;
    uint16_t attempts = 0;
    bool hadFailure = false;
    uint32_t firstFailureAtMs = 0;
    uint16_t firstFailureMode = UINT16_MAX;
    uint16_t firstFailureOutput = UINT16_MAX;
};

struct OssmHatControlSnapshot {
    bool valid = false;
    uint16_t modbusEnable = UINT16_MAX;
    uint16_t outputEnable = UINT16_MAX;
    uint32_t updatedAtMs = 0;
    uint32_t continuity = 0;
};

// Verbatim FC03 response covering registers 0x00 through 0x19, including its CRC.
// The observation time uses the device uptime clock.
struct OssmHatDriveConfig {
    uint8_t frame[57] = {};
    uint32_t observedAtMs = 0;
    uint32_t continuity = 0;
};

#if OSSM_HAT_SERIAL_BACKEND
namespace shared_bus { struct Observation; }
// Master: this board owns the bus and the drive is in serial control.
// StepDir: this board owns the bus but the drive is in STEP/DIR control.
// ReceiveOnly: another master (the Test Rig's PC guard) owns the bus.
enum class OssmHatBusMode : uint8_t { Undetected, Master, StepDir, ReceiveOnly };
OssmHatBusMode getOssmHatBusMode();
inline bool ossmHatCanSelectSerial() {
    return getOssmHatBusMode() == OssmHatBusMode::Master;
}
// Capture mode, telemetry and control from the same UART publication state.
// The caller supplies the motion backend's separate serial-selection latch.
shared_bus::Observation getOssmHatSharedBusObservation();
bool readOssmHatDriveConfig(OssmHatDriveConfig &out);
// Ask the UART owner to make its next read the full one (registers 0x00 to
// 0x19) instead of waiting for the once-a-second one. Does nothing on a bus
// another master owns: there the full reads are that master's. Never blocks.
void requestOssmHatDriveConfigRead();
// Device processing timestamps, independently sampled for fault diagnosis.
// They do not assert when a byte reached the UART pins.
struct OssmHatRxProgress {
    uint32_t pollAtMs, byteAtMs, publishAtMs, bytesSinceSample, crcSinceSample;
};
OssmHatRxProgress getOssmHatRxProgress();
#endif

#if OSSM_HAT_SERIAL_BACKEND
// The servo's output cap (register 0x18, tenths of a percent), which the
// Force Limit lowers so the motor itself bounds its push
// (lib/OSSMLogic/src/drive_cap_logic.h). Written to the drive's RAM only,
// never saved, and only while this board is the bus's one master and the
// drive runs on STEP/DIR.
struct OssmHatOutputCap {
    // This board may write the register now and has read its value.
    bool possible = false;
    // Several writes in a row went unanswered; cleared by the next that is.
    bool unreliable = false;
    uint16_t known = 0;       // as last read or confirmed, 0 = not read yet
    uint16_t wanted = 0;      // the pending request, 0 = none
    uint32_t writes = 0;      // confirmed
    uint32_t failures = 0;    // unanswered or refused
    uint32_t confirmedAtMs = 0;
    uint32_t baudRate = 0;
};
OssmHatOutputCap getOssmHatOutputCap();
// Ask the UART owner to bring the register to `value` (0 = leave it alone).
// The newest request replaces the one before it. `urgent` sends a lower
// value at once instead of waiting for it to differ by a whole step. Never
// blocks; safe from a timer callback.
void requestOssmHatOutputCap(uint16_t value, bool urgent);
#endif

constexpr uint32_t ossmHatFreshnessMs = 250;

// Starts the sole background UART2 owner. Discovery/telemetry is read-only;
// explicit guarded APIs separately queue RAM motion setup/absolute targets or
// priority output disable. No EEPROM writes are sent. Call after pin setup.
void initOssmHat();
bool ossmHatDetected();
// Read-only: whether a HAT is installed, for the serial console and BLE.
// Available on every board, including the ALT.
ossm_hat_presence::Report getOssmHatPresence();
bool readOssmHatTelemetry(OssmHatTelemetry &out);
OssmHatStatus getOssmHatStatus();
// Read-only register 0/1 snapshot, refreshed once a second by the active UART
// owner. False after 2s, on a telemetry gap, or before controls were observed.
bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out);

// Priority request serviced by the UART owner, never by a second bus client.
// The caller must immediately disable GPIO ENA/pulses before requesting this.
// It writes ONLY register1=0 and reads registers0/1 back. It never changes
// control mode: mode0 remains mode0. Serial stop is verified only for mode1
// with output bit0 off. It never restores control or physical power and
// refuses TX on a passive/shared bus.
// Idempotent until an explicit reviewed clear: repeated enforcement preserves
// the first result instead of replacing it or re-queueing bus commands.
// After an unverified stop, the owner may reassert ONLY output-off/readback
// at>=1s intervals on a restored fresh sole-master link. First failure/attempt
// diagnostics remain available; no motion or mode-selection retry occurs.
void requestOssmHatEmergencyStop();
OssmHatStopStatus getOssmHatEmergencyStopStatus();

// Explicit review only: clear the stop-command latch while ENA is high and no
// owner command is pending/in flight. No TX, drive restore or automatic arm.
bool clearOssmHatStopAfterReview();

// TX/RX/DE remain reserved while discovery/reconnect is running, including
// when no motor answers. IO15 is not connected to the V2.3 HAT and stays free.
bool ossmHatOwnsPin(int pin);

enum class OssmHatPositionFault : uint8_t {
    None, Cancelled, InvalidParameters, SessionRejected, Expired,
    TelemetryLost, SharedBus, UnsupportedBaud, ControlMismatch, Protocol
};

struct OssmHatPositionStatus {
    uint64_t session = 0;
    bool requested = false;
    bool prepared = false;
    bool enabled = false;
    bool pending = false;
    bool faulted = false;
    OssmHatPositionFault fault = OssmHatPositionFault::None;
    uint32_t queuedRequestId = 0;
    uint32_t acknowledgedRequestId = 0;
    int32_t targetCounts = 0;
    // Intended target of the correlated request, not the FC7B response word.
    int32_t acknowledgedTargetCounts = 0;
    uint16_t maximumSpeedRpm = 0;
    uint16_t accelerationRpmPerSec = 0;
    uint32_t acknowledgedAtMs = 0;
    // Raw low-word-first FC7B response value; the immediate current-position
    // word need not equal the accepted target. Diagnostic only: it never
    // refreshes coherent FC03 telemetry or proves physical arrival.
    bool vendorReplyAvailable = false;
    int32_t vendorReplyValue = 0;
    uint32_t vendorReplyAtMs = 0;
};

// The guard owns authorization. Invoked outside the HAT state lock before
// every committed setup/enable/position TX; zero is never a valid session.
// A true motion argument additionally requires live arm/enable authorization.
using OssmHatPositionValidator = bool (*)(uint64_t session, bool motion);
void setOssmHatPositionValidator(OssmHatPositionValidator validator);

// Software transport only. Preparation requires already-verified serial
// mode1/output0, exclusive115200 UART and healthy coherent >=30Hz telemetry.
// It seeds an absolute encoder hold and verifies RAM speed/acceleration;
// output remains disabled until a separate explicit guarded enable request.
// No motor encoder re-zero, STEP/DIR gear, baud or EEPROM writes are made.
bool requestOssmHatPreparePositionControl(uint64_t session, int32_t holdCounts,
                                        uint16_t maximumSpeedRpm,
                                        uint16_t accelerationRpmPerSec);
bool requestOssmHatEnablePositionControl(uint64_t session);

// A single coalescing mailbox: newer targets replace unsent targets, with at
// most one ordinary absolute target transaction per20ms. Positions
// are signed raw encoder counts (32768/rev), never planner steps. FC0x7B is
// absolute; FC0x10@0x0C is incremental and is deliberately not used for moves.
// Limits must equal the disabled/readback-verified session limits; trajectory
// speed/acceleration changes belong to the local planner, not live RAM writes.
// A positive transport ACK is not physical arrival; use fresh telemetry.
bool queueOssmHatPositionTarget(uint64_t session, uint32_t requestId,
                               int32_t targetCounts, uint16_t maximumSpeedRpm,
                               uint16_t accelerationRpmPerSec,
                               uint32_t maximumAgeMs = 100);
OssmHatPositionStatus getOssmHatPositionStatus();

// Revokes all queued intent immediately and queues the existing priority
// register1=0 stop/readback (no mode change). A frame committed before cancellation can finish;
// only verified serial stop is a serial-motion stop acknowledgement. GPIO ENA
// or pulse cessation alone is not proof that a serial move has stopped.
void cancelOssmHatPositionControl();

enum class OssmHatControlWriteType : uint8_t {
    None, AbsoluteTarget, OutputEnable, OutputDisable, SpeedSetup,
    AccelerationSetup, ModeWrite, Other, OutputCap
};

struct OssmHatTxAudit {
    uint64_t controlWrites = 0;
    uint64_t absoluteTargets = 0;
    uint64_t outputEnables = 0;
    uint64_t outputDisables = 0;
    uint64_t setupWrites = 0;
    uint64_t modeWrites = 0;
    uint64_t outputCapWrites = 0;  // register 0x18, the Force Limit's cap
    OssmHatControlWriteType lastType = OssmHatControlWriteType::None;
    uint8_t lastFunction = 0;
    uint16_t lastRegister = UINT16_MAX;  // FC7B has no register address
    int32_t lastValue = 0;  // request target is int32 MSB-first; FC06 is uint16
    uint32_t lastAtMs = 0;
    uint16_t lastAcceptedBytes = 0;
    bool lastCompleteFrame = false;
};

// Actual UART writes accepted by the sole owner, before ACK/readback. Reads,
// queued intents and rejected/cancelled requests do not count. A partial
// control frame counts conservatively and is labeled incomplete. No reset API.
OssmHatTxAudit getOssmHatTxAudit();

#if !OSSM_HAT_SERIAL_BACKEND
#include "hat_logic.h"

// Compatibility API for the telemetry-only STEP/DIR board. These readings
// never authorize the classic ESP32 serial-position backend.
namespace ossm_hat {

// The latest full read of the servo.
struct Telemetry : hat_logic::ServoReading {
    uint32_t sampledMs = 0;  // millis() of the read
};

// Look for the servo and start the reader task. Returns true when the HAT
// answered.
bool begin();
// The HAT answered at boot; it keeps its expansion pins until reboot.
bool isPresent();
// Readings are live. Turns false for good once the servo stops answering.
bool isAnswering();
Telemetry telemetry();
// Measured minus commanded position, in STEP pulses counted the way the
// native stepper frame counts (see services/stepper.h).
int32_t followingErrorPulses();

}  // namespace ossm_hat

#endif
