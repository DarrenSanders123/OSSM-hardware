#pragma once

#include <cstdint>

// Pure decision logic for an OSSM HAT whose motion stays on STEP/DIR: either
// it shares its RS-485 bus with another Modbus master, such as the Test Rig's
// independent PC guard, or it owns the bus but the drive is in STEP/DIR
// control. No hardware dependencies — testable on native platform.
//
// RTU has no arbitration, so the HAT stays receive-only on such a bus until
// reboot. It can then never send a serial target or a serial stop. Motion
// stays on STEP/DIR, as on a board without a HAT, and the other master is the
// independent monitor. STEP pulses are valid only while that master keeps
// reporting the drive in STEP/DIR control (register 0 == 0): a drive switched
// to serial control counts pulses without executing them and runs them when
// control is handed back. A HAT that owns the bus applies the same interlock
// to its own polling.

namespace shared_bus {

struct Observation {
    bool hatDetected = false;
    // Another master was observed. Latched until reboot.
    bool receiveOnly = false;
    // This board owns the bus and the drive reported STEP/DIR control when the
    // HAT was detected. Latched until reboot.
    bool stepDirDrive = false;
    // The serial backend was selected while the HAT still owned the bus. A
    // board that selected it never returns to pulses.
    bool serialSelected = false;
    // A coherent position/current/voltage/alarm sample from the other
    // master's reads.
    bool telemetryFresh = false;
    // A register 0/1 snapshot from the same telemetry continuity.
    bool controlsFresh = false;
    // Register 0: 0 = STEP/DIR control, 1 = serial control.
    uint16_t modbusEnable = UINT16_MAX;
};

enum class Interlock : uint8_t {
    NotShared,        // no HAT, or a HAT in serial control: other rules apply
    Ready,            // the other master reports STEP/DIR control
    MonitorSilent,    // its telemetry or control reads stopped
    DriveNotStepDir,  // it took the drive out of STEP/DIR control
};

inline bool active(const Observation &seen) {
    return seen.hatDetected && (seen.receiveOnly || seen.stepDirDrive) && !seen.serialSelected;
}

inline Interlock interlock(const Observation &seen) {
    if (!active(seen)) return Interlock::NotShared;
    if (!seen.telemetryFresh || !seen.controlsFresh) return Interlock::MonitorSilent;
    return seen.modbusEnable == 0 ? Interlock::Ready : Interlock::DriveNotStepDir;
}

/// STEP pulses and the ENA output may be used only in this state.
inline bool pulsesAllowed(const Observation &seen) {
    return interlock(seen) == Interlock::Ready;
}

inline const char *reason(Interlock state, bool sharedBus = true) {
    switch (state) {
        case Interlock::Ready:
            return sharedBus ? "Another RS485 master guards the motor; moving on STEP/DIR"
                             : "OSSM HAT monitors the motor; moving on STEP/DIR";
        case Interlock::MonitorSilent:
            return sharedBus
                ? "Shared RS485 bus: waiting for the other master's telemetry and control reads"
                : "Waiting for fresh OSSM HAT telemetry and control reads";
        case Interlock::DriveNotStepDir:
            return sharedBus
                ? "Shared RS485 bus: the other master holds the drive out of STEP/DIR control"
                : "The drive left STEP/DIR control";
        case Interlock::NotShared:
            break;
    }
    return "";
}

}  // namespace shared_bus
