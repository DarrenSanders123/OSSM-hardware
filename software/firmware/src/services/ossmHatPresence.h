#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>

// Whether an OSSM RS-485 HAT is installed, as the serial console and BLE
// report it. There is no presence pin: a HAT counts as installed once its
// motor answered a complete, CRC-valid read, so a HAT whose motor is
// unpowered, unwired or differently addressed reads as not found. Detection
// stays latched until reboot.
namespace ossm_hat_presence {

enum class Presence : uint8_t {
    Checking,   // The board has not finished looking for a HAT.
    Installed,  // A HAT answered.
    NotFound,   // The board looked and nothing answered (it keeps looking).
    Off,        // The board does not look: `hat off`, or a build without HAT support.
};

// How a detected HAT uses the RS-485 bus.
enum class Bus : uint8_t {
    None,         // No HAT detected.
    Serial,       // Sole master; the drive is in RS-485 control.
    StepDir,      // Sole master; the drive follows STEP/DIR, the HAT reads it.
    ReceiveOnly,  // Another master owns the bus; the HAT only listens.
};

struct Report {
    Presence presence = Presence::Checking;
    Bus bus = Bus::None;
    uint32_t baudRate = 0;  // Locked baud once installed, else 0.
};

inline Presence classify(bool off, bool checked, bool detected) {
    if (off) return Presence::Off;
    if (detected) return Presence::Installed;
    return checked ? Presence::NotFound : Presence::Checking;
}

// The `installed` value in RAD_HAT and the BLE motor.hat reading.
inline const char *installedName(Presence presence) {
    switch (presence) {
        case Presence::Installed: return "yes";
        case Presence::NotFound: return "no";
        case Presence::Off: return "off";
        case Presence::Checking: break;
    }
    return "checking";
}

// The `busMode` value; nullptr when no HAT is detected.
inline const char *busName(Bus bus) {
    switch (bus) {
        case Bus::Serial: return "serial";
        case Bus::StepDir: return "stepdir";
        case Bus::ReceiveOnly: return "receive_only";
        case Bus::None: break;
    }
    return nullptr;
}

// One readable console line, newline included, for the boot log that the web
// flasher's Logs & Console shows. Returns 0 if it does not fit.
inline size_t formatLine(char *output, size_t capacity, const Report &report) {
    const char *detail = nullptr;
    switch (report.bus) {
        case Bus::Serial: detail = "motion over RS-485"; break;
        case Bus::StepDir: detail = "drive in STEP/DIR control"; break;
        case Bus::ReceiveOnly: detail = "receive only: another RS-485 master is on the bus"; break;
        case Bus::None: break;
    }
    int size = 0;
    switch (report.presence) {
        case Presence::Installed:
            size = detail != nullptr
                ? std::snprintf(output, capacity, "OSSM HAT: installed (%lu baud, %s)\n",
                                static_cast<unsigned long>(report.baudRate), detail)
                : std::snprintf(output, capacity, "OSSM HAT: installed\n");
            break;
        case Presence::NotFound:
            size = std::snprintf(output, capacity,
                                 "OSSM HAT: not found (no HAT, or its motor is unpowered or unplugged)\n");
            break;
        case Presence::Off:
            size = std::snprintf(output, capacity,
                                 "OSSM HAT: not checked (HAT off; send \"hat auto\" and restart to look for one)\n");
            break;
        case Presence::Checking:
            size = std::snprintf(output, capacity, "OSSM HAT: checking\n");
            break;
    }
    return size > 0 && static_cast<size_t>(size) < capacity ? static_cast<size_t>(size) : 0;
}

}  // namespace ossm_hat_presence
