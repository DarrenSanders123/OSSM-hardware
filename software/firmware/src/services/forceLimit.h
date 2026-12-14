#pragma once

#include <cstdint>

// Force Limit ("Warm Up Mode") for machines with an OSSM HAT. The setting is
// settings.force (0-100 %, 100 = off). It is enforced in one of two ways:
//
//   In the motor. When this board is the RS-485 bus's one master and the
//   servo runs on STEP/DIR, the setting becomes the servo's own output cap
//   (lib/OSSMLogic/src/drive_cap_logic.h). A carriage that meets something
//   stops there and presses no harder than the setting; the mode that owns
//   the motor stops feeding steps, waits where it is for as long as the
//   pattern would have kept going, and retracts when the pattern does.
//
//   From the current reading. Everywhere else (the ALT board, a shared bus,
//   a drive in serial control), a few readings over the ceiling end the
//   extending stroke early (lib/OSSMLogic/src/force_limit_logic.h).
//
// Neither changes the speed the user set.
namespace forceLimit {

// Call once at boot, after motor::begin(). Allocates the reading timer; it
// does not run until a HAT answers.
void begin();

// An OSSM HAT answered, so the motor's load can be read. Without one the
// setting does nothing and Warm Up Mode is not offered. The first true
// answer starts the 5 ms readings (a timer callback, no task of its own).
bool available();

// A HAT answered and the setting is not off: reaching the ceiling ends
// extending strokes.
bool active();

// Multiply the requested speed by this: 1, or 0 while a ceiling is set and
// the HAT's readings are missing. Reaching the ceiling never changes it; the
// speed the user set is kept.
float speedScale();

// True once when the mode that owns the motor has to stop its extending
// stroke where it is (see endStroke): the carriage is held short of the
// commanded position (in the motor) or the ceiling was passed (from the
// current reading). yieldWaits() then says what follows. A streamed position
// waits where it stopped until the stream retracts.
bool takeYield();

// After takeYield() returned true: true when the carriage is pressing at the
// motor's own cap, so the mode waits out the rest of the stroke's time before
// its retraction; false when the stroke ends early and the retraction
// follows at once.
bool yieldWaits();

// The same question for a drawn pattern, a timed pulse stream that cannot
// wait: true once when it has to brake. In the motor that is only when the
// stream has run far ahead of a held carriage.
bool takeDrawnYield();

// No play mode owns the motor any more (the menu, an error page): the servo
// gets its own cap back as soon as the carriage is not held against
// something. Never blocks.
void rest();

// Homing needs the servo's whole output to find the end stops. Puts the
// servo's own cap back if this firmware lowered it (in this boot, or before a
// restart the motor stayed powered through) and waits for the servo to
// confirm, at most `timeoutMs`. Call from the homing task before it enables
// the motor. False when the cap could not be confirmed.
bool releaseDriveCap(uint32_t timeoutMs);

// The highest reading since the last call, on the setting's 0-100 scale, for
// the play screen's chart. 0 without a HAT.
int takePeakPercent();

// Brake the move that is running within 40 ms (a millimetre or two at
// warm-up speeds). Blocks until stopped, at most 400 ms. Call from the task
// that commands the motor.
void endStroke(uint64_t owner, bool (*validator)(uint64_t));

// A new play session: forget earlier yields and the eased speed.
void restart();

// For a remote's force gauge: the highest recent reading on the Force
// Limit's own 0-100 scale (lib/OSSMLogic/src/force_gauge_logic.h), so it
// meets the setting where the machine backs off. Reading it changes
// nothing. 0 without a HAT.
int loadPercent();

struct Status {
    bool available = false;
    int percent = 100;
    float ceilingAmps = 0;   // 0 when off
    float amps = 0;          // last reading
    float speedScale = 1;    // 0 while the readings are missing, else 1
    uint32_t yields = 0;     // strokes ended early at the ceiling
    bool stale = false;
    // Enforced by the servo's own output cap (see the top of this file).
    bool inMotor = false;
    float capPercent = 0;    // the servo's cap now, 0 when not read
    float ownCapPercent = 0; // the servo's own value
    float floorPercent = 0;  // the cap a setting of 0 % asks for now, 0 when not in control
    bool pressing = false;   // held short of the commanded position
    float lagMm = 0;         // commanded minus measured, at the last reading
    uint32_t holds = 0;      // strokes that waited at the cap
    uint32_t capWrites = 0;
    uint32_t capFailures = 0;
};
Status status();

}  // namespace forceLimit
