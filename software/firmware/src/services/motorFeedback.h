#pragma once

#include <cstdint>

#include "homing_session.h"

// Position follows the current shared stepper coordinate frame. Fresh HAT
// encoder feedback is used after a physical homing traverse establishes its
// polarity and home reference; otherwise this is the command-counter estimate.
float getMotorPositionMm();
bool motorPositionUsesRs485();

// True from the moment a measured home (set by a homing run with an OSSM HAT)
// stops standing until the next homing run begins: the servo went without a
// valid reading for longer than the freshness window, so it may have been
// power-cycled and its counter and STEP target may be new
// (home_reference_logic.h). Looks at the newest reading itself. The step
// count is all that is left then; homing::dropHomeIfReferenceLost() decides
// what that means for the machine. Always false without a HAT.
bool motorHomeReferenceLost();

// The newest encoder reading as a position in the current stepper frame,
// with the reading's own arrival time and sequence, for code that compares it
// with the commanded position at that moment (the Force Limit). False without
// a HAT, before homing set the reference, or when the reading is stale. Does
// not block; safe from a timer callback.
struct MotorPositionSample {
    float positionMm = 0;
    float voltageVolts = 0;
    uint32_t sampledAtMs = 0;
    uint32_t sequence = 0;
};
bool readMotorPositionSample(MotorPositionSample &out);

// These return false when fresh physical measurements are unavailable. They
// never relabel the legacy ADC percentage/raw values as amps or volts.
bool readMotorCurrentAmps(float &amps);
bool readMotorVoltageVolts(float &volts);

// Call begin/end with the motor stopped, while the counter is in Native frame.
// Finish must run before resetting the stepper's counter at the end of a pass.
// A short first pass may not establish polarity; the full second pass can.
bool beginMotorFeedbackHomingPass(homing_session::Ticket ticket);
bool finishMotorFeedbackHomingPass(homing_session::Ticket ticket);

// Call after the stopped native counter has been reset to zero at home. Waits
// up to 300 ms for a new physical sample, without changing any motor register.
// A missing/stale sample invalidates the reference until another valid home.
bool rebaseMotorFeedbackAtHome(homing_session::Ticket ticket);
