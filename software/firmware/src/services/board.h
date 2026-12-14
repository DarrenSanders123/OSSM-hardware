#ifndef OSSM_SOFTWARE_BOARD_H
#define OSSM_SOFTWARE_BOARD_H

#include <Arduino.h>
#include <NimBLEDevice.h>

#include "constants/Pins.h"
#include "services/encoder.h"
#include "services/led.h"
#include "services/stepper.h"

extern bool USE_LATENCY_COMPENSATION;
extern bool USE_SPEED_KNOB_AS_LIMIT;
// With `waitForDisableHold` false the caller must call
// finishStepperDisableHold() (stepper.h) before anything may enable the drive;
// setup() does, so that the display comes up during that wait too.
void initBoard(bool waitForDisableHold = true);
// Speed knob position, 0..100 %. A board without a knob reads 0.
// Blocks for 50 ms (50 samples a millisecond apart). For one-off checks.
float readSpeedKnobPercent();
// The same average over the last 48 samples, fed four at a time: for a loop
// that calls it every few milliseconds and must not stop for the knob.
float pollSpeedKnobPercent();

#endif  // OSSM_SOFTWARE_BOARD_H
