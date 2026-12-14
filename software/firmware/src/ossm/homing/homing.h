#ifndef OSSM_HOMING_HOMING_H
#define OSSM_HOMING_HOMING_H

#include "homing_session.h"

namespace homing {

/**
 * Start the homing task
 * Runs the sensorless homing procedure in a FreeRTOS task
 */
void startHoming();
bool hasTaskCreationFailed();
void startSecondHoming(homing_session::Ticket ticket);

/**
 * Check if the measured stroke is too short
 * @return true if stroke is below minimum threshold
 */
bool isStrokeTooShort();

/**
 * A home set with the OSSM HAT's measured position stands only while the
 * servo has answered without a gap (home_reference_logic.h). Once that
 * reference is lost the step count may describe a carriage that was moved
 * or a servo that restarted, so the machine gives up its home and the next
 * mode request homes first. Call where a mode is about to start and from the
 * menu; pass true while a pattern runs, which is never cut off by this.
 * @return true when the home was dropped by this call
 */
bool dropHomeIfReferenceLost(bool patternRunning);

}  // namespace homing

#endif  // OSSM_HOMING_HOMING_H
