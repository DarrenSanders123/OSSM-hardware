/**
 *   StrokeEngine
 *   A library to create a variety of stroking motions with a stepper or servo
 * motor on an ESP32. https://github.com/theelims/StrokeEngine
 *
 * Copyright (C) 2022 theelims <elims@gmx.net>
 *
 * This software may be modified and distributed under the terms
 * of the MIT license.  See the LICENSE file for details.
 */

#pragma once

#include <Arduino.h>

#include "FastAccelStepper.h"
#include "FastAccelStepperAxis.h"
#include "MotionAxis.h"
#include "motion_owner.h"
#include "pattern.h"

// Debug Levels
// #define DEBUG_TALKATIVE             // Show debug messages from the
// StrokeEngine on Serial #define DEBUG_STROKE                // Show debug
// messaged for each individual stroke on Serial
#define DEBUG_CLIPPING  // Show debug messages when motions violating the
                        // machine physics are commanded

/**************************************************************************/
/*!
  @brief  Struct defining the physical properties of the stroking machine.
*/
/**************************************************************************/
typedef struct {
    float physicalTravel;  /*> What is the maximum physical travel in mm */
    float keepoutBoundary; /*> Soft endstop preventing hard crashes in mm. Will
                            * be subtracted twice from physicalTravel. Should be
                            *  sufficiently to completley drive clear from
                            *  homing switch */
} machineGeometry;

/**************************************************************************/
/*!
  @brief  Struct defining the motor (stepper or servo with STEP/DIR
  interface) and the motion system translating the rotation into a
  linear motion.
*/
/**************************************************************************/
typedef struct {
    float maxSpeed;           /*> What is the maximum speed in mm/s */
    float maxAcceleration;    /*> Maximum acceleration in mm/s^2 */
    float stepsPerMillimeter; /*> Number of steps per millimeter */
    bool invertDirection;     /*> Set to true to invert the direction signal
                               *  The firmware expects the home switch to be located
                               * at the     end of an retraction move. That way the
                               * machine homes     itself away from the body. Home
                               * position is -KEEPOUTBOUNDARY */
    bool enableActiveLow;     /*> Polarity of the enable signal. True for active
                                 low. */
    int stepPin;              /*> Pin connected to the STEP input */
    int directionPin;         /*> Pin connected to the DIR input */
    int enablePin;            /*> Pin connected to the ENA input */
} motorProperties;

/**************************************************************************/
/*!
  @brief  Enum containing the states of the state machine
*/
/**************************************************************************/
typedef enum {
    UNDEFINED,   //!< No power to the servo. We don't know its position
    READY,       //!< Servo is energized and knows it position. Not running.
    PATTERN,     //!< Stroke Engine is running and servo is moving according to
                 //!< defined pattern.
    SETUPDEPTH,  //!< Interactive adjustment mode to setup depth and stroke
    STREAMING    //!< Tracks the depth-position whenever depth is updated.
} ServoState;

/**************************************************************************/
/*!
  @brief  Stroke Engine provides a convenient package for stroking motions
  created by stepper or servo motors. It's internal states are handled by a
  finite state machine. A pattern generator allows to creat a variety of
  motion profiles. Under the hood FastAccelStepper is used for interfacing
  a stepper or servo motor vie a STEP/DIR interface.
*/
/**************************************************************************/
class StrokeEngine {
    MotionAxis *_servo;
    FastAccelStepperAxis _legacyAxis;
    motion_owner::Gate _motionOwner;
    portMUX_TYPE _motionOwnerMux = portMUX_INITIALIZER_UNLOCKED;
    motion_owner::Ticket _ownerSnapshot();
    bool _ownerCurrent(motion_owner::Ticket owner);
    bool _startPattern(motion_owner::Ticket owner);
    void _stopMotion(motion_owner::Ticket owner);
    bool (*_outputGuard)() = nullptr;
    bool (*_outputEnableGuard)() = nullptr;
    bool (*_strokeYield)() = nullptr;
    bool (*_strokeYieldWaits)() = nullptr;

  public:
    // Bind before begin/startPattern. Revocation does not wait for telemetry
    // and an old worker never acquires a later binding's motion authority.
    bool bindMotionOwner(uint64_t revision, motion_owner::Validator validator);
    bool startPatternForOwner(uint64_t revision);
    void stopMotionForOwner(uint64_t revision);
    void setOutputGuard(bool (*guard)(), bool (*enable)() = nullptr) {
        _outputGuard = guard;
        _outputEnableGuard = enable;
    }
    // Polled every 10 ms while a pattern runs. When it returns true the
    // running stroke ends where it is (a short, step-accurate brake) and the
    // pattern carries on with its next stroke. Used by the force limit.
    // `waits`, asked right after a yield, says whether the carriage first
    // stays where it stopped for as long as the stroke that was cut short
    // would still have run and come back to that point (it is pressing at
    // the motor's own force cap), so the pattern keeps its rhythm.
    void setStrokeYield(bool (*yield)(), bool (*waits)() = nullptr) {
        _strokeYield = yield;
        _strokeYieldWaits = waits;
    }
    /**************************************************************************/
    /*!
      @brief  Initializes FastAccelStepper and configures all pins and outputs
      accordingly. StrokeEngine is in state UNDEFINED
    */
    /**************************************************************************/
    void begin(machineGeometry *physics, motorProperties *motor,
               FastAccelStepper *servo);
    void begin(machineGeometry *physics, motorProperties *motor,
               MotionAxis *servo);

    /**************************************************************************/
    /*!
      @brief  Set the desired peak motor speed as a percentage of
      motorProperties.maxSpeed. The library converts this into the appropriate
      timeOfStroke for the current stroke length so the pattern's peak step
      rate equals `speedPercent% * maxStepPerSecond`. timeOfStroke is
      automatically recomputed whenever setStroke() or setMaxSpeed() is called,
      so changing stroke length keeps the peak motor speed constant. Settings
      take effect with next stroke, or after calling applyNewSettingsNow().
      @param speedPercent Peak motor speed as a percentage. Constrained to
                          [0, 100].
      @param applyNow Set to true if changes should take effect immediately
    */
    /**************************************************************************/
    void setSpeed(float speedPercent, bool applyNow);

    /**************************************************************************/
    /*!
      @brief  Get the configured peak speed percentage.
      @return Peak motor speed as a percentage [0, 100].
    */
    /**************************************************************************/
    float getSpeed();

    /**************************************************************************/
    /*!
      @brief  Set the depth of a stroke. Settings tale effect with next stroke,
      or after calling applyNewSettingsNow().
      @param depth Depth in [mm]. Is constrained from 0 to TRAVEL
      @param applyNow Set to true if changes should take effect immediately
    */
    /**************************************************************************/
    void setDepth(float depth, bool applyNow);

    /**************************************************************************/
    /*!
      @brief  Returns the depth of a stroke.
      @return Depth in [mm]. Is constrained from 0 to TRAVEL
    */
    /**************************************************************************/
    float getDepth();

    /**************************************************************************/
    /*!
      @brief  Set the stroke length of a stroke. Settings take effect with next
      stroke, or after calling applyNewSettingsNow().
      @param stroke Stroke length in [mm]. Is constrained from 0 to TRAVEL
      @param applyNow Set to true if changes should take effect immediately
    */
    /**************************************************************************/
    void setStroke(float stroke, bool applyNow);

    /**************************************************************************/
    /*!
      @brief  Get the stroke length of a stroke.
      @return Stroke length in [mm].
    */
    /**************************************************************************/
    float getStroke();

    /**************************************************************************/
    /*!
      @brief  Set the sensation of a pattern. Sensation is an additional
      parameter a pattern may use to alter its behaviour. Settings takes
      effect with next stroke, or after calling applyNewSettingsNow().
      @param sensation  Sensation in [a.u.]. Is constrained from -100 to 100
                    with 0 beeing assumed as neutral.
      @param applyNow Set to true if changes should take effect immediately
    */
    /**************************************************************************/
    void setSensation(float sensation, bool applyNow);

    /**************************************************************************/
    /*!
      @brief  Get the sensation of a pattern. Sensation is an additional
      parameter a pattern may use to alter its behaviour.
      @return Sensation in [a.u.]. Is constrained from -100 to 100
                    with 0 beeing assumed as neutral.
    */
    /**************************************************************************/
    float getSensation();

    /**************************************************************************/
    /*!
      @brief  Choose a pattern for the StrokeEngine. Settings take effect with
      next stroke, or after calling applyNewSettingsNow().
      @param patternIndex  Index of a pattern
      @param applyNow Set to true if changes should take effect immediately
      @return TRUE on success, FALSE, if patternIndex is invalid. Previous
                    pattern will be retained.
    */
    /**************************************************************************/
    bool setPattern(Pattern *nextPattern, bool applyNow);

    /**************************************************************************/
    /*!
      @brief  Get the pattern index for the StrokeEngine.
      @return Index of a pattern
    */
    /**************************************************************************/
    int getPattern();

    /**************************************************************************/
    /*!
      @brief  Creates a FreeRTOS task to run a stroking pattern. Only valid in
      state READY. Pattern is initialized with the values from the set
      functions. If the task is running, state is PATTERN.
      @return TRUE when task was created and motion starts, FALSE on failure.
    */
    /**************************************************************************/
    bool startPattern();

    /**************************************************************************/
    /*!
      @brief  Stops the motion with MAX_ACCEL and deletes the stroking task. Is
      in state READY afterwards.
    */
    /**************************************************************************/
    void stopMotion();

    /**************************************************************************/
    /*!
      @brief  If no homing switch is present homing can be done manually. Push
      the endeffector all the way in and call thisIsHome(). This enables the
      the servo and sets the position to -KEEPOUT_BOUNDARY
      @param speed  Speed in mm/s used for finding the homing switch.
                    Defaults to 5.0 mm/s
    */
    /**************************************************************************/
    void thisIsHome(float speed = 5.0, bool resetOrigin = true);

    /**************************************************************************/
    /*!
      @brief  Retrieves the current servo state from the internal state machine.
      @return Current state of the state machine
    */
    /**************************************************************************/
    ServoState getState();

    /**************************************************************************/
    /*!
      @brief  Makes the pattern list available for the main program to retreive
      informations like pattern names.
      @param index index of a pattern.
      @return String holding a pattern name with a certain index. If index is
                    out of range it returns "Invalid"
    */
    /**************************************************************************/
    String getPatternName(int index);

    /**************************************************************************/
    /*!
      @brief  Makes the pattern list available for the main program to retreive
      informations like pattern names.
      @return The number of pattern available.
    */
    /**************************************************************************/
    unsigned int getNumberOfPattern() { return 0; };

    /**************************************************************************/
    /*!
      @brief  Updates the maximum speed number of StrokeEngine. This value is
      used to keep alle motions in check and as a safeguard.
      @param maxSpeed maximum Speed in mm/s
    */
    /**************************************************************************/
    void setMaxSpeed(float maxSpeed);

    /**************************************************************************/
    /*!
      @brief  Get the current set maximum speed
      @return maximum speed in mm/s
    */
    /**************************************************************************/
    float getMaxSpeed();

    /**************************************************************************/
    /*!
      @brief   Updates the maximum acceleration number of StrokeEngine. This
      value is used to keep alle motions in check and as a safeguard.
      @param maxAcceleration maximum acceleration in mm/s²
    */
    /**************************************************************************/
    void setMaxAcceleration(float maxAcceleration);

    /**************************************************************************/
    /*!
      @brief  Get the current set maximum acceleration
      @return maximum acceleration in mm/s²
    */
    /**************************************************************************/
    float getMaxAcceleration();

    /**************************************************************************/
    /*!
      @brief  Register a callback function that will update telemetry
      information about StrokeEngine. The provided function will be called
      whenever a motion is executed by a manual command or by a pattern. The
      returned values are the target position of this move, its top speed and
      wether clipping occurred.
      @param callbackTelemetry Function must be of type:
      void callbackTelemetry(float position, float speed, bool clipping)
    */
    /**************************************************************************/
    void registerTelemetryCallback(void (*callbackTelemetry)(float, float,
                                                             bool));

  protected:
    ServoState _state = UNDEFINED;
    motorProperties *_motor;
    machineGeometry *_physics;
    float _travel;
    int _minStep;
    int _maxStep;
    int _maxStepPerSecond;
    int _maxStepAcceleration;
    Pattern *pattern = new SimpleStroke("Simple Stroke");
    bool _isHomed = false;
    int _index = 0;
    int _depth;
    int _previousDepth;
    int _stroke;
    int _previousStroke;
    float _timeOfStroke;
    float _speedPercent = 0.0f;
    float _sensation;
    bool _applyUpdate = false;
    void _recalcTimeOfStroke();
    static void _strokingImpl(void *_this) {
        static_cast<StrokeEngine *>(_this)->_stroking();
    }
    void _stroking();
    static void _streamingImpl(void *_this) {
        static_cast<StrokeEngine *>(_this)->_streaming();
    }
    void _streaming();
    TaskHandle_t _taskStrokingHandle = NULL;
    TaskHandle_t _taskStreamingHandle = NULL;
    SemaphoreHandle_t _patternMutex = xSemaphoreCreateMutex();
    void _applyMotionProfile(motionParameter *motion, motion_owner::Ticket owner);
    void (*_callbackTelemetry)(float, float, bool) = NULL;
    int _homeingSpeed;
};
