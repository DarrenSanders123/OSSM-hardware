#ifndef OSSM_SOFTWARE_TASKS_H
#define OSSM_SOFTWARE_TASKS_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace Tasks {
    // Declare variables as extern
    extern TaskHandle_t drawHelloTaskH;
    extern TaskHandle_t drawMenuTaskH;
    extern TaskHandle_t drawPlayControlsTaskH;
    extern TaskHandle_t drawPatternControlsTaskH;
    extern TaskHandle_t wmTaskH;
    extern TaskHandle_t drawPreflightTaskH;
    // The task that runs the OSSM's own button (main.cpp). Bluetooth pairing
    // opens only from a press handled on it, never from a remote's request.
    extern TaskHandle_t buttonTaskH;

    extern TaskHandle_t runHomingTaskH;
    extern TaskHandle_t runSimplePenetrationTaskH;
    extern TaskHandle_t runStrokeEngineTaskH;

    // Constants can stay in the header
    constexpr int stepperCore = 1;
    constexpr int operationTaskCore = 0;
    // The radio controller and Wi-Fi run on CPU0. Service the bounded STEP
    // queue beside its driver, strictly below the HAT reader and FAS tasks.
    constexpr UBaseType_t hatReaderPriority = configMAX_PRIORITIES - 3;
    constexpr UBaseType_t streamingPriority = configMAX_PRIORITIES - 4;
    // BLE housekeeping (legacy commands, state notifications, the lost-link
    // ramp) shares the stepper core but only uses time the refill leaves.
    // Above the refill it rebuilt state notifications every 20 ms during
    // playback and starved the STEP queue after live Speed edits.
    constexpr UBaseType_t bleLoopPriority = streamingPriority - 1;

    // Start a motion mode's task. Internal RAM fragments while TLS sessions
    // come and go, so retry briefly before giving up; logs and returns false
    // if the task never starts.
    bool startOperation(TaskFunction_t task, const char *name,
                        uint32_t stackSize, TaskHandle_t *handle = nullptr,
                        void *context = nullptr, BaseType_t core = operationTaskCore,
                        UBaseType_t priority = configMAX_PRIORITIES - 1);
}

#endif  // OSSM_SOFTWARE_TASKS_H
