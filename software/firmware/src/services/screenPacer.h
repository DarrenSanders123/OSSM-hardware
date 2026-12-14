#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// Paces a screen loop at 125 Hz on the 1 kHz tick: the knobs are read and the
// picture can change every 8 ms. A pass that overran (a large redraw) yields
// once and restarts the schedule instead of bursting to catch up.
struct ScreenPacer {
    static constexpr TickType_t period = pdMS_TO_TICKS(8);
    TickType_t wake = xTaskGetTickCount();

    void wait() {
        if (xTaskGetTickCount() - wake >= period) {
            wake = xTaskGetTickCount();
            vTaskDelay(1);
            return;
        }
        vTaskDelayUntil(&wake, period);
    }
};
