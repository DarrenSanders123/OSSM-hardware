#include "preflight.h"

#include "Strings.h"
#include "constants/Config.h"
#include "constants/Menu.h"
#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "services/board.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "ui.h"
#include "utils/analog.h"
#include "utils/format.h"
#include "components/HeaderBar.h"

namespace sml = boost::sml;
using namespace sml;

namespace pages {

static void drawPreflightTask(void *pvParameters) {
    const uint32_t screen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pvParameters));
    auto menuString = menuStrings[menuState.currentOption];
    float speedPercentage;
    int shownPercentage = -1;
    ScreenPacer pacer;

    auto isInPreflight = []() {
        return stateMachine->is("simplePenetration.preflight"_s) ||
               stateMachine->is("streaming.preflight"_s) ||
               stateMachine->is("strokeEngine.preflight"_s);
    };

    showHeaderIcons = true;

    do {
#ifdef AJ_DEVELOPMENT_HARDWARE
        speedPercentage = 0;
#else
        speedPercentage = pollSpeedKnobPercent();
#endif
        displayStats::loop();
        if (speedPercentage < Config::Advanced::commandDeadZonePercentage) {
            stateMachine->process_event(Done{});
            break;
        };

        // The page shows the speed as a whole percentage.
        if (static_cast<int>(speedPercentage) != shownPercentage &&
            xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            if (ownsScreen(screen)) {
                ui::PreflightData data{menuString, speedPercentage,
                                       ui::strings::speed,
                                       ui::strings::speedWarning};
                ui::drawPreflight(display.getU8g2(), data);
                flushDisplay();
                shownPercentage = static_cast<int>(speedPercentage);
            }
            xSemaphoreGive(displayMutex);
        }

        pacer.wait();
    } while (isInPreflight());

    vTaskDelete(nullptr);
};

void drawPreflight() {
    int stackSize = 3 * configMINIMAL_STACK_SIZE;
    const uintptr_t screen = claimScreen();
    xTaskCreate(drawPreflightTask, "drawPreflightTask", stackSize,
                reinterpret_cast<void *>(screen), 1, &Tasks::drawPreflightTaskH);
}

}  // namespace pages
