#include "hello.h"

#include <atomic>
#include <string>

#include "HelloAnimation.h"
#include "Logos.h"
#include "Strings.h"
#include "components/HeaderBar.h"
#include "constants/Version.h"
#include "services/display.h"
#include "services/tasks.h"
#include "ui.h"

namespace pages {

// True from the moment the boot animation is asked for until it has drawn
// (or given up) its last page.
static std::atomic<bool> helloRunning{false};

static void drawMeasuring() {
    std::string measuringTitle =
        std::string(ui::strings::measuringStroke) + "         ";
    ui::LogoData measuring{measuringTitle.c_str(), ui::logos::KMLogo,
                           50, 50, 40, 14, VERSION};
    ui::drawLogo(display.getU8g2(), measuring);
}

static void drawHelloTask(void *pvParameters) {
    const uint32_t screen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pvParameters));
    showHeaderIcons = false;

    // Each step draws only while the animation still owns the screen: homing
    // can end, or fail into the error page, before the logos have played.
    auto show = [screen](void (*draw)(int), int frame) {
        if (xSemaphoreTake(displayMutex, 100) != pdTRUE) return true;
        const bool mine = ownsScreen(screen);
        if (mine) {
            draw(frame);
            flushDisplay();
        }
        xSemaphoreGive(displayMutex);
        return mine;
    };

    bool mine = true;
    for (int i = 0; mine && i < ui::HELLO_FRAME_COUNT; i++) {
        mine = show([](int frame) {
            ui::drawHelloFrame(display.getU8g2(), ui::HELLO_FRAMES[frame], VERSION);
        }, i);
        vTaskDelay(1);
    }

    if (mine) vTaskDelay(1500);

    mine = mine && show([](int) {
        ui::LogoData rdLogo{ui::strings::researchAndDesire,
                            ui::logos::RDLogo, 57, 50, 35, 14, VERSION};
        ui::drawLogo(display.getU8g2(), rdLogo);
    }, 0);

    if (mine) vTaskDelay(1000);

    mine = mine && show([](int) {
        ui::LogoData kmLogo{ui::strings::kinkyMakers, ui::logos::KMLogo,
                            50, 50, 40, 14, VERSION};
        ui::drawLogo(display.getU8g2(), kmLogo);
    }, 0);

    if (mine) vTaskDelay(1000);

    if (mine) show([](int) { drawMeasuring(); }, 0);

    helloRunning = false;
    vTaskDelete(nullptr);
}

void drawHello() {
    int stackSize = 3 * configMINIMAL_STACK_SIZE;
    const uintptr_t screen = claimScreen();
    helloRunning = true;
    if (xTaskCreate(drawHelloTask, "drawHello", stackSize,
                    reinterpret_cast<void *>(screen), 1,
                    &Tasks::drawHelloTaskH) != pdPASS) {
        helloRunning = false;
    }
}

void drawHoming() {
    // At boot the animation is already on screen and ends on this page.
    if (helloRunning) return;
    showHeaderIcons = false;
    if (beginPage()) {
        drawMeasuring();
        endPage();
    }
}

}  // namespace pages
