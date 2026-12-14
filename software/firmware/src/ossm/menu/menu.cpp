#include "menu.h"
#include "services/ossmHealth.h"

#include <atomic>
#include <cstdio>
#include <WiFi.h>

#include "constants/Menu.h"
#include "ossm/homing/homing.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "ossm/streaming/saved_pattern.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/screenPacer.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "services/communication/ble_pairing.h"
#include "services/radHil.h"
#include "services/tasks.h"
#include "ui.h"
#include "components/HeaderBar.h"

namespace sml = boost::sml;
using namespace sml;

namespace menu {
namespace {
constexpr int clicksPerRow = 3;
constexpr int back = -1;
std::atomic<int> highlightedSlot{back};
std::atomic<bool> writeFailed{false};

bool ownsMenu(bool chooser, TaskHandle_t task) {
    if (task != Tasks::drawMenuTaskH) return false;
    return chooser ? stateMachine->is("savedPatterns.idle"_s)
                   : stateMachine->is("menu"_s) || stateMachine->is("menu.idle"_s);
}

// The task's parameter: its screen claim, with the chooser flag in bit 0.
void *menuContext(bool chooser) {
    return reinterpret_cast<void *>((static_cast<uintptr_t>(claimScreen()) << 1) |
                                    (chooser ? 1u : 0u));
}

void drawMenuTask(void *context) {
    const auto packed = reinterpret_cast<uintptr_t>(context);
    const bool chooser = (packed & 1u) != 0;
    const uint32_t screen = static_cast<uint32_t>(packed >> 1);
    const auto task = xTaskGetCurrentTaskHandle();
    if (!ownsMenu(chooser, task)) {
        vTaskDelete(nullptr);
        return;
    }

    // The catalog can only change in the main menu. Keep a small name snapshot
    // for the chooser, with one explicit Back row and no waveform copies.
    char labels[streaming::patternSlotCount][streaming::maxPatternNameBytes + 5]{};
    const char *rows[streaming::patternSlotCount + 1]{};
    int slotForRow[streaming::patternSlotCount + 1]{};
    // Main menu rows: Warm Up Mode appears once an OSSM HAT answers.
    Menu options[Menu::NUM_OPTIONS]{};
    const char *optionRows[Menu::NUM_OPTIONS]{};
    bool warmUp = !chooser && forceLimit::available();
    int count = visibleMenuOptions(warmUp, options, ble_pairing::required());
    for (int index = 0; index < count; ++index) optionRows[index] = menuStrings[options[index]];
    // Written only when the highlighted entry is not shown (Warm Up Mode
    // without an OSSM HAT): writing the value back raced a remote's choice.
    const Menu highlighted = menuState.currentOption;
    int row = menuRowOf(highlighted, options, count);
    if (!chooser && options[row] != highlighted) menuState.currentOption = options[row];
    if (chooser) {
        const auto catalog = streaming::getPatternCatalog();
        count = 0;
        row = 0;
        for (int slot = 0; slot < streaming::patternSlotCount; ++slot) {
            if (!catalog.slots[slot].periodMs) continue;
            const bool selected = slot == catalog.selected;
            std::snprintf(labels[count], sizeof(labels[count]), "%c%c %s", selected ? '*' : ' ',
                          '1' + slot, catalog.slots[slot].name);
            if (selected) row = count;
            rows[count] = labels[count];
            slotForRow[count++] = slot;
        }
        rows[count] = count ? "Back" : "No saved patterns";
        slotForRow[count++] = back;
    }
    if (!ownsMenu(chooser, task)) {
        vTaskDelete(nullptr);
        return;
    }
    encoder.setBoundaries(0, clicksPerRow * count - 1, true);
    encoder.setAcceleration(0);
    encoder.setEncoderValue(row * clicksPerRow);
    showHeaderIcons = true;
    bool redraw = true;
    bool showedFailure = false;
    uint32_t lastClick = encoderClick.snapshot();
    wl_status_t wifi = WL_IDLE_STATUS;

    bool firstPass = true;
    uint32_t referenceCheckedAt = millis();
    ScreenPacer pacer;
    while (ownsMenu(chooser, task)) {
        displayStats::loop();
        if (!chooser) radHilProgress(stateMachine->is("menu.idle"_s));
        // Report this loop's own progress: a heartbeat from another task
        // alone must not hide a frozen menu task.
        if (!chooser && !firstPass && stateMachine->is("menu.idle"_s)) ossmHealthMenuProgress();
        firstPass = false;
        // A machine that lost its measured home while it sat in the menu
        // says so at once (`homed` over Bluetooth and in the heartbeat)
        // instead of at the next mode request. Nothing moves: the home is
        // only marked as gone.
        if (!chooser && static_cast<uint32_t>(millis() - referenceCheckedAt) >= 250) {
            referenceCheckedAt = millis();
            homing::dropHomeIfReferenceLost(!stateMachine->is("menu.idle"_s));
        }
        const auto click = encoderClick.snapshot();
        if (!chooser && warmUp != forceLimit::available() && encoderClick.unchangedAndIdle(click)) {
            // The HAT answered (or stopped answering) while the menu is open.
            const Menu selected = options[row];
            warmUp = !warmUp;
            count = visibleMenuOptions(warmUp, options, ble_pairing::required());
            for (int index = 0; index < count; ++index) optionRows[index] = menuStrings[options[index]];
            row = menuRowOf(selected, options, count);
            menuState.currentOption = options[row];
            encoder.setBoundaries(0, clicksPerRow * count - 1, true);
            encoder.setEncoderValue(row * clicksPerRow);
            redraw = true;
        }
        const auto currentWifi = WiFiClass::status();
        redraw |= wifi != currentWifi;
        wifi = currentWifi;
        if (encoderClick.unchangedAndIdle(click) && ownsMenu(chooser, task)) {
            if (click != lastClick) {
                encoder.setEncoderValue(row * clicksPerRow);
                lastClick = click;
            }
            const int candidate = encoder.readEncoder() / clicksPerRow;
            if (candidate >= 0 && candidate < count && candidate != row &&
                encoderClick.unchangedAndIdle(click) && ownsMenu(chooser, task)) {
                row = candidate;
                redraw = true;
                if (!chooser) menuState.currentOption = options[row];
                writeFailed = false;
            }
        }
        const bool failed = chooser && writeFailed.load();
        redraw |= failed != showedFailure;
        if (redraw && xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            if (ownsMenu(chooser, task) && ownsScreen(screen)) {
                if (chooser) highlightedSlot = slotForRow[row];
                const char *const *items = chooser ? rows : optionRows;
                const char *retry[] = {"Save failed - retry"};
                showedFailure = failed;
                ui::MenuData data{failed ? retry : items, failed ? 1 : count, failed ? 0 : row};
                ui::drawMenu(display.getU8g2(), data);
                flushDisplay();
                redraw = false;
            }
            xSemaphoreGive(displayMutex);
        }
        pacer.wait();
    }
    vTaskDelete(nullptr);
}
}  // namespace

void drawMenu() {
    xTaskCreate(drawMenuTask, "drawMenuTask", 5 * configMINIMAL_STACK_SIZE, menuContext(false),
                1, &Tasks::drawMenuTaskH);
}

void drawSavedPatterns() {
    highlightedSlot = back;
    writeFailed = false;
    xTaskCreate(drawMenuTask, "savedPatterns", 5 * configMINIMAL_STACK_SIZE, menuContext(true),
                1, &Tasks::drawMenuTaskH);
}

bool confirmSavedPattern() {
    const int slot = highlightedSlot.load();
    if (slot == back) return true;
    bool stored = false;
    streaming::selectPatternInMenu({slot, stored});
    writeFailed = !stored;
    if (stored) menuState.currentOption = Menu::Streaming;
    return stored;
}
}  // namespace menu
