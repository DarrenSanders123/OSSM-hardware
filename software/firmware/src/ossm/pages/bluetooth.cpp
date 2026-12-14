#include "bluetooth.h"

#include <esp_log.h>

#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Strings.h"
#include "components/HeaderBar.h"
#include "ossm/state/state.h"
#include "services/communication/ble_pairing.h"
#include "services/display.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace pages {
namespace {

using ble_pairing::ForgetPhase;
using ble_pairing::PairPhase;

// Each page's task only draws (and, for Forget, carries out the forget it
// was asked for). It ends when another page takes the screen or the state
// machine leaves the page.
constexpr uint32_t pairingPageStackBytes = 3 * 1024;
// Forgetting erases the stored pairings (NVS) and pauses advertising.
constexpr uint32_t forgetPageStackBytes = 5 * 1024;
constexpr TickType_t pagePassTicks = pdMS_TO_TICKS(50);

void drawPairing(const ble_pairing::View &view) {
    using namespace ui::strings;
    char code[8];
    ui::TextPage page;
    page.title = bluetoothPairing;
    page.bottomText = skip;
    switch (view.pair) {
        case PairPhase::Waiting:
            page.subtitle = blePairWindow;
            page.body = blePairWaiting;
            break;
        case PairPhase::Code:
            std::snprintf(code, sizeof(code), "%06lu",
                          static_cast<unsigned long>(view.code % 1000000UL));
            page.subtitle = code;
            page.body = blePairCode;
            break;
        case PairPhase::Paired:
            page.title = blePairedTitle;
            page.body = blePairedBody;
            break;
        case PairPhase::Failed:
            page.title = blePairFailedTitle;
            page.body = blePairFailedBody;
            break;
        case PairPhase::Closed:
            page.body = blePairClosedBody;
            break;
        case PairPhase::Unavailable:
        default:
            page.body = blePairUnavailable;
            break;
    }
    ui::drawTextPage(display.getU8g2(), page);
}

void drawForget(const ble_pairing::View &view, int pairings) {
    using namespace ui::strings;
    char count[24];
    ui::TextPage page;
    page.title = forgetBluetooth;
    page.bottomText = skip;
    switch (view.forget) {
        case ForgetPhase::Confirm:
            std::snprintf(count, sizeof(count), "%d paired", pairings);
            page.subtitle = count;
            page.body = bleForgetBody;
            break;
        case ForgetPhase::Forgetting:
            page.body = bleForgetting;
            page.bottomText = nullptr;
            break;
        case ForgetPhase::Forgotten:
            page.title = bleForgottenTitle;
            page.body = bleForgottenBody;
            break;
        case ForgetPhase::Failed:
        default:
            page.body = bleForgetFailed;
            break;
    }
    ui::drawTextPage(display.getU8g2(), page);
}

bool onPairingPage() {
    return stateMachine->is("blePairing"_s) || stateMachine->is("blePairing.idle"_s);
}

bool onForgetPage() {
    return stateMachine->is("bleForget"_s) || stateMachine->is("bleForget.idle"_s);
}

// Draws the page when what it shows changed. False once the page is gone.
bool redraw(uint32_t screen, bool forget, uint32_t &shownRevision) {
    const ble_pairing::View view = ble_pairing::view();
    if (view.revision == shownRevision) return true;
    // Read before taking the display: it walks the bond store.
    const int pairings = forget ? ble_pairing::pairingCount() : 0;
    if (xSemaphoreTake(displayMutex, pdMS_TO_TICKS(100)) != pdTRUE) return true;
    const bool owned = ownsScreen(screen);
    if (owned) {
        showHeaderIcons = false;
        if (forget) drawForget(view, pairings);
        else drawPairing(view);
        flushDisplay();
        shownRevision = view.revision;
    }
    xSemaphoreGive(displayMutex);
    return owned;
}

void pairingPageTask(void *parameter) {
    const uint32_t screen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(parameter));
    uint32_t shown = ~0U;
    while (redraw(screen, false, shown) && onPairingPage()) vTaskDelay(pagePassTicks);
    vTaskDelete(nullptr);
}

void forgetPageTask(void *parameter) {
    const uint32_t screen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(parameter));
    uint32_t shown = ~0U;
    bool forgot = false;
    while (redraw(screen, true, shown) && onForgetPage()) {
        forgot |= ble_pairing::serviceForget();
        vTaskDelay(pagePassTicks);
    }
    if (forgot)
        ESP_LOGI("BLE_PAIRING", "Forget page: stack left=%u of %u",
                 static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)),
                 static_cast<unsigned>(forgetPageStackBytes));
    vTaskDelete(nullptr);
}

void startPage(TaskFunction_t task, const char *name, uint32_t stackBytes, bool forget) {
    const uint32_t screen = claimScreen();
    if (xTaskCreate(task, name, stackBytes, reinterpret_cast<void *>(static_cast<uintptr_t>(screen)),
                    1, nullptr) == pdPASS)
        return;
    ESP_LOGE("BLE_PAIRING", "Could not create %s", name);
    // Show the page once from here; it will not update.
    uint32_t shown = ~0U;
    redraw(screen, forget, shown);
}

}  // namespace

void drawBluetoothPairing() {
    startPage(pairingPageTask, "blePairingPage", pairingPageStackBytes, false);
}

void drawForgetBluetooth() {
    startPage(forgetPageTask, "bleForgetPage", forgetPageStackBytes, true);
}

}  // namespace pages
