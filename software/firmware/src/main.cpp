#include "Arduino.h"
#include "OneButton.h"
#include "components/HeaderBar.h"
#include "esp_log.h"
#include "esp_system.h"
#include "ossm/Events.h"
#include "ossm/menu/menu.h"
#include "ossm/streaming/saved_pattern.h"
#include "ossm/OSSM.h"
#include "ossm/pages/pairing.h"
#include "ossm/state/state.h"
#include "services/board.h"
#include "services/radHil.h"
#include "services/communication/mqtt.h"
#include "services/communication/nimble.h"
#include "services/display.h"
#include "services/encoder.h"
#include "services/fleet/fleet.h"
#include "services/led.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "services/ossmHat.h"
#include "services/ossmHealth.h"
#include "services/wm.h"
#include "utils/firmware_md5.h"
#include "utils/update.h"

namespace sml = boost::sml;
using namespace sml;

/*
 *  ██████╗ ███████╗███████╗███╗   ███╗
 * ██╔═══██╗██╔════╝██╔════╝████╗ ████║
 * ██║   ██║███████╗███████╗██╔████╔██║
 * ██║   ██║╚════██║╚════██║██║╚██╔╝██║
 * ╚██████╔╝███████║███████║██║ ╚═╝ ██║
 *  ╚═════╝ ╚══════╝╚══════╝╚═╝     ╚═╝
 *
 * Welcome to the open source sex machine!
 * This is a product of Kinky Makers and is licensed under the MIT license.
 *
 * Research and Desire is a financial sponsor of this project.
 *
 * But our biggest sponsor is you! If you want to support this project, please
 * contribute, fork, branch and share!
 */

OneButton button(Pins::Remote::encoderSwitch, false);

#ifdef CONFIG_APP_ROLLBACK_ENABLE
// Keep Arduino core startup from accepting a pending image before OSSM has
// initialized enough of the application to confirm it explicitly.
extern "C" bool verifyRollbackLater() { return true; }
#endif

// The MQTT TLS session competes with homing for internal RAM and can leave
// the backward homing pass unable to start. Bring MQTT and the pairing check
// up once the boot homing run is over (capped so comms still come up if
// something else stalls). Later re-homes pause and resume MQTT themselves.
static constexpr uint32_t bootWaitStackBytes = 6 * configMINIMAL_STACK_SIZE;

static void waitForBootHoming() {
    for (int waited = 0; waited < 1200; waited++) {
        const bool bootHomingPending =
            stateMachine->is("idle"_s) || stateMachine->is("homing"_s) ||
            stateMachine->is("homing.forward"_s) ||
            stateMachine->is("homing.backward"_s);
        if (!bootHomingPending) break;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// First start of a new image: hash it now that the boot homing run is over
// and before Bluetooth, Wi-Fi and MQTT start (getSketchMD5 needs a big
// buffer). Hashing stalls everything outside IRAM, which no longer holds up
// homing. Runs at low priority so the idle task still feeds the watchdog.
static void hashNewImageAfterBootHoming() {
    if (imageHashesReady()) return;
    waitForBootHoming();
    const UBaseType_t priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, 1);
    cacheSketchMd5();
    vTaskPrioritySet(nullptr, priority);
    ossmHealthBoot();
}

static void startPairingAfterBootHoming() {
    waitForBootHoming();
    // Only schedules the pairing-status check: a timer starts each round,
    // and retries if it cannot. MQTT's client is created when the first
    // round is over; internal RAM cannot hold both at once (see
    // ossm/pages/pairing.cpp).
    // Fleet builds talk to their own server instead of the RAD dashboard.
    initFleet();  // no-op unless built as the fleet environment
    if (!fleetOwnsCloudLink()) pages::startPairingStatusCheck();
}

void __attribute__((weak)) setup() {
    // Suppress verbose GPIO configuration logs
    esp_log_level_set("gpio", ESP_LOG_WARN);

    /** Board setup */
    initBoard(false);  // the drive-disable hold is finished below
    radHilStart();
    fleetEarlyInit();  // no-op unless built as the fleet environment

    // Why the previous run ended (panic, task watchdog, brownout, ...), so an
    // unexpected restart leaves a cause in the USB log. See esp_reset_reason_t.
    ESP_LOGW("MAIN", "Starting OSSM; reset reason %d", static_cast<int>(esp_reset_reason()));

    // Display
    initDisplay();

    // Discovery must finish before homing selects its current sensor. The HAT
    // state machine has not started any motion during discovery.
    const uint32_t discoveryStarted = millis();
    while (!getOssmHatStatus().discoveryComplete &&
           millis() - discoveryStarted < 10000) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    // What is left of the 600 ms the drive is held disabled at start-up
    // (initStepper). The HAT search and the display start ran during it.
    finishStepperDisableHold();

    // Initialize header bar task
    initHeaderBar();

    // Create OSSM instance for backward compatibility (BLE command handling)
    ossm = new OSSM();

    // The image's MD5 and SHA-256 come from NVS. On the first start of a new
    // image there are none yet: hashing stalls everything outside IRAM,
    // including the OSSM HAT readings homing stops on, so the communication
    // task hashes it after the boot homing run (hashNewImageAfterBootHoming)
    // and homing starts straight away (utils/firmware_md5.h).
    const bool imageHashesStored = loadStoredImageHashes();
    streaming::loadSavedPattern();

    // The production health boot record carries the image's SHA-256. It
    // registers its Wi-Fi hook before the communication task starts Wi-Fi;
    // on a new image's first start that task sends it after hashing.
    if (imageHashesStored) ossmHealthBoot();

    // Initialize state machine after global state is set up
    initStateMachine();

    // The board, display, and state machine initialized successfully. Confirm
    // the running image if a rollback-capable bootloader marked it pending.
    ossmConfirmRunningImage();

    // ialize LED for BLE and machine status indication
    ESP_LOGI("MAIN", "LED initialized for BLE and machine status indication");
    updateLEDForMachineStatus();  // Set initial LED state

    // // link functions to be called on events.
    button.attachClick([]() {
        if (stateMachine->is("savedPatterns.idle"_s))
            stateMachine->process_event(menu::WiredPatternChoice{});
        else
            stateMachine->process_event(ButtonPress{});
    });
    button.attachDoubleClick([]() {
        // Only the physical switch may start a loop without a BLE lease.
        if (stateMachine->is("streaming.idle"_s)) {
            streaming::toggleWiredPattern();
        } else {
            stateMachine->process_event(DoublePress{});
        }
    });
    button.attachLongPressStart(
        []() { stateMachine->process_event(LongPress{}); });

    xTaskCreatePinnedToCore(
        [](void *pvParameters) {
            while (true) {
                button.tick();
                encoderClick.update(button.isIdle());
                vTaskDelay(25 / portTICK_PERIOD_MS);
            }
        },
        "buttonTask", 4 * configMINIMAL_STACK_SIZE, nullptr,
        configMAX_PRIORITIES - 1, &Tasks::buttonTaskH, 0);

    // Communication must remain available while homing and in motor-power
    // error states. This also makes diagnostics and recovery possible when the
    // drive supply is intentionally disconnected.
    xTaskCreatePinnedToCore(
        [](void *pvParameters) {
            ESP_LOGD("MAIN", "Initializing communication services");
            hashNewImageAfterBootHoming();
            initNimble();
            initWM();
            // The wait for the boot homing run goes to a small task, so this
            // one's 24 KB stack is free while the machine homes. Held through
            // the wait, it left 23 KB of internal RAM during homing (17 KB
            // with an OSSM HAT), and a remote connecting in that window took
            // it down to 1.0 to 5.8 KB (Test Rigs, 2026-12-09): the window in
            // which the second homing pass could not create its task.
            if (xTaskCreatePinnedToCore(
                    [](void *) {
                        startPairingAfterBootHoming();
                        ESP_LOGW("MAIN", "Boot wait task: stack left=%u of %u",
                                 (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                                 (unsigned)bootWaitStackBytes);
                        vTaskDelete(nullptr);
                    },
                    "bootWait", bootWaitStackBytes, nullptr, 1, nullptr, 0) != pdPASS) {
                ESP_LOGW("MAIN", "Boot wait task did not start; waiting here");
                startPairingAfterBootHoming();
            }
            vTaskDelete(nullptr);
        },
        "initNimbleTask", 32 * configMINIMAL_STACK_SIZE, nullptr,
        configMAX_PRIORITIES - 1, nullptr, 0);
};

void __attribute__((weak)) loop() { vTaskDelete(nullptr); };
