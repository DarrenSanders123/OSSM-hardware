#include <atomic>
#include "pairing.h"

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>

#include <ArduinoJson.h>

#include "FirmwareProvenance.h"
#include "services/deviceIdentity.h"
#include "services/feedbackTiming.h"
#include "services/motorSafety.h"
#include "services/radHil.h"
#include "pairing_logic.h"
#include "tls_budget_logic.h"
#include "worker_start_retry.h"

#include "constants/Version.h"
#include "ossm/Events.h"
#include "ossm/pages/update.h"
#include "ossm/streaming/drawn_pattern.h"
#include "ossm/state/network.h"
#include "ossm/state/state.h"
#include "components/HeaderBar.h"
#include "services/communication/mqtt.h"
#include "services/display.h"
#include "ui.h"
#include "utils/firmware_md5.h"
#include "utils/https_client.hpp"
#include "utils/tls_session.hpp"

namespace sml = boost::sml;
using namespace sml;

// How often to ask the dashboard whether the code was claimed while the
// pairing page is open. MQTT stays paused for the whole page (TlsSession), so
// each poll has the same heap budget as the first request. 0 disables polling
// and the user exits the page by hand after claiming the code.
#ifndef OSSM_PAIRING_POLL_INTERVAL_MS
#define OSSM_PAIRING_POLL_INTERVAL_MS 10000
#endif

// Background pairing-status poll (started at boot, feeds isOssmPaired()).
#ifndef OSSM_PAIRING_STATUS_INTERVAL_MS
#define OSSM_PAIRING_STATUS_INTERVAL_MS 60000
#endif

// Starting each round's worker: the first round waits this long after boot
// asks for it, so the boot initializer has exited and its stack is free.
// Failed or deferred attempts retry after this delay, doubling up to the poll
// interval, until the worker starts or the device is paired another way.
#ifndef OSSM_PAIRING_STATUS_START_DELAY_MS
#define OSSM_PAIRING_STATUS_START_DELAY_MS 1000
#endif
#ifndef OSSM_PAIRING_STATUS_RETRY_MS
#define OSSM_PAIRING_STATUS_RETRY_MS 2000
#endif
// MQTT is brought up when the boot's first round is over. If that round has
// not even started its worker by this long after boot asked for it (no room,
// a foreground TLS job, a drawn pattern), MQTT stops waiting for it.
#ifndef OSSM_PAIRING_STATUS_FIRST_ROUND_WAIT_MS
#define OSSM_PAIRING_STATUS_FIRST_ROUND_WAIT_MS 15000
#endif
static_assert(OSSM_PAIRING_STATUS_START_DELAY_MS > 0 &&
                  OSSM_PAIRING_STATUS_RETRY_MS > 0 &&
                  OSSM_PAIRING_STATUS_RETRY_MS <= OSSM_PAIRING_STATUS_INTERVAL_MS,
              "pairing-status worker start delays must be positive and capped");

namespace pages {

// The dashboard's last answer. It is kept across restarts (NVS namespace
// "pairing"), because asking costs a TLS handshake that internal RAM can
// hold only in a short window after boot, and not at all on some machines
// (with an OSSM HAT fitted the round was skipped on every look, Test Rig,
// 2026-12-09). The pairing page and every round that gets an answer update
// it.
static volatile bool paired = false;
// The dashboard answered on this boot (a round or the pairing page).
static std::atomic<bool> pairedConfirmed{false};

static void rememberPaired(bool value) {
    paired = value;
    networkStatus.isPaired = value;
    pairedConfirmed = true;
    Preferences prefs;
    if (!prefs.begin("pairing", false)) return;
    if (prefs.getBool("paired", false) != value) prefs.putBool("paired", value);
    prefs.end();
}

static void loadStoredPaired() {
    Preferences prefs;
    if (!prefs.begin("pairing", false)) return;
    const bool stored = prefs.getBool("paired", false);
    prefs.end();
    if (!stored) return;
    paired = true;
    networkStatus.isPaired = true;
    ESP_LOGW("PAIRING", "Pairing status: paired, from the last answer stored");
}

static HttpsHeaders provenanceHeaders() {
    HttpsHeaders headers;
    headers.emplace_back("X-RAD-Firmware-Provenance-Capability", String("1"));
    const auto token = firmware::provenance::currentToken();
    if (!token.empty()) {
        headers.emplace_back("X-RAD-Firmware-Provenance", String(token.c_str()));
        headers.emplace_back("X-RAD-Firmware-Provenance-ID",
                             String(firmware::provenance::currentTokenId().c_str()));
        headers.emplace_back("X-RAD-Firmware-Image-SHA256",
                             String(firmware::provenance::currentImageSha256().c_str()));
    }
    return headers;
}

// POST /api/ossm/auth. Caller holds a TlsSession. Returns the HTTP status
// (0 on transport failure, error filled). Updates `paired`; updates
// networkStatus.pairingCode when asked. Sends this OSSM's secret
// (services/deviceIdentity.h), and stores the broker login of its own that a
// dashboard which knows the secret answers with; MQTT signs in with it from
// its next start.
static int requestDeviceAuth(bool updatePairingCode, String &error) {
    JsonDocument doc;
    doc["mac"] = WiFi.macAddress();
    doc["chip"] = String((uint32_t)ESP.getEfuseMac(), HEX);
    doc["md5"] = sketchMd5();
    doc["device"] = "OSSM";
    doc["version"] = VERSION;
    const String secret = deviceSecret();
    if (!secret.isEmpty()) doc["secret"] = secret;
    String body;
    serializeJson(doc, body);

    const HttpsHeaders headers = provenanceHeaders();
    const String url = String(RAD_SERVER) + "/api/ossm/auth";
    int status = 0;
    String payload;
    if (!httpsPostJson(url, body, status, payload, error, 30000, &headers)) {
        return 0;
    }
    if (status != 200) return status;

    JsonDocument response;
    if (deserializeJson(response, payload) != DeserializationError::Ok) {
        error = "invalid auth response";
        return 0;
    }
    const char *pairingCode = response["pairingCode"].as<const char *>();
    if (updatePairingCode && !pairing_logic::isValidPairingCode(pairingCode)) {
        error = "invalid pairing code";
        return 0;
    }
    rememberPaired(response["isPaired"].as<bool>());
    const JsonObjectConst login = response["mqtt"].as<JsonObjectConst>();
    if (!login.isNull()) {
        offerBrokerLogin(login["username"] | "", login["password"] | "");
    }
    if (updatePairingCode) {
        networkStatus.pairingCode = pairingCode;
    }
    return status;
}

// The pairing page's claim on the screen, taken when the page is entered.
// Its task draws after network calls that can outlast the page: by then the
// menu may own the screen, and must keep it.
static std::atomic<uint32_t> pairingScreen{0};

static void drawPairingScreen() {
    if (xSemaphoreTake(displayMutex, 200) != pdTRUE) {
        return;
    }
    if (!ownsScreen(pairingScreen.load())) {
        xSemaphoreGive(displayMutex);
        return;
    }
    showHeaderIcons = false;

    String qrUrl = String(RAD_SERVER) + "?ossm=" + networkStatus.pairingCode;
    ESP_LOGD("PAIRING", "QR URL: %s (len=%d)", qrUrl.c_str(), qrUrl.length());

    ui::TextPage page = ui::pages::pairingPage;
    page.subtitle = networkStatus.pairingCode.c_str();
    page.qrUrl = qrUrl.c_str();
    ui::drawTextPage(display.getU8g2(), page);

    refreshPage(true, true);
    xSemaphoreGive(displayMutex);
}

static bool onPairingPage() {
    return stateMachine->is("pairing"_s) || stateMachine->is("pairing.idle"_s);
}

static void failPairing(const char *code, const String &detail) {
    ESP_LOGW("PAIRING", "Pairing failed (%s): %s", code, detail.c_str());
    networkStatus.error = code;
    stateMachine->process_event(Error{});
}

// The pairing page's task stack. A page that reached its claim code used
// 4,428 and 5,132 bytes of it, and one whose handshake failed 5,116 and 5,260
// (Test Rig Thailand, 2026-12-09, "Pairing task: stack left" below). It was
// 15,360 bytes: with that, a production build with an OSSM HAT began its
// check with 34.2 and 37.5 KB and was left with 2.1 and 2.8 KB at the
// handshake's peak. These 6 KB are that margin.
#ifndef OSSM_PAIRING_PAGE_STACK_BYTES
#define OSSM_PAIRING_PAGE_STACK_BYTES (12 * configMINIMAL_STACK_SIZE)
#endif
static constexpr uint32_t pairingPageStackBytes = OSSM_PAIRING_PAGE_STACK_BYTES;

// Registers this OSSM with the dashboard and shows the claim code. Runs in
// its own task: the TLS handshake needs more stack than the button task has.
// The whole page holds one TlsSession so MQTT cannot steal the heap between
// the auth call and the is-paired polls.
static void runPairing() {
    // First, before any return: it owns the MQTT pause checkPairing took.
    TlsSession tls("pairing", true, OSSM_TLS_MIN_FREE_PAIRING_PAGE);
    networkStatus.clearError();
    networkStatus.clearPairing();

    if (xSemaphoreTake(displayMutex, 200) == pdTRUE) {
        if (ownsScreen(pairingScreen.load())) {
            showHeaderIcons = false;
            ui::drawTextPage(display.getU8g2(), ui::pages::pairingConnectingPage);
            flushDisplay();
        }
        xSemaphoreGive(displayMutex);
    }

    if (WiFi.status() != WL_CONNECTED) {
        failPairing("wifi", "Wi-Fi is disconnected");
        return;
    }

    if (!tls.ok()) {
        failPairing("low-memory", tls.error());
        return;
    }

    String error;
    const int status = requestDeviceAuth(true, error);
    if (status != 200) {
        failPairing("pairing-failed",
                    error.isEmpty() ? "HTTP " + String(status) : error);
        return;
    }
    ESP_LOGD("PAIRING", "Auth response: code=%s isPaired=%d",
             networkStatus.pairingCode.c_str(), networkStatus.isPaired);

    if (networkStatus.isPaired) {
        stateMachine->process_event(Done{});
        return;
    }

    drawPairingScreen();

#if OSSM_PAIRING_POLL_INTERVAL_MS > 0
    JsonDocument pollDoc;
    pollDoc["macAddress"] = WiFi.macAddress();
    // Once the dashboard holds this OSSM's secret it answers only polls that
    // carry it.
    const String pollSecret = deviceSecret();
    if (!pollSecret.isEmpty()) pollDoc["secret"] = pollSecret;
    String pollBody;
    serializeJson(pollDoc, pollBody);
    const String pollUrl = String(RAD_SERVER) + "/api/ossm/is-paired";

    while (onPairingPage()) {
        // Sleep in slices so leaving the page ends the task promptly.
        for (int waited = 0; waited < OSSM_PAIRING_POLL_INTERVAL_MS && onPairingPage();
             waited += 250) {
            vTaskDelay(pdMS_TO_TICKS(250));
        }
        if (!onPairingPage()) break;

        // The page's floor was checked before its first handshake only, and
        // every poll is a handshake of its own. A remote that connects while
        // the page is open takes RAM the first one had, so look again before
        // each poll and wait for the next one when it does not fit.
        const size_t pollFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        const size_t pollLargest =
            heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (tls_budget::check(pollFree, pollLargest, true, OSSM_TLS_MIN_LARGEST_BLOCK,
                              OSSM_TLS_MIN_FREE_IN_WORKER, OSSM_TLS_MIN_FREE_PAIRING_PAGE) !=
            tls_budget::Verdict::Ok) {
            ESP_LOGW("PAIRING", "is-paired poll skipped: internal free=%u largest=%u, needs %u",
                     (unsigned)pollFree, (unsigned)pollLargest,
                     (unsigned)OSSM_TLS_MIN_FREE_PAIRING_PAGE);
            continue;
        }

        String pollPayload;
        String pollError;
        int pollStatus = 0;
        const bool sent =
            httpsPostJson(pollUrl, pollBody, pollStatus, pollPayload, pollError);
        ESP_LOGI("PAIRING", "is-paired poll: sent=%d status=%d %s", sent,
                 pollStatus, pollError.c_str());
        // 200 = paired, 418 = not yet; anything else is retried next round.
        if (sent && pollStatus == 200 && onPairingPage()) {
            rememberPaired(true);
            stateMachine->process_event(Done{});
            break;
        }
    }
#endif
}

static void pairingTask(void *pvParameters) {
    runPairing();  // TlsSession restores MQTT when this returns
    ESP_LOGW("PAIRING", "Pairing task: stack left=%u of %u",
             (unsigned)uxTaskGetStackHighWaterMark(nullptr),
             (unsigned)pairingPageStackBytes);
    vTaskDelete(nullptr);
}

void checkPairing() {
    ESP_LOGI("PAIRING", "checkPairing action triggered");
    pairingScreen = claimScreen();
    pauseMqttForTls();  // frees MQTT's TLS buffers so the task stack fits
    if (xTaskCreatePinnedToCore(pairingTask, "pairingTask",
                                pairingPageStackBytes, nullptr, 1,
                                nullptr, 0) != pdPASS) {
        resumeMqttAfterTls();
        failPairing("low-memory", "could not create pairing task");
    }
}

// Background poll: asks the dashboard once a minute whether this OSSM is
// paired, until it is (after that the timer still ticks once a minute and
// starts nothing, so the rounds resume if the pairing page learns that the
// dashboard has unpaired this OSSM). Each round runs in its own short-lived task, so the
// stack is held only while a round works, not across the minute in
// between (holding it for a whole unpaired boot left too little internal RAM
// for other TLS work alongside MQTT and BLE). A one-shot esp_timer starts
// every round: its callbacks run in the long-lived esp_timer task, which
// outlives the boot initializer and can re-arm the timer when a creation
// fails. A round never pauses MQTT; when the heap cannot take a TLS handshake
// alongside MQTT and BLE it skips the request instead of failing (the pairing
// page, which does pause MQTT, also sets `paired`). Exactly one of the armed
// timer or a running round owns the schedule at any time.
//
// Internal RAM cannot hold a round (its worker stack plus a handshake that
// peaks near 37 KB) beside the MQTT client, so the boot runs them in order:
// this check first, and MQTT's client is created when the first round is
// over (settleFirstRound). A round that does not fit is skipped before its
// worker is created. On 1.0.77 the client existed first, the round started
// with 16 KB free, failed in 15 of 16 boots and took internal RAM down to a
// few hundred bytes each time; one such boot crashed (Test Rig, 2026-12-08).
// The worker's stack. A round used 4,716 to 4,764 bytes of it (six boots on
// the Test Rig, 2026-12-09, "worker stack left" below); storing a changed
// answer in NVS adds a flash write on top. It was 15,360 bytes, and those
// 6 KB decide whether a round fits at all.
#ifndef OSSM_PAIRING_STATUS_STACK_BYTES
#define OSSM_PAIRING_STATUS_STACK_BYTES (12 * configMINIMAL_STACK_SIZE)
#endif
static constexpr uint32_t pairingStatusStackBytes = OSSM_PAIRING_STATUS_STACK_BYTES;
static esp_timer_handle_t pairingStatusTimer = nullptr;
static worker_start_retry::Backoff pairingStatusBackoff(OSSM_PAIRING_STATUS_RETRY_MS,
                                                        OSSM_PAIRING_STATUS_INTERVAL_MS);
static uint32_t pairingStatusRounds = 0;
// The boot's first round is over (or will not run): see
// pairingStatusFirstRoundSettled().
static std::atomic<bool> firstRoundSettled{false};
static std::atomic<bool> roundRunning{false};
static esp_timer_handle_t firstRoundCapTimer = nullptr;

// The boot's first round is over, was skipped, or is no longer waited for:
// MQTT may come up. Once per boot.
static void settleFirstRound() {
    if (firstRoundSettled.exchange(true)) return;
    requestMqttStart();
}

static void schedulePairingStatusRound(uint32_t delayMs) {
    if (pairingStatusTimer == nullptr ||
        esp_timer_start_once(pairingStatusTimer, static_cast<uint64_t>(delayMs) * 1000) !=
            ESP_OK) {
        ESP_LOGE("PAIRING", "Pairing status round %u: could not schedule it",
                 (unsigned)(pairingStatusRounds + 1));
    }
}

static void runPairingStatusRound() {
    // Once-a-minute memory trend: the number that decides whether any
    // TLS job can run, next to the BLE central count that drives it.
    ESP_LOGW("MEM", "idle: internal free=%u largest=%u bleCentrals=%u mqtt=%d",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL |
                                                        MALLOC_CAP_8BIT),
             (unsigned)(NimBLEDevice::getServer() != nullptr
                            ? NimBLEDevice::getServer()->getConnectedCount()
                            : 0),
             mqttConnected ? 1 : 0);
    if (WiFi.status() != WL_CONNECTED) return;

    TlsSession budget("pairing-status", /*pauseMqtt=*/false);
    if (!budget.ok()) {
        ESP_LOGW("PAIRING", "Pairing status check skipped: %s", budget.error().c_str());
        return;
    }
    String error;
    const int status = requestDeviceAuth(false, error);
    if (status != 200) {
        ESP_LOGW("PAIRING", "Pairing status check failed: HTTP %d %s", status,
                 error.c_str());
    } else {
        ESP_LOGI("PAIRING", "Pairing status: isPaired=%d", paired);
    }
}

static void pairingStatusTask(void *pvParameters) {
    runPairingStatusRound();  // its TLS session and strings are released here
    radHilTlsJob(false);
    ESP_LOGW("PAIRING", "Pairing status round: worker stack left=%u of %u",
             (unsigned)uxTaskGetStackHighWaterMark(nullptr), (unsigned)pairingStatusStackBytes);
    // Always: once paired, the timer only checks that it still is.
    schedulePairingStatusRound(OSSM_PAIRING_STATUS_INTERVAL_MS);
    roundRunning = false;
    settleFirstRound();
    vTaskDelete(nullptr);
}

bool isOssmPaired() { return paired; }

bool pairingStatusFirstRoundSettled() { return firstRoundSettled.load(); }

static void startPairingStatusRound(void *) {
    using worker_start_retry::Decision;
    const unsigned round = pairingStatusRounds + 1;
    const bool tlsJob = mqttPausedForTls();
    // A homing run needs its own task stacks while it runs: a round that took
    // internal RAM down while the machine homed again left the second homing
    // pass unable to start, and the machine on its error page (Test Rig
    // Thailand, 2026-12-09).
    const bool homing = motorHomingSessionActive();
    // MQTT asked for, no session yet: its handshake is about to take the
    // heap, or is taking it. The heap readings below cannot see that coming
    // (the 15 s cap below starts MQTT a few milliseconds before the fourth
    // look of a boot), so the round waits for the session.
    const bool brokerConnecting = mqttStartingUp();
    const Decision decision = worker_start_retry::decide(
        worker_start_retry::answerKnown(paired, pairedConfirmed.load(),
                                        firstRoundSettled.load()),
        tlsJob, streaming::drawnPatternBusy() || homing || brokerConnecting);
    if (decision == Decision::NotNeeded) {
        // Keep looking once a minute: the pairing page can learn that the
        // dashboard has unpaired this OSSM, and the rounds then have to
        // start again. Dropping the schedule here left them stopped until
        // the next restart.
        static bool logged = false;
        if (!logged) {
            logged = true;
            ESP_LOGI("PAIRING", "Pairing status round %u not needed: already paired", round);
        }
        settleFirstRound();
        schedulePairingStatusRound(OSSM_PAIRING_STATUS_INTERVAL_MS);
        return;
    }
    if (decision == Decision::Defer) {
        // A foreground TLS job (pairing page, update) paused MQTT and needs
        // the heap itself, the machine is homing, or a drawn pattern is
        // playing: take nothing.
        const uint32_t delayMs = pairingStatusBackoff.nextDelayMs();
        ESP_LOGI("PAIRING", "Pairing status round %u deferred: %s; retry in %u ms", round,
                 tlsJob ? "a TLS job has MQTT paused"
                        : homing ? "the machine is homing"
                                 : brokerConnecting ? "MQTT is connecting"
                                                    : "a drawn pattern is playing",
                 (unsigned)delayMs);
        schedulePairingStatusRound(delayMs);
        return;
    }

    const size_t freeBefore = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t largestBefore =
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!tls_budget::workerFits(freeBefore, largestBefore, pairingStatusStackBytes,
                                OSSM_TLS_MIN_FREE_BACKGROUND)) {
        // No room for the worker and its handshake (a remote is connected,
        // or MQTT is up): take nothing. While MQTT still waits for the first
        // round, look again soon; after that, once a minute.
        const uint32_t delayMs = firstRoundSettled.load()
                                     ? OSSM_PAIRING_STATUS_INTERVAL_MS
                                     : pairingStatusBackoff.nextDelayMs();
        ESP_LOGW("PAIRING",
                 "Pairing status round %u skipped: internal free=%u largest=%u, needs "
                 "%u for its worker and %u more; next look in %u ms",
                 round, (unsigned)freeBefore, (unsigned)largestBefore,
                 (unsigned)pairingStatusStackBytes, (unsigned)OSSM_TLS_MIN_FREE_BACKGROUND,
                 (unsigned)delayMs);
        schedulePairingStatusRound(delayMs);
        return;
    }

    const uint32_t attempt = pairingStatusBackoff.beginAttempt();
    feedbackTimingMilestone(feedback_timing::Milestone::PairingRound);
    // The staging observer's internet probe stands aside from here until the
    // worker has released its TLS session.
    radHilTlsJob(true);
    roundRunning = true;
    if (xTaskCreatePinnedToCore(pairingStatusTask, "pairingStatusTask",
                                pairingStatusStackBytes, nullptr, 1, nullptr,
                                0) == pdPASS) {
        pairingStatusRounds = round;
        pairingStatusBackoff.started();
        ESP_LOGI("PAIRING",
                 "Pairing status round %u: worker started on attempt %u: stack=%u "
                 "internal free=%u largest=%u before, free=%u largest=%u after",
                 round, (unsigned)attempt, (unsigned)pairingStatusStackBytes,
                 (unsigned)freeBefore, (unsigned)largestBefore,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL |
                                                            MALLOC_CAP_8BIT));
        return;
    }

    roundRunning = false;
    radHilTlsJob(false);
    const uint32_t delayMs = pairingStatusBackoff.nextDelayMs();
    ESP_LOGW("PAIRING",
             "Pairing status round %u: attempt %u could not create its task: "
             "stack=%u internal free=%u largest=%u; retry in %u ms",
             round, (unsigned)attempt, (unsigned)pairingStatusStackBytes,
             (unsigned)freeBefore, (unsigned)largestBefore, (unsigned)delayMs);
    schedulePairingStatusRound(delayMs);
}

void startPairingStatusCheck() {
    if (pairingStatusTimer != nullptr) return;  // already scheduled
    loadStoredPaired();
    // Read here, on the boot task, so the MQTT service never reads NVS.
    loadDeviceIdentity();

    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = startPairingStatusRound;
    timerArgs.dispatch_method = ESP_TIMER_TASK;
    timerArgs.name = "pairingStatus";
    if (esp_timer_create(&timerArgs, &pairingStatusTimer) != ESP_OK) {
        pairingStatusTimer = nullptr;
        ESP_LOGE("PAIRING", "Pairing status check: no timer, trying one round now");
        startPairingStatusRound(nullptr);
        // Without a timer nothing retries a round that could not start.
        if (pairingStatusRounds == 0) settleFirstRound();
        return;
    }
    // MQTT waits for the first round, but not for ever: a round whose worker
    // has not started by then is no longer waited for (a running one always
    // ends, and settles when it does).
    esp_timer_create_args_t capArgs = {};
    capArgs.callback = [](void *) {
        if (!roundRunning.load()) settleFirstRound();
    };
    capArgs.dispatch_method = ESP_TIMER_TASK;
    capArgs.name = "pairingFirstCap";
    if (esp_timer_create(&capArgs, &firstRoundCapTimer) != ESP_OK ||
        esp_timer_start_once(firstRoundCapTimer,
                             static_cast<uint64_t>(OSSM_PAIRING_STATUS_FIRST_ROUND_WAIT_MS) *
                                 1000) != ESP_OK) {
        settleFirstRound();  // no cap possible: do not make MQTT wait
    }
    schedulePairingStatusRound(OSSM_PAIRING_STATUS_START_DELAY_MS);
}

void drawPairingSuccess() {
    showHeaderIcons = true;

    if (!beginPage()) {
        return;
    }

    ui::drawTextPage(display.getU8g2(), ui::pages::pairingSuccessPage);

    endPage();
}

void drawPairingFailed() {
    showHeaderIcons = true;

    if (!beginPage()) {
        return;
    }

    ui::TextPage page = ui::pages::pairingFailedPage;
    page.subtitle = networkErrorReason(networkStatus.error);
    ui::drawTextPage(display.getU8g2(), page);

    endPage();
}

}  // namespace pages
