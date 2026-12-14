#include "services/fleet/fleet.h"
#include "mqtt.h"

#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <mutex>
#include <utils/getEfuseMac.h>
#include <utils/random.h>
#include "FirmwareProvenance.h"
#include "broker_identity.h"
#include "utils/firmware_md5.h"
#include "constants/Version.h"
#include "ossm/pages/pairing.h"
#include "ossm/streaming/drawn_pattern.h"
#include "services/feedbackTiming.h"
#include "services/deviceIdentity.h"
#include "services/ossmHealth.h"
#include "tls_budget_logic.h"

// Define the global variables here
bool mqttConnected = false;
esp_mqtt_client_handle_t mqttClient = nullptr;
String sessionId = "";

// certificate
#ifdef VERSIONDEV
static const char* root_ca = nullptr;
#else
static const char* root_ca =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh\n"
    "MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3\n"
    "d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH\n"
    "MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT\n"
    "MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j\n"
    "b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG\n"
    "9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI\n"
    "2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx\n"
    "1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ\n"
    "q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz\n"
    "tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ\n"
    "vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP\n"
    "BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV\n"
    "5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY\n"
    "1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4\n"
    "NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG\n"
    "Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91\n"
    "8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe\n"
    "pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl\n"
    "MrY=\n"
    "-----END CERTIFICATE-----";
#endif

// True from the broker's CONNECT acknowledgement until the session drops or
// the client is stopped. Separate from mqttConnected, which the health
// records read and which a stop has never cleared.
static std::atomic<bool> sessionUp{false};
static std::atomic<bool> initWanted{false};
// The client has no session and sits waiting (automatic reconnects are off,
// see OSSM_MQTT_MIN_FREE_START). Set in the client's task when a session or
// an attempt ends, cleared when an attempt begins.
static std::atomic<bool> reconnectDue{false};
// When the attempt in progress began, and whether it is being held back for
// a drawn pattern (event_before_connect_handler).
static std::atomic<uint32_t> attemptBeganMs{0};
static std::atomic<bool> attemptHeld{false};
static void lookAtReconnectSoon();

// Which login the client is configured with (services/deviceIdentity.h):
// this OSSM's own broker login, used as its client id and in its topic
// ossm/<login>, or the build's login with ossm/<MAC>. Written only while the
// client is stopped (initMQTT, applyIdentityLocked); publishers read the
// topic through mqttTopic().
static std::mutex topicLock;
static char activeIdentity[broker_identity::kLoginChars + 1] = {};  // topicLock
static std::atomic<bool> activeOwn{false};
static uint32_t activeGeneration = 0;  // clientLock
// Refusals of the own login in a row (broker_identity::refusalsAfter).
// Written by the client's task, and reset under clientLock while the client
// is stopped.
static std::atomic<uint8_t> ownRefusals{0};

static void setActiveIdentity(const char *identity, bool own) {
    std::lock_guard<std::mutex> lock(topicLock);
    strncpy(activeIdentity, identity, sizeof activeIdentity - 1);
    activeIdentity[sizeof activeIdentity - 1] = '\0';
    activeOwn = own;
}

String mqttTopic() {
    std::lock_guard<std::mutex> lock(topicLock);
    if (activeIdentity[0] == '\0') return "ossm/" + getMacAddress();
    return String("ossm/") + activeIdentity;
}

void event_connected_handler(void* handler_args, esp_event_base_t base,
                             int32_t event_id, void* event_data) {
    ESP_LOGD("MQTT", "Connected to MQTT broker");
    mqttConnected = true;
    sessionUp = true;
    // What the handshake cost: the lowest internal RAM seen on this boot.
    ESP_LOGW("MQTT", "MQTT connected: internal free=%u lowest ever=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    feedbackTimingMilestone(feedback_timing::Milestone::MqttConnected);
    ossmHealthMqttConnected(MQTT_SERVER);
    const auto token = firmware::provenance::currentToken();
    JsonDocument document;
    document["provenanceCapability"] = 1;
    document["provenance"] = token;
    document["provenanceId"] = firmware::provenance::currentTokenId();
    document["imageSha256"] = runningImageSha256Hex();
    document["track"] = FIRMWARE_TRACK;
    document["version"] = VERSION;
    document["buildSha"] = FIRMWARE_BUILD_SHA;
    String payload;
    serializeJson(document, payload);
    const String topic = mqttTopic() + "/firmware";
    esp_mqtt_client_publish(mqttClient, topic.c_str(), payload.c_str(),
                            payload.length(), 1, true);

    const bool own = activeOwn.load();
    ownRefusals = broker_identity::refusalsAfter(ownRefusals.load(), own, true, 0);
    static int8_t loggedOwn = -1;
    if (loggedOwn != (own ? 1 : 0)) {
        loggedOwn = own ? 1 : 0;
        ESP_LOGW("MQTT", "MQTT session signed in with %s",
                 own ? "this OSSM's own broker login" : "the build's broker login");
    }
}

// A broker that answers CONNECT with a refusal. Only refusals of the login
// itself count, and only while the OSSM's own login is in use: after
// broker_identity::kRefusalsBeforeBuildLogin of them in a row the next start
// goes back to the build's login for the rest of this boot (a login handed
// out before the broker knew it must not keep the OSSM off the broker).
void event_error_handler(void* handler_args, esp_event_base_t base, int32_t event_id,
                         void* event_data) {
    const auto event = static_cast<esp_mqtt_event_handle_t>(event_data);
    if (event == nullptr || event->error_handle == nullptr ||
        event->error_handle->error_type != MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
        return;
    }
    const int code = event->error_handle->connect_return_code;
    const bool own = activeOwn.load();
    const uint8_t before = ownRefusals.load();
    const uint8_t after = broker_identity::refusalsAfter(before, own, false, code);
    ownRefusals = after;
    ESP_LOGW("MQTT", "Broker refused %s (CONNACK %d)",
             own ? "this OSSM's own broker login" : "the build's broker login", code);
    if (own && !broker_identity::useOwnLogin(true, after) &&
        broker_identity::useOwnLogin(true, before)) {
        ESP_LOGW("MQTT", "Own broker login refused %u times in a row; the build's login is used "
                 "until a new login arrives or the OSSM restarts",
                 (unsigned)after);
    }
}

void event_disconnected_handler(void* handler_args, esp_event_base_t base,
                                int32_t event_id, void* event_data) {
    ESP_LOGD("MQTT", "Disconnected from MQTT broker");
    mqttConnected = false;
    sessionUp = false;
    reconnectDue = true;
    lookAtReconnectSoon();
}

// The client's task has a 6 KB stack in internal RAM. When a remote connects
// while the OSSM boots, that stack did not fit at the moment MQTT was started
// in 8 of 10 boots on the Test Rig (2026-12-09, "Error create mqtt task"), and
// nothing tried again: MQTT stayed down until the next restart. Starts
// therefore go through here, and one that fails is tried again by a timer.
#ifndef OSSM_MQTT_START_RETRY_MS
#define OSSM_MQTT_START_RETRY_MS 5000
#endif
// From the client being created to its start: long enough for the idle task
// to free the init task's stack.
#ifndef OSSM_MQTT_AFTER_INIT_MS
#define OSSM_MQTT_AFTER_INIT_MS 250
#endif

// Internal RAM the broker's handshake must find before it is attempted.
// Measured from the check (client created, its task not yet) to the session
// being up, the start took 27.7 to 30.4 KB with no remote on both test rigs
// and 28.2 to 31.6 KB with a RADR linked, once 33.7 KB (2026-12-09, staging
// builds): begun with 32 to 35 KB at that point it left 1.6 to 3.5 KB, and
// 384 bytes with the RADR driving Stroke Engine. So there are two budgets.
// With a central linked: 38 KB, which leaves 5 KB at the worst measured cost.
// A staging build with an OSSM HAT and a RADR linked has 37 KB at the check
// while Stroke Engine is open and 43 KB in the menu, so its MQTT waits for
// the menu. With a 36 KB budget it went ahead in Stroke Engine and was left
// with 3.3 to 8.7 KB (Test Rig Thailand, 7 boots).
// With none: 32.5 KB. That machine has 38.8 KB at the check after boot, and
// 33.9 KB once a remote has played Stroke Engine and gone (the first play
// leaves its motion task and patterns behind); a start from 38.5 KB there
// kept more than 9.8 KB free, so it costs at most 28.6 KB and one from the
// budget leaves 4.7 KB. With one budget of 35 KB MQTT never came back on
// that machine after a play session (3 of 3). Below the budget the attempt
// is not made and the firmware looks again (OSSM_MQTT_START_RETRY_MS).
//
// A lost session is not reconnected in place. The client's own automatic
// reconnect is off: it tried every 10 s whatever was free. Asking the waiting
// client to reconnect when RAM allowed did not work either: a client that
// waits keeps its 6 KB task and about 4 KB more, so the same machine has
// 26.3 to 27.3 KB there, too little for a handshake to leave a margin, and
// MQTT never came back (Test Rig Thailand, 2026-12-09). The waiting client
// is stopped instead, which returns that memory, and started again through
// the same check as the first start (mqttRestartTask).
#ifndef OSSM_MQTT_MIN_FREE_START
#define OSSM_MQTT_MIN_FREE_START (32 * 1024 + 512)
#endif
#ifndef OSSM_MQTT_MIN_FREE_START_LINKED
#define OSSM_MQTT_MIN_FREE_START_LINKED (38 * 1024)
#endif
// From a lost session, or a failed attempt, to the look that restarts the
// client: the spacing the client's own reconnect timer had.
#ifndef OSSM_MQTT_RECONNECT_MS
#define OSSM_MQTT_RECONNECT_MS 10000
#endif
// Between the two looks that must both find room (tls_budget::Settled).
#ifndef OSSM_MQTT_SETTLE_MS
#define OSSM_MQTT_SETTLE_MS 3000
#endif
// No attempt lasts this long: the transport gives up after 10 s.
#ifndef OSSM_MQTT_LONGEST_ATTEMPT_MS
#define OSSM_MQTT_LONGEST_ATTEMPT_MS 60000
#endif
// A client without a session is looked at this often even when no event
// asked for it: the event that reports a failed attempt is itself a small
// allocation, and one that was lost would leave the client waiting for ever.
#ifndef OSSM_MQTT_IDLE_LOOK_MS
#define OSSM_MQTT_IDLE_LOOK_MS 30000
#endif
#ifndef OSSM_MQTT_MIN_LARGEST_BLOCK
#define OSSM_MQTT_MIN_LARGEST_BLOCK (8 * 1024)
#endif

static std::mutex clientLock;
static int pauseCount = 0;          // clientLock
static bool clientRunning = false;  // clientLock: started and not stopped since
static bool startDue = false;       // clientLock: should run, its task did not fit
static tls_budget::Settled roomSettled;  // clientLock
static std::atomic<bool> initRunning{false};
static std::atomic<bool> restartRunning{false};
static std::atomic<bool> centralLinked{false};

void mqttCentralLinked(bool linked) { centralLinked = linked; }
static esp_timer_handle_t serviceTimer = nullptr;

// Whether a broker handshake fits now. Says so once when it does not, and
// once when it does again: a wait can last as long as a remote is connected.
static bool brokerFitsNow(size_t minFree, const char *what, bool say = true) {
    static std::atomic<bool> waiting{false};
    const size_t freeNow = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t largest =
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const bool fits =
        tls_budget::brokerFits(freeNow, largest, minFree, OSSM_MQTT_MIN_LARGEST_BLOCK);
    if (!say) return fits;
    if (fits == waiting.exchange(!fits)) {
        ESP_LOGW("MQTT", "MQTT %s %s: internal free=%u largest=%u, needs %u", what,
                 fits ? "goes ahead" : "waits for internal RAM", (unsigned)freeNow,
                 (unsigned)largest, (unsigned)minFree);
    }
    return fits;
}

static void armService(uint32_t delayMs) {
    if (serviceTimer == nullptr) return;
    esp_timer_stop(serviceTimer);  // an armed timer is simply moved
    esp_timer_start_once(serviceTimer, static_cast<uint64_t>(delayMs) * 1000);
}

static void lookAtReconnectSoon() { armService(OSSM_MQTT_RECONNECT_MS); }

static const char lastWill[] = "{\"state\": \"disconnected\"}";

// The client's whole configuration for one identity. esp_mqtt_set_config
// puts every field it is not given back to its default (automatic reconnect
// included), so a change of login passes all of them again. The strings are
// copied by the client.
static esp_mqtt_client_config_t clientConfig(const char *identity, const char *username,
                                             const char *password, const char *willTopic) {
    esp_mqtt_client_config_t mqtt_cfg = {
        .uri = MQTT_SERVER,
        .port = MQTT_PORT,
        .client_id = identity,
        .username = username,
        .password = password,
        .lwt_topic = willTopic,
        .lwt_msg = lastWill,
        .lwt_qos = 2,
        .lwt_retain = true,
        .keepalive = 15,
        // A lost session is restarted by mqttService, when the handshake fits.
        .disable_auto_reconnect = true,
        .buffer_size = 1024,
        .cert_pem = root_ca,
        // Only how often a waiting client looks up (half of this), so that
        // a stop does not wait 5 s for it.
        .reconnect_timeout_ms = 1000};
    return mqtt_cfg;
}

// What the next connection signs in with: the OSSM's own login unless the
// broker has refused it this boot (broker_identity::useOwnLogin).
struct IdentityStep {
    bool initialize;  // create the client (initMQTT) rather than reconfigure it
    bool newLogin;    // a different login was stored since the client was configured
    esp_mqtt_client_handle_t client;
    bool changed;
    bool ok;
};

static void configureForLogin(const BrokerLogin *login, void *context) {
    auto *step = static_cast<IdentityStep *>(context);
    const bool own = broker_identity::useOwnLogin(login != nullptr, ownRefusals.load());
    if (!step->initialize && !(own && step->newLogin) && own == activeOwn.load()) {
        std::lock_guard<std::mutex> lock(topicLock);
        if (!own || strcmp(activeIdentity, login->username) == 0) return;  // as configured
    }
    const String mac = own ? String() : getMacAddress();
    const char *identity = own ? login->username : mac.c_str();
    char willTopic[sizeof "ossm/" + broker_identity::kLoginChars];
    snprintf(willTopic, sizeof willTopic, "ossm/%s", identity);
    const esp_mqtt_client_config_t config =
        clientConfig(identity, own ? login->username : MQTT_USERNAME,
                     own ? login->password : MQTT_PASSWORD, willTopic);
    step->changed = true;
    if (step->initialize) {
        step->client = esp_mqtt_client_init(&config);
        step->ok = step->client != nullptr;
    } else {
        step->ok = esp_mqtt_set_config(mqttClient, &config) == ESP_OK;
    }
    if (step->ok) setActiveIdentity(identity, own);
}

// Brings the stopped client's login up to date before a start: a new login
// from the dashboard, or the build's login after the own one was refused.
// Runs once the start's RAM check has passed, because a failed
// esp_mqtt_set_config discards the client's whole configuration. Its frame
// stays small (the login is not copied): it can run on the esp_timer task.
static bool __attribute__((noinline)) applyIdentityLocked(bool &changed) {
    const uint32_t generation = brokerLoginGeneration();
    const bool newLogin = generation != activeGeneration;
    if (newLogin) {
        activeGeneration = generation;
        ownRefusals = 0;  // a new login is tried afresh
    }
    IdentityStep step{false, newLogin, nullptr, false, true};
    withBrokerLogin(configureForLogin, &step);
    changed = step.changed;
    return step.ok;
}

static void tryStartLocked() {
    if (mqttClient == nullptr || clientRunning || pauseCount > 0) return;
    if (WiFi.status() != WL_CONNECTED) {
        // No network, no broker: a client started now only fails its name
        // lookup and is stopped and started again every 14 s (38 times in
        // 8.7 minutes on a machine that had lost Wi-Fi). Look again later.
        roomSettled.forget();
        startDue = true;
        mqttConnected = false;
        armService(OSSM_MQTT_START_RETRY_MS);
        return;
    }
    const bool fits = brokerFitsNow(
        tls_budget::brokerBudget(centralLinked.load(), OSSM_MQTT_MIN_FREE_START,
                                 OSSM_MQTT_MIN_FREE_START_LINKED),
        "start");
    if (!fits) {
        roomSettled.forget();
        startDue = true;
        // No client task runs, so no event will say so: a stop leaves the
        // flag as it was for the length of a pause, and this is not one.
        mqttConnected = false;
        armService(OSSM_MQTT_START_RETRY_MS);
        return;
    }
    if (!roomSettled.look(fits)) {
        // The first look that found room: look once more before starting.
        startDue = true;
        armService(OSSM_MQTT_SETTLE_MS);
        return;
    }
    // What the start had: with the "lowest ever" of the connected line, this
    // is what the handshake cost whenever it set a new low.
    const size_t freeAtStart = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t largestAtStart =
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t lowestAtStart =
        heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    bool identityChanged = false;
    if (!applyIdentityLocked(identityChanged)) {
        // The client lost its whole configuration: make a new one.
        ESP_LOGE("MQTT", "MQTT client could not take its new login; creating it again");
        esp_mqtt_client_destroy(mqttClient);
        mqttClient = nullptr;
        startDue = false;
        mqttConnected = false;
        roomSettled.forget();
        armService(OSSM_MQTT_START_RETRY_MS);
        return;
    }
    if (identityChanged) {
        ESP_LOGW("MQTT", "MQTT client now signs in with %s",
                 activeOwn.load() ? "this OSSM's own broker login" : "the build's broker login");
    }
    if (esp_mqtt_client_start(mqttClient) == ESP_OK) {
        ESP_LOGW("MQTT", "MQTT started: internal free=%u largest=%u lowest ever=%u, central %s",
                 (unsigned)freeAtStart, (unsigned)largestAtStart, (unsigned)lowestAtStart,
                 centralLinked.load() ? "linked" : "none");
        clientRunning = true;
        startDue = false;
        attemptBeganMs = 0;
        feedbackTimingMilestone(feedback_timing::Milestone::MqttStarted);
        armService(OSSM_MQTT_IDLE_LOOK_MS);
        return;
    }
    startDue = true;
    mqttConnected = false;
    ESP_LOGW("MQTT", "MQTT task did not start (internal free=%u largest=%u); retry in %u ms",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)OSSM_MQTT_START_RETRY_MS);
    armService(OSSM_MQTT_START_RETRY_MS);
}

// esp_mqtt_client_stop refuses, and stops nothing, when the client's task was
// created a moment ago and has not run yet, and when it cannot build its
// disconnect message. Both pass within a few task switches, so ask again; if
// it still refuses, the client is still running and is recorded as such, so
// the next pause tries again and no second start is made on a live client.
static void stopLocked() {
    for (int attempt = 0; attempt < 5; attempt++) {
        if (attempt > 0) vTaskDelay(pdMS_TO_TICKS(50));
        // May block until the client's task has ended.
        if (esp_mqtt_client_stop(mqttClient) == ESP_OK) {
            clientRunning = false;
            sessionUp = false;
            reconnectDue = false;  // a start connects by itself
            return;
        }
    }
    ESP_LOGE("MQTT", "MQTT client did not stop for a pause; the next pause tries again");
}

void mqttPause() {
    std::lock_guard<std::mutex> lock(clientLock);
    if (pauseCount++ == 0) {
        fleetPauseLink();  // no-op unless built as the fleet environment
        startDue = false;
        roomSettled.forget();
    }
    // Also on a nested pause: an earlier stop may have been refused.
    if (mqttClient != nullptr && clientRunning) stopLocked();
}

bool mqttStartingUp() { return initWanted.load() && !sessionUp.load(); }

void mqttResume() {
    std::lock_guard<std::mutex> lock(clientLock);
    if (pauseCount == 0) return;
    if (--pauseCount > 0) return;
    fleetResumeLink();
    tryStartLocked();
    // A client whose stop was refused is still waiting for its reconnect.
    if (clientRunning && reconnectDue.load()) armService(OSSM_MQTT_RECONNECT_MS);
}

// A TLS handshake briefly needs most of the free internal RAM and CPU0 time,
// both of which drawn-pattern playback depends on. While a pattern plays,
// hold each reconnect in the MQTT task until it ends; an established session
// stays connected. Runs in the MQTT task, which owns the client's API lock
// here: nothing else calls the client while it is disconnected, and TLS jobs,
// homing and OTA end playback before they stop MQTT.
void event_before_connect_handler(void* handler_args, esp_event_base_t base,
                                  int32_t event_id, void* event_data) {
    // The client is created only after the boot's first pairing-status round
    // (requestMqttStart, called from ossm/pages/pairing.cpp): internal RAM
    // cannot hold that round's worker and handshake beside this client. The
    // round's worker stack is returned by the idle task after it exits.
    reconnectDue = false;
    static bool firstConnection = true;
    if (firstConnection) {
        firstConnection = false;
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    if (streaming::drawnPatternBusy()) {
        attemptHeld = true;
        ESP_LOGW("MQTT", "Reconnect deferred while a drawn pattern plays");
        while (streaming::drawnPatternBusy()) vTaskDelay(pdMS_TO_TICKS(250));
    }
    const uint32_t now = millis();
    attemptBeganMs = now == 0 ? 1 : now;
    attemptHeld = false;
}

bool initMQTT() {
    ESP_LOGD("MQTT", "Initializing MQTT");

    // this will be used to identify sessions to the
    sessionId = uuid();

    activeGeneration = brokerLoginGeneration();
    IdentityStep step{true, false, nullptr, false, false};
    withBrokerLogin(configureForLogin, &step);
    esp_mqtt_client_handle_t client = step.client;
    if (client == nullptr) {
        ESP_LOGW("MQTT", "MQTT client could not be created (internal free=%u largest=%u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        return false;
    }
    // Registered before the client starts: its task raises BEFORE_CONNECT
    // for the first connection as soon as it runs.
    esp_mqtt_client_register_event(client, MQTT_EVENT_CONNECTED,
                                   event_connected_handler, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_DISCONNECTED,
                                   event_disconnected_handler, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_BEFORE_CONNECT,
                                   event_before_connect_handler, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_ERROR, event_error_handler, nullptr);
    ESP_LOGW("MQTT", "MQTT client signs in with %s",
             activeOwn.load() ? "this OSSM's own broker login" : "the build's broker login");
    std::lock_guard<std::mutex> lock(clientLock);
    mqttClient = client;
    // Started by mqttService once this task has ended and its 6 KB stack is
    // free again: checked from in here, the start budget was 6 KB short on a
    // machine with an OSSM HAT and waited 5 s on every boot. A job that
    // holds a pause starts it with its last resume instead.
    startDue = true;
    armService(OSSM_MQTT_AFTER_INIT_MS);
    return true;
}

static void mqttInitTask(void*) {
    const bool created = initMQTT();
    ESP_LOGW("MQTT", "MQTT client %s (init task stack left=%u)",
             created ? "created" : "not created; retrying",
             (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    initRunning = false;
    if (!created) armService(OSSM_MQTT_START_RETRY_MS);
    vTaskDelete(nullptr);
}

// Stops a client that has no session and is not in the middle of an attempt,
// and hands it to the start path. A task of its own, because the stop waits
// for the client's task to end and mqttService runs on the esp_timer task.
static void mqttRestartTask(void*) {
    {
        std::lock_guard<std::mutex> lock(clientLock);
        // Looked at again under the lock: a pause, a session or a fresh
        // attempt may have come in between (this task runs at priority 1 and
        // can be held off). Stopping an attempt that is under way would wait
        // for it, holding the lock every pause needs.
        if (mqttClient != nullptr && clientRunning && pauseCount == 0 && !sessionUp.load() &&
            tls_budget::brokerIdle(reconnectDue.load(), attemptHeld.load(), attemptBeganMs.load(),
                                   millis(), OSSM_MQTT_LONGEST_ATTEMPT_MS)) {
            stopLocked();
            if (!clientRunning) {
                startDue = true;
                mqttConnected = false;
                roomSettled.forget();
                ESP_LOGW("MQTT", "MQTT client stopped to start again: internal free=%u (task stack left=%u)",
                         (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                         (unsigned)uxTaskGetStackHighWaterMark(nullptr));
            }
        }
        // Cleared before the service is armed: a look that comes once it is
        // armed must not find this task still marked as running, or it
        // returns without arming anything and nothing looks again.
        restartRunning = false;
        // The idle task frees the client's stack before the start is checked.
        armService(clientRunning ? OSSM_MQTT_RECONNECT_MS : OSSM_MQTT_AFTER_INIT_MS);
    }
    vTaskDelete(nullptr);
}

// esp_timer task: keep this light, and never wait for the client lock (a
// pause can hold it for as long as the client takes to stop).
static void mqttService(void*) {
    if (mqttClient == nullptr) {
        if (!initWanted.load() || initRunning.exchange(true)) return;
        if (xTaskCreatePinnedToCore(mqttInitTask, "mqttInit", 8 * configMINIMAL_STACK_SIZE,
                                    nullptr, 1, nullptr, 0) != pdPASS) {
            initRunning = false;
            ESP_LOGW("MQTT", "MQTT init task did not start; retry in %u ms",
                     (unsigned)OSSM_MQTT_START_RETRY_MS);
            armService(OSSM_MQTT_START_RETRY_MS);
        }
        return;
    }
    std::unique_lock<std::mutex> lock(clientLock, std::try_to_lock);
    if (!lock.owns_lock()) {
        armService(OSSM_MQTT_START_RETRY_MS);
        return;
    }
    if (startDue) {
        tryStartLocked();
        return;
    }
    // A pause stops the client instead, and its next start connects.
    if (!clientRunning || pauseCount > 0 || sessionUp.load()) return;
    // No session. The client sits waiting (reconnectDue), is in the middle of
    // an attempt, or waits and the event that says so was lost.
    if (!tls_budget::brokerIdle(reconnectDue.load(), attemptHeld.load(), attemptBeganMs.load(),
                                millis(), OSSM_MQTT_LONGEST_ATTEMPT_MS)) {
        armService(OSSM_MQTT_IDLE_LOOK_MS);
        return;
    }
    if (restartRunning.exchange(true)) return;  // it arms the service when done
    lock.unlock();
    if (xTaskCreatePinnedToCore(mqttRestartTask, "mqttRestart", 4 * configMINIMAL_STACK_SIZE,
                                nullptr, 1, nullptr, 0) != pdPASS) {
        restartRunning = false;
        ESP_LOGW("MQTT", "MQTT restart task did not start; retry in %u ms",
                 (unsigned)OSSM_MQTT_START_RETRY_MS);
        armService(OSSM_MQTT_START_RETRY_MS);
    }
}

void requestMqttStart() {
    if (initWanted.exchange(true)) return;
    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = mqttService;
    timerArgs.dispatch_method = ESP_TIMER_TASK;
    timerArgs.name = "mqttService";
    if (esp_timer_create(&timerArgs, &serviceTimer) != ESP_OK) {
        serviceTimer = nullptr;
        ESP_LOGE("MQTT", "MQTT service: no timer, one attempt now");
        mqttService(nullptr);  // without a timer nothing retries
        return;
    }
    armService(1);
}
