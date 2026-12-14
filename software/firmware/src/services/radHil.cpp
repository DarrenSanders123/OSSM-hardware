#include "radHil.h"

#if defined(RAD_HIL_VARIANT) && defined(ARDUINO)
#include <Arduino.h>
#include "staging_probe_gate.h"
#include <WiFi.h>
#include <atomic>
#include <cstring>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>
#include <esp_heap_caps.h>
#include <time.h>
#include <esp_crt_bundle.h>
#include <esp_http_client.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <esp_timer.h>
// MQTT and the staging HTTPS observer share limited internal RAM. CMake can
// retain an older sdkconfig even when sdkconfig.hil.defaults has changed.
// Fail the build instead of silently shipping that incompatible TLS setup.
#if !CONFIG_MBEDTLS_DYNAMIC_BUFFER || !CONFIG_MBEDTLS_DYNAMIC_FREE_PEER_CERT
#error "Staging requires the dynamic TLS buffers in sdkconfig.hil.defaults"
#endif
#if CONFIG_MBEDTLS_SSL_KEEP_PEER_CERTIFICATE || CONFIG_MBEDTLS_DYNAMIC_FREE_CONFIG_DATA
#error "Staging must release peer certificates and retain reusable TLS configuration"
#endif
static_assert(CONFIG_MBEDTLS_SSL_IN_CONTENT_LEN == 16384 &&
              CONFIG_MBEDTLS_SSL_OUT_CONTENT_LEN == 4096,
              "Staging must retain standard TLS record capacities");
#if __has_include("mqtt.h")
#include "mqtt.h"
#define RAD_HIL_LOCKBOX_MQTT
#endif
// The OSSM's own broker session: while it is up it is the internet evidence
// (staging_probe::evidence), and the Test Rig's play phase checks it stays up
// while a BLE central drives motion.
#include "services/communication/mqtt.h"
// The broker session is this observer's only internet evidence on the OSSM,
// and it opens no TLS session of its own. Its HTTPS probe could run only
// before MQTT had been asked for, where its first call did no more than ask
// for the clock, so it never proved anything; what it cost was the 10 KB
// stack a handshake needs, on a build whose broker waits for internal RAM.
#define RAD_HIL_BROKER_ONLY
#if defined(RAD_HIL_BROKER_ONLY)
#elif __has_include("CertificateDateClient.h")
#include "CertificateDateClient.h"
#include <HTTPClient.h>
#include <time.h>
#define RAD_HIL_CERTIFICATE_DATE_CLIENT
#ifndef RAD_HIL_ARDUINO_HTTP
#define RAD_HIL_ARDUINO_HTTP
#endif
#elif defined(RAD_HIL_ARDUINO_HTTP)
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#else
// Arduino 2 also ships a header with this name exposing only its wrapper.
// The IDF symbol is present in the pinned SDK's libmbedtls.a in both builds.
extern "C" esp_err_t esp_crt_bundle_attach(void *conf);
#endif
#if ESP_IDF_VERSION_MAJOR >= 5
#include <esp_mac.h>
#endif

namespace {
// Arduino 2's log_printf uses the ROM character writer, bypassing the serial
// driver's mutex. Route both Arduino and IDF task logs through the same buffered
// writer as health records. Keep every log (including faults) intact.
int serialLog(const char* format, va_list arguments) {
    char local[256];
    va_list copy;
    va_copy(copy, arguments);
    const int count = vsnprintf(local, sizeof(local), format, copy);
    va_end(copy);
    if (count < 0) return count;
    if (static_cast<size_t>(count) < sizeof(local)) {
        return Serial.write(reinterpret_cast<const uint8_t*>(local), count);
    }
    auto* expanded = static_cast<char*>(malloc(static_cast<size_t>(count) + 1));
    if (!expanded) {
        Serial.print("\nRAD_HEALTH log allocation failed\n");
        return -1;
    }
    vsnprintf(expanded, static_cast<size_t>(count) + 1, format, arguments);
    const int written = Serial.write(reinterpret_cast<const uint8_t*>(expanded), count);
    free(expanded);
    return written;
}

// One buffered serial write prevents concurrent task logs from splitting JSON.
// The initial newline separates a record from a partial ordinary log message.
void emitHealth(const char* format, ...) {
    char frame[768];
    frame[0] = '\n';
    va_list arguments;
    va_start(arguments, format);
    const int count = vsnprintf(frame + 1, sizeof(frame) - 1, format, arguments);
    va_end(arguments);
    if (count > 0 && static_cast<size_t>(count) < sizeof(frame) - 1) {
        if (Serial.write(reinterpret_cast<const uint8_t*>(frame), count + 1) !=
            static_cast<size_t>(count + 1)) {
            Serial.print("\nRAD_HEALTH incomplete serial write\n");
        }
    }
}
std::atomic<uint32_t> progressMs{0};
std::atomic<bool> ready{false};
std::atomic<uint32_t> disconnects{0};
std::atomic<bool> bleLinked{false};
uint32_t bootId = 0;
uint32_t lastNetworkMs = 0;
bool internet = false;
staging_probe::Gate probeGate;
staging_probe::Overlap tlsJobs;

#if defined(RAD_HIL_ARDUINO_HTTP) && !defined(RAD_HIL_BROKER_ONLY)
#if defined(RAD_HIL_CERTIFICATE_DATE_CLIENT)
using VerifiedClient = firmware::CertificateDateClient;
#else
using VerifiedClient = WiFiClientSecure;
#endif
class IdleProbeClient final : public VerifiedClient {
    uint32_t ticket_;
public:
    explicit IdleProbeClient(uint32_t ticket) : ticket_(ticket) {}
    int connect(const char* host, uint16_t port, int32_t timeout) override {
        return probeGate.connect(ticket_,
            [&] { return VerifiedClient::connect(host, port, timeout); },
            [&] { stop(); });
    }
    uint8_t connected() override {
        if (!probeGate.current(ticket_)) { stop(); return 0; }
        return VerifiedClient::connected();
    }
    size_t write(const uint8_t* bytes, size_t size) override {
        if (!probeGate.current(ticket_)) { stop(); return 0; }
        return VerifiedClient::write(bytes, size);
    }
};
#endif

// Internal RAM as task stacks, TLS handshakes and the BLE host need it. The
// minimum is the low-water mark since boot, so a dip between two heartbeats
// still shows.
constexpr uint32_t internalRam = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

unsigned long long uptimeMs() {
    return static_cast<unsigned long long>(esp_timer_get_time() / 1000);
}

#if !defined(RAD_HIL_BROKER_ONLY)
// What the probe's handshake must find free.
constexpr size_t probeMinFree = 36 * 1024;
constexpr size_t probeMinLargestBlock = 8 * 1024;

bool probeHasRoom() {
    return staging_probe::room(mqttStartingUp(), heap_caps_get_free_size(internalRam),
                               heap_caps_get_largest_free_block(internalRam), probeMinFree,
                               probeMinLargestBlock);
}

bool checkInternet(uint32_t ticket) {
    if (!probeGate.current(ticket)) return false;
    // TLS certificate dates require a synchronized clock. Some products do
    // not initialize SNTP during ordinary idle startup, so the staging-only
    // observer requests it once and waits without weakening verification.
    static bool clockRequested = false;
    if (time(nullptr) < 1704067200) {
        if (!clockRequested) {
            configTime(0, 0, "time.cloudflare.com", "pool.ntp.org");
            clockRequested = true;
        }
        return false;
    }
    // A read-only request with full certificate/hostname validation. Never
    // follow a redirect to a different environment or send device credentials.
#if defined(RAD_HIL_ARDUINO_HTTP)
    // Reuse the Trainer's existing HTTP stack to retain its small OTA slot.
    extern const uint8_t bundleStart[] asm("_binary_x509_crt_bundle_start");
    IdleProbeClient client(ticket);
    client.setCACertBundle(bundleStart);
    client.setHandshakeTimeout(5);
    HTTPClient http;
    http.setConnectTimeout(5000);
    http.setTimeout(5000);
    http.setReuse(false);
    http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
    if (!http.begin(client, "https://staging.researchanddesire.com/")) return false;
    const int status = http.sendRequest("HEAD");
    http.end();
    return status >= 200 && status < 400;
#else
    esp_http_client_config_t config = {};
    config.url = "https://staging.researchanddesire.com/";
    config.method = HTTP_METHOD_HEAD;
    config.transport_type = HTTP_TRANSPORT_OVER_SSL;
    config.timeout_ms = 5000;
    config.disable_auto_redirect = true;
    config.buffer_size = 512;
#if defined(FIRMWARE_USE_IDF_CRT_BUNDLE)
    config.crt_bundle_attach = esp_crt_bundle_attach;
#else
    config.crt_bundle_attach = arduino_esp_crt_bundle_attach;
#endif
    auto client = esp_http_client_init(&config);
    if (!client) return false;
    const auto result = esp_http_client_perform(client);
    const int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return result == ESP_OK && status >= 200 && status < 400;
#endif
}
#endif  // !RAD_HIL_BROKER_ONLY

// The observer formats one 768-byte record and reads Wi-Fi state: about 2 KB
// of stack. With the probe it needed 10 KB for the handshake.
#if defined(RAD_HIL_BROKER_ONLY)
constexpr uint32_t observerStack = 5120;
#else
constexpr uint32_t observerStack = 10240;
#endif

void observeTask(void*) {
    // Boot and an immediately scheduled reporter can share one millisecond.
    // Start at the normal cadence so the first heartbeat proves advancing time.
    vTaskDelay(pdMS_TO_TICKS(5000));
    uint32_t previousProbe = 0;
    uint32_t previousJobs = 0;
    uint32_t leastStack = observerStack;
    for (;;) {
        const uint32_t now = millis();
        const bool wifi = WiFi.status() == WL_CONNECTED;
        if (!wifi) internet = false;
        bool deferred = false;
        // A job that ended since the last tick may not have returned its
        // stack yet; give it one tick.
        const uint32_t jobs = tlsJobs.mark();
        const bool crowded = staging_probe::crowded(previousJobs, jobs);
        previousJobs = jobs;
        const auto source =
            staging_probe::evidence(wifi, mqttConnected, staging_probe::due(previousProbe, now));
        if (source == staging_probe::Evidence::Broker) {
            // A live broker session proves the network; no second TLS
            // session is opened beside it.
            internet = true;
            lastNetworkMs = millis();
        } else if (source == staging_probe::Evidence::Probe) {
            const uint32_t ticket = probeGate.ticket();
#if defined(RAD_HIL_BROKER_ONLY)
            if (ticket != 0) {
                // No broker session, so nothing proves the network. The last
                // verdict stands and keeps ageing until the session is back.
                deferred = !crowded;
#else
            if (ticket != 0 && (crowded || !probeHasRoom())) {
                // The firmware's own TLS job has the heap, or has only just
                // let go of it, the broker's client is about to use it, or
                // there is too little: wait for the next tick. The last
                // verdict stands and keeps ageing.
                deferred = !crowded;
            } else if (ticket != 0) {
                previousProbe = now;
                const bool verified = checkInternet(ticket);
                deferred = !probeGate.current(ticket);
                switch (staging_probe::verdict(verified, deferred, tlsJobs.since(jobs))) {
                    case staging_probe::Verdict::Online:
                        internet = true;
                        lastNetworkMs = millis();
                        break;
                    case staging_probe::Verdict::Retry:
                        // Lost the heap to that job mid-handshake: try again.
                        previousProbe = 0;
                        break;
                    case staging_probe::Verdict::Offline:
                        if (deferred) previousProbe = 0;
                        internet = false;
                        break;
                }
#endif
            } else {
                // The previous observation has aged out. Continue reporting
                // its actual age and try again on the first eligible tick.
                internet = false;
                deferred = true;
            }
        }
        const auto lastProgress = progressMs.load(std::memory_order_relaxed);
        // Read progress first: another core can advance it while we sample.
        // Taking the clock first could report a wrapped, enormous task age.
        const uint32_t sampled = millis();
        bool applicationReady = ready.load(std::memory_order_relaxed) && lastProgress != 0 &&
                                probeGate.menuIsIdle();
#if defined(RAD_HIL_LOCKBOX_MQTT)
        // Retain the original Lockbox gate's staging MQTT requirement.
        applicationReady = applicationReady && mqttConnected && mqtt_server != nullptr &&
            std::strcmp(mqtt_server, "mqtts://x15ff600.ala.us-east-1.emqxsl.com") == 0;
#endif
        emitHealth(
            "RAD_HEALTH {\"event\":\"heartbeat\",\"boot_id\":%lu,\"uptime_ms\":%llu,"
            "\"ready\":%s,\"app_age_ms\":%lu,\"wifi\":%s,\"bench_wifi\":%s,"
            "\"ip\":\"%s\",\"internet\":%s,\"network_age_ms\":%lu,\"network_probe_deferred\":%s,\"disconnects\":%lu,"
            "\"mqtt\":%s,\"ble\":%s,\"ram_free\":%u,\"ram_largest\":%u,\"ram_min\":%u}\n",
            static_cast<unsigned long>(bootId), uptimeMs(),
            applicationReady ? "true" : "false",
            static_cast<unsigned long>(sampled-lastProgress),
            WiFi.status() == WL_CONNECTED ? "true" : "false",
            WiFi.SSID() == "IoT_PHB" ? "true" : "false", WiFi.localIP().toString().c_str(),
            internet ? "true" : "false", static_cast<unsigned long>(sampled-lastNetworkMs),
            deferred ? "true" : "false", static_cast<unsigned long>(disconnects.load(std::memory_order_relaxed)),
            mqttConnected ? "true" : "false", bleLinked.load(std::memory_order_relaxed) ? "true" : "false",
            static_cast<unsigned>(heap_caps_get_free_size(internalRam)),
            static_cast<unsigned>(heap_caps_get_largest_free_block(internalRam)),
            static_cast<unsigned>(heap_caps_get_minimum_free_size(internalRam)));
        // Say so when this task's stack gets closer to its end than before.
        const uint32_t stackLeft = uxTaskGetStackHighWaterMark(nullptr);
        if (stackLeft + 128 <= leastStack) {
            leastStack = stackLeft;
            ESP_LOGW("radHil", "observer stack left=%u of %u", static_cast<unsigned>(stackLeft),
                     static_cast<unsigned>(observerStack));
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
}  // namespace

extern "C" int log_printfv(const char* format, va_list arguments);
extern "C" int __wrap_log_printf(const char* format, ...) {
    va_list arguments;
    va_start(arguments, format);
    const int written = bootId == 0 ? log_printfv(format, arguments)
                                    : serialLog(format, arguments);
    va_end(arguments);
    return written;
}

void radHilStateChanged(const char* state) {
    probeGate.menuIdle(std::strcmp(state, "menu.idle") == 0);
}
void radHilBleConnected(bool connected) {
    bleLinked.store(connected, std::memory_order_relaxed);
    probeGate.bleConnected(connected);
}
void radHilTlsJob(bool running) { running ? tlsJobs.begin() : tlsJobs.end(); }

void radHilStart() {
    if (bootId != 0) return;
    esp_log_set_vprintf(serialLog);
    bootId = esp_random();
    if (bootId == 0) bootId = 1;
    uint8_t mac[6] = {};
    esp_efuse_mac_get_default(mac);
    char deviceId[13];
    snprintf(deviceId, sizeof(deviceId), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    uint8_t hash[32] = {};
    const auto partition = esp_ota_get_running_partition();
    if (!partition || esp_partition_get_sha256(partition, hash) != ESP_OK) {
        emitHealth( "RAD_HEALTH invalid running image\n");
        return;
    }
    char imageHash[65];
    for (size_t i = 0; i < sizeof(hash); ++i) snprintf(imageHash+i*2, 3, "%02x", hash[i]);
    emitHealth(
        "RAD_HEALTH {\"event\":\"boot\",\"schema\":1,\"boot_id\":%lu,\"uptime_ms\":%llu,"
        "\"product\":\"%s\",\"variant\":\"%s\",\"device_id\":\"%s\",\"flash_bytes\":%lu,"
        "\"build_sha\":\"%s\",\"image_sha256\":\"%s\",\"track\":\"%s\"}\n",
        static_cast<unsigned long>(bootId), uptimeMs(), RAD_HIL_PRODUCT, RAD_HIL_VARIANT,
        deviceId, static_cast<unsigned long>(ESP.getFlashChipSize()), FIRMWARE_BUILD_SHA, imageHash, FIRMWARE_TRACK);
    WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) {
        disconnects.fetch_add(1, std::memory_order_relaxed);
    }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    if (xTaskCreate(observeTask, "radHil", observerStack, nullptr, 1, nullptr) != pdPASS) {
        emitHealth( "RAD_HEALTH observer task creation failed\n");
    }
}

void radHilProgress(bool idleAndReady) {
    ready.store(idleAndReady, std::memory_order_relaxed);
    progressMs.store(millis(), std::memory_order_relaxed);
}
#else
void radHilStart() {}
void radHilProgress(bool) {}
#endif
