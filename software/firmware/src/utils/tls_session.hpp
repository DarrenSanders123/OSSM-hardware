#ifndef OSSM_UTILS_TLS_SESSION_HPP
#define OSSM_UTILS_TLS_SESSION_HPP

#include <Arduino.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include "services/communication/mqtt.h"
#include "tls_budget_logic.h"

// Largest contiguous internal-RAM block a TLS handshake needs on this board.
// Measured 2026-09-08 with MQTT paused: free 83,772 B, largest 29,696 B, and
// the handshake succeeds (mbedTLS input buffer is 16 KB). 24 KB leaves margin
// while still refusing a genuinely starved heap. Override per env with
// -D OSSM_TLS_MIN_LARGEST_BLOCK.
#ifndef OSSM_TLS_MIN_LARGEST_BLOCK
#define OSSM_TLS_MIN_LARGEST_BLOCK (8 * 1024)
#endif

// Free internal RAM a background HTTPS job (the pairing-status check) must
// see before it starts its handshake, measured inside its worker. The request
// takes 35.1 to 37.0 KB at its peak (six boots on the Test Rig, 2026-12-09),
// and the rest of the firmware (Bluetooth, the RAD BLE snapshots, MQTT)
// keeps allocating while it runs, so this leaves it at least 7 KB. With the
// first value, 38 KB, rounds ran internal RAM down to 2.0 to 4.9 KB. Below
// this the job is skipped, never attempted: see tls_budget_logic.h for what
// an attempt cost.
#ifndef OSSM_TLS_MIN_FREE_BACKGROUND
#define OSSM_TLS_MIN_FREE_BACKGROUND (43 * 1024)
#endif
// What the worker itself must still find. 1 KB less than what it was let in
// for: between the two looks free RAM moves by a couple of KB, and a round
// that had 46.1 KB after its worker was created found 43,980 bytes inside it
// and was skipped for 52 bytes (Test Rig, 2026-12-09). The boot's first round
// is the only one that fits beside nothing else, so a skip there costs the
// whole boot's check. Leaves at least 6 KB.
#ifndef OSSM_TLS_MIN_FREE_IN_WORKER
#define OSSM_TLS_MIN_FREE_IN_WORKER (OSSM_TLS_MIN_FREE_BACKGROUND - 1024)
#endif
// Free internal RAM the pairing page must see, with MQTT paused and its own
// task running, before it starts its handshake. Measured on the page, the
// handshake and request took 32.1 and 34.7 KB where they completed
// (production builds, from 34.2 and 37.5 KB down to 2.1 and 2.8 KB) and
// failed 2 of 2 from 29.4 and 30.0 KB, leaving 996 and 1,692 bytes (staging
// build; all on a machine with an OSSM HAT, Test Rig Thailand, 2026-12-09).
// 37 KB leaves a page that is let in at least 3 KB at the larger cost.
// Bluetooth keeps allocating while the page works, and a failed allocation
// there is what restarted the processor on 1.0.77. Below this the page is
// refused before its handshake and shows the failure.
#ifndef OSSM_TLS_MIN_FREE_PAIRING_PAGE
#define OSSM_TLS_MIN_FREE_PAIRING_PAGE (37 * 1024)
#endif

/**
 * Scoped budget for one HTTPS job. Every TLS call on the OSSM goes through
 * this so the two rules that keep TLS working here are never skipped:
 *
 *   1. MQTT is paused for the duration (its own TLS session would otherwise
 *      compete for the same heap) and restored when the scope ends.
 *   2. The largest free internal block is checked before the handshake; if
 *      it is below the budget the caller gets ok()==false and a reason, and
 *      nothing is attempted. A refused call is a visible error, never a hang.
 *   3. A background job (pauseMqtt=false) must also find
 *      OSSM_TLS_MIN_FREE_IN_WORKER free in total, or it is skipped.
 */
// MQTT's own TLS session holds the heap that both a TLS handshake and the
// stack of the task doing it need. Pause it before creating that task;
// the TlsSession inside the task adopts the pause and restores MQTT on exit.
//
// A task that takes the pause this way must build its TlsSession before any
// early return, or the pause is never released: MQTT then stays down and
// every background round is deferred until another TLS job runs to its end.
//
// Every job holds its own counted pause (tls_budget::PauseHandoff), so MQTT
// comes back only when the last of them has ended.
inline tls_budget::PauseHandoff &tlsPauses() {
    static tls_budget::PauseHandoff pauses;
    return pauses;
}

// True while any TLS job holds MQTT paused.
inline bool mqttPausedForTls() { return tlsPauses().any(); }

inline void takeMqttPauseForTls(bool first) {
    // Held even before the client exists, so MQTT cannot come up in the
    // middle of the job.
    const bool hadClient = mqttClient != nullptr;
    mqttPause();
    if (first && hadClient) vTaskDelay(pdMS_TO_TICKS(100));  // let the MQTT socket close
}

inline void releaseMqttPauseForTls() {
    tlsPauses().release();
    mqttResume();  // starts MQTT again unless another job or a homing run holds it
    ESP_LOGW("TLS", "mqtt pause released (internal free=%u largest=%u)",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL |
                                                        MALLOC_CAP_8BIT));
}

// Before creating a TLS task: its TlsSession takes this pause over.
inline void pauseMqttForTls() { takeMqttPauseForTls(tlsPauses().offer()); }

// Only when that task could not be created: gives the offered pause back.
inline void resumeMqttAfterTls() {
    if (tlsPauses().adopt()) releaseMqttPauseForTls();
}

class TlsSession {
   public:
    // pauseMqtt=false: measure only, never touch MQTT. For low-priority
    // background polls that should skip a round rather than churn MQTT.
    // minFreeForeground: for a foreground job, free RAM below which it is
    // refused instead of attempted (0: the block alone decides).
    explicit TlsSession(const char* what, bool pauseMqtt = true, size_t minFreeForeground = 0)
        : what_(what) {
        if (pauseMqtt) {
            // The pause its creator took for it, or one of its own.
            if (!tlsPauses().adopt()) takeMqttPauseForTls(tlsPauses().own());
            mqttStopped_ = true;
        }
        freeBefore_ = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        largestBefore_ =
            heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        const auto verdict = tls_budget::check(freeBefore_, largestBefore_, pauseMqtt,
                                               OSSM_TLS_MIN_LARGEST_BLOCK,
                                               OSSM_TLS_MIN_FREE_IN_WORKER, minFreeForeground);
        ok_ = verdict == tls_budget::Verdict::Ok;
        ESP_LOGW("TLS", "%s: internal free=%u largest=%u (need largest %u%s%s) -> %s", what_,
                 (unsigned)freeBefore_, (unsigned)largestBefore_,
                 (unsigned)OSSM_TLS_MIN_LARGEST_BLOCK,
                 pauseMqtt ? "" : ", free ",
                 pauseMqtt ? "" : String((unsigned)OSSM_TLS_MIN_FREE_IN_WORKER).c_str(),
                 ok_ ? "ok" : (pauseMqtt ? "REFUSED" : "skipped"));
        if (verdict == tls_budget::Verdict::HeapTooLow) {
            error_ = "low-memory: " + String(freeBefore_) + " B free, need " +
                     String((unsigned)(pauseMqtt ? minFreeForeground
                                                 : (size_t)OSSM_TLS_MIN_FREE_IN_WORKER));
        } else if (!ok_) {
            error_ = "low-memory: largest free block " + String(largestBefore_) +
                     " B, need " + String((unsigned)OSSM_TLS_MIN_LARGEST_BLOCK);
            if (pauseMqtt) {
                // A refused foreground job is worth the per-region picture.
                heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);
            }
        }
    }

    ~TlsSession() {
        if (ok_ && !mqttStopped_) {
            // What a background job cost: the lowest internal RAM ever seen
            // on this boot, next to what it started with.
            ESP_LOGW("TLS", "%s: done, internal free=%u lowest ever=%u (started with %u)", what_,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                     (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL |
                                                               MALLOC_CAP_8BIT),
                     (unsigned)freeBefore_);
        }
        if (mqttStopped_) releaseMqttPauseForTls();
    }

    TlsSession(const TlsSession&) = delete;
    TlsSession& operator=(const TlsSession&) = delete;

    bool ok() const { return ok_; }
    const String& error() const { return error_; }
    size_t freeBefore() const { return freeBefore_; }
    size_t largestBefore() const { return largestBefore_; }

   private:
    const char* what_;
    bool mqttStopped_ = false;
    bool ok_ = false;
    size_t freeBefore_ = 0;
    size_t largestBefore_ = 0;
    String error_;
};

#endif  // OSSM_UTILS_TLS_SESSION_HPP
