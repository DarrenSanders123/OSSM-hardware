#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

// Internal-RAM budget for TLS work. Pure logic, tested on the native
// platform; the firmware supplies the heap readings, the tasks and the logs.
namespace tls_budget {

enum class Verdict : uint8_t {
    Ok,
    BlockTooSmall,  // no contiguous block big enough for the handshake buffers
    HeapTooLow,     // a background job would take the heap down to nothing
};

// A foreground job (the pairing page, an update) has paused MQTT and owns the
// screen: it only needs the contiguous block, and a refusal is shown to the
// user. A background job runs beside MQTT and Bluetooth with nobody watching.
// It must also leave the rest of the firmware its small allocations, so it
// needs `minFreeBackground` free in total; otherwise it is skipped, never
// attempted.
//
// Why: on 1.0.77 the background pairing-status handshake started with 16 KB
// free and ran internal RAM down to a few hundred bytes on almost every boot
// (lowest readings 56 to 560 bytes on the Test Rig, 2026-12-08). It failed
// anyway, and a String that could not be allocated in the RAD BLE snapshot
// refresh during that window crashed the processor.
//
// A foreground job can name a floor of its own (`minFreeForeground`): free RAM
// below which its handshake fails or leaves next to nothing. The pairing page
// on a staging build with an OSSM HAT started with 29.4 to 30.0 KB, passed on
// its block alone, failed its handshake (`alloc(4437 bytes) failed`) and left
// 996 and 1,692 bytes on the way; on production builds it completed from 34.2
// and 37.5 KB and left 2.1 and 2.8 KB (Test Rig Thailand, 2026-12-09).
// Refused before the handshake, the page shows a failure and the RAM stays
// where it was.
inline Verdict check(size_t freeBytes, size_t largestBlock, bool foreground,
                     size_t minLargestBlock, size_t minFreeBackground,
                     size_t minFreeForeground = 0) {
    if (largestBlock < minLargestBlock) return Verdict::BlockTooSmall;
    if (!foreground && freeBytes < minFreeBackground) return Verdict::HeapTooLow;
    if (foreground && freeBytes < minFreeForeground) return Verdict::HeapTooLow;
    return Verdict::Ok;
}

// Whether a background worker may be created at all: its stack must fit in
// one block, and the job's own budget must still be free once it has it.
inline bool workerFits(size_t freeBytes, size_t largestBlock, size_t stackBytes,
                       size_t minFreeBackground) {
    if (largestBlock < stackBytes) return false;
    return freeBytes >= stackBytes && freeBytes - stackBytes >= minFreeBackground;
}

// The broker's own handshake is TLS work beside Bluetooth too, and nothing
// budgeted it: the client connected whenever it was started and tried again
// every 10 s. With a remote driving Stroke Engine on a machine with an OSSM
// HAT, five attempts in a row failed for lack of RAM and the first took
// internal RAM down to 384 bytes (Test Rig Thailand, 2026-12-09). An attempt
// is made only when it fits; otherwise the client waits and the firmware
// looks again.
inline bool brokerFits(size_t freeBytes, size_t largestBlock, size_t minFree,
                       size_t minLargestBlock) {
    return largestBlock >= minLargestBlock && freeBytes >= minFree;
}

// What the broker's start must find free. A linked central costs the start
// more (its notifications and requests allocate while the handshake runs), so
// the budget is higher while one is linked.
inline size_t brokerBudget(bool centralLinked, size_t alone, size_t linked) {
    return centralLinked ? linked : alone;
}

// Room for the broker's handshake must be seen on two looks in a row before
// the client is started. One look can land in a moment that does not last: a
// remote that linked a second ago has not taken its memory yet, and Wi-Fi
// that has just come back has not either. A reconnect let in on one look,
// 1.1 s after a RADR linked, ran out of RAM 3.4 s later with the RADR in
// Stroke Engine and left 940 bytes (Test Rig Thailand, 2026-12-09).
class Settled {
  public:
    // One look. True when this one and the one before both found room.
    bool look(bool fits) {
        const bool both = fits && seen_;
        seen_ = fits && !both;
        return both;
    }
    void forget() { seen_ = false; }

  private:
    bool seen_ = false;
};

// Whether a client without a session is waiting to be restarted, as opposed
// to being in the middle of an attempt. The client's task says so when a
// session or an attempt ends (told); if that event was lost, an attempt that
// began longer ago than any attempt lasts counts as over. An attempt that is
// held back for a drawn pattern has not begun.
inline bool brokerIdle(bool told, bool held, uint32_t attemptBeganMs, uint32_t nowMs,
                       uint32_t longestAttemptMs) {
    if (told) return true;
    if (held || attemptBeganMs == 0) return false;
    return nowMs - attemptBeganMs > longestAttemptMs;
}

// Who holds MQTT paused for TLS work. A state-machine action pauses MQTT
// before it creates its TLS task (the task's stack needs the heap MQTT
// holds) and the task's session takes that pause over. Every job holds a
// pause of its own, so one job ending cannot bring MQTT back under another
// that is still in its handshake: with a single shared flag, a pairing task
// that was still winding down released the pause an update check had just
// started under.
class PauseHandoff {
   public:
    // A pause taken for a task about to be created. True when no TLS job
    // held MQTT paused before it.
    bool offer() {
        offered_.fetch_add(1);
        return held_.fetch_add(1) == 0;
    }
    // A job starts, or a task could not be created: takes over one offered
    // pause. False when there is none to take.
    bool adopt() {
        int offered = offered_.load();
        while (offered > 0) {
            if (offered_.compare_exchange_weak(offered, offered - 1)) return true;
        }
        return false;
    }
    // A job that found nothing to adopt takes a pause of its own. True when
    // no TLS job held MQTT paused before it.
    bool own() { return held_.fetch_add(1) == 0; }
    // A job's pause ends.
    void release() { held_.fetch_sub(1); }
    bool any() const { return held_.load() > 0; }

   private:
    std::atomic<int> offered_{0};
    std::atomic<int> held_{0};
};

}  // namespace tls_budget
