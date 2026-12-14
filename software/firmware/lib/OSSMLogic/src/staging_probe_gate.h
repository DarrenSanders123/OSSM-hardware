#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace staging_probe {
// One word captures availability and its generation. A quick transition out
// and back invalidates an in-flight probe just as a sustained transition does.
class Gate {
    static constexpr uint32_t menu = 1, peer = 2;
    std::atomic<uint32_t> state_{0};

    void update(uint32_t bit, bool set) {
        uint32_t before = state_.load();
        while (bool(before & bit) != set) {
            const uint32_t after = ((before + 4) & ~bit) | (set ? bit : 0);
            if (state_.compare_exchange_weak(before, after)) return;
        }
    }
public:
    void menuIdle(bool idle) { update(menu, idle); }
    void bleConnected(bool connected) { update(peer, connected); }
    bool menuIsIdle() const { return (state_.load() & menu) != 0; }
    uint32_t ticket() const {
        const auto value = state_.load();
        return (value & (menu | peer)) == menu ? value : 0;
    }
    bool current(uint32_t ticket) const { return ticket != 0 && ticket == state_.load(); }

    // Only the observer task calls open and close. A mode or peer callback
    // invalidates the ticket immediately, without touching the TLS socket.
    template <class Open, class Close>
    int connect(uint32_t ticket, Open open, Close close) const {
        if (!current(ticket)) return 0;
        const int result = open();
        if (current(ticket)) return result;
        close();
        return 0;
    }
};

// The firmware's own background TLS job (the pairing status round) and the
// probe do not both fit in internal RAM on every board. A probe that failed
// while such a job ran says nothing about the network: the observer retries
// it and keeps its last verdict, whose age it still reports.
class Overlap {
    std::atomic<uint32_t> edges_{0};  // odd while a job runs
public:
    void begin() { if ((edges_.load() & 1) == 0) edges_.fetch_add(1); }
    void end() { if ((edges_.load() & 1) != 0) edges_.fetch_add(1); }
    uint32_t mark() const { return edges_.load(); }
    // True when a job was running at `mark` or has started since.
    bool since(uint32_t mark) const { return (mark & 1) != 0 || edges_.load() != mark; }
};

// No probe on a tick when a job is running or one started or ended since the
// previous tick's mark.
inline bool crowded(uint32_t previousMark, uint32_t mark) {
    return (mark & 1) != 0 || mark != previousMark;
}

// What one probe attempt does to the observer's verdict.
enum class Verdict { Online, Offline, Retry };
inline Verdict verdict(bool verified, bool deferred, bool overlapped) {
    if (verified && !deferred) return Verdict::Online;
    if (!verified && !deferred && overlapped) return Verdict::Retry;
    return Verdict::Offline;
}

// The OSSM's own MQTT session is a verified TLS connection to the cloud
// broker. While it is up it is the observer's internet evidence, and the
// observer opens no TLS session of its own beside it: without PSRAM the heap
// cannot reliably hold a second handshake (2026-12-03 rig runs: the probe's
// handshake ran out of internal RAM in 3 of 4 boots, and once it took the
// block the broker's ping needed). The HTTPS probe runs only while the broker
// is down. Production builds have no probe at all.
enum class Evidence { None, Broker, Probe };
inline Evidence evidence(bool wifi, bool brokerConnected, bool probeDue) {
    if (!wifi) return Evidence::None;
    if (brokerConnected) return Evidence::Broker;
    return probeDue ? Evidence::Probe : Evidence::None;
}

// The probe is a TLS handshake of its own, so it is budgeted like the
// firmware's: none while the broker's client wants a session (it is about to
// handshake, or waits for the same RAM, and goes first), and none below the
// RAM a handshake takes. Unbudgeted, it ran 1.4 s after a RADR left a machine
// whose broker waited for RAM: with 26 KB free it failed with
// `alloc(4770 bytes) failed`, took internal RAM down to 1,776 bytes and kept
// the broker from reconnecting (Test Rig Thailand, 2026-12-09).
inline bool room(bool brokerWantsSession, size_t freeBytes, size_t largestBlock,
                 size_t minFree, size_t minLargestBlock) {
    return !brokerWantsSession && freeBytes >= minFree && largestBlock >= minLargestBlock;
}

constexpr uint32_t intervalMs = 30000;
inline bool due(uint32_t previous, uint32_t now) {
    return previous == 0 || now - previous >= intervalMs;
}
}
