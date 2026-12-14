#pragma once

#include <stdint.h>

// How long the search for an OSSM HAT may take at start-up.
//
// Up to 1.0.78 every boot listened 0.7 s on each of four baud rates for
// another bus master, then waited a second of silence before each probe:
// 4.9 s before a HAT at 19200 baud answered and 7.2 s before a board without
// a HAT started homing (Test Rig Thailand, 2026-12-11). The machine stood
// still for all of it.
//
// A bus on which not one byte arrives while each baud rate is listened to for
// 100 ms has no master that polls a drive: the firmware's own receive-only
// mode needs a reading at least every 250 ms, and the Test Rig's guard polls
// 30 times a second. On such a bus the probes follow at once. A byte heard
// while listening puts the whole search back on the slow timing above.
//
// A servo that is powered up together with the board may not answer yet when
// the first probes go out. So a search that finds nothing ends early only on
// a board that has never had a HAT (the motor guard's stored `requireHat` is
// set the first time one is seen and stays set); a board that has had one is
// probed for as long as the search took before. A HAT fitted to a board for
// the first time whose servo answers late is found by the reader a moment
// later, as a HAT that appears after start-up always was, and is expected
// from the next boot on.
namespace hat_discovery {

constexpr uint32_t quickListenSlotMs = 100;
constexpr uint32_t quickQuietBeforeProbeMs = 20;
constexpr uint32_t searchWindowMs = 7200;
class BootSearch {
  public:
    explicit BootSearch(bool hatExpected) : hatExpected_(hatExpected) {}

    // A byte arrived. Only bytes heard while listening count: once this board
    // probes, the bytes are its own requests and the drive's replies.
    void heardByte() {
        if (listening_) heard_ = true;
    }
    void listeningDone() { listening_ = false; }
    // Found, another master seen, or given up: later searches (a lost link)
    // keep the slow timing.
    void finished() { done_ = true; }

    bool quick() const { return !heard_ && !done_; }
    uint32_t listenSlotMs(uint32_t slow) const { return quick() ? quickListenSlotMs : slow; }
    uint32_t quietBeforeProbeMs(uint32_t slow) const {
        return quick() ? quickQuietBeforeProbeMs : slow;
    }
    // A probe of every baud rate found nothing. True: the search is over and
    // the board has no HAT as far as this boot can tell. False: probe again.
    bool sweepEndsSearch(uint32_t sinceStartMs) const {
        if (!quick()) return true;
        return !hatExpected_ || sinceStartMs >= searchWindowMs;
    }

  private:
    bool hatExpected_;
    bool listening_ = true;
    bool heard_ = false;
    bool done_ = false;
};

}  // namespace hat_discovery
