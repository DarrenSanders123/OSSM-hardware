#pragma once

#include <cstdint>

// The Arduino Wi-Fi core connects again after most disconnect reasons, but
// not after all of them: 39 (TIMEOUT, an association that got no answer),
// 202 (AUTH_FAIL) and 8 (ASSOC_LEAVE) are left alone, and then nothing ever
// asks the station to connect again. An OSSM whose association timed out
// once, during a Wi-Fi share from a remote, stayed off Wi-Fi for 8.7 minutes
// until it was reset (Test Rig Canada, 2026-12-09).
//
// The keeper asks again when the station has stored credentials, is not
// connected, and nobody has tried for a while. While the core's own retry
// loop runs it produces a disconnect event every few seconds and the keeper
// stays out of it. The wait doubles after each request (a wrong password
// stays wrong), up to a longest wait.
namespace wifi_keeper {

class Keeper {
  public:
    Keeper(uint32_t firstWaitMs, uint32_t longestWaitMs)
        : firstWaitMs_(firstWaitMs), longestWaitMs_(longestWaitMs), waitMs_(firstWaitMs) {}

    // New credentials, or a connection: start from the short wait again.
    void fresh() { waitMs_ = firstWaitMs_; }

    // Called every few seconds. lastEventMs is when the station last
    // reported a disconnect or was last asked to connect.
    bool due(bool connected, bool attemptRunning, uint32_t lastEventMs, uint32_t nowMs) {
        if (connected) {
            fresh();
            return false;
        }
        if (attemptRunning) return false;
        if (nowMs - lastEventMs < waitMs_) return false;
        if (asked_ && nowMs - lastAskMs_ < waitMs_) return false;
        asked_ = true;
        lastAskMs_ = nowMs;
        waitMs_ = waitMs_ >= longestWaitMs_ / 2 ? longestWaitMs_ : waitMs_ * 2;
        return true;
    }

    uint32_t waitMs() const { return waitMs_; }

  private:
    uint32_t firstWaitMs_;
    uint32_t longestWaitMs_;
    uint32_t waitMs_;
    uint32_t lastAskMs_ = 0;
    bool asked_ = false;
};

}  // namespace wifi_keeper
