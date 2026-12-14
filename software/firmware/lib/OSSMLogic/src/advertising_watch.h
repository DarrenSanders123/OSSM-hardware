#pragma once

#include <cstdint>

// When the Bluetooth advertiser has to be started again. Pure logic, tested
// on the native platform.
namespace advertising_watch {

// With no central connected the OSSM must advertise, or nothing can find it
// until it is restarted. The server callbacks start advertising after a
// disconnect, but a start can fail, and a connection attempt that reaches the
// radio and is never established stops advertising without any disconnect.
// This watch asks for a start once the advertiser has been off for `graceMs`
// with no link, and again every `retryMs` while that stays true. The grace
// covers the moment between the radio accepting a connection and the host
// reporting it.
class Watch {
   public:
    constexpr Watch(uint32_t graceMs, uint32_t retryMs) noexcept
        : graceMs_(graceMs), retryMs_(retryMs) {}

    // Call regularly. True: start advertising now.
    bool due(int connectedCount, bool advertising, uint32_t nowMs) {
        if (connectedCount > 0 || advertising) {
            silent_ = false;
            return false;
        }
        if (!silent_) {
            silent_ = true;
            sinceMs_ = nowMs;
            waitMs_ = graceMs_;
            return false;
        }
        if (nowMs - sinceMs_ < waitMs_) return false;
        sinceMs_ = nowMs;
        waitMs_ = retryMs_;
        ++starts_;
        return true;
    }

    uint32_t starts() const { return starts_; }

   private:
    uint32_t graceMs_;
    uint32_t retryMs_;
    uint32_t sinceMs_ = 0;
    uint32_t waitMs_ = 0;
    uint32_t starts_ = 0;
    bool silent_ = false;
};

}  // namespace advertising_watch
