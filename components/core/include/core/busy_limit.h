// Ends waiting for a door that is reported busy for ever.
#pragma once

#include <cstdint>

class BusyLimit {
public:
    // Call regularly, also while nobody waits. Returns busy, but false once it lasted 5 min without
    // a break: no movement takes that long, so the report is wrong. Without this limit, a drive or a
    // decoding error that reports a movement for ever would block updates and restarts for good.
    bool blocks(bool busy, uint32_t nowMs) {
        if (!busy) {
            idleMs_ = nowMs;
            over_ = false;
        } else if (nowMs - idleMs_ >= kLimitMs) {
            over_ = true;
        }
        return busy && !over_;
    }

private:
    static constexpr uint32_t kLimitMs = 300000;

    uint32_t idleMs_ = 0;  // since boot
    bool over_ = false;
};
