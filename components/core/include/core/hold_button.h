// A button that has to be held for 10 s.
#pragma once

#include <cstdint>

class HoldButton {
public:
    // Call regularly. Returns true once per press. It has to be seen released first, so a line that
    // is stuck since boot never fires.
    bool held(bool pressed, uint32_t nowMs) {
        if (!pressed) {
            armed_ = true;
            releasedMs_ = nowMs;
        }
        if (!armed_ || nowMs - releasedMs_ < kHoldMs) return false;
        armed_ = false;
        return true;
    }

private:
    static constexpr uint32_t kHoldMs = 10000;

    bool armed_ = false;
    uint32_t releasedMs_ = 0;
};
