// A button that has to be held for 10 s.
#pragma once

#include <cstdint>
#include <optional>

class HoldButton {
public:
    // Call regularly. Returns true once per press. It has to be seen released first, so a line that
    // is stuck since boot never fires.
    bool held(bool pressed, uint32_t nowMs) {
        if (!pressed) releasedMs_ = nowMs;
        if (!releasedMs_ || nowMs - *releasedMs_ < kHoldMs) return false;
        releasedMs_.reset();
        return true;
    }

private:
    static constexpr uint32_t kHoldMs = 10000;

    std::optional<uint32_t> releasedMs_;  // last seen released; empty: ignore until the next release
};
