// Decides whether a freshly flashed OTA image stays.
#pragma once

#include <cstdint>
#include <optional>

namespace ota {

enum class Verdict { Wait, MarkValid, Rollback };

// The image stays after 60 s of health without a break, so one that crashes soon after the start
// does not. The first 60 s have to begin within 300 s. After that, any break is a rollback.
class Trial {
public:
    explicit Trial(uint32_t startMs) : startMs_(startMs) {}

    // Call regularly. A rollback is final.
    Verdict update(bool healthy, uint32_t nowMs);

private:
    uint32_t startMs_;
    std::optional<uint32_t> healthyMs_;  // healthy since then
    bool failed_ = false;
};

}  // namespace ota
