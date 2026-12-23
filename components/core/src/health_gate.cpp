#include "core/health_gate.h"

namespace ota {

static constexpr uint32_t kLimitMs = 300000;
static constexpr uint32_t kHealthyMs = 60000;

Verdict Trial::update(bool healthy, uint32_t nowMs) {
    if (!healthy) {
        healthyMs_.reset();
        if (nowMs - startMs_ >= kLimitMs) failed_ = true;
    } else if (!healthyMs_) {
        healthyMs_ = nowMs;
    }
    if (failed_) return Verdict::Rollback;
    return healthyMs_ && nowMs - *healthyMs_ >= kHealthyMs ? Verdict::MarkValid : Verdict::Wait;
}

}  // namespace ota
