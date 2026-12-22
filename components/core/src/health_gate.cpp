#include "core/health_gate.h"

namespace ota {

static constexpr uint32_t kLimitMs = 300000;

Verdict evaluate(bool wifiUp, bool matterUp, bool busUp, uint32_t elapsedMs) {
    if (wifiUp && matterUp && busUp) return Verdict::MarkValid;
    return elapsedMs >= kLimitMs ? Verdict::Rollback : Verdict::Wait;
}

}  // namespace ota
