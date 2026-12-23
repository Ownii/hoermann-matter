#include "core/health_gate.h"

namespace ota {

static constexpr uint32_t kLimitMs = 300000;

Verdict evaluate(bool wifiUp, bool matterUp, bool busUp, bool serverUp, uint32_t elapsedMs) {
    if (wifiUp && matterUp && busUp && serverUp) return Verdict::MarkValid;
    return elapsedMs >= kLimitMs ? Verdict::Rollback : Verdict::Wait;
}

}  // namespace ota
