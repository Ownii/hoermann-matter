#include "core/health_gate.h"

namespace ota {

Verdict evaluate(bool wifiUp, bool matterUp, bool busUp, uint32_t elapsedMs, uint32_t limitMs) {
    if (wifiUp && matterUp && busUp) return Verdict::MarkValid;
    return elapsedMs >= limitMs ? Verdict::Rollback : Verdict::Wait;
}

}  // namespace ota
