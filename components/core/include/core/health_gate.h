// Decides whether a freshly flashed OTA image stays.
#pragma once

#include <cstdint>

namespace ota {

enum class Verdict { Wait, MarkValid, Rollback };

Verdict evaluate(bool wifiUp, bool matterUp, bool busUp, uint32_t elapsedMs, uint32_t limitMs = 300000);

}  // namespace ota
