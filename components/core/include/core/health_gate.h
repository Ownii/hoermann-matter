// Decides whether a freshly flashed OTA image stays.
#pragma once

#include <cstdint>

namespace ota {

enum class Verdict { Wait, MarkValid, Rollback };

// serverUp: the HTTP server for the next update runs. Without it, only USB could replace the image.
Verdict evaluate(bool wifiUp, bool matterUp, bool busUp, bool serverUp, uint32_t elapsedMs);

}  // namespace ota
