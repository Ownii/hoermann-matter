// Connects the HCP engine to the drive: RS485, or the USB console with CONFIG_HCP_TRANSPORT_CONSOLE.
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>

#include <esp_timer.h>

#include "core/hoermann.h"

void hcp_transport_start();

// Overflows, breaks, parity and framing errors on RS485.
extern std::atomic<uint32_t> hcp_uart_errors;

namespace hcp_detail {
extern hcp::Engine engine;
extern std::mutex mutex; // a FreeRTOS mutex underneath, so it inherits priority
} // namespace hcp_detail

// Returns f(engine, nowMs), called with the engine locked. Keep f short: replies to the drive wait.
// The time is read after locking. An older one would make the engine drop pending commands as expired.
template <class F>
auto with_hcp(F f)
{
    std::lock_guard lock(hcp_detail::mutex);
    const uint32_t now_ms = esp_timer_get_time() / 1000;
    return f(hcp_detail::engine, now_ms);
}
