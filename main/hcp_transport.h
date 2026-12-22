// Connects the HCP engine to the drive: RS485, or the USB console with CONFIG_HCP_TRANSPORT_CONSOLE.
#pragma once

#include <cstdint>
#include <mutex>

#include "core/hoermann.h"

// Hold hcp_mutex() for every engine call, but only briefly: replies to the drive wait for it.
// Call now_ms() after locking. An older time makes the engine drop pending commands as expired.
hcp::Engine &hcp_engine();
std::mutex &hcp_mutex();
uint32_t now_ms();

void hcp_transport_start();
