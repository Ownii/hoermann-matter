#include "log_store.h"

#include <cinttypes>
#include <cstdarg>
#include <cstdio>
#include <mutex>

#include <esp_app_desc.h>
#include <esp_attr.h>
#include <esp_core_dump.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lib/support/logging/CHIPLogging.h>
#include <platform/logging/LogV.h>
#include <sdkconfig.h>

#if CONFIG_HCP_TRANSPORT_CONSOLE
#include <esp_console.h>
#endif

#include "core/log_ring.h"

static const char TAG[] = "log";

static __NOINIT_ATTR LogRing ring;
static std::mutex mutex; // for the ring and the line
static char line[256];   // not on the stack: some tasks that log have little of it
static vprintf_like_t console;
static TaskHandle_t unfinished; // task whose line goes on: the Wi-Fi driver writes its lines in parts

static void store(const char *prefix, const char *format, va_list args)
{
    std::lock_guard lock(mutex);
    size_t len = snprintf(line, sizeof(line), "%s", prefix);
    const int text = vsnprintf(line + len, sizeof(line) - len, format, args);
    if (text < 0) {
        return;
    }
    len += text;
    if (len >= sizeof(line)) { // cut off
        len = sizeof(line) - 1;
    }
    const bool finished = *prefix || (len > 0 && line[len - 1] == '\n');
    while (len > 0 && line[len - 1] == '\n') {
        --len;
    }
    const TaskHandle_t task = xTaskGetCurrentTaskHandle();
    if (*prefix || unfinished != task) {
        if (!isLogWorthy({line, len})) {
            return;
        }
        if (unfinished) {
            ring.append("\n");
        }
    }
    ring.append({line, len});
    if (finished) {
        ring.append("\n");
    }
    unfinished = finished ? nullptr : task;
}

static int log_line(const char *format, va_list args)
{
    va_list copy;
    va_copy(copy, args);
    store("", format, copy);
    va_end(copy);
    return console(format, args);
}

// Matter prints the start of its lines past the log functions, so its errors need their own way.
static void log_matter(const char *module, uint8_t category, const char *format, va_list args)
{
    if (category == chip::Logging::kLogCategory_Error) {
        char prefix[40];
        snprintf(prefix, sizeof(prefix), "E (%" PRIu32 ") chip[%s]: ", esp_log_timestamp(), module);
        va_list copy;
        va_copy(copy, args);
        store(prefix, format, copy);
        va_end(copy);
    }
    chip::Logging::Platform::LogV(module, category, format, args);
}

static const char *reset_reason()
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_SW: return "restart by the firmware";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog, something hung";
    case ESP_RST_BROWNOUT: return "supply voltage too low";
    case ESP_RST_USB: return "over USB";
    default: return "other";
    }
}

void log_store_start()
{
    ring.begin();
    console = esp_log_set_vprintf(log_line);
    chip::Logging::SetLogRedirectCallback(log_matter);
    ESP_LOGI(TAG, "---- start of %s, reason: %s (%d)", esp_app_get_description()->version, reset_reason(),
             esp_reset_reason());

#if CONFIG_HCP_TRANSPORT_CONSOLE
    esp_console_cmd_t command = {};
    command.command = "crash";
    command.help = "Crash, to test the log";
    command.func = [](int, char **) -> int { abort(); };
    ESP_ERROR_CHECK(esp_console_cmd_register(&command));
#endif
}

// The crash itself stays in flash, also without power. It holds stacks with keys and passwords, so
// only this summary leaves the board.
static void send_last_crash(httpd_req_t *req, char *text, size_t size)
{
    esp_core_dump_summary_t crash;
    if (esp_core_dump_get_summary(&crash) != ESP_OK) {
        httpd_resp_sendstr_chunk(req, "last crash: none\n");
        return;
    }
    char reason[120] = "";
    esp_core_dump_get_panic_reason(reason, sizeof(reason)); // empty for example for a bad memory access
    snprintf(text, size, "last crash: task %.16s, cause %" PRIu32 ", address 0x%08" PRIx32 " %s\n  firmware %.9s, backtrace",
             crash.exc_task, crash.ex_info.exc_cause, crash.ex_info.exc_vaddr, reason,
             reinterpret_cast<const char *>(crash.app_elf_sha256));
    httpd_resp_sendstr_chunk(req, text);
    for (uint32_t i = 0; i < crash.exc_bt_info.depth && i < 16; ++i) {
        snprintf(text, size, " 0x%08" PRIx32, crash.exc_bt_info.bt[i]);
        httpd_resp_sendstr_chunk(req, text);
    }
    httpd_resp_sendstr_chunk(req, "\n");
}

esp_err_t log_store_handle_get(httpd_req_t *req)
{
    char text[512];
    httpd_resp_set_type(req, "text/plain; charset=utf-8");

    wifi_ap_record_t ap = {};
    esp_wifi_sta_get_ap_info(&ap);
    snprintf(text, sizeof(text), "%s, firmware %.9s\nup %" PRId64 " s, free memory %u, lowest %u, Wi-Fi %d dBm\n",
             esp_app_get_description()->version, esp_app_get_elf_sha256_str(), esp_timer_get_time() / 1000000,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT)), ap.rssi);
    httpd_resp_sendstr_chunk(req, text);
    send_last_crash(req, text, sizeof(text));
    httpd_resp_sendstr_chunk(req, "\n(milliseconds since the start)\n");

    uint32_t pos = 0;
    while (true) {
        size_t len;
        {
            std::lock_guard lock(mutex);
            len = ring.read(pos, text, sizeof(text));
        }
        if (len == 0) {
            return httpd_resp_send_chunk(req, nullptr, 0);
        }
        if (httpd_resp_send_chunk(req, text, len) != ESP_OK) {
            return ESP_FAIL; // the client is gone
        }
    }
}
