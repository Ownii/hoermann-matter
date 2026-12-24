#include "ota.h"

#include <atomic>
#include <cinttypes>
#include <cstring>
#include <optional>

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_err.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_matter.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "core/busy_limit.h"
#include "core/health_gate.h"
#include "core/hold_button.h"
#include "hcp_transport.h"
#include "log_store.h"

static constexpr char TAG[] = "ota";

static constexpr gpio_num_t kBootButton = GPIO_NUM_0;
static constexpr uint32_t kRetryMs = 10000; // after a restart or a flash write that did not work
// A client that sends very slowly must not block the server for ever. --max-time in
// tools/ota_push.sh is a bit longer, so that the answer arrives.
static constexpr int64_t kMaxUploadUs = 600 * 1000000LL;
static constexpr size_t kSectorSize = 4096;
static constexpr uint32_t kPauseTimeoutMs = 3000; // the drive asks several times a second
static constexpr uint32_t kDriveAsksMs = 10000;    // silent for longer: it does not poll at the moment
static constexpr uint32_t kBusGapMs = 40;         // no frame for this long: none is under way

static std::atomic<bool> wifi_up{false};
static std::atomic<bool> matter_ready{false};
static std::atomic<bool> server_up{false};
static std::atomic<bool> on_trial{false};      // new image, not yet marked valid
static std::atomic<bool> restarting{false};    // the supervisor left the bus for good
static std::atomic<bool> update_ready{false};  // the next restart boots the uploaded image

// At the limit, a partial target or a stop may get lost, and the drive runs to its end stop.
static BusyLimit busy_limit; // guarded by with_hcp()

static bool door_busy()
{
    return with_hcp(
        [](hcp::Engine &engine, uint32_t now_ms) { return busy_limit.blocks(engine.doorBusy(now_ms), now_ms); });
}

// Logs when the bus comes up or goes down, and every minute while it is down.
static bool check_bus(uint32_t now_ms)
{
    static bool logged_up = false;
    static uint32_t logged_ms = 0;
    bool up;
    const hcp::Status status = with_hcp([&](hcp::Engine &engine, uint32_t now_ms) {
        up = engine.busAlive(now_ms);
        return engine.status();
    });
    if (up != logged_up || (!up && now_ms - logged_ms >= 60000)) {
        logged_up = up;
        logged_ms = now_ms;
        ESP_LOG_LEVEL(up ? ESP_LOG_INFO : ESP_LOG_WARN, "hcp",
                      "bus %s, since boot: %" PRIu32 " good frames, %" PRIu32 " rejected, %" PRIu32 " UART errors",
                      up ? "up" : "down", status.goodFrames, status.frames - status.goodFrames, hcp_uart_errors.load());
    }
    static uint32_t logged_silence_ms = 500;
    if (status.longestSilenceMs >= 2 * logged_silence_ms) {
        logged_silence_ms = status.longestSilenceMs;
        ESP_LOGI("hcp", "the drive was silent for %" PRIu32 " ms", status.longestSilenceMs);
    }
    return up;
}

// After a forced update the drive has probably dropped the board. It needs a power cycle, which would
// end the trial, so that trial cannot wait for the bus. Survives the restart, not a power cycle.
// Has to keep its address between builds (behind the log ring); if not, the trial just needs the bus.
static constexpr uint32_t kBusOptional = 0x4E4F4255;
static RTC_NOINIT_ATTR uint32_t next_trial;
static bool bus_optional = false;

static ota::Verdict trial_verdict(bool bus_up, uint32_t now_ms)
{
    static ota::Trial trial;
    // Without the server, only USB could replace the image.
    const bool healthy = wifi_up && matter_ready && (bus_up || bus_optional) && server_up;
    static uint32_t logged_ms = 0;
    if (now_ms - logged_ms >= 10000) {
        logged_ms = now_ms;
        ESP_LOGW(TAG, "new firmware on trial: wifi %d, matter %d, bus %d, server %d", wifi_up.load(),
                 matter_ready.load(), bus_up, server_up.load());
    }
    return trial.update(healthy, now_ms);
}

static void keep_firmware()
{
    const esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cannot mark the new firmware as valid: %s", esp_err_to_name(err));
        return;
    }
    on_trial = false;
}

// The image is still pending, so the bootloader marks it as aborted and starts the previous one. If
// that is damaged, the bootloader starts this one again, no longer on trial: uploads work then.
// esp_ota_mark_app_invalid_rollback_and_reboot() would first check the previous image here, and stay
// in this one if that fails, for example because it uses up the memory.
static void roll_back()
{
    ESP_LOGE(TAG, "new firmware does not work, going back to the previous one");
    esp_restart();
}

enum class Leave { Agreed, Refused, DoorMoves };

// Flash writes stall both cores, a restart takes seconds: the bus would go unanswered, and the drive
// would drop the board until its next power cycle. So ask it for a pause first. If it does not poll
// at the moment, there is nothing to wait for, but it gets the same answer when it comes back.
static Leave leave_bus(bool door_may_move)
{
    bool drive_asks = false;
    const bool door_stands = with_hcp([&](hcp::Engine &engine, uint32_t now_ms) {
        if (!door_may_move && busy_limit.blocks(engine.doorBusy(now_ms), now_ms)) {
            return false;
        }
        drive_asks = engine.status().goodFrames > 0 && now_ms - engine.status().lastFrameMs < kDriveAsksMs;
        engine.pause();
        return true;
    });
    if (!door_stands) {
        return Leave::DoorMoves;
    }
    bool agreed = !drive_asks;
    for (uint32_t waited_ms = 0; drive_asks && waited_ms < kPauseTimeoutMs; waited_ms += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));
        bool gap = false;
        const bool paused = with_hcp([&](hcp::Engine &engine, uint32_t now_ms) {
            gap = now_ms - engine.status().lastFrameMs >= kBusGapMs;
            return engine.paused();
        });
        agreed = agreed || paused;
        if (paused && gap) {
            break;
        }
    }
    ESP_LOG_LEVEL(agreed ? ESP_LOG_INFO : ESP_LOG_WARN, "hcp", "%s",
                  !drive_asks ? "going quiet, the drive does not ask" :
                  agreed      ? "the drive agreed to a pause" :
                                "the drive did not agree to a pause");
    return agreed ? Leave::Agreed : Leave::Refused;
}

static void return_to_bus()
{
    with_hcp([](hcp::Engine &engine, uint32_t) {
        if (!restarting) { // checked under the lock: the supervisor sets it before its own pause
            engine.resume();
        }
    });
}

// Everything that restarts the board, the trial of a new image, and the log of the bus.
static void supervisor_task(void *)
{
    HoldButton button;
    bool reset_requested = false;
    std::optional<uint32_t> attempt_ms;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(100));
        const uint32_t now_ms = esp_timer_get_time() / 1000; // since boot
        if (button.held(gpio_get_level(kBootButton) == 0, now_ms)) {
            ESP_LOGW(TAG, "BOOT button held: factory reset");
            reset_requested = true;
        }
        const bool busy = door_busy(); // every time, for its limit
        const bool bus_up = check_bus(now_ms);
        const ota::Verdict verdict = on_trial ? trial_verdict(bus_up, now_ms) : ota::Verdict::Wait;
        if (!reset_requested && !update_ready && verdict == ota::Verdict::Wait) {
            continue;
        }
        if (busy || (attempt_ms && now_ms - *attempt_ms < kRetryMs)) {
            continue;
        }

        attempt_ms = now_ms;
        if (verdict != ota::Verdict::MarkValid || reset_requested || update_ready) {
            restarting = true;
            leave_bus(true); // restarts in any case
        }
        if (reset_requested) {
            esp_matter::factory_reset(); // restarts from the Matter task
        } else if (update_ready) {
            ESP_LOGI(TAG, "restarting into the new firmware");
            esp_restart();
        } else if (verdict == ota::Verdict::MarkValid) {
            ESP_LOGI(TAG, "new firmware works, keeping it");
            keep_firmware();
        } else {
            roll_back();
        }
    }
}

void ota_start()
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    // An image flashed over USB is not on trial: the bootloader marks it valid.
    on_trial = esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY;
    bus_optional = on_trial && next_trial == kBusOptional;
    next_trial = 0;
    ESP_LOGI(TAG, "running from %s%s%s", running->label, on_trial ? ", new firmware on trial" : "",
             bus_optional ? ", also without the bus" : "");

    gpio_config_t config = {};
    config.pin_bit_mask = 1ULL << kBootButton;
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&config));

    const BaseType_t created = xTaskCreate(supervisor_task, "supervisor", 4096, nullptr, 2, nullptr);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

void ota_note_wifi(bool up)
{
    wifi_up = up;
}

void ota_note_matter_ready()
{
    matter_ready = true;
}

struct Answer {
    const char *status; // nullptr: go on
    const char *text;
};

static Answer receive_image(httpd_req_t *req, esp_ota_handle_t ota)
{
    char buffer[1024];
    size_t received = 0;
    const int64_t until_us = esp_timer_get_time() + kMaxUploadUs;
    while (received < req->content_len) {
        const int len = httpd_req_recv(req, buffer, sizeof(buffer));
        if (len <= 0) { // timeout or disconnect
            return {"400 Bad Request", "upload incomplete"};
        }
        if (esp_timer_get_time() >= until_us) {
            return {"408 Request Timeout", "aborted, the upload took longer than 10 minutes"};
        }
        if (door_busy()) {
            return {"409 Conflict", "aborted, the door started to move: try again when it stands"};
        }
        if (const esp_err_t err = esp_ota_write(ota, buffer, len); err != ESP_OK) {
            return {"400 Bad Request", err == ESP_ERR_OTA_VALIDATE_FAILED ? "not a firmware image" : "flash write failed"};
        }
        const size_t sector = received / kSectorSize;
        received += len;
        if (received / kSectorSize != sector) {
            vTaskDelay(pdMS_TO_TICKS(10)); // the idle task needs time as well, else the watchdog bites
        }
    }
    return {};
}

static Answer write_image(httpd_req_t *req, const esp_partition_t *slot)
{
    esp_ota_handle_t ota;
    if (esp_ota_begin(slot, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) { // leaves no handle behind
        return {"400 Bad Request", "cannot start the update"};
    }
    if (const Answer failure = receive_image(req, ota); failure.status) {
        esp_ota_abort(ota);
        return failure;
    }
    // Checks the signature against the key of the running image. Frees the handle in any case.
    if (esp_ota_end(ota) != ESP_OK) {
        return {"400 Bad Request", "image damaged or not signed with the key of this board"};
    }
    if (esp_ota_set_boot_partition(slot) != ESP_OK) {
        return {"400 Bad Request", "cannot activate the image"};
    }
    return {"200 OK", "update installed, the board restarts as soon as the door stands"};
}

static Answer install(httpd_req_t *req)
{
    if (restarting) {
        return {"409 Conflict", "the board is about to restart: try again in a minute"};
    }
    if (update_ready) {
        return {"409 Conflict", "an update is already installed, the board restarts as soon as the door stands"};
    }
    if (on_trial) { // esp_ota_begin() would refuse as well
        return {"409 Conflict", "the running firmware is still on trial: try again in a few minutes"};
    }
    const esp_partition_t *slot = esp_ota_get_next_update_partition(nullptr);
    if (req->content_len == 0 || req->content_len > slot->size) { // 0: also without Content-Length
        return {"413 Content Too Large", "Content-Length is missing or larger than the slot for the firmware"};
    }

    // The way out if a drive never agrees.
    char query[8] = "";
    const bool force = httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK && strcmp(query, "force") == 0;
    const Leave left = leave_bus(false);
    if (left == Leave::DoorMoves) {
        return {"409 Conflict", "the door is moving: try again when it stands"};
    }
    Answer answer = {"503 Service Unavailable", "the drive did not agree to a pause: try again, or see --force in the README"};
    if (left == Leave::Agreed || force) {
        const uint32_t frames_before = with_hcp([](hcp::Engine &engine, uint32_t) { return engine.status().goodFrames; });
        answer = write_image(req, slot);
        const uint32_t frames = with_hcp([](hcp::Engine &engine, uint32_t) { return engine.status().goodFrames; });
        ESP_LOGI("hcp", "%" PRIu32 " good frames during the upload", frames - frames_before);
    }
    if (answer.status[0] != '2') {
        return_to_bus();
    } else if (force) { // even if it agreed: it may not take the board back
        next_trial = kBusOptional;
    }
    return answer;
}

// The server handles one request at a time, so there are no parallel uploads.
static esp_err_t handle_upload(httpd_req_t *req)
{
    ESP_LOGI(TAG, "upload, %u bytes", static_cast<unsigned>(req->content_len));
    const Answer answer = install(req);
    const bool installed = answer.status[0] == '2';
    ESP_LOG_LEVEL(installed ? ESP_LOG_INFO : ESP_LOG_WARN, TAG, "%s: %s", answer.status, answer.text);

    char body[128];
    snprintf(body, sizeof(body), "%s\n", answer.text);
    httpd_resp_set_status(req, answer.status);
    httpd_resp_sendstr(req, body); // if this fails, the client is gone
    if (installed) {
        vTaskDelay(pdMS_TO_TICKS(500)); // let the answer out
        update_ready = true;
        return ESP_OK;
    }
    // Closing the connection while the client still sends would reset it, and the client might never
    // see the answer. So read on until it stops, but not for ever.
    const int64_t until_us = esp_timer_get_time() + 5000000;
    while (esp_timer_get_time() < until_us && httpd_req_recv(req, body, sizeof(body)) > 0) {
    }
    return ESP_FAIL; // closes the connection
}

void ota_server_start()
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.task_priority = 1; // like Matter
    config.stack_size = 8192; // for the signature check
    config.recv_wait_timeout = 30; // a weak Wi-Fi in the garage must not end an upload
    config.lru_purge_enable = true; // connections of vanished clients must not block the next upload

    httpd_uri_t upload = {};
    upload.uri = "/ota";
    upload.method = HTTP_POST;
    upload.handler = handle_upload;

    httpd_uri_t log = {};
    log.uri = "/log";
    log.method = HTTP_GET;
    log.handler = [](httpd_req_t *req) { return log_store_handle_get(req); };

    httpd_handle_t server;
    esp_err_t err = httpd_start(&server, &config);
    if (err == ESP_OK) {
        err = httpd_register_uri_handler(server, &upload);
        httpd_register_uri_handler(server, &log); // updates matter more, so its failure is no error
    }
    if (err != ESP_OK) { // the door still works, so keep going
        ESP_LOGE(TAG, "no updates possible, HTTP server failed: %s", esp_err_to_name(err));
        return;
    }
    server_up = true;
}
