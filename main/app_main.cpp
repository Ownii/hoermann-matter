#include <fcntl.h>
#include <unistd.h>

#include <app/server/Server.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_matter.h>
#include <esp_matter_console.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <linenoise/linenoise.h>
#include <nvs_flash.h>
#include <platform/CHIPDeviceConfig.h>
#include <setup_payload/OnboardingCodesUtil.h>

#include "hcp_transport.h"
#include "log_store.h"
#include "matter_door.h"
#include "ota.h"

static_assert(CHIP_DEVICE_CONFIG_USE_TEST_SETUP_PIN_CODE != 20202021,
              "public default passcode: run tools/gen_secrets.sh");
static_assert(CHIP_DEVICE_CONFIG_USE_TEST_SETUP_DISCRIMINATOR != 3840,
              "public default discriminator: run tools/gen_secrets.sh");

// Overrides linenoise's weak default. Without a USB host, read() on the USB console fails at once
// instead of blocking, and the Matter shell would retry in a busy loop: that is the normal case
// once the board sits in the drive.
extern "C" void linenoiseSetReadCharacteristics()
{
    fcntl(fileno(stdin), F_SETFL, fcntl(fileno(stdin), F_GETFL) & ~O_NONBLOCK);
    linenoiseSetReadFunction([](int fd, void *buf, size_t len) -> ssize_t {
        ssize_t n;
        while ((n = read(fd, buf, len)) <= 0) {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
        return n;
    });
}

// These two errors persist across reboots. Aborting would be a boot loop that only USB can fix, so
// give up the stored data (pairing, Wi-Fi) instead; the board can be commissioned again over BLE.
static void init_nvs()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW("app", "NVS unusable (%s), erasing it: pairing is lost", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

// Matter itself opens the pairing window only at boot. Over IP only: BLE is off since the first
// pairing, Wi-Fi stays connected. A failed first pairing also ends up here, usually with the window
// still open.
static void reopen_pairing_window()
{
    chip::Server &server = chip::Server::GetInstance();
    chip::CommissioningWindowManager &window = server.GetCommissioningWindowManager();
    if (server.GetFabricTable().FabricCount() > 0 || window.IsCommissioningWindowOpen()) {
        return;
    }
    const CHIP_ERROR err = window.OpenBasicCommissioningWindow(
        chip::System::Clock::Seconds32(CHIP_DEVICE_CONFIG_DISCOVERY_TIMEOUT_SECS),
        chip::CommissioningWindowAdvertisement::kDnssdOnly);
    if (err == CHIP_NO_ERROR) {
        ESP_LOGI("app", "last pairing removed, pairing over Wi-Fi is open for %d s",
                 CHIP_DEVICE_CONFIG_DISCOVERY_TIMEOUT_SECS);
    } else {
        ESP_LOGE("app", "last pairing removed, cannot open pairing: %" CHIP_ERROR_FORMAT, err.Format());
    }
}

// Runs in the Matter task with the stack locked.
static void on_matter_event(const chip::DeviceLayer::ChipDeviceEvent *event, intptr_t)
{
    using namespace chip::DeviceLayer;
    if (event->Type == DeviceEventType::kServerReady) { // initialized and listening on the network
        ota_note_matter_ready();
    } else if (event->Type == DeviceEventType::kFabricRemoved) { // already out of the fabric table
        reopen_pairing_window();
    } else if (event->Type == DeviceEventType::kBLEDeinitialized) { // paired: until the next restart
        // Mains powered. Power saving costs seconds at times, but Wi-Fi needs it next to Bluetooth.
        const esp_err_t err = esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI("app", "Bluetooth is off, Wi-Fi power saving off: %s", esp_err_to_name(err));
    } else if (event->Type == DeviceEventType::kWiFiConnectivityChange) {
        if (event->WiFiConnectivityChange.Result == kConnectivity_Lost) { // IPv4_Lost comes 2 min later
            ota_note_wifi(false);
        }
    } else if (event->Type == DeviceEventType::kInterfaceIpAddressChanged) {
        const InterfaceIpChangeType change = event->InterfaceIpAddressChanged.Type;
        if (change == InterfaceIpChangeType::kIpV4_Assigned) {
            ota_note_wifi(true);
        } else if (change == InterfaceIpChangeType::kIpV4_Lost) {
            ota_note_wifi(false);
        }
    }
}

extern "C" void app_main()
{
    using namespace esp_matter;
    using namespace chip::app::Clusters;
    namespace feature = cluster::window_covering::feature;

    log_store_start();
    ota_start(); // before anything that may fail
    init_nvs();
    hcp_transport_start(); // before Matter: the drive expects replies early

    node::config_t node_config;
    node_t *node = node::create(&node_config, matter_door_on_attribute, nullptr);

    // Endpoint 1
    endpoint::window_covering::config_t cover_config;
    cover_config.window_covering.feature_flags = feature::lift::get_id() | feature::position_aware_lift::get_id();
    endpoint_t *cover = endpoint::window_covering::create(node, &cover_config, ENDPOINT_FLAG_NONE, nullptr);

    // esp-matter restores the current position from NVS. It is unknown until the drive reports it, so
    // reset it to null. The target position is not persisted and starts as null.
    esp_matter_attr_val_t unknown = esp_matter_nullable_uint16(nullable<uint16_t>());
    esp_err_t err = attribute::set_val(attribute::get(endpoint::get_id(cover), WindowCovering::Id,
                                                      WindowCovering::Attributes::CurrentPositionLiftPercent100ths::Id),
                                       &unknown, false);
    if (err != ESP_ERR_NOT_FINISHED) { // means: was already null
        ESP_ERROR_CHECK(err);
    }

    // Endpoint 2
    endpoint::on_off_light::config_t light_config;
    endpoint_t *light = endpoint::on_off_light::create(node, &light_config, ENDPOINT_FLAG_NONE, nullptr);

    ESP_ERROR_CHECK(esp_matter::start(on_matter_event));
    matter_door_init(endpoint::get_id(cover), endpoint::get_id(light));

    // No line editing. Matter only turns it off when no terminal answers at boot; with it on, every
    // prompt asks for the cursor position and swallows input if nothing answers, as in
    // tools/hoermann_sim.py after the monitor was closed.
    linenoiseSetDumbMode(1);
    console::wifi_register_commands();
    ESP_ERROR_CHECK(console::init());

    PrintOnboardingCodes(chip::RendezvousInformationFlags(chip::RendezvousInformationFlag::kBLE,
                                                          chip::RendezvousInformationFlag::kOnNetwork));
    ota_server_start();
}
