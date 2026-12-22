#include <fcntl.h>
#include <unistd.h>

#include <esp_err.h>
#include <esp_matter.h>
#include <esp_matter_console.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <linenoise/linenoise.h>
#include <nvs_flash.h>
#include <platform/CHIPDeviceConfig.h>
#include <setup_payload/OnboardingCodesUtil.h>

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
            vTaskDelay(1);
        }
        return n;
    });
}

extern "C" void app_main()
{
    using namespace esp_matter;
    using namespace cluster::window_covering;

    ESP_ERROR_CHECK(nvs_flash_init());

    node::config_t node_config;
    node_t *node = node::create(&node_config, nullptr, nullptr);

    // Endpoint 1. The position attributes default to null (unknown).
    endpoint::window_covering::config_t cover_config;
    cover_config.window_covering.feature_flags = feature::lift::get_id() | feature::position_aware_lift::get_id();
    endpoint::window_covering::create(node, &cover_config, ENDPOINT_FLAG_NONE, nullptr);

    // Endpoint 2
    endpoint::on_off_light::config_t light_config;
    endpoint::on_off_light::create(node, &light_config, ENDPOINT_FLAG_NONE, nullptr);

    ESP_ERROR_CHECK(esp_matter::start(nullptr));

    console::wifi_register_commands();
    ESP_ERROR_CHECK(console::init());

    PrintOnboardingCodes(chip::RendezvousInformationFlags(chip::RendezvousInformationFlag::kBLE,
                                                          chip::RendezvousInformationFlag::kOnNetwork));
}
