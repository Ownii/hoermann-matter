#include "hcp_transport.h"

#include <vector>

#include <esp_err.h>
#include <esp_timer.h>
#include <sdkconfig.h>

#if CONFIG_HCP_TRANSPORT_CONSOLE
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <esp_console.h>
#else
#include <driver/gpio.h>
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#endif

static hcp::Engine s_engine;
static std::mutex s_mutex; // a FreeRTOS mutex underneath, so it inherits priority

hcp::Engine &hcp_engine()
{
    return s_engine;
}

std::mutex &hcp_mutex()
{
    return s_mutex;
}

uint32_t now_ms()
{
    return esp_timer_get_time() / 1000;
}

static std::vector<uint8_t> handle_frame(const uint8_t *frame, size_t len)
{
    std::lock_guard lock(s_mutex);
    return s_engine.handleFrame(frame, len, now_ms());
}

#if CONFIG_HCP_TRANSPORT_CONSOLE

// hcp <hex>: the line protocol of test/host/hcp_host.cpp, for tools/hoermann_sim.py --serial
static int hcp_command(int argc, char **argv)
{
    const char *hex = argc == 2 ? argv[1] : "";
    const size_t digits = strlen(hex);
    if (digits == 0 || digits % 2 || strspn(hex, "0123456789abcdefABCDEF") != digits) {
        printf("\nERR usage: hcp <hex>\n");
        return 0;
    }

    std::vector<uint8_t> frame;
    for (size_t i = 0; i < digits; i += 2) {
        const char byte[] = {hex[i], hex[i + 1], '\0'};
        frame.push_back(strtoul(byte, nullptr, 16));
    }

    std::string reply;
    for (uint8_t value : handle_frame(frame.data(), frame.size())) {
        char byte[3];
        snprintf(byte, sizeof(byte), "%02x", value);
        reply += byte;
    }
    // Matter prints a log line in several parts. The leading \n keeps the reply at the start of a
    // line when another task is in the middle of one.
    printf("\nHCP> %s\n", reply.empty() ? "-" : reply.c_str());
    return 0;
}

void hcp_transport_start()
{
    esp_console_cmd_t command = {};
    command.command = "hcp";
    command.help = "Handle a bus frame and print the reply";
    command.hint = "<hex>";
    command.func = hcp_command;
    ESP_ERROR_CHECK(esp_console_cmd_register(&command));
}

#else

static constexpr uart_port_t kUart = UART_NUM_1;
static constexpr gpio_num_t kTxPin = GPIO_NUM_17; // no DE pin: the board switches direction by itself
static constexpr gpio_num_t kRxPin = GPIO_NUM_18;
static constexpr uint8_t kFrameGapSymbols = 3; // silence that ends a frame, 0.6 ms
static constexpr int kRxBufferSize = 256;      // must exceed the 128-byte FIFO; frames are below 40 bytes

// No logging or other blocking calls in the loop: the drive reports an error when replies are late.
static void uart_task(void *)
{
    // Installed here so that the interrupt runs on the core of this task.
    QueueHandle_t events;
    ESP_ERROR_CHECK(uart_driver_install(kUart, kRxBufferSize, 0, 16, &events, 0));
    uart_config_t config = {};
    config.baud_rate = 57600;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_EVEN;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(kUart, &config));
    ESP_ERROR_CHECK(uart_set_pin(kUart, kTxPin, kRxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_set_rx_timeout(kUart, kFrameGapSymbols));

    uint8_t frame[kRxBufferSize];
    while (true) {
        uart_event_t event;
        xQueueReceive(events, &event, portMAX_DELAY);
        if (event.type != UART_DATA) { // overflow, buffer full, break, parity or framing error
            uart_flush_input(kUart);
            continue;
        }
        if (!event.timeout_flag) {
            continue; // the frame goes on, its bytes stay in the driver's buffer
        }
        // Take everything instead of event.size: after a flush, events of dropped bytes may be left.
        const int len = uart_read_bytes(kUart, frame, sizeof(frame), 0);
        if (len <= 0) {
            continue;
        }
        // If the transceiver echoes our reply, it ends up here as well. The engine ignores it.
        const std::vector<uint8_t> reply = handle_frame(frame, len);
        if (!reply.empty()) {
            uart_write_bytes(kUart, reply.data(), reply.size()); // fits the FIFO, returns at once
        }
    }
}

void hcp_transport_start()
{
    const BaseType_t created =
        xTaskCreatePinnedToCore(uart_task, "hcp", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

#endif
