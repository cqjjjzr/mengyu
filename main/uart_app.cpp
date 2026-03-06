#include "io.hpp"

#include "pm.hpp"

#include <esp_check.h>
#include <driver/uart.h>
#include <esp_log.h>
#include <esp_pm.h>
#include <esp_sleep.h>

namespace mengyu::io::uart
{
static const char* TAG = "IO/uart";
void uart_bus::run_trampoline(void* args)
{
    ESP_LOGI(TAG, "Entering UART Bus worker");
    auto weak = static_cast<std::weak_ptr<uart_bus>*>(args);
    while (true)
    {
        auto bus = weak->lock();
        // we need to hold the bus while waiting for the data to ensure that the ringbuffer is not destroyed.
        if (!bus)
            break;
        bus->tick_recv();
    }

    ESP_LOGI(TAG, "Exiting UART Bus worker");
    delete weak;
    vTaskDelete(nullptr);
}

void uart_bus::tick_recv()
{
    uart_event_t event;
    if (xQueueReceive(_uart_queue, &event, pdMS_TO_TICKS(max_wait_time_ms)) == pdPASS)
    {
        if (event.type != UART_DATA && event.type != UART_WAKEUP)
        {
            ESP_LOGW(TAG, "event %d", (int)event.type);
            return;
        }
        auto guard = _pm_lock.lock();
        auto v_pm_timer = pm::g_pm_timer;
        if (v_pm_timer)
            v_pm_timer->fire();
        size_t remaining = 0;  // at least read 80b
        ESP_ERROR_CHECK_WITHOUT_ABORT(uart_get_buffered_data_len(addr::uart_num, &remaining));
        remaining = remaining < 80 ? 80 : remaining;
        do
        {
            auto len = uart_read_bytes(
                addr::uart_num, _recv_buffer.data(), std::min(_recv_buffer.size(), remaining),
                pdMS_TO_TICKS(max_wait_time_ms)
            );
            if (len < 0)
            {
                ESP_LOGE(TAG, "Error reading from UART");
                return;
            }
            if (len == 0)
                return;
            if (auto h = _handler.load(std::memory_order_relaxed))
                h->on_recv(std::span(_recv_buffer.data(), len));
            ESP_ERROR_CHECK_WITHOUT_ABORT(uart_get_buffered_data_len(addr::uart_num, &remaining));
        } while (remaining > 0);
        char ub[16] = {0};
        uart_write_bytes(addr::uart_num, ub, 100);
    }
}

uart_bus::uart_bus()
    : _pm_lock(ESP_PM_NO_LIGHT_SLEEP, "uart")
{
    _recv_buffer.resize(uart_buffer_size);
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 122,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {
            .allow_pd = false,
            .backup_before_sleep = false,
        }
    };
#pragma GCC diagnostic pop
    ESP_ERROR_CHECK(uart_driver_install(addr::uart_num, uart_buffer_size, uart_buffer_size, 16, &_uart_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(addr::uart_num, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(addr::uart_num, pin::uart1_txd, pin::uart1_rxd, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE)
    );
    ESP_ERROR_CHECK(uart_set_wakeup_threshold(addr::uart_num, 3));
    ESP_LOGI(TAG, "UART driver installed");
}

uart_bus::~uart_bus()
{
    uart_driver_delete(addr::uart_num);
}

void uart_bus::setup()
{
    TaskHandle_t task = nullptr;
    auto ret =
        xTaskCreate(run_trampoline, "uart_worker", 16384, new std::weak_ptr(std::move(weak_from_this())), 2, &task);
    if (ret != pdPASS)
    {
        ESP_LOGE(TAG, "Error creating uart task");
        abort();
    }
    _task.store(task, std::memory_order_relaxed);
}

void uart_bus::set_baudrate(int baudrate)
{
    ESP_ERROR_CHECK(uart_set_baudrate(addr::uart_num, baudrate));
    ESP_LOGI(TAG, "UART speed set to %d", baudrate);
}

int uart_bus::send(std::span<uint8_t> data)
{
    return uart_write_bytes(addr::uart_num, data.data(), data.size());
}

}  // namespace mengyu::io::uart
