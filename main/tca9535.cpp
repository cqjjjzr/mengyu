#include "tca9535.hpp"
#include "io.hpp"

#include <esp_check.h>
#include <esp_log.h>
#include <driver/gpio.h>
#include <hal/gpio_ll.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <bit>

static const char* TAG = "IO/TCA9535";

namespace mengyu::periph
{
using namespace mengyu::io;
using namespace mengyu::io::i2c;

void tca9535_task_handler(void* arg);
void tca9535_isr_handler(void* arg);

namespace
{
constexpr UBaseType_t task_notify_idx = task_notify_idx_default;
constexpr uint32_t task_notify_bit = (1UL << 0);
const intptr_t poison_task = 0x1;
}  // namespace

esp_err_t tca9535::write_2_register(uint8_t reg_addr, uint16_t value_val)
{
    // SPI big endian, so the host will write MSB, LSB
    // However, when writing 2 registers, actually are doing little endian
    return _dev->write_reg_16(reg_addr, std::byteswap(value_val));
}

esp_err_t tca9535::read_2_register(uint8_t reg_addr, uint16_t* value_val)
{
    auto ret = _dev->read_reg_16(reg_addr, value_val);
    if (ret == ESP_OK)
        *value_val = std::byteswap(*value_val);
    return ret;
}

tca9535::tca9535(i2c_device* dev)
    : _dev(dev)
{
}

tca9535::~tca9535()
{
    gpio_isr_handler_remove(pin::gpio_int);  // ignore error
    // weak_ptr::lock will return nullptr when the dtor is being executed...
    const auto t = _task.exchange(nullptr, std::memory_order_relaxed);
    if (t && t != reinterpret_cast<TaskHandle_t>(poison_task))
        xTaskNotifyIndexed(t, task_notify_idx, task_notify_bit, eSetBits);
    // No need to vTaskDelete here - the target task will self-delete
}

esp_err_t tca9535::setup()
{
    ESP_LOGI(TAG, "Initializing TCA9535 IO Expander...");
    _write_state.store(0, std::memory_order_relaxed);
    _read_state.store(0, std::memory_order_relaxed);
    _dev->assert_device_present();

    // Disable Polarity Inversion for all
    // Write into 2 ports at once
    ESP_RETURN_ON_ERROR(write_2_register(0x04, 0x0000), TAG, "Error initializing TCA9535: disable p.i.");

    // Clear all output pins
    ESP_RETURN_ON_ERROR(write_2_register(0x02, 0x0000), TAG, "Error initializing TCA9535: clear output");

    // Configure Modes
    uint16_t port_mode = 0;  // need to negate since 1: input, 0: output for TCA9535
    for (const auto p : pin::ex_output_pins)
        port_mode |= 1 << p;
    ESP_LOGI(TAG, "Setting mode %u", ~port_mode);
    ESP_RETURN_ON_ERROR(write_2_register(0x06, ~port_mode), TAG, "Error initializing TCA9535: set mode");

    // Clear input interrupts
    uint16_t disposed = 0;
    ESP_RETURN_ON_ERROR(read_2_register(0x00, &disposed), TAG, "Error initializing TCA9535: read");

    init_interrupts();
    return ESP_OK;
}

void tca9535::init_interrupts()
{
    TaskHandle_t task = nullptr;
    auto ret = xTaskCreate(
        tca9535_task_handler, "tca9535_task_handler", 8192, new std::weak_ptr(std::move(weak_from_this())), 5, &task
    );
    if (ret != pdPASS || !task)
    {
        ESP_LOGE(TAG, "Error creating tca9535 task");
        abort();
    }
    _task.store(task, std::memory_order_relaxed);

    gpio_isr_handler_remove(pin::gpio_int);  // ignore error
    ESP_ERROR_CHECK(gpio_sleep_set_direction(pin::gpio_int, GPIO_MODE_INPUT));
    ESP_ERROR_CHECK(gpio_sleep_set_pull_mode(pin::gpio_int, GPIO_FLOATING));
    ESP_ERROR_CHECK(gpio_wakeup_enable(pin::gpio_int, GPIO_INTR_LOW_LEVEL));
    ESP_ERROR_CHECK(gpio_set_intr_type(pin::gpio_int, GPIO_INTR_LOW_LEVEL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(pin::gpio_int, tca9535_isr_handler, this));
}

esp_err_t tca9535::update_read_state()
{
    uint16_t read_state;
    ESP_RETURN_ON_ERROR(read_2_register(0x00, &read_state), TAG, "Error reading TCA9535");
    ESP_LOGI(TAG, "Read %u", read_state);
    _read_state.store(read_state);
    for (auto i = 0; i < _listeners.size(); ++i)
    {
        auto expected_handle = _listeners[i].load(std::memory_order_relaxed);
        // poison_task is a lightweight lock.
        auto pt = reinterpret_cast<TaskHandle_t>(poison_task);
        while (expected_handle != nullptr)
        {
            assert(expected_handle != pt);
            if (_listeners[i].compare_exchange_strong(expected_handle, pt, std::memory_order_acq_rel))
            {
                xTaskNotifyIndexed(expected_handle, listener_notify_idx, (1 << i) & read_state, eSetValueWithOverwrite);
                _listeners[i].store(expected_handle, std::memory_order_release);
                break;
            }
            usleep(1000);
        }
    }
    return ESP_OK;
}

esp_err_t tca9535::update_write_state()
{
    ESP_RETURN_ON_ERROR(
        write_2_register(0x02, _write_state.load(std::memory_order_relaxed)), TAG, "Error writing TCA9535"
    );
    return ESP_OK;
}

esp_err_t tca9535::update_write_state(uint16_t value)
{
    _write_state.store(value, std::memory_order_relaxed);
    return update_write_state();
}

esp_err_t tca9535::update_write_state_single_bit(uint8_t bit, bool value)
{
    auto expected = _write_state.load(std::memory_order_relaxed);
    while (true)
    {
        auto new_value = (expected & ~(1 << bit)) | (value << bit);
        if (_write_state.compare_exchange_weak(expected, new_value, std::memory_order_relaxed))
            break;
        usleep(1000);
    }
    return update_write_state();
}

void tca9535::register_listener(uint8_t pin, TaskHandle_t listener)
{
    if (pin >= max_p_port)
        return;
    auto current = _listeners[pin].load(std::memory_order_relaxed);
    while (true)
    {
        if (current == listener)
            return;
        auto pt = reinterpret_cast<TaskHandle_t>(poison_task);
        if (current == pt)
        {
            taskYIELD();
            current = _listeners[pin].load(std::memory_order_relaxed);
            continue;
        }
        if (current != nullptr && listener != nullptr)
            assert(false && "current slot is not empty");
        if (_listeners[pin].compare_exchange_strong(current, listener, std::memory_order_acq_rel))
            break;
        usleep(1000);
    }
}

void tca9535_task_handler(void* arg)
{
    ESP_LOGI(TAG, "TCA9535 worker Task started");
    const auto weak = static_cast<std::weak_ptr<tca9535>*>(arg);
    {
        const auto dev = weak->lock();
        if (dev == nullptr)
            goto exit;
        if (const auto err = dev->update_read_state(); err != ESP_OK)
            ESP_LOGW(TAG, "Error updating TCA9535: %d", err);
    }
    while (true)
    {
        xTaskNotifyWaitIndexed(task_notify_idx, 0x00, task_notify_bit, NULL, pdMS_TO_TICKS(tca9535::max_idle_ms));
        const auto dev = weak->lock();
        if (dev == nullptr)
            break;
        while (true)
        {
            if (const auto err = dev->update_read_state(); err != ESP_OK)
            ESP_LOGW(TAG, "Error updating TCA9535: %d", err);
            if (!gpio_get_level(pin::gpio_int))
                usleep(1000);
            else
                break;
        }
        gpio_intr_enable(pin::gpio_int);
    }
exit:
    ESP_LOGI(TAG, "TCA9535 worker Task exiting");
    delete weak;
    vTaskDelete(nullptr);
    // weak is probably leaked if terminated before vTaskDelete, but little can we do to help that
}

void IRAM_ATTR tca9535_isr_handler(void* arg)
{
    // ESP_EARLY_LOGI(TAG, "On interrupt");
    gpio_intr_disable(pin::gpio_int);
    const auto dev = static_cast<tca9535*>(arg);
    if (auto t = dev->_task.load(std::memory_order_relaxed); t)
    {
        BaseType_t woken = pdFALSE;
        xTaskNotifyIndexedFromISR(dev->_task, task_notify_idx, task_notify_bit, eSetBits, &woken);
        if (woken == pdTRUE)
            portYIELD_FROM_ISR();
    }
    // weak is leaked, but little can we do to help that
    // not 100% safe to save the arg in tca9535 class and delete when removing ISR: multiprocessor system?
}
}  // namespace mengyu::periph
