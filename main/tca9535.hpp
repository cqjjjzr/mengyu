#pragma once

#include "io.hpp"

#include <esp_err.h>
#include <FreeRTOS/FreeRTOS.h>
#include <FreeRTOS/task.h>
#include <memory>
#include <atomic>

namespace mengyu::periph
{
class tca9535 : public std::enable_shared_from_this<tca9535>
{
    friend void tca9535_isr_handler(void* arg);
    static constexpr uint8_t max_p_port = 020;  // = 16

    std::atomic_bool _deleted = false;
    io::i2c::i2c_device* _dev;
    std::atomic_uint16_t _read_state = {0};
    std::atomic_uint16_t _write_state = {0};
    std::atomic<TaskHandle_t> _task = nullptr;
    std::array<std::atomic<TaskHandle_t>, max_p_port> _listeners = {};

    esp_err_t write_2_register(uint8_t reg_addr, uint16_t value_val);
    esp_err_t read_2_register(uint8_t reg_addr, uint16_t* value_val);
    void init_interrupts();

public:
    static constexpr int max_idle_ms = 20000;
    static constexpr uint8_t listener_notify_idx = io::task_notify_idx_default;

    explicit tca9535(io::i2c::i2c_device* dev);
    ~tca9535();

    esp_err_t setup();
    esp_err_t update_read_state();
    esp_err_t update_write_state();
    esp_err_t update_write_state(uint16_t value);
    esp_err_t update_write_state_single_bit(uint8_t bit, bool value);
    uint16_t get_read_state() const { return _read_state.load(std::memory_order_relaxed); }
    uint16_t get_write_state() const { return _write_state; }
    void register_listener(uint8_t pin, TaskHandle_t listener);

    tca9535(const tca9535 &other) = delete;
    tca9535(tca9535 &&other) noexcept = delete;
    tca9535 &operator=(const tca9535 &other) = delete;
    tca9535 &operator=(tca9535 &&other) noexcept = delete;
};

}  // namespace mengyu::periph
