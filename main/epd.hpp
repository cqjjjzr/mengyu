#pragma once

#include <esp_err.h>
#include <driver/spi_master.h>
#include <cstdint>
#include <functional>
#include <span>
#include <memory>
#include <atomic>

namespace mengyu::periph::epd
{

class waveshare_2in9_v2
{
    // Waveshare 2.9in, probably SSD1680 IC
public:
    static constexpr size_t lut_size = 153;
    static constexpr int32_t max_wait_time_ms = 2500;
    using check_busy_func_t = std::function<bool()>;
    enum class init_mode
    {
        full = 0,
        fast,
        invalid,
        // partial
    };

private:
    static const uint8_t lut_partial_update[];
    static const uint8_t lut_20_30[];
    static const uint8_t lut_full_fast[];
    static const uint8_t lut_gray4[];

    spi_device_handle_t _dev = nullptr;
    std::atomic_bool _transmitting = false;
    bool _current_dc_level = false;  // no need to atomic, the SPI driver is executed on this task
    check_busy_func_t _check_busy;
    uint8_t _busy_wait_idx = 0;

    esp_err_t transmit(uint8_t cmd, std::span<const uint8_t> data) { return transmit(cmd, data.data(), data.size()); }
    esp_err_t transmit(uint8_t cmd, uint8_t const* data, size_t size);

    static void pre_trans_cb(spi_transaction_t* tran);
    esp_err_t sw_reset();
    esp_err_t send_lut(std::span<const uint8_t> lut, bool with_other_configuration);

public:
    static constexpr int32_t screen_w = 128;
    static constexpr int32_t screen_h = 296;
    static constexpr size_t framebuffer_size = screen_w * screen_h / 8; // 1bpp

    explicit waveshare_2in9_v2(spi_host_device_t master_dev, check_busy_func_t check_busy_func, uint8_t busy_wait_idx);
    ~waveshare_2in9_v2();

    esp_err_t wait_busy() const;
    esp_err_t init_display(init_mode mode);
    esp_err_t clear_display();
    esp_err_t send_framebuffer(std::span<const uint8_t> fb, bool double_register);
    esp_err_t turn_on_display(bool partial);
    esp_err_t set_windows(int32_t x_start, int32_t y_start, int32_t x_end, int32_t y_end);
    esp_err_t set_cursor(int32_t x, int32_t y);
    esp_err_t deep_sleep();

    [[nodiscard]] bool epd_available() const
    {
        return !_check_busy() && !_transmitting.load(std::memory_order_relaxed);
    }

    waveshare_2in9_v2(const waveshare_2in9_v2& other) = delete;
    waveshare_2in9_v2(waveshare_2in9_v2&& other) noexcept = delete;
    waveshare_2in9_v2& operator=(const waveshare_2in9_v2& other) = delete;
    waveshare_2in9_v2& operator=(waveshare_2in9_v2&& other) noexcept = delete;
};

class epd_control : public std::enable_shared_from_this<epd_control>
{
public:
    using epd_type = waveshare_2in9_v2;  // will change to template later
    using power_ctrl_func_t = std::function<void(bool)>;
    static constexpr uint32_t max_idle_time_ms = 5000;
    static constexpr int full_refresh_threshold = 8;

private:
    epd_type _epd;
    power_ctrl_func_t _power_ctrl;
    int _refresh_since_last_full = 0;
    std::atomic<TaskHandle_t> _task = nullptr;
    std::atomic_bool _pending = false;
    std::vector<uint8_t> _pending_framebuffer;
    bool _power_off_after_pending = false;
    std::atomic_bool _power_status = false;
    TimeOut_t _idle_timeout = {};
    TickType_t _idle_timeout_ticks = pdMS_TO_TICKS(max_idle_time_ms);
    epd_type::init_mode _last_init = epd_type::init_mode::invalid;

    void handle_tick();
    static void run_task_trampoline(void* args);
    void change_power_status(bool onoff);

public:
    template <typename... Args>
    explicit epd_control(power_ctrl_func_t power_ctrl_func, Args&&... args)
        : _epd(std::forward<Args>(args)...),
          _power_ctrl(std::move(power_ctrl_func))
    {
        _pending_framebuffer.resize(epd_type::framebuffer_size);
    }
    void setup();
    ~epd_control();

    [[nodiscard]] bool epd_available() const
    {
        return !_power_status.load(std::memory_order_relaxed)
               || (_epd.epd_available() && !_pending.load(std::memory_order_relaxed));
    }
    bool pending() const { return _pending.load(std::memory_order_relaxed); }
    bool power_status() const { return _power_status.load(std::memory_order_relaxed); }
    bool epd_available_inner() const { return _epd.epd_available(); }
    std::span<uint8_t> framebuffer_span() { return _pending_framebuffer; }
    /// will fail when the epd is unavailable
    esp_err_t send_framebuffer(bool power_off_after);
    TaskHandle_t task() const { return _task.load(std::memory_order_relaxed); }

    epd_control(const epd_control& other) = delete;
    epd_control(epd_control&& other) noexcept = delete;
    epd_control& operator=(const epd_control& other) = delete;
    epd_control& operator=(epd_control&& other) noexcept = delete;
};

}  // namespace mengyu::periph::epd