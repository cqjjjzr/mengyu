#include "epd.hpp"

#include "io.hpp"

#include <esp_check.h>
#include <driver/gpio.h>
#include <hal/gpio_ll.h>
#include <memory>

static const char* TAG = "PERIPH/Waveshare2in9";

namespace mengyu::periph::epd
{

namespace
{
constexpr UBaseType_t task_notify_idx = io::task_notify_idx_default;
constexpr uint32_t task_notify_bit = (1UL << 0);
}  // namespace

#define transmit_check(...) ESP_RETURN_ON_ERROR(transmit(__VA_ARGS__), TAG, "%s:%d: transmit error", __func__, __LINE__)

esp_err_t waveshare_2in9_v2::wait_busy() const
{
    TimeOut_t timeout;
    vTaskSetTimeOutState(&timeout);
    auto max_wait = pdMS_TO_TICKS(max_wait_time_ms);
    while (_check_busy())
    {
        xTaskNotifyWaitIndexed(_busy_wait_idx, 0, 0, nullptr, max_wait);
        if (xTaskCheckForTimeOut(&timeout, &max_wait) == pdTRUE)
        {
            ESP_LOGE(TAG, "EPD busy signal timeout");
            return ESP_ERR_TIMEOUT;
        }
    }
    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::transmit(uint8_t cmd, uint8_t const* data, size_t size)
{
    // TODO: 大数据用中断模式节省 CPU
    auto transmitting_lambda = [&](int*) -> void
    {
        _transmitting.store(false, std::memory_order_relaxed);
    };
    _transmitting.store(true, std::memory_order_relaxed);
    auto transmitting_guard =
        std::unique_ptr<int, decltype(transmitting_lambda)>(reinterpret_cast<int*>(1), transmitting_lambda);
    auto guard = io::spi::spi_bus_guard::acquire(_dev);
    if (const auto err = std::get_if<esp_err_t>(&guard); err)
        ESP_RETURN_ON_ERROR(*err, TAG, "failed to acquire bus");

#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    spi_transaction_t tx = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 8,
        .rxlength = 0,
        .user = this,
        .tx_data = {cmd},
        .rx_buffer = nullptr,
    };
#pragma GCC diagnostic pop
    _current_dc_level = false;
    ESP_RETURN_ON_ERROR(spi_device_polling_transmit(_dev, &tx), TAG, "cmd transmit failed");

    tx.flags = 0;
    tx.length = size * 8;
    tx.rxlength = 0;
    tx.tx_buffer = data;
    tx.rx_buffer = nullptr;
    _current_dc_level = true;
    ESP_RETURN_ON_ERROR(spi_device_polling_transmit(_dev, &tx), TAG, "data transmit failed");

    return ESP_OK;
}

void IRAM_ATTR waveshare_2in9_v2::pre_trans_cb(spi_transaction_t* trans)
{
    auto level = static_cast<waveshare_2in9_v2*>(trans->user)->_current_dc_level;
    gpio_ll_set_level(&GPIO, io::pin::epd_dc, level);
}

esp_err_t waveshare_2in9_v2::sw_reset()
{
    transmit_check(0x12, nullptr, 0);  // Soft Reset
    usleep(10 * 1000);
    ESP_RETURN_ON_ERROR(wait_busy(), TAG, "sw reset fail: busy timeout @ soft reset");
    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::send_lut(std::span<const uint8_t> lut, bool with_other_configuration)
{
    assert(lut.size() >= lut_size);
    transmit_check(0x32, lut.data(), lut_size);  // Write LUT register. 153 bytes for SSD1680.
    ESP_RETURN_ON_ERROR(wait_busy(), TAG, "send_lut fail: busy timeout @ send lut");

    if (!with_other_configuration)
        return ESP_OK;
    assert(lut.size() >= lut_size + 6);
    auto lut_raw = lut.data();
    transmit_check(0x3F, lut_raw + 153, 1);  // End Option
    transmit_check(0x03, lut_raw + 154, 1);  // Gate Driving Voltage Control
    transmit_check(0x04, lut_raw + 155, 3);  // Source Driving Voltage Control
    transmit_check(0x2C, lut_raw + 158, 1);  // VCOM
    return ESP_OK;
}

waveshare_2in9_v2::waveshare_2in9_v2(
    spi_host_device_t master_dev, check_busy_func_t check_busy_func, uint8_t busy_wait_idx
)
    : _check_busy(std::move(check_busy_func)),
      _busy_wait_idx(busy_wait_idx)
{
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    const spi_device_interface_config_t config = {
        .command_bits = 0,  // we use data mode to transfer commands due to the D/C line..., so no C, A, and D stages
        .address_bits = 0,
        .dummy_bits = 0,
        .mode = 0,
        .clock_source = SPI_CLK_SRC_DEFAULT,

        .cs_ena_pretrans = 6,
        .cs_ena_posttrans = 6,
        .clock_speed_hz = 1 * 1000 * 1000,
        .spics_io_num = io::pin::epd_cs,

        .queue_size = 16,
        .pre_cb = pre_trans_cb,
    };
#pragma GCC diagnostic pop
    ESP_ERROR_CHECK(spi_bus_add_device(master_dev, &config, &_dev));
}

waveshare_2in9_v2::~waveshare_2in9_v2()
{
    if (_dev)
        ESP_ERROR_CHECK(spi_bus_remove_device(_dev));
    _dev = nullptr;
}

esp_err_t waveshare_2in9_v2::init_display(init_mode mode)
{
    ESP_RETURN_ON_ERROR(sw_reset(), TAG, "init fail: sw fail");
    transmit_check(0x01, {{0x27, 0x01, 0x00}});  // Driver Output Control A=0x127, B=0x0, GD=0, SM=0, TB=0
    transmit_check(0x11, {{0x03}});              // Data Entry Mode A=0x3, x increment, y increment, addr update in X
    set_windows(0, 0, screen_w - 1, screen_h - 1);
    if (mode == init_mode::fast)  // IDK why
        transmit_check(
            0x3C, {{0x05}}
        );  // Border Waveform Control, A=0x05=0b101, LUT1, Follow LUT, VBD=VSS, GS Transition
    transmit_check(0x21, {{0x00, 0x80}});  // Display Update Control 1, A=0, B=1 (Available Source from S8 to S167)
    set_cursor(0, 0);
    ESP_RETURN_ON_ERROR(wait_busy(), TAG, "init fail: busy timeout @ before lut");
    std::span<const uint8_t> lut;
    switch (mode)
    {
    case init_mode::full:
        lut = {lut_20_30, lut_size + 6};
        break;
    case init_mode::fast:
        lut = {lut_full_fast, lut_size + 6};
        break;
    default:
        assert(false && "unknown init mode");
        abort();
    }
    ESP_RETURN_ON_ERROR(send_lut(lut, true), TAG, "init fail: lut send failure");

    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::clear_display()
{
    std::vector<uint8_t> buffer(framebuffer_size, 0xFF);
    transmit_check(0x24, buffer);
    transmit_check(0x26, buffer);
    return turn_on_display(false);
}

esp_err_t waveshare_2in9_v2::send_framebuffer(std::span<const uint8_t> fb, bool double_register)
{
    ESP_LOGI(TAG, "transmitting framebuffer, size: %u", (unsigned)fb.size());
    transmit_check(0x24, std::span(fb));
    transmit_check(0x26, std::span(fb));
    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::turn_on_display(bool partial)
{
    uint8_t sequence = partial ? 0x0F : 0xC7;  // 0x0F not in datasheet, but in example program, IDK why
    transmit_check(0x22, {{sequence}});        // Display Update Control 2
    transmit_check(0x20, nullptr, 0);          // Activate Display Update Sequence
    ESP_RETURN_ON_ERROR(wait_busy(), TAG, "turn on display: busy timeout");
    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::set_windows(int32_t x_start, int32_t y_start, int32_t x_end, int32_t y_end)
{
    // Set RAM X - Address Start / End Position
    transmit_check(
        0x44, {{
                  static_cast<uint8_t>(x_start >> 3 & 0xFF),
                  static_cast<uint8_t>(x_end >> 3 & 0xFF),
              }}
    );
    // Set RAM Y - Address Start / End Position
    transmit_check(
        0x45, {{
                  static_cast<uint8_t>(y_start & 0xFF),
                  static_cast<uint8_t>(y_start >> 8 & 0xFF),
                  static_cast<uint8_t>(y_end & 0xFF),
                  static_cast<uint8_t>(y_end >> 8 & 0xFF),
              }}
    );
    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::set_cursor(int32_t x, int32_t y)
{
    // Set RAM Address Counter
    transmit_check(0x4E, {{static_cast<uint8_t>(x & 0xFF)}});
    transmit_check(0x4F, {{static_cast<uint8_t>(y & 0xFF), static_cast<uint8_t>(y >> 8 & 0xFF)}});
    return ESP_OK;
}

esp_err_t waveshare_2in9_v2::deep_sleep()
{
    transmit_check(0x10, {{0x01}});
    usleep(10 * 1000);
    return ESP_OK;
}

void epd_control::handle_tick()
{
    // Take the framebuffer
    esp_err_t err = ESP_OK;
    auto power_status = _power_status.load(std::memory_order_relaxed);
    if (!_pending.load(std::memory_order_acquire))
    {
        if (!power_status)
            return;
        if (xTaskCheckForTimeOut(&_idle_timeout, &_idle_timeout_ticks) == pdFALSE)
            return;
        // power off the EPD
        ESP_LOGI(TAG, "IDLE timeout: power off epd");
        err = _epd.deep_sleep();
        change_power_status(false);
        if (err != ESP_OK)
            ESP_ERROR_CHECK_WITHOUT_ABORT(err);
        return;
    }
    if (!power_status)
    {
        ESP_LOGI(TAG, "IDLE timeout: power on epd");
        change_power_status(true);
        usleep(10 * 1000);
        _last_init = epd_type::init_mode::invalid;
    }
    // check init
    if (_last_init == epd_type::init_mode::invalid || _refresh_since_last_full >= full_refresh_threshold)
    {
        ESP_LOGI(TAG, "EPD full init");
        err = _epd.init_display(epd_type::init_mode::full);
        _last_init = epd_type::init_mode::full;
        _refresh_since_last_full = 0;
    }
    else if (_last_init == epd_type::init_mode::full)
    {
        ESP_LOGI(TAG, "EPD fast init");
        err = _epd.init_display(epd_type::init_mode::fast);
        _last_init = epd_type::init_mode::fast;
        _refresh_since_last_full = 1;
    }
    else if (_last_init == epd_type::init_mode::fast)
    {
        _refresh_since_last_full++;
    }
    else
    {
        ESP_LOGE(TAG, "Invalid last init status");
        abort();
    }
    if (err != ESP_OK)
        goto error_exit;

    err = _epd.send_framebuffer(_pending_framebuffer, _last_init == epd_type::init_mode::fast);
    if (err != ESP_OK)
        goto error_exit;
    err = _epd.turn_on_display(false);
    if (err != ESP_OK)
        goto error_exit;
    vTaskSetTimeOutState(&_idle_timeout);
    _idle_timeout_ticks = pdMS_TO_TICKS(max_idle_time_ms);

    goto exit;
error_exit:
    change_power_status(false);
    _last_init = epd_type::init_mode::invalid;
    ESP_ERROR_CHECK_WITHOUT_ABORT(err);
exit:
    if (_power_off_after_pending)
    {
        usleep(200 * 1000);
        ESP_ERROR_CHECK_WITHOUT_ABORT(_epd.wait_busy());
        ESP_LOGI(TAG, "requested EPD poweroff.");
        change_power_status(false);
        _last_init = epd_type::init_mode::invalid;
    }

    // release pending status
    _pending.store(false, std::memory_order_relaxed);
}

void epd_control::run_task_trampoline(void* arg)
{
    ESP_LOGI(TAG, "EPD ctrl worker thread starting");
    const auto weak = static_cast<std::weak_ptr<epd_control>*>(arg);
    while (true)
    {
        xTaskNotifyWaitIndexed(task_notify_idx, 0x00, task_notify_bit, NULL, pdMS_TO_TICKS(max_idle_time_ms));
        const auto ctrl = weak->lock();
        if (ctrl == nullptr)
            break;
        ctrl->handle_tick();
    }

    ESP_LOGI(TAG, "EPD ctrl worker thread exiting");
    delete weak;
    vTaskDelete(nullptr);
    // weak is probably leaked if terminated before vTaskDelete, but little can we do to help that
}

void epd_control::change_power_status(bool onoff)
{
    _power_ctrl(onoff);
    _power_status.store(onoff, std::memory_order_relaxed);
}

void epd_control::setup()
{
    vTaskSetTimeOutState(&_idle_timeout);
    _idle_timeout_ticks = pdMS_TO_TICKS(max_idle_time_ms);
    TaskHandle_t task = nullptr;
    auto ret = xTaskCreate(
        run_task_trampoline, "epd_control_worker", 8192, new std::weak_ptr(std::move(weak_from_this())), 2, &task
    );
    if (ret != pdPASS)
    {
        ESP_LOGE(TAG, "Error creating epd control worker task");
        abort();
    }
    _task.store(task, std::memory_order_relaxed);
}

epd_control::~epd_control()
{
    const auto t = _task.exchange(nullptr, std::memory_order_relaxed);
    if (t)
        xTaskNotifyIndexed(t, task_notify_idx, task_notify_bit, eSetBits);
    // No need to vTaskDelete here - the target task will self-delete
}

esp_err_t epd_control::send_framebuffer(bool power_off_after)
{
    if (_pending.load(std::memory_order_acquire))
        return ESP_ERR_INVALID_STATE;

    _power_off_after_pending = power_off_after;

    _pending.store(true, std::memory_order_release);
    if (const auto t = _task.load(std::memory_order_relaxed))
        xTaskNotifyIndexed(t, task_notify_idx, task_notify_bit, eSetBits);
    return ESP_OK;
}

const uint8_t waveshare_2in9_v2::lut_partial_update[159] = {
    0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L0
    0x80, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L1
    0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L2
    0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L4
    0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02,                                // TP, SR, RP of Group0
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group1
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group2
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group4
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group5
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group6
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group7
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group8
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group9
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group10
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group11
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00,                    // FR, XON
    0x22, 0x17, 0x41, 0xB0, 0x32, 0x36,                                      // EOPT VGH VSH1 VSH2 VSL VCOM
};

const uint8_t waveshare_2in9_v2::lut_20_30[159] = {
    0x80, 0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00,  // VS L0
    0x10, 0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00,  // VS L1
    0x80, 0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00,  // VS L2
    0x10, 0x66, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00,  // VS L3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L4
    0x14, 0x08, 0x00, 0x00, 0x00, 0x00, 0x01,                                // TP, SR, RP of Group0
    0x0A, 0x0A, 0x00, 0x0A, 0x0A, 0x00, 0x01,                                // TP, SR, RP of Group1
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group2
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group4
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group5
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group6
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group7
    0x14, 0x08, 0x00, 0x01, 0x00, 0x00, 0x01,                                // TP, SR, RP of Group8
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,                                // TP, SR, RP of Group9
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group10
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group11
    0x44, 0x44, 0x44, 0x44, 0x44, 0x44, 0x00, 0x00, 0x00,                    // FR, XON
    0x22, 0x17, 0x41, 0x00, 0x32, 0x36                                       // EOPT VGH VSH1 VSH2 VSL VCOM
};

const uint8_t waveshare_2in9_v2::lut_gray4[159] = {
    0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L0	 //2.28s
    0x20, 0x60, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L1
    0x28, 0x60, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L2
    0x2A, 0x60, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L3
    0x00, 0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L4
    0x00, 0x02, 0x00, 0x05, 0x14, 0x00, 0x00,                                // TP, SR, RP of Group0
    0x1E, 0x1E, 0x00, 0x00, 0x00, 0x00, 0x01,                                // TP, SR, RP of Group1
    0x00, 0x02, 0x00, 0x05, 0x14, 0x00, 0x00,                                // TP, SR, RP of Group2
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group4
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group5
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group6
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group7
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group8
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group9
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group10
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group11
    0x24, 0x22, 0x22, 0x22, 0x23, 0x32, 0x00, 0x00, 0x00,                    // FR, XON
    0x22, 0x17, 0x41, 0xAE, 0x32, 0x28,                                      // EOPT VGH VSH1 VSH2 VSL VCOM
};

const uint8_t waveshare_2in9_v2::lut_full_fast[159] = {
    0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L0	1.00S
    0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L1
    0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L2
    0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // VS L4
    0x19, 0x19, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group1
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group2
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group3
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group4
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group5
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group6
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group7
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group8
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group9
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group10
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                                // TP, SR, RP of Group11
    0x24, 0x42, 0x22, 0x22, 0x23, 0x32, 0x00, 0x00, 0x00,                    // FR, XON
    0x22, 0x17, 0x41, 0xAE, 0x32, 0x38,                                      // EOPT VGH VSH1 VSH2 VSL VCOM
};

}  // namespace mengyu::periph::epd