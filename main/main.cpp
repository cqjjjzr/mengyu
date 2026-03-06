// ReSharper disable CppDFAEndlessLoop

#include "io.hpp"
#include "ina3221.hpp"
#include "tca9535.hpp"
#include "epd.hpp"
#include "pm.hpp"
#include "ui.hpp"
#include "conf_storage.hpp"
#include "sdcard.hpp"
#include "gnss.hpp"
#include "message_log.hpp"

#include <cstdlib>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <esp_log.h>
#include <esp_sleep.h>
#include <esp_pm.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char* TAG = "main";

using namespace mengyu::ui;
using namespace mengyu::io;
using namespace mengyu::conf;
using namespace mengyu::storage;
using namespace mengyu::pm;
using namespace mengyu::periph;

// Globals
static std::string g_message = "Starting...";
static SemaphoreHandle_t g_ui_content_mutex = nullptr;

std::shared_ptr<epd_control> setup_epd(std::shared_ptr<tca9535> const& v_tca9535)
{
    auto epd_power_ctrl_func = [v_tca9535](bool onoff)
    {
        ESP_LOGI(TAG, "EPD PWR: %u", (unsigned)onoff);
        v_tca9535->update_write_state_single_bit(pin::ex_epd_rst, onoff);
        auto ret = v_tca9535->update_write_state_single_bit(pin::ex_epd_pwrctl, true);
        if (onoff && ret == ESP_OK)
        {
            v_tca9535->update_write_state_single_bit(pin::ex_epd_rst, false);
            usleep(5000);  // 5ms delay
            v_tca9535->update_write_state_single_bit(pin::ex_epd_rst, true);
        }
    };
    auto check_busy_func = [v_tca9535]() -> bool
    {
        // The busy pin is active high.
        return !!(v_tca9535->get_read_state() & (1 << pin::ex_epd_busy));  // busy high, non-busy low
    };
    auto v_epd = std::make_shared<epd_control>(
        std::move(epd_power_ctrl_func), addr::spi_num, std::move(check_busy_func), tca9535::listener_notify_idx
    );

    v_epd->setup();
    v_tca9535->register_listener(pin::ex_epd_busy, v_epd->task());
    return v_epd;
}

std::shared_ptr<sdcard_storage> setup_sdcard(
    std::shared_ptr<tca9535> const& v_tca9535, update_message_func_t update_message_func
)
{
    auto sdc_power_ctrl_func = [v_tca9535](bool onoff)
    {
        ESP_LOGI(TAG, "SDC PWR: %u", (unsigned)onoff);
        v_tca9535->update_write_state_single_bit(pin::ex_sdc_pwrctl, onoff);
    };
    auto check_sdc_present_func = [v_tca9535]() -> bool
    {
        return !(v_tca9535->get_read_state() & (1 << pin::ex_sdc_present));  // present low, absent high
    };

    auto v_sdcard_storage = std::make_shared<sdcard_storage>(
        std::move(check_sdc_present_func), std::move(sdc_power_ctrl_func), std::move(update_message_func)
    );
    v_sdcard_storage->setup();
    v_tca9535->register_listener(pin::ex_sdc_present, v_sdcard_storage->task());
    return v_sdcard_storage;
}

std::shared_ptr<gnss::gnss_context> setup_gnss(
    const std::shared_ptr<io_global_context>& v_igc, const std::shared_ptr<tca9535>& v_tca9535,
    const std::shared_ptr<conf_storage>& v_conf_storage, const std::shared_ptr<sdcard_storage>& v_sdcard_storage,
    update_message_func_t update_message_func
)
{
    auto on_fix_updated_func = [v_sdcard_storage](gnss::fix_info const& fix)
    {
        if (fix.success)
        {
            // TODO: Move this into a separate task using queue!
            if (fix.year > 10000 || fix.month > 12 || fix.day > 31)
            {
                ESP_LOGW(
                    TAG, "Malformed date in GNSS fix: %u-%u-%u", static_cast<unsigned>(fix.year),
                    static_cast<unsigned>(fix.month), static_cast<unsigned>(fix.day)
                );
                return;
            }
            char filename_buf[14] = {};  // "YYYYMMDD.csv\0" -> 4+2+2+4+1 = 13
            char line_buf[512] = {};
            serialize_gnss_fix(fix, line_buf, sizeof(line_buf));
            std::snprintf(
                filename_buf, sizeof(filename_buf), "%04" PRIu32 "%02" PRIu8 "%02" PRIu8 ".csv",  // YYYYMMDD.csv
                fix.year, fix.month, fix.day
            );
            if (auto end_pos = memchr(line_buf, '\0', sizeof(line_buf)))
                v_sdcard_storage->append_chunk_later(
                    std::string_view(filename_buf, 12), line_buf, static_cast<char*>(end_pos) - line_buf
                );
        }
    };
    auto set_gnss_cs_func = [v_tca9535](uint8_t module_idx)
    {
        ESP_LOGI(TAG, "GNSS CS select: %u", (unsigned)module_idx);
        assert(module_idx < 2);
        // Module 0 -> CS# = 1, Module 1 -> CS# = 0
        v_tca9535->update_write_state_single_bit(pin::ex_gnss_cs, !module_idx);
    };
    auto lc29haa_pwr_ctrl = [v_tca9535](bool onoff)
    {
        ESP_LOGI(TAG, "GNSS0 PWR: %u", (unsigned)onoff);
        v_tca9535->update_write_state_single_bit(pin::ex_gnss0_rst, true);
        auto ret = v_tca9535->update_write_state_single_bit(pin::ex_gnss0_pwrctl, onoff);
        if (onoff && ret == ESP_OK)
        {
            v_tca9535->update_write_state_single_bit(pin::ex_gnss0_rst, false);
            usleep(105000);  // 105ms
            v_tca9535->update_write_state_single_bit(pin::ex_gnss0_rst, true);
            usleep(1500000);  // 1.5s
        }
        ESP_LOGI(TAG, "GNSS0 PWR Finish");
    };
    auto ubloxm10_pwr_ctrl = [v_tca9535](bool onoff)
    {
        ESP_LOGI(TAG, "GNSS1 PWR: %u", (unsigned)onoff);
        auto ret = v_tca9535->update_write_state_single_bit(pin::ex_gnss1_pwrctl, onoff);
        if (onoff && ret == ESP_OK)
            usleep(1500000);  // 1.5s
    };
    auto v_gnss_context = std::make_shared<gnss::gnss_context>(
        v_igc->uart_bus(), v_conf_storage, std::move(set_gnss_cs_func), std::move(lc29haa_pwr_ctrl),
        std::move(ubloxm10_pwr_ctrl), std::move(on_fix_updated_func), std::move(update_message_func)
    );
    v_gnss_context->setup();
    return v_gnss_context;
}

auto setup_ui(std::shared_ptr<tca9535> const& v_tca9535, std::shared_ptr<epd_control> const& v_epd)
{
    auto read_button_func = [v_tca9535]() -> uint16_t
    {
        return static_cast<uint16_t>((v_tca9535->get_read_state() >> pin::ex_btn_1) & 0b1111);
    };

    lvgl_context::global_init();
    auto v_ui = std::make_shared<ui_context>();
    auto v_lvgl = std::make_shared<lvgl_context>(v_epd, std::move(read_button_func), v_ui);
    v_lvgl->start(3, 0);

    auto lvgl_task_handle = v_lvgl->task();
    v_tca9535->register_listener(pin::ex_btn_1, lvgl_task_handle);

    return std::make_tuple(v_lvgl, v_ui);
}

void setup_ui_callbacks(
    std::shared_ptr<ui_context> const& v_ui, std::shared_ptr<ina3221> const& v_ina3221,
    std::shared_ptr<sdcard_storage> const& v_sdcard_storage, std::shared_ptr<gnss::gnss_context> const& v_gnss_context
)
{
    assert(v_ui && v_ina3221 && v_sdcard_storage && v_gnss_context);
    auto on_update_screen_func = [v_ina3221, v_sdcard_storage, v_gnss_context](ui_status_content& c)
    {
        auto [last_fix, last_fix_time] = v_gnss_context->last_fix();
#define COPY_FROM_FIX(name) c.name = last_fix.name
        COPY_FROM_FIX(year);
        COPY_FROM_FIX(month);
        COPY_FROM_FIX(day);
        COPY_FROM_FIX(hour);
        COPY_FROM_FIX(minute);
        COPY_FROM_FIX(num_satellites);
#undef COPY_FROM_FIX
        if (last_fix.success)
        {
            c.vacc = last_fix.epe_vert;
            c.hacc = last_fix.epe_hor;
        }

        if (!last_fix_time)
            c.last_fix_duration_sec = -1;
        else
        {
            time_t now = 0;
            time(&now);
            tm timeinfo{};
            gmtime_r(&last_fix_time, &timeinfo);
            c.last_fix_hour = timeinfo.tm_hour;
            c.last_fix_minute = timeinfo.tm_min;
            c.last_fix_second = timeinfo.tm_sec;
            c.last_fix_duration_sec = static_cast<decltype(c.last_fix_duration_sec)>(now - last_fix_time);
        }

        c.gnss_engine_idx = v_gnss_context ? v_gnss_context->module_idx() + 1 : -1;
        auto sdc_status = v_sdcard_storage->status();
        c.sdcard = sdc_status == sdcard_storage::status_t::active || sdc_status == sdcard_storage::status_t::valid_idle;
        // TODO: c.ble = ?
        c.ble = false;

        int32_t readval;
        static_assert(exp_volamp == 2);
        constexpr static int shunt_res_milliohm = 100;
        c.batt1 = v_ina3221->read_bus_voltage_mv(0, &readval) == ESP_OK ? readval / 10 : -1;
        c.batt2 = v_ina3221->read_bus_voltage_mv(1, &readval) == ESP_OK ? readval / 10 : -1;
        c.pwr_rail = v_ina3221->read_bus_voltage_mv(2, &readval) == ESP_OK ? readval / 10 : -1;
        c.pwr_current =
            v_ina3221->read_shunt_voltage_uv(2, &readval) == ESP_OK ? readval * 100 / shunt_res_milliohm : -1;

        if (xSemaphoreTake(g_ui_content_mutex, portMAX_DELAY) != pdTRUE)
            return;
        c.message = g_message;
        xSemaphoreGive(g_ui_content_mutex);
    };
    auto on_menu_action_func = [v_gnss_context, v_sdcard_storage](button_action action)
    {
        ESP_LOGI(TAG, "Button Action: %u", (unsigned)action);
        switch (action)
        {
        case button_action::switch_gnss:
            if (v_gnss_context)
                v_gnss_context->switch_module();
            break;
        case button_action::ble_toggle: /* TODO */
            break;
        case button_action::ble_pair: /* TODO */
            break;
        case button_action::eject_sdcard:
            if (v_sdcard_storage)
                v_sdcard_storage->eject();
            break;
        }
    };
    v_ui->set_callbacks(std::move(on_menu_action_func), std::move(on_update_screen_func));
}


esp_err_t before_sleep_callback(int64_t sleep_time_us, void*)
{
    ESP_EARLY_LOGW(TAG, "LS E %lld", sleep_time_us);
    return ESP_OK;
}

esp_err_t after_wake_up_callback(int64_t sleep_time_us, void* arg)
{
    ESP_EARLY_LOGW(TAG, "LS W %lld", sleep_time_us);
    return ESP_OK;
}


void setup_power_management()
{
    esp_pm_sleep_cbs_register_config_t cb_conf = {
        .enter_cb = before_sleep_callback,
        .exit_cb = after_wake_up_callback,
        .enter_cb_user_arg = nullptr,
        .exit_cb_user_arg = nullptr,
        .enter_cb_prior = 5,
        .exit_cb_prior = 5,
    };
    // esp_pm_light_sleep_register_cbs(&cb_conf);

    esp_pm_config_t esp_pm = {
        .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .min_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
        .light_sleep_enable = true,
    };
    ESP_ERROR_CHECK(esp_pm_configure(&esp_pm));
    ESP_ERROR_CHECK(esp_sleep_enable_gpio_wakeup());
    gpio_sleep_set_direction(pin::uart1_rxd, GPIO_MODE_INPUT);
    gpio_sleep_set_pull_mode(pin::uart1_rxd, GPIO_FLOATING);
    ESP_ERROR_CHECK(esp_sleep_enable_uart_wakeup(addr::uart_num));
    ESP_LOGI(TAG, "PM setup.");
}

extern "C" void app_main(void)
{
    using namespace mengyu::ui;
    using namespace mengyu::io;
    using namespace mengyu::conf;
    using namespace mengyu::storage;
    using namespace mengyu::periph;

    // sleep(2);
    ESP_LOGI(TAG, "mengyu Starting...");
    g_ui_content_mutex = xSemaphoreCreateMutex();

    // Wire everything together
    // Initialize IO
    initialize_io();
    auto v_igc = std::make_shared<io_global_context>();
    auto v_ina3221 = std::make_shared<ina3221>(v_igc->power_monitor_dev());
    auto v_tca9535 = std::make_shared<tca9535>(v_igc->io_expander_dev());
    ESP_ERROR_CHECK(v_ina3221->setup());
    ESP_ERROR_CHECK(v_tca9535->setup());
    ESP_LOGI(TAG, "Power Monitor IC and I/O Expander initialized.");

    auto v_conf_storage = std::make_shared<conf_storage>();
    auto v_epd = setup_epd(v_tca9535);
    auto [v_lvgl, v_ui] = setup_ui(v_tca9535, v_epd);
    update_message_func_t update_message_func = [&](std::string_view msg) -> void
    {
        if (xSemaphoreTake(g_ui_content_mutex, portMAX_DELAY) != pdTRUE)
            return;
        g_message = msg;
        v_lvgl->force_update_screen(true);
        xSemaphoreGive(g_ui_content_mutex);
    };
    auto v_sdcard_storage = setup_sdcard(v_tca9535, update_message_func);
    auto v_gnss_context = setup_gnss(v_igc, v_tca9535, v_conf_storage, v_sdcard_storage, update_message_func);
    setup_ui_callbacks(v_ui, v_ina3221, v_sdcard_storage, v_gnss_context);

    if (!((v_tca9535->get_read_state() >> pin::ex_btn_2) & 1))
    {
        setup_power_management();
        update_message_func("PM set up.");
    }
    auto timer = std::make_shared<pm_timer>();
    g_pm_timer = timer;
    g_pm_timer->setup();
    ESP_LOGI(TAG, "Initialized.");

    // the main task needs to be alive to keep the stack and hold all memories above.
    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(10 * 1000));
        // heap_caps_print_heap_info(MALLOC_CAP_DEFAULT);
        // heap_caps_print_heap_info(MALLOC_CAP_RETENTION);
        heap_caps_check_integrity_all(true);
    }
    __unreachable();
}