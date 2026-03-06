#pragma once

#include "epd.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lvgl.h>

#include <atomic>
#include <functional>
#include <memory>
#include <vector>

namespace mengyu::periph::gnss
{
struct fix_info;
}

namespace mengyu::ui
{

using periph::epd::epd_control;
class ui_context;

enum class button_action : uintptr_t
{
    switch_gnss = 0,
    ble_toggle,
    ble_pair,
    eject_sdcard,
};

class lvgl_context : public std::enable_shared_from_this<lvgl_context>
{
public:
    using read_button_func_t = std::function<uint16_t()>;
    static constexpr int num_buttons = 4;

private:
    void setup();
    static void event_callback(lv_event_t* e);

    static constexpr uint32_t idle_timeout_ms = 10000;
    static constexpr uint32_t active_refresh_interval_ms = 200;
    static constexpr uint32_t idle_refresh_interval_ms = 30000;
    static constexpr UBaseType_t ui_task_notify_idx = 0;

    enum class ui_state_t
    {
        idle,
        active
    };
    ui_state_t _state{ui_state_t::active};
    TimeOut_t _idle_timeout_state = {};
    TickType_t _idle_timeout_ticks = pdMS_TO_TICKS(idle_timeout_ms);
    uint32_t _idle_refresh_counter = 0;

    std::atomic<TaskHandle_t> _task{nullptr};

    std::shared_ptr<epd_control> _epd_control;
    read_button_func_t _read_button;

    lv_display_t* _display = nullptr;
    lv_indev_t* _indev = nullptr;
    std::vector<uint8_t> _draw_buffer_data;
    lv_draw_buf_t _draw_buffer = {};
    std::vector<lv_point_t> _button_points;

    lv_obj_t* _label = nullptr;
    uint32_t _counter = 0;
    std::vector<lv_obj_t*> _virtual_buttons;
    std::shared_ptr<ui_context> _ui_context;

    uint32_t _current_button_state = 0;
    uint32_t _last_reported_button_id = 0;

    static void ui_task_trampoline(void* arg);
    void setup_display_driver();
    void setup_input_driver();
    void map_input_device_to_points();

    static void flush_callback(lv_display_t* disp, const lv_area_t* area, uint8_t* px_map);
    static void read_callback(lv_indev_t* indev, lv_indev_data_t* data);

public:
    lvgl_context(std::shared_ptr<epd_control> epd, read_button_func_t read_button_func, std::shared_ptr<ui_context> ui_context);
    ~lvgl_context();
    static void global_init();

    void start(int task_priority, int task_core);
    TaskHandle_t task() const { return _task.load(std::memory_order_relaxed); }
    void force_update_screen(bool notify = false);

    lvgl_context(const lvgl_context&) = delete;
    lvgl_context& operator=(const lvgl_context&) = delete;
    lvgl_context(lvgl_context&&) = delete;
    lvgl_context& operator=(lvgl_context&&) = delete;
};

class touch_region_screen;
class status_screen;
class settings_screen;

constexpr int exp_dist = 3;  // consistent with gnss.hpp
constexpr int exp_volamp = 2;
constexpr int divider_dist = 1000; // 10^2
constexpr int divider_volamp = 100; // 10^2
struct ui_status_content
{
    int32_t year, month, day;
    int32_t hour, minute;
    int32_t num_satellites;
    int8_t gnss_engine_idx;
    int32_t vacc, hacc;  // in 0.01 m
    bool ble, sdcard;
    uint8_t last_fix_hour, last_fix_minute, last_fix_second;
    int32_t last_fix_duration_sec;
    int32_t pwr_rail, pwr_current;  // in 0.01 V/A
    int32_t batt1, batt2;
    std::string_view message;
};

class ui_context
{
public:
    using on_menu_action_func_t = std::function<void(button_action)>;
    using on_update_content_func_t = std::function<void(ui_status_content&)>;
private:
    std::unique_ptr<touch_region_screen> _root_screen;
    std::unique_ptr<status_screen> _status_screen;
    std::unique_ptr<settings_screen> _settings_screen;
    ui_status_content _content;
    on_menu_action_func_t _on_menu_action = {};
    on_update_content_func_t _on_update_content_func = {};

public:
    explicit ui_context();
    void set_callbacks(on_menu_action_func_t on_menu_action_func, on_update_content_func_t on_update_content_func);
    ~ui_context();  // must be defined to workaround the incomplete classes

    // switch windows
    void setup();
    void open_settings();
    void open_status();
    void update_content();
    on_menu_action_func_t* on_menu_action_func() { return &_on_menu_action; }

    ui_context(const ui_context& other) = delete;
    ui_context(ui_context&& other) noexcept = delete;
    ui_context& operator=(const ui_context& other) = delete;
    ui_context& operator=(ui_context&& other) noexcept = delete;
};

}  // namespace mengyu::ui