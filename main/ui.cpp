#include "ui.hpp"

#include "esp_log.h"
#include "esp_timer.h"

#include <core/lv_refr_private.h>
#include <list>
#include <cstdlib>
#include <cstring>
#include <memory>

namespace mengyu::ui
{

static const char* TAG = "UI";
static constexpr int32_t screen_w = epd_control::epd_type::screen_h;  // NOTE: 90 degree rotated!
static constexpr int32_t screen_h = epd_control::epd_type::screen_w;
static constexpr int32_t screen_stride = (screen_w + 7) >> 3;

namespace
{
void bitblt_epd(const uint8_t* src, uint8_t* dst, int width, int height, int src_stride);
}

lvgl_context::lvgl_context(
    std::shared_ptr<epd_control> epd, read_button_func_t read_button_func, std::shared_ptr<ui_context> ui_context
)
    : _epd_control(std::move(epd)),
      _read_button(std::move(read_button_func)),
      _ui_context(std::move(ui_context))
{
    ESP_LOGI(TAG, "LVGL UI object: ctor");
}

lvgl_context::~lvgl_context()
{
    if (const auto t = _task.exchange(nullptr, std::memory_order_relaxed))
        xTaskNotifyIndexed(t, ui_task_notify_idx, 0, eNoAction);
    ESP_LOGI(TAG, "LVGL UI object: dtor");
}

void lvgl_context::global_init()
{
    lv_init();
    lv_tick_set_cb(
        []() -> uint32_t
        {
            return esp_timer_get_time() / 1000;
        }
    );
    ESP_LOGI(TAG, "LVGL core initialized.");
}

void lvgl_context::setup()
{
    auto theme = lv_theme_mono_init(_display, false, LV_FONT_DEFAULT);
    lv_display_set_theme(_display, theme);
}

void lvgl_context::start(int task_priority, int task_core)
{
    auto* weak_this = new std::weak_ptr(weak_from_this());

    TaskHandle_t task = nullptr;
    if (xTaskCreatePinnedToCore(ui_task_trampoline, "lvgl_ui_task", 8192, weak_this, task_priority, &task, task_core)
        != pdPASS)
    {
        ESP_LOGE(TAG, "xTaskCreatePinnedToCore failed.");
        delete weak_this;
        abort();
    }
    _task.store(task, std::memory_order_relaxed);
    ESP_LOGI(TAG, "LVGL UI task started on core %d.", task_core);
}

void lvgl_context::ui_task_trampoline(void* arg)
{
    const auto* weak = static_cast<std::weak_ptr<lvgl_context>*>(arg);

    {
        // Initialization
        auto _this = weak->lock();
        if (!_this)
        {
            ESP_LOGE(TAG, "LVGL UI Task: early exiting");
            delete weak;
            vTaskDelete(nullptr);
            return;
        }
        _this->setup_display_driver();
        _this->setup_input_driver();
        _this->map_input_device_to_points();
        _this->setup();
        _this->_ui_context->setup();
        vTaskSetTimeOutState(&_this->_idle_timeout_state);
    }

    while (true)
    {
        xTaskNotifyWaitIndexed(ui_task_notify_idx, 0, 0, nullptr, pdMS_TO_TICKS(active_refresh_interval_ms));
        const auto _this = weak->lock();
        if (!_this)
            break;

        // read pin
        const auto button_pins = _this->_read_button();
        _this->_current_button_state = button_pins;
        static constexpr uint16_t button_pattern = (static_cast<uint16_t>(1) << num_buttons) - 1;
        if ((button_pins & button_pattern) != button_pattern)
        {
            if (_this->_state == ui_state_t::idle)
                ESP_LOGI(TAG, "Input activity or forced update. Switching to ACTIVE state.");
            _this->force_update_screen();
        }
        else
        {
            // No input active
            if (_this->_state == ui_state_t::active)
            {
                if (xTaskCheckForTimeOut(&_this->_idle_timeout_state, &_this->_idle_timeout_ticks) == pdTRUE)
                {
                    ESP_LOGI(TAG, "Inactivity timeout. Switching to IDLE state.");
                    _this->_state = ui_state_t::idle;
                    _this->_idle_refresh_counter = 0;
                }
            }
        }

        auto refresh = false;
        if (_this->_state == ui_state_t::active)
        {
            _this->_idle_refresh_counter = 0;
            if (_this->_epd_control->epd_available())
                refresh = true;
            else
                ESP_LOGI(
                    TAG, "not refreshing due to unavailable EPD. %i %i %i", (int)_this->_epd_control->pending(),
                    (int)_this->_epd_control->power_status(), (int)_this->_epd_control->epd_available_inner()
                );
            // skip if not available
        }
        else  // IDLE
        {
            _this->_idle_refresh_counter++;
            static constexpr auto idle_ticks_threshold = idle_refresh_interval_ms / active_refresh_interval_ms;
            if (_this->_idle_refresh_counter >= idle_ticks_threshold)
            {
                if (_this->_epd_control->epd_available())
                {
                    _this->_idle_refresh_counter = 0;
                    refresh = true;
                }
                else
                    ESP_LOGI(
                        TAG, "not refreshing due to unavailable EPD. %i %i %i", (int)_this->_epd_control->pending(),
                        (int)_this->_epd_control->power_status(), (int)_this->_epd_control->epd_available_inner()
                    );
            }
        }

        if (refresh)
            _this->_ui_context->update_content();
        lv_timer_handler();  // this will not rerender and refresh because we removed refr timer
        if (refresh)
            lv_display_refr_timer(nullptr);
    }

    ESP_LOGI(TAG, "LVGL UI Task: exiting");
    delete weak;
    vTaskDelete(nullptr);
}

void lvgl_context::force_update_screen(bool notify)
{
    _state = ui_state_t::active;
    vTaskSetTimeOutState(&_idle_timeout_state);  // Reset idle timer
    _idle_timeout_ticks = pdMS_TO_TICKS(idle_timeout_ms);
    if (notify)
        if (auto t = _task.load(std::memory_order_relaxed))
            xTaskNotifyIndexed(t, ui_task_notify_idx, 0, eNoAction);
}

void lvgl_context::setup_display_driver()
{
    constexpr auto cf = LV_COLOR_FORMAT_I1;
    _draw_buffer_data.resize(screen_h * screen_stride + 16);  // an unused palette takes space
    lv_draw_buf_init(
        &_draw_buffer, screen_w, screen_h, cf, screen_stride, _draw_buffer_data.data(), _draw_buffer_data.size()
    );

    _display = lv_display_create(screen_w, screen_h);
    lv_display_set_user_data(_display, this);
    lv_display_set_draw_buffers(_display, &_draw_buffer, nullptr);
    lv_display_set_flush_cb(_display, flush_callback);
    lv_display_set_render_mode(_display, LV_DISPLAY_RENDER_MODE_FULL);
    lv_display_set_color_format(_display, cf);  // 1-bit monochrome
    lv_display_delete_refr_timer(_display);
}

void lvgl_context::setup_input_driver()
{
    _indev = lv_indev_create();
    lv_indev_set_type(_indev, LV_INDEV_TYPE_BUTTON);
    lv_indev_set_user_data(_indev, this);
    lv_indev_set_read_cb(_indev, read_callback);

    ESP_LOGI(TAG, "LVGL input driver initialized.");
}

void lvgl_context::flush_callback(lv_display_t* disp, const lv_area_t* area, uint8_t* px_map)
{
    (void)area;
    const auto* _this = static_cast<lvgl_context*>(lv_display_get_user_data(disp));
    if (!_this)
        return;
    const auto power_off = _this->_state == ui_state_t::idle;
    bitblt_epd(px_map + 8, _this->_epd_control->framebuffer_span().data(), screen_w, screen_h, screen_stride);
    _this->_epd_control->send_framebuffer(power_off);
    lv_display_flush_ready(disp);
}

void lvgl_context::read_callback(lv_indev_t* indev, lv_indev_data_t* data)
{
    auto* _this = static_cast<lvgl_context*>(lv_indev_get_user_data(indev));
    if (!_this)
        return;

    int pressed_id = -1;
    for (int i = 0; i < num_buttons; ++i)
    {
        // ReSharper disable once CppRedundantParentheses
        if (!((_this->_current_button_state >> i) & 1))
        {
            pressed_id = i;
            break;
        }
    }

    if (pressed_id != -1)
    {
        data->state = LV_INDEV_STATE_PRESSED;
        _this->_last_reported_button_id = pressed_id;
    }
    else
        data->state = LV_INDEV_STATE_RELEASED;

    data->btn_id = _this->_last_reported_button_id;
}

void lvgl_context::map_input_device_to_points()
{
    constexpr lv_coord_t w = screen_w;
    constexpr lv_coord_t h = screen_h;

    _button_points.resize(num_buttons);

    for (int32_t i = 0; i < num_buttons; ++i)  // map to the center point
        _button_points[i] = {(w / 2), (h / num_buttons * i + h / num_buttons / 2)};

    lv_indev_set_button_points(_indev, _button_points.data());
}

// The actual UI code below...

extern "C"
{
    LV_IMAGE_DECLARE(img_dsc_bolt);
    LV_IMAGE_DECLARE(img_dsc_battery);
    LV_IMAGE_DECLARE(img_dsc_satellite);
    LV_IMAGE_DECLARE(img_dsc_microchip);
    LV_IMAGE_DECLARE(img_dsc_sdcard);
    LV_IMAGE_DECLARE(img_dsc_bluetooth);
}

class screen_with_button_handler
{
public:
    virtual ~screen_with_button_handler() = default;
    virtual lv_obj_t* get_screen() = 0;
    virtual void handle_event(int32_t idx, lv_event_code_t evt) = 0;

    void hide() { lv_obj_add_flag(get_screen(), LV_OBJ_FLAG_HIDDEN); }
    void show() { lv_obj_remove_flag(get_screen(), LV_OBJ_FLAG_HIDDEN); }
};

class touch_region_screen
{
    std::unique_ptr<lv_obj_t, void (*)(lv_obj_t*)> _screen;
    screen_with_button_handler* _content = nullptr;
    std::vector<lv_obj_t*> _buttons;

public:
    touch_region_screen(
        int32_t n_buttons, int32_t total_w, int32_t total_h, std::initializer_list<lv_event_code_t> evts
    )
        : _screen(lv_obj_create(nullptr), lv_obj_delete)
    {
        for (int32_t i = 0; i < n_buttons; ++i)
        {
            auto btn = lv_button_create(_screen.get());
            _buttons.push_back(btn);

            lv_obj_remove_style_all(btn);
            lv_obj_set_style_opa(btn, 0, 0);
            lv_obj_set_size(btn, total_w, total_h / n_buttons);
            lv_obj_set_pos(btn, 0, total_h / n_buttons * i);
            for (auto evt : evts)
                lv_obj_add_event_cb(btn, handle_event_trampoline, evt, this);
        }
    }

    [[nodiscard]] lv_obj_t* get_screen() const { return _screen.get(); }

    void set_content(screen_with_button_handler* content)
    {
        if (_content)
            _content->hide();
        content->show();
        auto ns = content->get_screen();
        lv_obj_set_parent(ns, _screen.get());
        lv_obj_set_pos(ns, 0, 0);
        lv_obj_set_size(ns, lv_pct(100), lv_pct(100));
        _content = content;
        for (auto it : _buttons)
            lv_obj_move_foreground(it);
    }

    void handle_event(lv_event_t* evt) const
    {
        if (!_content)
            return;
        auto obj = lv_event_get_target(evt);
        for (uint32_t idx = 0; idx < _buttons.size(); ++idx)
        {
            if (_buttons[idx] == obj)
            {
                _content->handle_event(static_cast<int32_t>(idx), lv_event_get_code(evt));
                return;
            }
        }
    }

    static void handle_event_trampoline(lv_event_t* evt)
    {
        auto _this = static_cast<touch_region_screen*>(lv_event_get_user_data(evt));
        _this->handle_event(evt);
    }
};

class status_screen final : public screen_with_button_handler
{
    ui_context* _ctx;
    lv_obj_t* _icon_bluetooth = nullptr;
    lv_obj_t* _icon_sdcard = nullptr;
    lv_obj_t* _screen = nullptr;

    // No std::string since we require stable pointers to these
#define LABEL_CONT(name, len)                           \
    std::array<char, len> _label_##name##_content = {}; \
    lv_obj_t* _label_##name = nullptr
    LABEL_CONT(time_last_fix, 16);
    LABEL_CONT(duration_last_fix, 16);
    LABEL_CONT(hacc, 24);
    LABEL_CONT(vacc, 24);
    LABEL_CONT(batt1, 16);
    LABEL_CONT(batt2, 16);
    LABEL_CONT(pwr_rail, 16);
    LABEL_CONT(pwr_current, 16);
    LABEL_CONT(module, 16);
    LABEL_CONT(satellite, 16);
    LABEL_CONT(clock, 32);
    LABEL_CONT(message, 128);
#undef LABEL_CONT

public:
    explicit status_screen(lv_obj_t* parent, ui_context* ctx)
        : _ctx(ctx)
    {
        using namespace std::literals::string_view_literals;
        std::ranges::copy("2025-06-02 00:00"sv, _label_clock_content.begin());
        std::ranges::copy("L.F.: 00:00:00"sv, _label_time_last_fix_content.begin());
        std::ranges::copy("(00.00 min)"sv, _label_duration_last_fix_content.begin());
        std::ranges::copy("Hacc: -- m"sv, _label_hacc_content.begin());
        std::ranges::copy("Vacc: -- m"sv, _label_vacc_content.begin());
        std::ranges::copy("#1 -- V"sv, _label_batt1_content.begin());
        std::ranges::copy("#2 -- V"sv, _label_batt2_content.begin());
        std::ranges::copy("-- V"sv, _label_pwr_rail_content.begin());
        std::ranges::copy("-- A"sv, _label_pwr_current_content.begin());
        std::ranges::copy("1"sv, _label_module_content.begin());
        std::ranges::copy("-"sv, _label_satellite_content.begin());
        std::ranges::copy("Starting..."sv, _label_message_content.begin());

        _screen = lv_obj_create(parent);
        auto screen = _screen;
        lv_obj_remove_style_all(screen);
        lv_obj_set_size(screen, screen_w, screen_h);
        lv_obj_set_layout(screen, LV_LAYOUT_FLEX);
        lv_obj_set_flex_flow(screen, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_style_pad_gap(screen, 0, 0);
        lv_obj_set_style_pad_all(screen, 0, 0);

        auto cont_status_bar = lv_obj_create(screen);
        lv_obj_remove_style_all(cont_status_bar);
        lv_obj_set_size(cont_status_bar, screen_w, 32);
        lv_obj_set_layout(cont_status_bar, LV_LAYOUT_FLEX);
        lv_obj_set_flex_flow(cont_status_bar, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(cont_status_bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_all(cont_status_bar, 2, 0);  // Small padding

        // Clock (Left)
        auto label_clock = lv_label_create(cont_status_bar);
        lv_label_set_text(label_clock, _label_clock_content.data());
        lv_obj_set_flex_grow(label_clock, false);

        // Status Icons (Right)
        auto cont_icons = lv_obj_create(cont_status_bar);
        lv_obj_remove_style_all(cont_icons);
        lv_obj_set_layout(cont_icons, LV_LAYOUT_FLEX);
        lv_obj_set_flex_flow(cont_icons, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(cont_icons, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_gap(cont_icons, 3, 0);

        // Module Icon
        auto icon_module = lv_image_create(cont_icons);
        lv_image_set_src(icon_module, &img_dsc_microchip);
        auto label_module = lv_label_create(cont_icons);
        lv_label_set_text(label_module, _label_module_content.data());
        lv_obj_set_width(label_module, 10);
        // Bluetooth Icon
        auto icon_bluetooth = lv_image_create(cont_icons);
        lv_image_set_src(icon_bluetooth, &img_dsc_bluetooth);
        // SDCARD Icon
        auto icon_sdcard = lv_image_create(cont_icons);
        lv_image_set_src(icon_sdcard, &img_dsc_sdcard);
        // Satellite Icon
        auto icon_satellite = lv_image_create(cont_icons);
        lv_image_set_src(icon_satellite, &img_dsc_satellite);
        auto label_satellite = lv_label_create(cont_icons);
        lv_label_set_text(label_satellite, _label_satellite_content.data());
        lv_obj_set_width(label_satellite, 24);

        // --- 2. Main Info Pane ---
        auto cont_center = lv_obj_create(screen);
        lv_obj_remove_style_all(cont_center);
        lv_obj_set_size(cont_center, screen_w, 64);
        lv_obj_set_layout(cont_center, LV_LAYOUT_FLEX);
        lv_obj_set_flex_flow(cont_center, LV_FLEX_FLOW_ROW);
        lv_obj_set_style_pad_all(cont_center, 2, 0);
        lv_obj_set_style_border_side(
            cont_center, static_cast<lv_border_side_t>(LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_BOTTOM), 0
        );
        lv_obj_set_style_border_width(cont_center, 1, 0);

        // Left Part of Main Pane
        auto cont_main_left = lv_obj_create(cont_center);
        lv_obj_remove_style_all(cont_main_left);
        lv_obj_set_flex_grow(cont_main_left, 1);  // Take half the space (or adjust grow value)
        lv_obj_set_height(cont_main_left, lv_pct(100));
        lv_obj_set_layout(cont_main_left, LV_LAYOUT_FLEX);
        lv_obj_set_style_flex_flow(cont_main_left, LV_FLEX_FLOW_COLUMN, 0);  // Vertical arrangement
        lv_obj_set_flex_align(cont_main_left, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_side(cont_main_left, LV_BORDER_SIDE_RIGHT, 0);
        lv_obj_set_style_border_width(cont_main_left, 1, 0);

        // Last Fix Time & Duration Container
        auto cont_last_fix_time = lv_obj_create(cont_main_left);
        lv_obj_remove_style_all(cont_last_fix_time);
        lv_obj_set_size(cont_last_fix_time, lv_pct(100), LV_SIZE_CONTENT);
        // lv_obj_set_flex_grow(cont_last_fix_time, 1);
        lv_obj_set_layout(cont_last_fix_time, LV_LAYOUT_FLEX);
        lv_obj_set_style_flex_flow(cont_last_fix_time, LV_FLEX_FLOW_COLUMN, 0);
        lv_obj_set_flex_align(cont_last_fix_time, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        auto label_time_last_fix = lv_label_create(cont_last_fix_time);
        lv_label_set_text(label_time_last_fix, _label_time_last_fix_content.data());
        lv_obj_set_style_text_font(label_time_last_fix, &lv_font_montserrat_16, 0);

        auto label_duration_last_fix = lv_label_create(cont_last_fix_time);
        lv_label_set_text(label_duration_last_fix, _label_duration_last_fix_content.data());
        lv_obj_set_style_text_font(label_duration_last_fix, &lv_font_montserrat_10, 0);

        // Accuracy Info Container
        auto cont_acc = lv_obj_create(cont_main_left);
        lv_obj_remove_style_all(cont_acc);
        lv_obj_set_size(cont_acc, lv_pct(100), LV_SIZE_CONTENT);
        // lv_obj_set_flex_grow(cont_acc, 1);
        lv_obj_set_layout(cont_acc, LV_LAYOUT_FLEX);
        lv_obj_set_style_flex_flow(cont_acc, LV_FLEX_FLOW_ROW_WRAP, 0);
        lv_obj_set_flex_align(cont_acc, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        auto label_hacc = lv_label_create(cont_acc);
        lv_label_set_text(label_hacc, _label_hacc_content.data());
        lv_obj_set_style_text_font(label_hacc, &lv_font_montserrat_10, 0);
        auto label_vacc = lv_label_create(cont_acc);
        lv_label_set_text(label_vacc, _label_vacc_content.data());
        lv_obj_set_style_text_font(label_vacc, &lv_font_montserrat_10, 0);

        // Right Part of Main Pane (2x2 Grid)
        auto cont_main_right = lv_obj_create(cont_center);
        lv_obj_remove_style_all(cont_main_right);
        lv_obj_set_flex_grow(cont_main_right, 1);  // Take the other half
        lv_obj_set_height(cont_main_right, lv_pct(100));
        lv_obj_set_layout(cont_main_right, LV_LAYOUT_GRID);

        // Define grid columns and rows
        static lv_coord_t col_dsc[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};  // 2 equal columns
        static lv_coord_t row_dsc[] = {LV_GRID_FR(1), LV_GRID_FR(1), LV_GRID_TEMPLATE_LAST};  // 2 equal rows
        lv_obj_set_grid_dsc_array(cont_main_right, col_dsc, row_dsc);
        lv_obj_set_style_pad_all(cont_main_right, 2, 0);
        lv_obj_set_style_pad_gap(cont_main_right, 2, 0);

        // Helper function for creating icon + label cells
        auto create_grid_cell = [&](lv_obj_t* inner_parent, lv_img_dsc_t const* icon_src, const char* initial_text,
                                    const int r, const int c)
        {
            auto cont_cell = lv_obj_create(inner_parent);
            lv_obj_remove_style_all(cont_cell);
            lv_obj_set_grid_cell(cont_cell, LV_GRID_ALIGN_STRETCH, c, 1, LV_GRID_ALIGN_STRETCH, r, 1);
            lv_obj_set_layout(cont_cell, LV_LAYOUT_FLEX);
            lv_obj_set_style_flex_flow(cont_cell, LV_FLEX_FLOW_ROW, 0);
            lv_obj_set_flex_align(cont_cell, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_all(cont_cell, 1, 0);  // Minimal padding within cell

            if (icon_src)
            {
                auto icon = lv_image_create(cont_cell);
                lv_image_set_src(icon, icon_src);
                lv_image_set_scale(icon, 180);
            }
            auto label = lv_label_create(cont_cell);
            lv_label_set_text(label, initial_text);
            lv_obj_set_style_text_font(label, &lv_font_montserrat_10, 0);
            return label;  // Return label to update it later
        };

        auto label_batt1 = create_grid_cell(cont_main_right, &img_dsc_battery, _label_batt1_content.data(), 0, 0);
        auto label_batt2 = create_grid_cell(cont_main_right, &img_dsc_battery, _label_batt2_content.data(), 0, 1);
        auto label_pwr_rail = create_grid_cell(cont_main_right, &img_dsc_bolt, _label_pwr_rail_content.data(), 1, 0);
        auto label_pwr_current = create_grid_cell(cont_main_right, nullptr, _label_pwr_current_content.data(), 1, 1);

        // --- 3. Message Bar ---
        auto cont_message_bar = lv_obj_create(screen);
        lv_obj_remove_style_all(cont_message_bar);
        lv_obj_set_size(cont_message_bar, screen_w, 32);
        lv_obj_set_layout(cont_message_bar, LV_LAYOUT_FLEX);
        lv_obj_set_flex_align(cont_message_bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_all(cont_message_bar, 2, 0);

        auto label_message = lv_label_create(cont_message_bar);
        lv_obj_set_style_text_font(label_message, &lv_font_montserrat_10, 0);
        lv_label_set_text(label_message, _label_message_content.data());

#define ATTACH_TO_CLASS(name) _##name = name
        ATTACH_TO_CLASS(icon_bluetooth);
        ATTACH_TO_CLASS(icon_sdcard);
        ATTACH_TO_CLASS(label_time_last_fix);
        ATTACH_TO_CLASS(label_duration_last_fix);
        ATTACH_TO_CLASS(label_hacc);
        ATTACH_TO_CLASS(label_vacc);
        ATTACH_TO_CLASS(label_batt1);
        ATTACH_TO_CLASS(label_batt2);
        ATTACH_TO_CLASS(label_pwr_rail);
        ATTACH_TO_CLASS(label_pwr_current);
        ATTACH_TO_CLASS(label_module);
        ATTACH_TO_CLASS(label_satellite);
        ATTACH_TO_CLASS(label_clock);
        ATTACH_TO_CLASS(label_message);
#undef ATTACH_TO_CLASS
    }

    lv_obj_t* get_screen() override { return _screen; }

    void handle_event(int32_t idx, lv_event_code_t evt) override
    {
        if (idx == 0 && evt == LV_EVENT_CLICKED)
            _ctx->open_settings();
    }
    void update_content(const ui_status_content& content);

    ~status_screen() override = default;
    status_screen(const status_screen& other) = delete;
    status_screen(status_screen&& other) noexcept = delete;
    status_screen& operator=(const status_screen& other) = delete;
    status_screen& operator=(status_screen&& other) noexcept = delete;
};

class settings_screen final : public screen_with_button_handler
{
    ui_context* _ctx;
    lv_obj_t* _screen = nullptr;
    lv_group_t* _group = nullptr;

    struct cb_data
    {
        ui_context* _ctx;
        button_action act;
    };
    std::list<cb_data> _cb_data;

public:
    explicit settings_screen(lv_obj_t* parent, ui_context* ctx)
        : _ctx(ctx)
    {
        _screen = lv_obj_create(parent);
        auto screen = _screen;
        lv_obj_set_size(screen, screen_w, screen_h);
        lv_obj_set_layout(screen, LV_LAYOUT_FLEX);
        lv_obj_set_flex_flow(screen, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(screen, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_all(screen, 0, 0);
        lv_obj_set_style_pad_gap(screen, 0, 0);

        _group = lv_group_create();
        auto group_buttons = _group;
        lv_group_set_wrap(group_buttons, true);

        // 3. Create the settings list
        auto list_buttons = lv_list_create(screen);
        lv_obj_set_size(list_buttons, screen_w, screen_h);  // List fills the screen
        lv_obj_align(list_buttons, LV_ALIGN_CENTER, 0, 0);
        lv_obj_set_style_pad_all(list_buttons, 0, 0);
        lv_obj_set_style_pad_gap(list_buttons, 0, 0);

        // Helper to add a button to the list, style its label, and add to the navigation group
        auto add_list_item_to_group = [&](const char* text_content, button_action act) -> lv_obj_t*
        {
            auto btn = lv_list_add_button(list_buttons, nullptr, text_content);  // NULL for no icon
            if (lv_obj_get_child_count(btn) > 0)
            {
                if (auto label = lv_obj_get_child(btn, 0))
                    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
            }
            lv_group_add_obj(group_buttons, btn);
            lv_obj_set_style_bg_color(btn, lv_color_hex(0x000000), LV_STATE_FOCUSED);
            lv_obj_set_style_text_color(btn, lv_color_hex(0xFFFFFF), LV_STATE_FOCUSED);
            auto cb_data = &_cb_data.emplace_back(_ctx, act);
            lv_obj_add_event_cb(btn, handler_settings_evt_trempoline, LV_EVENT_CLICKED, cb_data);
            return btn;
        };

        // 3. Add menu entries
        auto btn_first = add_list_item_to_group("SWITCH GNSS", button_action::switch_gnss);
        add_list_item_to_group("ENABLE BLE", button_action::ble_toggle);
        add_list_item_to_group("BLE PAIR", button_action::ble_pair);
        add_list_item_to_group("EJECT SD CARD", button_action::eject_sdcard);
        lv_group_focus_obj(btn_first);
    }

    lv_obj_t* get_screen() override { return _screen; }

    void handle_event(int32_t idx, lv_event_code_t evt) override
    {
        if (evt != LV_EVENT_CLICKED && idx != 3)
            return;
        switch (idx)
        {
        case 0:
            // back
            _ctx->open_status();
            break;
        case 1:
            // up => prev
            lv_group_focus_prev(_group);
            break;
        case 2:
            // down => next
            lv_group_focus_next(_group);
            break;
        case 3:
            // ok => enter
            {
                if (auto b = lv_group_get_focused(_group))
                    lv_obj_send_event(b, evt, nullptr);
            }
            break;
        default:
            ESP_LOGE(TAG, "Invalid event idx. %ld", idx);  // no need to abort here
            break;
        }
    }

    static void handler_settings_evt_trempoline(lv_event_t* evt)
    {
        auto v_cb_data = static_cast<cb_data*>(lv_event_get_user_data(evt));
        if (auto func_ptr = v_cb_data->_ctx->on_menu_action_func(); func_ptr && *func_ptr)
            (*func_ptr)(v_cb_data->act);
        v_cb_data->_ctx->open_status();
    }

    ~settings_screen() override = default;
    settings_screen(const settings_screen& other) = delete;
    settings_screen(settings_screen&& other) noexcept = delete;
    settings_screen& operator=(const settings_screen& other) = delete;
    settings_screen& operator=(settings_screen&& other) noexcept = delete;
};

ui_context::ui_context()
    : _content({})

{
}

void ui_context::set_callbacks(
    on_menu_action_func_t on_menu_action_func, on_update_content_func_t on_update_content_func
)
{
    _on_menu_action = std::move(on_menu_action_func);
    _on_update_content_func = std::move(on_update_content_func);
}

ui_context::~ui_context() = default;

void ui_context::setup()
{
    assert(!_root_screen && "double setup prohibited");
    _root_screen = std::make_unique<touch_region_screen>(
        4, screen_w, screen_h, std::initializer_list{LV_EVENT_LONG_PRESSED, LV_EVENT_SHORT_CLICKED, LV_EVENT_CLICKED}
    );
    _status_screen = std::make_unique<status_screen>(_root_screen->get_screen(), this);
    _settings_screen = std::make_unique<settings_screen>(_root_screen->get_screen(), this);
    _settings_screen->hide();
    _root_screen->set_content(_status_screen.get());
    lv_screen_load(_root_screen->get_screen());
}

void ui_context::open_settings()
{
    _root_screen->set_content(_settings_screen.get());
}

void ui_context::open_status()
{
    _root_screen->set_content(_status_screen.get());
}

void ui_context::update_content()
{
    if (_on_update_content_func)
        _on_update_content_func(_content);
    _status_screen->update_content(_content);
}

void status_screen::update_content(const ui_status_content& content)
{
    // Handle boolean icon visibility
    if (content.ble)
        lv_obj_clear_flag(_icon_bluetooth, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(_icon_bluetooth, LV_OBJ_FLAG_HIDDEN);
    if (content.sdcard)
        lv_obj_clear_flag(_icon_sdcard, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(_icon_sdcard, LV_OBJ_FLAG_HIDDEN);

    // --- Time and Date ---
    std::snprintf(
        _label_clock_content.data(), _label_clock_content.size(),
        "%04" PRId32 "-%02" PRId32 "-%02" PRId32 " %02" PRId32 ":%02" PRId32,  // yyyy-mm-dd HH:MM
        content.year, content.month, content.day, content.hour, content.minute
    );

    // --- GNSS/GPS Info ---
    std::snprintf(
        _label_time_last_fix_content.data(), _label_time_last_fix_content.size(),
        "L.F.: %02" PRIu8 ":%02" PRIu8 ":%02" PRIu8,  // L.F.: HH:MM:SS
        content.last_fix_hour, content.last_fix_minute, content.last_fix_second
    );
    if (content.last_fix_duration_sec < 0)
        std::snprintf(_label_duration_last_fix_content.data(), _label_duration_last_fix_content.size(), "(-- min)");
    else
    {
        const int32_t hundredths_of_min = (content.last_fix_duration_sec * 100) / 60;
        const int32_t min_part = hundredths_of_min / 100;
        const int32_t min_frac = hundredths_of_min % 100;
        std::snprintf(
            _label_duration_last_fix_content.data(), _label_duration_last_fix_content.size(),
            "(%02" PRId32 ".%02" PRId32 " min)",  // (int.frac min)
            min_part, min_frac
        );
    }
    std::snprintf(_label_module_content.data(), _label_module_content.size(), "%" PRId8, content.gnss_engine_idx);

    if (content.num_satellites <= 0)
        std::snprintf(_label_satellite_content.data(), _label_satellite_content.size(), "-");
    else
        std::snprintf(
            _label_satellite_content.data(), _label_satellite_content.size(), "%" PRId32, content.num_satellites
        );
    if (content.hacc <= 0)
        std::snprintf(_label_hacc_content.data(), _label_hacc_content.size(), "Hacc: -- m");
    else
        std::snprintf(
            _label_hacc_content.data(), _label_hacc_content.size(), "Hacc: %" PRId32 ".%02" PRId32 "m",
            content.hacc / divider_dist, content.hacc % divider_dist
        );
    if (content.vacc <= 0)
        std::snprintf(_label_vacc_content.data(), _label_vacc_content.size(), "Vacc: -- m");
    else
        std::snprintf(
            _label_vacc_content.data(), _label_vacc_content.size(), "Vacc: %" PRId32 ".%02" PRId32 "m",
            content.vacc / divider_dist, content.vacc % divider_dist
        );

    // --- Power and Battery (display "--" if value is 0, since uint can't be negative) ---
    if (content.pwr_rail <= 0)
        std::snprintf(_label_pwr_rail_content.data(), _label_pwr_rail_content.size(), "-- V");
    else
        std::snprintf(
            _label_pwr_rail_content.data(), _label_pwr_rail_content.size(), "%" PRIu32 ".%02" PRIu32 " V",
            content.pwr_rail / divider_volamp, content.pwr_rail % divider_volamp
        );
    if (content.pwr_current <= 0)
        std::snprintf(_label_pwr_current_content.data(), _label_pwr_current_content.size(), "-- mA");
    else
        std::snprintf(
            _label_pwr_current_content.data(), _label_pwr_current_content.size(), "%" PRIu32 ".%02" PRIu32 " mA",
            content.pwr_current / divider_volamp, content.pwr_current % divider_volamp
        );
    if (content.batt1 == 0)
        std::snprintf(_label_batt1_content.data(), _label_batt1_content.size(), "#1 -- V");
    else
        std::snprintf(
            _label_batt1_content.data(), _label_batt1_content.size(), "#1 %" PRIu32 ".%02" PRIu32 " V",
            content.batt1 / divider_volamp, content.batt1 % divider_volamp
        );
    if (content.batt2 == 0)
        std::snprintf(_label_batt2_content.data(), _label_batt2_content.size(), "#2 -- V");
    else
        std::snprintf(
            _label_batt2_content.data(), _label_batt2_content.size(), "#2 %" PRIu32 ".%02" PRIu32 " V",
            content.batt2 / divider_volamp, content.batt2 % divider_volamp
        );

    // --- Status Message ---
    std::ranges::copy(content.message, _label_message_content.begin());
    _label_message_content[content.message.size()] = '\0';

    // Update to labels
#define UPDATE_CONDITIONALLY(name)                                                                                    \
    do                                                                                                                \
    {                                                                                                                 \
        if (strncmp(lv_label_get_text(_label_##name), _label_##name##_content.data(), _label_##name##_content.size()) \
            != 0)                                                                                                     \
            lv_label_set_text_fmt(_label_##name, _label_##name##_content.data());                                     \
    } while (0)
    UPDATE_CONDITIONALLY(time_last_fix);
    UPDATE_CONDITIONALLY(duration_last_fix);
    UPDATE_CONDITIONALLY(hacc);
    UPDATE_CONDITIONALLY(vacc);
    UPDATE_CONDITIONALLY(batt1);
    UPDATE_CONDITIONALLY(batt2);
    UPDATE_CONDITIONALLY(pwr_rail);
    UPDATE_CONDITIONALLY(pwr_current);
    UPDATE_CONDITIONALLY(module);
    UPDATE_CONDITIONALLY(satellite);
    UPDATE_CONDITIONALLY(clock);
    UPDATE_CONDITIONALLY(message);
#undef UPDATE_CONDITIONALLY
}

namespace
{
void bitblt_epd(const uint8_t* src, uint8_t* dst, const int width, const int height, const int src_stride)
{
    assert(height % 8 == 0 && "height must be multiply of 8.");
    const int dest_stride_bytes = height / 8;

    // Iterate in the dst, line by line (i.e., from the rightmost column to the leftmost)
    for (int dx = 0; dx < width; ++dx)
    {
        const int sx = width - 1 - dx;
        // The bit position (from the right, 0-7). MSB is bit 7.
        const int src_bit_pos = 7 - sx % 8;
        const uint8_t* src_col_base_ptr = src + sx / 8;
        uint8_t* dest_col_ptr = dst + dx * dest_stride_bytes;
        for (int dy_byte_idx = 0; dy_byte_idx < dest_stride_bytes; ++dy_byte_idx)
        {
            const uint8_t* p = src_col_base_ptr + dy_byte_idx * 8 * src_stride;
            // clang-format off
            const uint8_t dest_byte = (*(p + 0 * src_stride) >> src_bit_pos & 1) << 7
                                    | (*(p + 1 * src_stride) >> src_bit_pos & 1) << 6
                                    | (*(p + 2 * src_stride) >> src_bit_pos & 1) << 5
                                    | (*(p + 3 * src_stride) >> src_bit_pos & 1) << 4
                                    | (*(p + 4 * src_stride) >> src_bit_pos & 1) << 3
                                    | (*(p + 5 * src_stride) >> src_bit_pos & 1) << 2
                                    | (*(p + 6 * src_stride) >> src_bit_pos & 1) << 1
                                    | (*(p + 7 * src_stride) >> src_bit_pos & 1) << 0;
            // clang-format on
            dest_col_ptr[dy_byte_idx] = dest_byte;
        }
    }
}
}  // namespace

}  // namespace mengyu::ui