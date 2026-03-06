#pragma once

#include "conf_storage.hpp"
#include "io.hpp"
#include "message_log.hpp"

#include <atomic>
#include <memory>
#include <cstdint>
#include <functional>

namespace mengyu::periph::gnss
{
constexpr int exp_coord = 8;        // The actual value of lat/lon should be multiplied by 10e8
constexpr int divider_coord = 1e8;  // The actual value of lat/lon should be multiplied by 10e8
constexpr int exp_heading = 2;
constexpr int divider_heading = 1e2;
constexpr int exp_dist_vel_spd = 3;
constexpr int divider_dist_vel_spd = 1e3;
struct fix_info
{
    uint32_t year;
    int32_t millisecond;
    bool success;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t num_satellites;
    int64_t lat;
    int64_t lon;
    int32_t alt;
    int32_t sep;
    int32_t speed;
    int32_t vert_velocity;
    int32_t heading;
    int32_t epe_hor;  // estimated position error
    int32_t epe_vert;
};

using on_fix_updated_func_t = std::function<void(fix_info const&)>;
void serialize_gnss_fix(fix_info const& fix, char* buf, size_t buf_size);

class lc29haa_gnss_driver;
class ubloxm10_gnss_driver;
class gnss_context : public std::enable_shared_from_this<gnss_context>
{
public:
    using set_gnss_cs_func_t = std::function<void(uint8_t)>;
    using power_ctrl_t = std::function<void(bool)>;

private:
    set_gnss_cs_func_t _set_gnss_cs_func;
    on_fix_updated_func_t _on_fix_updated_func;
    pm::update_message_func_t _update_message_func;

    std::shared_ptr<lc29haa_gnss_driver> _lc29haa;
    std::shared_ptr<ubloxm10_gnss_driver> _ubloxm10;
    std::shared_ptr<conf::conf_storage> _conf_storage;
    std::atomic_uint8_t _module_idx = 1;
    std::atomic<double> _min_distance = 3.0;
    std::atomic<int32_t> _min_accuracy_mm = 15000;  // 15m

    SemaphoreHandle_t _mutex;
    fix_info _last_fix = {};
    time_t _last_fix_time = 0;

    void on_update_internal(uint8_t from_module_idx, fix_info const& fix);

public:
    explicit gnss_context(
        io::uart::uart_bus* bus, std::shared_ptr<conf::conf_storage> conf_storage, set_gnss_cs_func_t set_gnss_cs_func,
        power_ctrl_t lc29haa_pwr_ctrl, power_ctrl_t ubloxm10_pwr_ctrl,
        on_fix_updated_func_t on_fix_updated_func, pm::update_message_func_t update_message_func
    );
    ~gnss_context();
    void setup();
    void switch_module();
    uint8_t module_idx() const { return _module_idx.load(std::memory_order_relaxed); }
    std::pair<fix_info, time_t> last_fix();

    gnss_context(const gnss_context& other) = delete;
    gnss_context(gnss_context&& other) noexcept = delete;
    gnss_context& operator=(const gnss_context& other) = delete;
    gnss_context& operator=(gnss_context&& other) noexcept = delete;
};
}  // namespace mengyu::periph::gnss