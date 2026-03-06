#include "gnss.hpp"

#include "util.hpp"
#include "gnss_lc29h.hpp"
#include "gnss_ubloxm10.hpp"

#include <esp_log.h>
#include <cinttypes>
#include <cmath>

static const char* TAG = "GNSS";

namespace mengyu::periph::gnss
{

namespace
{
double calculate_distance(int64_t lat1_e8, int64_t lon1_e8, int64_t lat2_e8, int64_t lon2_e8)
{
    static constexpr double EARTH_RADIUS_METERS = 6371000.0;
    static constexpr double DEGREES_TO_RADIANS = std::numbers::pi / 180.0;
    const double lat1_rad = static_cast<double>(lat1_e8) / static_cast<double>(divider_coord) * DEGREES_TO_RADIANS;
    const double lon1_rad = static_cast<double>(lon1_e8) / static_cast<double>(divider_coord) * DEGREES_TO_RADIANS;
    const double lat2_rad = static_cast<double>(lat2_e8) / static_cast<double>(divider_coord) * DEGREES_TO_RADIANS;
    const double lon2_rad = static_cast<double>(lon2_e8) / static_cast<double>(divider_coord) * DEGREES_TO_RADIANS;
    // use Haversine Formula
    const double d_lat = lat2_rad - lat1_rad;
    const double d_lon = lon2_rad - lon1_rad;
    // 'a' is the square of half the chord length between the points.
    const double a = std::sin(d_lat / 2.0) * std::sin(d_lat / 2.0)
                     + std::cos(lat1_rad) * std::cos(lat2_rad) * std::sin(d_lon / 2.0) * std::sin(d_lon / 2.0);
    // 'c' is the angular distance in radians.
    const double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
    const double distance_meters = EARTH_RADIUS_METERS * c;
    return distance_meters;
}
}  // namespace

void gnss_context::on_update_internal(uint8_t from_module_idx, fix_info const& fix)
{
    if (from_module_idx != _module_idx.load(std::memory_order_relaxed))
        return;
    if (fix.year > 0 && fix.success)
    {
        auto tv = utc_to_timeval(
            static_cast<int>(fix.year), fix.month, fix.day, fix.hour, fix.minute, fix.second, fix.millisecond
        );
        settimeofday(&tv, nullptr);
    }
    const auto distance = calculate_distance(fix.lat, fix.lon, _last_fix.lat, _last_fix.lon);
    auto update = _last_fix.success != fix.success                              // update on fix status changed
                  || (distance > _min_distance.load(std::memory_order_relaxed)  // must greater than min distance
                      && fix.epe_hor < _min_accuracy_mm.load(std::memory_order_relaxed)
                      && fix.epe_hor > 0);  // must better than min accuracy & have valid accuracy
    if (xSemaphoreTake(_mutex, portMAX_DELAY) == pdTRUE)
    {
        _last_fix = fix;
        if (fix.success)
            time(&_last_fix_time);
        xSemaphoreGive(_mutex);
    }
    if (update && _on_fix_updated_func)
        _on_fix_updated_func(fix);
}

gnss_context::gnss_context(
    io::uart::uart_bus* bus, std::shared_ptr<conf::conf_storage> conf_storage, set_gnss_cs_func_t set_gnss_cs_func,
    power_ctrl_t lc29haa_pwr_ctrl, power_ctrl_t ubloxm10_pwr_ctrl, on_fix_updated_func_t on_fix_updated_func,
    pm::update_message_func_t update_message_func
)
    : _set_gnss_cs_func(std::move(set_gnss_cs_func)),
      _on_fix_updated_func(std::move(on_fix_updated_func)),
      _update_message_func(std::move(update_message_func)),
      _lc29haa(
          std::make_shared<lc29haa_gnss_driver>(
              std::move(lc29haa_pwr_ctrl),
              [this](auto const& p) -> void
              {
                  on_update_internal(0, p);
              },
              bus
          )
      ),
      _ubloxm10(
          std::make_shared<ubloxm10_gnss_driver>(
              std::move(ubloxm10_pwr_ctrl),
              [this](auto const& p) -> void
              {
                  on_update_internal(1, p);
              },
              bus
          )
      ),
      _conf_storage(std::move(conf_storage)),
      _mutex(xSemaphoreCreateMutex())
{
    _module_idx.store(1, std::memory_order_relaxed);
    //_module_idx.store(_conf_storage->read_conf(&conf::key::active_gnss), std::memory_order_relaxed);
}

gnss_context::~gnss_context()
{
    if (_mutex)
        vSemaphoreDelete(_mutex);
    _mutex = nullptr;
}

void gnss_context::setup()
{
    auto idx = _module_idx.load(std::memory_order_relaxed);
    ESP_LOGI(TAG, "Setup for GNSS%d", static_cast<int>(idx));
    _set_gnss_cs_func(idx);
    switch (idx)
    {
    case 0:
        _ubloxm10->switch_enabled(false);
        usleep(500 * 1024);
        do
        {
            if (_lc29haa->switch_enabled(true) == ESP_OK)
                return;
            ESP_LOGW(TAG, "Failed to initialize LC29H, retrying...");
            sleep(5);
        } while (true);
        break;
    case 1:
        _lc29haa->switch_enabled(false);
        usleep(500 * 1024);
        _ubloxm10->switch_enabled(true);
        break;
    default:
        assert(0);
        __unreachable();
    }
}

void gnss_context::switch_module()
{
    auto old = _module_idx.load(std::memory_order_relaxed);
    auto new_val = old == 0 ? 1 : 0;
    _module_idx.store(new_val, std::memory_order_release);
    setup();

    _conf_storage->write_conf(&conf::key::active_gnss, new_val);
}

std::pair<fix_info, time_t> gnss_context::last_fix()
{
    if (xSemaphoreTake(_mutex, portMAX_DELAY) != pdTRUE)
        return {};
    auto ret = std::make_pair(_last_fix, _last_fix_time);
    xSemaphoreGive(_mutex);
    return ret;
}

void serialize_gnss_fix(fix_info const& fix, char* buf, size_t buf_size)
{
    if (!fix.success)
    {
        buf[0] = 0;
        return;
    }
    std::snprintf(
        buf, buf_size,
        "%" PRIu32 ",%" PRIu8 ",%" PRIu8 ",%" PRIu8 ",%" PRIu8 ",%" PRIu8 ",%" PRId32
        ","  // Timestamp
        "%" PRId64 ",%" PRId64 ",%" PRId32
        ","  // Position
        "%" PRId32 ",%" PRId32 ",%" PRId32
        ","  // Motion
        "%" PRIu8 ",%" PRId32 ",%" PRId32 ",%" PRId32 "\n",
        // Quality
        // Timestamp fields
        fix.year, fix.month, fix.day, fix.hour, fix.minute, fix.second, fix.millisecond,
        // Position fields
        fix.lat, fix.lon, fix.alt,
        // Motion fields
        fix.speed, fix.heading, fix.vert_velocity,
        // Data quality and satellite info fields
        fix.num_satellites, fix.epe_hor, fix.epe_vert, fix.sep
    );
}

}  // namespace mengyu::periph::gnss