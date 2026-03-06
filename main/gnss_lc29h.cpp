#include "gnss_lc29h.hpp"

#include "nmea.hpp"

#include <esp_check.h>
#include <esp_log.h>
#include <FreeRTOS/FreeRTOS.h>

#include <charconv>

namespace mengyu::periph::gnss
{

namespace
{

/// return 0 on failure
template <typename T>
T sv_to_int(std::string_view sv)
{
    if (sv.empty())
        return 0;
    T value{};
    std::from_chars(sv.data(), sv.data() + sv.size(), value);
    return value;
}

/// e.g. sv_to_scaled_integer<int32_t>("12.345", 3) = 12345
/// return 0 on failure
template <typename T>
T sv_to_scaled_integer(std::string_view sv, int exponent)
{
    if (sv.empty())
        return 0;

    bool is_negative = false;
    if (sv.starts_with('-'))
    {
        is_negative = true;
        sv.remove_prefix(1);
    }

    long long integer_part = 0;
    long long fractional_part = 0;
    int fractional_digits = 0;

    const auto dot_pos = sv.find('.');
    const auto integer_sv = sv.substr(0, dot_pos);

    if (!integer_sv.empty())  // parse integer part
        std::from_chars(integer_sv.data(), integer_sv.data() + integer_sv.size(), integer_part);

    if (dot_pos != std::string_view::npos)  // parse fraction part
    {
        auto fractional_sv = sv.substr(dot_pos + 1);
        if (!fractional_sv.empty())
        {
            if (fractional_sv.length() > exponent)  // drop parts that are too big
                fractional_sv = fractional_sv.substr(0, exponent);
            fractional_digits = static_cast<int>(fractional_sv.length());
            std::from_chars(fractional_sv.data(), fractional_sv.data() + fractional_sv.size(), fractional_part);
        }
    }

    long long multiplier = 1;
    for (int i = 0; i < exponent; ++i)
        multiplier *= 10;

    long long frac_multiplier = 1;
    for (int i = 0; i < exponent - fractional_digits; ++i)
        frac_multiplier *= 10;

    T result = static_cast<T>(integer_part * multiplier + fractional_part * frac_multiplier);
    return is_negative ? -result : result;
}
}  // namespace

static const char* TAG = "PERIPH/lc29haa";

esp_err_t lc29haa_gnss_driver::send_command_and_wait(
    command_type type, const char* command_id, std::vector<std::string>& out_data, nmea::nmea_sentence_view const& data
)
{
    const char* existing_command = nullptr;
    while (!_waiting_command.compare_exchange_strong(existing_command, command_id, std::memory_order_seq_cst))
    {
        if (existing_command != nullptr)
        {
            ESP_LOGE(TAG, "Fail: there is already a pending command: %s", existing_command);
            return ESP_ERR_NOT_FINISHED;
        }
        usleep(1000);
    }
    _waiting_command_type = type;
    _waiting_command_task.store(xTaskGetCurrentTaskHandle(), std::memory_order_release);

    xTaskNotifyStateClearIndexed(nullptr, task_notify_idx);
    write(std::move(data));
    if (xTaskNotifyWaitIndexed(task_notify_idx, 0x0, 0x0, nullptr, pdMS_TO_TICKS(500)) == pdFALSE)
    {
        _waiting_command.store(nullptr, std::memory_order_seq_cst);
        out_data.clear();
        return ESP_ERR_TIMEOUT;
    }

    out_data = _current_command_result;
    _waiting_command.store(nullptr, std::memory_order_seq_cst);
    return ESP_OK;
}

esp_err_t lc29haa_gnss_driver::execute_pqtm_set(const char* cmd, std::convertible_to<std::string_view> auto&&... params)
{
    std::vector<std::string> out_data;
    std::vector<std::string_view> ux = {cmd, "W", params...};
    auto ret = send_command_and_wait(command_type::pqtm, cmd, out_data, ux);
    if (ret != ESP_OK)
        return ret;
    if (out_data.size() < 2 || out_data[1] != "OK")
    {
        if (out_data.size() >= 3)
            ESP_LOGE(TAG, "Failed to execute %s, code: %s", cmd, out_data[2].c_str());
        else
            ESP_LOGE(TAG, "Failed to execute %s, code unknown", cmd);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t lc29haa_gnss_driver::execute_pair_set(const char* cmd, std::convertible_to<std::string_view> auto&&... params)
{
    std::vector<std::string> out_data;
    std::vector<std::string_view> ux = {cmd, params...};
    auto ret = send_command_and_wait(command_type::pair, cmd + 4, out_data, ux);
    if (ret != ESP_OK)
        return ret;
    if (out_data.size() < 3 || out_data[2] != "0")
    {
        if (out_data.size() >= 3)
            ESP_LOGE(TAG, "Failed to execute %s, code: %s", cmd, out_data[2].c_str());
        else
            ESP_LOGE(TAG, "Failed to execute %s, code unknown", cmd);
        return ESP_FAIL;
    }
    return ESP_OK;
}

void lc29haa_gnss_driver::write(nmea::nmea_sentence_view const& data)
{
    if (!_enabled.load(std::memory_order_relaxed))
        return;
    auto size = nmea::write_nmea(_write_buffer, data);
    if (!size)
        return;
    ESP_LOGI(TAG, "Writing: %.*s", size_t(size), _write_buffer.data());
    _bus->send(std::span(reinterpret_cast<uint8_t*>(_write_buffer.data()), size));
}

void lc29haa_gnss_driver::on_recv(std::span<uint8_t> rcvd)
{
    if (!_enabled.load(std::memory_order_relaxed))
        return;
    std::span data(reinterpret_cast<char*>(rcvd.data()), rcvd.size());
    ESP_LOGI(TAG, "Received raw data: %.*s", rcvd.size(), reinterpret_cast<const char*>(rcvd.data()));

    _nmea_parser->add_data(data);
    for (auto line : *_nmea_parser)
    {
        if (line.empty())
            continue;  // ??
        // match on line[0]
        ESP_LOGI(TAG, "Received line: %.*s", line[0].size(), reinterpret_cast<const char*>(line[0].data()));
        auto first = line[0];
        if (first.starts_with("PAIR"))
            handle_pair_recv(line);
        else if (first.starts_with("PQTM"))
            handle_pqtm_recv(line);
        // ignore others
    }
}

void write_sv_vec_to_s_vec(std::vector<std::string_view> const& data, std::vector<std::string>& dst)
{
    dst.clear();
    dst.reserve(data.size());
    for (auto const& p : data)
        dst.emplace_back(p);
}

void lc29haa_gnss_driver::handle_pair_recv(std::vector<std::string_view> const& data)
{
    if (data[0] == "PAIR001")
    {
        // response ACK
        if (auto waiting = _waiting_command.load(std::memory_order_seq_cst);
            waiting && _waiting_command_type == command_type::pair && data[1] == std::string_view(waiting))
        {
            write_sv_vec_to_s_vec(data, _current_command_result);
            if (auto waiting_task = _waiting_command_task.load(std::memory_order_relaxed))
                xTaskNotifyIndexed(waiting_task, task_notify_idx, 0x00, eNoAction);
        }
    }
}

void lc29haa_gnss_driver::handle_pqtm_recv(std::vector<std::string_view> const& data)
{
    if (data.empty())
        return;
    if (auto waiting = _waiting_command.load(std::memory_order_seq_cst);
        waiting && _waiting_command_type == command_type::pqtm && data[0] == std::string_view(waiting))
    {
        write_sv_vec_to_s_vec(data, _current_command_result);
        if (auto waiting_task = _waiting_command_task.load(std::memory_order_relaxed))
            xTaskNotifyIndexed(waiting_task, task_notify_idx, 0x00, eNoAction);
    }

    if (data[0] == "PQTMPVT")
    {
        // From Quectel LC29H GNSS Protocol Specification
        // Synopsis: $PQTMPVT,<MsgVer>,<TOW>,<Date>,<Time>,<Res>,<FixMode>,<NumSatUsed>,<LeapS>,<Lat>,<Lon>,<Alt>,<Sep>,<VelN>,<VelE>,<VelD>,<Spd>,<Heading>,<HDOP>,<PDOP>*<Checksum><CR><LF>
        if (data.size() < 18 || data[1] != "1")
        {
            ESP_LOGW(TAG, "Malformed PQTMPVT received from LC29H");
            return;
        }

        fix_info fix{};

        // Field 6: FixMode (0=No fix, 2=2D fix, 3=3D fix)
        auto fix_mode_sv = data[6];
        fix.success = (fix_mode_sv == "2" || fix_mode_sv == "3");

        // Field 3: Date (YYYYMMDD)
        if (std::string_view date_sv = data[3]; date_sv.length() == 8)
        {
            fix.year = sv_to_int<decltype(fix.year)>(date_sv.substr(0, 4));
            fix.month = sv_to_int<decltype(fix.month)>(date_sv.substr(4, 2));
            fix.day = sv_to_int<decltype(fix.day)>(date_sv.substr(6, 2));
        }

        // Field 4: Time (hhmmss.sss)
        if (std::string_view time_sv = data[4]; time_sv.length() >= 6)
        {
            fix.hour = sv_to_int<decltype(fix.hour)>(time_sv.substr(0, 2));
            fix.minute = sv_to_int<decltype(fix.minute)>(time_sv.substr(2, 2));
            fix.second = sv_to_int<decltype(fix.second)>(time_sv.substr(4, 2));
            if (time_sv.length() > 6 && time_sv[6] == '.')
            {
                auto ms_sv = time_sv.substr(7);
                if (ms_sv.length() > 3)
                    ms_sv = ms_sv.substr(0, 3);
                auto ms = sv_to_int<uint32_t>(ms_sv);
                // Pad with zeros, e.g., ".1" -> 100ms, ".12" -> 120ms
                for (size_t i = ms_sv.length(); i < 3; ++i)
                    ms *= 10;
                fix.millisecond = ms;
            }
        }

        if (fix.success)
        {
            fix.num_satellites = sv_to_int<decltype(fix.num_satellites)>(data[7]);
            fix.lat = sv_to_scaled_integer<decltype(fix.lat)>(data[9], exp_coord);
            fix.lon = sv_to_scaled_integer<decltype(fix.lon)>(data[10], exp_coord);
            fix.alt = sv_to_scaled_integer<decltype(fix.alt)>(data[11], exp_dist_vel_spd);
            fix.sep = sv_to_scaled_integer<decltype(fix.sep)>(data[12], exp_dist_vel_spd);
            fix.vert_velocity = sv_to_scaled_integer<decltype(fix.vert_velocity)>(data[15], exp_dist_vel_spd);
            fix.speed = sv_to_scaled_integer<decltype(fix.speed)>(data[16], exp_dist_vel_spd);
            fix.heading = sv_to_scaled_integer<decltype(fix.heading)>(data[17], exp_heading);

            if (_last_epe.has_value())
            {
                fix.epe_hor = _last_epe->epe_hor;
                fix.epe_vert = _last_epe->epe_vert;
            }
            else
            {
                fix.epe_hor = -1;
                fix.epe_vert = -1;
            }
        }

        if (_update_fix)
            _update_fix(fix);
    }
    else if (data[0] == "PQTMEPE")
    {
        // Synopsis: $PQTMEPE,<MsgVer>,<EPE_North>,<EPE_East>,<EPE_Down>,<EPE_2D>,<EPE_3D>
        // We need fields up to index 5 (EPE_2D).
        if (data.size() < 7 || data[1] != "2")
        {
            ESP_LOGW(TAG, "Malformed PQTMPVT received from LC29H");
            return;
        }
        epe_info current_epe = {};
        current_epe.epe_hor = sv_to_scaled_integer<int32_t>(data[5], exp_dist_vel_spd);
        current_epe.epe_vert = sv_to_scaled_integer<int32_t>(data[4], exp_dist_vel_spd);
        _last_epe.emplace(current_epe);
    }
}

lc29haa_gnss_driver::lc29haa_gnss_driver(
    gnss_context::power_ctrl_t power_ctrl, on_fix_updated_func_t update_fix, io::uart::uart_bus* bus
)
    : _bus(bus),
      _pm_lock(ESP_PM_NO_LIGHT_SLEEP, "lc29haa"),
      _power_ctrl(std::move(power_ctrl)),
      _nmea_parser(std::make_unique<nmea::nmea_parser>()),
      _update_fix(std::move(update_fix))
{
    _write_buffer.resize(nmea::nmea_max_line_length + 1);
}

lc29haa_gnss_driver::~lc29haa_gnss_driver() = default;

esp_err_t lc29haa_gnss_driver::switch_enabled(bool enabled)
{
    auto guard = _pm_lock.lock();
    _initialization_finished.store(false, std::memory_order_relaxed);
    _enabled.store(enabled, std::memory_order_relaxed);
    if (enabled)
    {
        _bus->set_handler(nullptr);
        _bus->set_baudrate(115200);  // default value, not going to change this,
        // because it's hard to determine the current value once changed
    }
    _power_ctrl(enabled);
    if (enabled)
        _bus->set_handler(this);
    if (!enabled)
        return ESP_OK;

    std::vector<std::string> out_data;
    ESP_RETURN_ON_ERROR(
        set_message_enabled_pqtm("PQTMGEOFENCESTATUS", false, "1"), TAG,
        "Failed to set message rate for PQTMGEOFENCESTATUS"
    );
    ESP_RETURN_ON_ERROR(set_message_enabled_pqtm("PQTMEPE", true, "2"), TAG, "Failed to set message rate for PQTMEPE");
    ESP_RETURN_ON_ERROR(set_message_enabled_pqtm("PQTMPL", false, "1"), TAG, "Failed to set message rate for PQTMEPE");
    ESP_RETURN_ON_ERROR(set_message_enabled_pqtm("PQTMDOP", false, "1"), TAG, "Failed to set message rate for PQTMEPE");
    ESP_RETURN_ON_ERROR(set_message_enabled_pqtm("PQTMVEL", false, "1"), TAG, "Failed to set message rate for PQTMEPE");
    ESP_RETURN_ON_ERROR(set_message_enabled_pqtm("PQTMODO", false, "1"), TAG, "Failed to set message rate for PQTMEPE");
    ESP_RETURN_ON_ERROR(set_message_enabled_pqtm("PQTMPVT", true, "1"), TAG, "Failed to set message rate for PQTMPVT");
    ESP_RETURN_ON_ERROR(set_message_enabled_pair("0", false), TAG, "Failed to set message rate for GGA");
    ESP_RETURN_ON_ERROR(set_message_enabled_pair("1", false), TAG, "Failed to set message rate for GLL");
    ESP_RETURN_ON_ERROR(set_message_enabled_pair("2", false), TAG, "Failed to set message rate for GSA");
    ESP_RETURN_ON_ERROR(set_message_enabled_pair("3", false), TAG, "Failed to set message rate for GSV");
    ESP_RETURN_ON_ERROR(set_message_enabled_pair("4", false), TAG, "Failed to set message rate for RMC");
    ESP_RETURN_ON_ERROR(set_message_enabled_pair("5", false), TAG, "Failed to set message rate for VTG");
    ESP_RETURN_ON_ERROR(set_fix_rate(1000), TAG, "Failed to set fix rate");
    _initialization_finished.store(true, std::memory_order_relaxed);
    ESP_LOGI(TAG, "Initialization succeeded.");

    return ESP_OK;
}

esp_err_t lc29haa_gnss_driver::set_fix_rate(int32_t rate)
{
    auto v_pm_timer = pm::g_pm_timer;
    if (v_pm_timer)
        v_pm_timer->set_threshold(rate);
    return execute_pqtm_set("PQTMCFGFIXRATE", std::to_string(rate));
}

esp_err_t lc29haa_gnss_driver::set_message_enabled_pqtm(const char* message, bool enabled, const char* msg_ver)
{
    return execute_pqtm_set("PQTMCFGMSGRATE", message, enabled ? "1" : "0", msg_ver);
}

esp_err_t lc29haa_gnss_driver::set_message_enabled_pair(const char* message, bool enabled)
{
    return execute_pair_set("PAIR062", message, enabled ? "1" : "0");
}

}  // namespace mengyu::periph::gnss
