#pragma once

#include "io.hpp"
#include "gnss.hpp"
#include "pm.hpp"

#include <memory>
#include <atomic>
#include <vector>
#include <string_view>
#include <functional>
#include <optional>

namespace mengyu::periph::gnss
{

namespace nmea
{
class nmea_parser;
}
class lc29haa_gnss_driver : public std::enable_shared_from_this<lc29haa_gnss_driver>, public io::uart::uart_handler
{
public:
    enum class command_type
    {
        pair, pqtm
    };

private:
    static constexpr UBaseType_t task_notify_idx = io::task_notify_idx_default;

    io::uart::uart_bus* _bus;
    pm::pm_lock _pm_lock;
    gnss_context::power_ctrl_t _power_ctrl;
    std::atomic_bool _enabled = {false};
    std::atomic_bool _initialization_finished = {false};
    std::atomic_bool _error = {false};
    std::string _message = {};
    std::unique_ptr<nmea::nmea_parser> _nmea_parser;
    std::vector<char> _write_buffer;

    std::atomic<const char*> _waiting_command = {nullptr};
    command_type _waiting_command_type = command_type::pair;
    std::atomic<TaskHandle_t> _waiting_command_task = {nullptr};
    std::vector<std::string> _current_command_result = {};

    on_fix_updated_func_t _update_fix;
    struct epe_info
    {
        int32_t epe_hor;
        int32_t epe_vert;
    };
    std::optional<epe_info> _last_epe;

    void write(std::vector<std::string_view> const& data);
    esp_err_t send_command_and_wait(
        command_type type, const char* command_id, std::vector<std::string>& out_data,
        std::vector<std::string_view> const& data
    );
    esp_err_t execute_pqtm_set(const char* cmd, std::convertible_to<std::string_view> auto&&... params);
    esp_err_t execute_pair_set(const char* cmd, std::convertible_to<std::string_view> auto&&... params);
    void handle_pair_recv(std::vector<std::string_view> const& data);
    void handle_pqtm_recv(std::vector<std::string_view> const& data);
    esp_err_t set_message_enabled_pqtm(const char* message, bool enabled, const char* msg_ver);
    esp_err_t set_message_enabled_pair(const char* message, bool enabled);

public:
    lc29haa_gnss_driver(gnss_context::power_ctrl_t power_ctrl, on_fix_updated_func_t update_fix, io::uart::uart_bus* bus);
    ~lc29haa_gnss_driver() override;

    void on_recv(std::span<uint8_t> rcvd) override;
    esp_err_t switch_enabled(bool enabled);
    esp_err_t set_fix_rate(int32_t rate);

    std::string const& message() const { return _message; }
    bool enabled() const { return _enabled.load(std::memory_order_relaxed); }
    bool error() const { return _error.load(std::memory_order_relaxed); }

    lc29haa_gnss_driver(const lc29haa_gnss_driver& other) = delete;
    lc29haa_gnss_driver(lc29haa_gnss_driver&& other) noexcept = delete;
    lc29haa_gnss_driver& operator=(const lc29haa_gnss_driver& other) = delete;
    lc29haa_gnss_driver& operator=(lc29haa_gnss_driver&& other) noexcept = delete;
};

}  // namespace mengyu::periph::gnss