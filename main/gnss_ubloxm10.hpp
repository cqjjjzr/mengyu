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
namespace ubx
{
class ubx_parser;
}

class ubloxm10_gnss_driver : public std::enable_shared_from_this<ubloxm10_gnss_driver>, public io::uart::uart_handler
{
    static constexpr UBaseType_t task_notify_idx = io::task_notify_idx_default;

    io::uart::uart_bus* _bus;
    pm::pm_lock _pm_lock;
    gnss_context::power_ctrl_t _power_ctrl;
    std::atomic_bool _enabled = {false};
    std::atomic_bool _initialization_finished = {false};
    std::string _message = {};
    std::vector<char> _write_buffer;
    std::unique_ptr<ubx::ubx_parser> _ubx_parser;

    on_fix_updated_func_t _update_fix;

    void handle_pvt_message(std::span<const std::byte> payload);

public:
    ubloxm10_gnss_driver(gnss_context::power_ctrl_t power_ctrl, on_fix_updated_func_t update_fix, io::uart::uart_bus* bus);
    ~ubloxm10_gnss_driver() override;

    void on_recv(std::span<uint8_t> rcvd) override;
    esp_err_t switch_enabled(bool enabled);
    void set_fix_rate(int32_t rate);

    std::string const& message() const { return _message; }
    bool enabled() const { return _enabled.load(std::memory_order_relaxed); }

    ubloxm10_gnss_driver(const ubloxm10_gnss_driver& other) = delete;
    ubloxm10_gnss_driver(ubloxm10_gnss_driver&& other) noexcept = delete;
    ubloxm10_gnss_driver& operator=(const ubloxm10_gnss_driver& other) = delete;
    ubloxm10_gnss_driver& operator=(ubloxm10_gnss_driver&& other) noexcept = delete;
};

}  // namespace mengyu::periph::gnss