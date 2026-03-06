#include "gnss_ubloxm10.hpp"

#include "ubx.hpp"
#include "pm.hpp"

#include <esp_check.h>
#include <esp_log.h>
#include <FreeRTOS/FreeRTOS.h>

#include <bit>
#include <cstring>

namespace mengyu::periph::gnss
{

static const char* TAG = "PERIPH/ubloxm10";

namespace
{
std::pair<uint8_t, uint8_t> calculate_ubx_checksum(std::span<uint8_t> message)
{
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    for (const auto& byte : message)
    {
        ck_a = static_cast<uint8_t>(ck_a + byte);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    return {ck_a, ck_b};
}

std::vector<uint8_t> generate_pvt_config_command(uint16_t fix_period_ms)
{
    // Base message structure (Class, ID, Length, and Payload)
    // The CFG-RATE-MEAS value (0x30210001) is set to a placeholder (0x0000).
    uint8_t message_body[] = {
        // Class & ID
        0x06, 0x8A,
        // Length (66 bytes, constant for this command)
        0x42, 0x00,
        // Payload Header
        0x00,        // Version
        0x07,        // Layers (RAM, BBR, Flash)
        0x00, 0x00,  // Reserved
        // --- Configuration Key-Value Pairs ---
        // Key: CFG-RATE-MEAS (0x30210001), Value: meas_period_ms
        0x01, 0x00, 0x21, 0x30,
        static_cast<uint8_t>(fix_period_ms & 0xFF),       // LSB
        static_cast<uint8_t>(fix_period_ms >> 8 & 0xFF),  // MSB
        // Key: CFG-RATE-NAV (0x30210002), Value: 1
        0x02, 0x00, 0x21, 0x30, 0x01, 0x00,
        // Key: CFG-MSGOUT-UBX_NAV_PVT_UART1 (0x20910007), Value: 1
        0x07, 0x00, 0x91, 0x20, 0x01,
        // Key: CFG-MSGOUT-NMEA_ID_GGA_UART1 (0x209100bb), Value: 0
        0xBB, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-NMEA_ID_GLL_UART1 (0x209100ca), Value: 0
        0xCA, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-NMEA_ID_GSA_UART1 (0x209100c0), Value: 0
        0xC0, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-NMEA_ID_GSV_UART1 (0x209100c5), Value: 0
        0xC5, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-NMEA_ID_RMC_UART1 (0x209100ac), Value: 0
        0xAC, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-NMEA_ID_VTG_UART1 (0x209100b1), Value: 0
        0xB1, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-UBX_NAV_STATUS_UART1 (0x2091001b), Value: 0
        0x1b, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-UBX_NAV_SAT_UART1 (0x20910016), Value: 0
        0x16, 0x00, 0x91, 0x20, 0x00,
        // Key: CFG-MSGOUT-UBX_NAV_ODO_UART1 (0x2091007f), Value: 0
        0x7F, 0x00, 0x91, 0x20, 0x00
    };

    // Calculate the checksum over the message body
    auto [ck_a, ck_b] = calculate_ubx_checksum(message_body);

    // Construct the final command with sync chars and checksum
    std::vector<uint8_t> full_command;
    full_command.reserve(2 + sizeof(message_body) + 2);
    full_command.push_back(0xB5);  // Sync Char 1
    full_command.push_back(0x62);  // Sync Char 2
    full_command.insert(full_command.end(), message_body, message_body + sizeof(message_body));
    full_command.push_back(ck_a);  // CK_A
    full_command.push_back(ck_b);  // CK_B

    return full_command;
}

template <typename T>
T read_from_payload(std::span<const std::byte> payload, size_t offset)
{
    T value{};
    if (offset + sizeof(T) <= payload.size())
    {
        std::memcpy(&value, payload.data() + offset, sizeof(T));
        if constexpr (std::endian::native == std::endian::big)
            value = std::byteswap(value);
    }
    else
        ESP_LOGW(TAG, "Read attempt past payload boundary");
    return value;
}

void bin_to_strhex(const unsigned char* bin, unsigned int binsz, unsigned char* result)
{
    unsigned char hex_str[] = "0123456789abcdef";
    result[binsz * 2] = 0;
    if (!binsz)
        return;
    for (unsigned int i = 0; i < binsz; i++)
    {
        result[i * 2 + 0] = hex_str[bin[i] >> 4 & 0x0F];
        result[i * 2 + 1] = hex_str[bin[i] & 0x0F];
    }
}
}  // namespace

void ubloxm10_gnss_driver::on_recv(std::span<uint8_t> rcvd)
{
    if (!_enabled.load(std::memory_order_relaxed))
        return;
    std::span data(reinterpret_cast<char*>(rcvd.data()), rcvd.size());
    static std::string rcvd_str;
    rcvd_str.resize(rcvd.size() * 2 + 2);
    bin_to_strhex(
        reinterpret_cast<const unsigned char*>(data.data()), data.size(),
        reinterpret_cast<unsigned char*>(rcvd_str.data())
    );
    ESP_LOGI(TAG, "Received raw data: %.*s", rcvd_str.size(), reinterpret_cast<const char*>(rcvd_str.data()));

    _ubx_parser->add_data(data);
    for (auto line : *_ubx_parser)
    {
        ESP_LOGI(
            TAG, "Received MSG 0x%02x 0x%02x", static_cast<unsigned>(line.msg_class), static_cast<unsigned>(line.msg_id)
        );
        if (line.msg_class == 0x01 && line.msg_id == 0x07)
            handle_pvt_message(line.payload);
    }
}

void ubloxm10_gnss_driver::handle_pvt_message(std::span<const std::byte> payload)
{
    if (payload.size() < 92)
    {
        ESP_LOGW(TAG, "Malformed NAV-PVT received from u-blox M10: incorrect size");
        return;
    }

    // ReSharper disable CppRedundantCastExpression
    fix_info fix = {};
    // Offset 20, U1: fixType (GNSSfix Type)
    // 0=no fix, 1=dead reckoning, 2=2D-fix, 3=3D-fix, 4=GNSS+dead reckoning, 5=time only
    uint8_t fix_type = read_from_payload<uint8_t>(payload, 20);

    // Offset 21, X1: flags (Fix status flags)
    // Bit 0 (gnssFixOK): 1 = valid fix (i.e. within DOP & accuracy masks)
    uint8_t flags1 = read_from_payload<uint8_t>(payload, 21);
    bool gnss_fix_ok = flags1 & 0x01;
    fix.success = (fix_type == 2 || fix_type == 3) && gnss_fix_ok;

    // Offset 11, X1: valid (Validity flags)
    // Bit 0 (validDate): 1 = UTC Date is valid
    // Bit 1 (validTime): 1 = UTC Time of day is valid
    uint8_t valid_flags = read_from_payload<uint8_t>(payload, 11);
    bool is_date_valid = valid_flags & 0x01;
    bool is_time_valid = valid_flags & 0x02;

    if (is_date_valid)
    {
        fix.year = static_cast<decltype(fix.year)>(read_from_payload<uint16_t>(payload, 4));
        fix.month = static_cast<decltype(fix.month)>(read_from_payload<uint8_t>(payload, 6));
        fix.day = static_cast<decltype(fix.day)>(read_from_payload<uint8_t>(payload, 7));
    }

    if (is_time_valid)
    {
        fix.hour = static_cast<decltype(fix.hour)>(read_from_payload<uint8_t>(payload, 8));
        fix.minute = static_cast<decltype(fix.minute)>(read_from_payload<uint8_t>(payload, 9));
        fix.second = static_cast<decltype(fix.second)>(read_from_payload<uint8_t>(payload, 10));
        auto ms = read_from_payload<int32_t>(payload, 16) / 1000000;
        fix.millisecond = static_cast<decltype(fix.millisecond)>(std::max(ms, static_cast<int32_t>(0)));
    }

    if (fix.success)
    {
        // Offset 23, U1: numSV (Number of satellites used in Nav Solution)
        fix.num_satellites = static_cast<decltype(fix.num_satellites)>(read_from_payload<uint8_t>(payload, 23));
        static_assert(exp_coord == 8);
        static_assert(exp_heading == 2);
        static_assert(exp_dist_vel_spd == 3);

        // Offset 28, I4: lat (Latitude). Scale: 1e-7. Target scale: 1e-8.
        // We multiply by 10 to convert from 1e-7 to 1e-8 scaling.
        fix.lat = static_cast<decltype(fix.lat)>(read_from_payload<int32_t>(payload, 28)) * 10;

        // Offset 24, I4: lon (Longitude). Scale: 1e-7. Target scale: 1e-8.
        // We multiply by 10 to convert from 1e-7 to 1e-8 scaling.
        fix.lon = static_cast<decltype(fix.lon)>(read_from_payload<int32_t>(payload, 24)) * 10;

        // Offset 32, I4: height (Height above ellipsoid). Unit: mm. Target scale: 1e3 (mm).
        int32_t height_ellipsoid = read_from_payload<int32_t>(payload, 32);
        fix.alt = static_cast<decltype(fix.alt)>(height_ellipsoid);

        // Offset 36, I4: hMSL (Height above mean sea level). Unit: mm.
        // Geoidal Separation = height above ellipsoid - height above mean sea level.
        int32_t height_msl = read_from_payload<int32_t>(payload, 36);
        fix.sep = static_cast<decltype(fix.sep)>(height_ellipsoid - height_msl);

        // Offset 56, I4: velD (NED down velocity). Unit: mm/s. Target scale: 1e3 (mm/s).
        fix.vert_velocity = static_cast<decltype(fix.vert_velocity)>(read_from_payload<int32_t>(payload, 56));

        // Offset 60, I4: gSpeed (Ground Speed 2D). Unit: mm/s. Target scale: 1e3 (mm/s).
        fix.speed = static_cast<decltype(fix.speed)>(read_from_payload<int32_t>(payload, 60));

        // Offset 64, I4: headMot (Heading of motion 2D). Scale: 1e-5 deg. Target scale: 1e2.
        // Conversion: (value * 1e-5) * 1e2 = value / 1000.
        fix.heading = static_cast<decltype(fix.heading)>(read_from_payload<int32_t>(payload, 64) / 1000);

        // EPE (Estimated Position Error)
        // Offset 40, U4: hAcc (Horizontal accuracy). Unit: mm. Target scale: 1e3 (mm).
        fix.epe_hor = static_cast<decltype(fix.epe_hor)>(read_from_payload<uint32_t>(payload, 40));

        // Offset 44, U4: vAcc (Vertical accuracy). Unit: mm. Target scale: 1e3 (mm).
        fix.epe_vert = static_cast<decltype(fix.epe_vert)>(read_from_payload<uint32_t>(payload, 44));
    }

    if (_update_fix)
        _update_fix(fix);
    // ReSharper restore CppRedundantCastExpression
}

ubloxm10_gnss_driver::ubloxm10_gnss_driver(
    gnss_context::power_ctrl_t power_ctrl, on_fix_updated_func_t update_fix, io::uart::uart_bus* bus
)
    : _bus(bus),
      _pm_lock(ESP_PM_NO_LIGHT_SLEEP, "ubloxm10"),
      _power_ctrl(std::move(power_ctrl)),
      _ubx_parser(std::make_unique<ubx::ubx_parser>()),
      _update_fix(std::move(update_fix))
{
    _write_buffer.resize(ubx::ubx_max_message_length + 1);
}

ubloxm10_gnss_driver::~ubloxm10_gnss_driver() = default;

esp_err_t ubloxm10_gnss_driver::switch_enabled(bool enabled)
{
    auto guard = _pm_lock.lock();
    _initialization_finished.store(false, std::memory_order_relaxed);
    _enabled.store(enabled, std::memory_order_relaxed);
    if (enabled)
    {
        _bus->set_handler(this);
        _bus->set_baudrate(115200);  // default value, not going to change this,
        // because it's hard to determine the current value once changed
    }
    _power_ctrl(enabled);
    if (!enabled)
        return ESP_OK;

    set_fix_rate(1000);
    usleep(200 * 1000);
    _initialization_finished.store(true, std::memory_order_relaxed);
    ESP_LOGI(TAG, "Initialization succeeded.");

    return ESP_OK;
}

void ubloxm10_gnss_driver::set_fix_rate(int32_t rate)
{
    auto cmd = generate_pvt_config_command(rate);
    auto v_pm_timer = pm::g_pm_timer;
    if (v_pm_timer)
        v_pm_timer->set_threshold(rate);
    _bus->send(cmd);
}
}  // namespace mengyu::periph::gnss
