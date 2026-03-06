#include "ina3221.hpp"

#include "io.hpp"

#include <esp_check.h>
#include <esp_log.h>

static auto TAG = "IO/ina3221";

namespace mengyu::periph
{
using namespace mengyu::io;
using namespace mengyu::io::i2c;

ina3221::ina3221(i2c_device* dev)
    : _dev(dev)
{
}

esp_err_t ina3221::reset()
{
    ESP_RETURN_ON_ERROR(write_register(reg_config, 1U << 15), TAG, "Failed to write reset command");
    return ESP_OK;
}

esp_err_t ina3221::verify_device_id()
{
    uint16_t manufacturer_id = 0;
    ESP_RETURN_ON_ERROR(read_register(reg_manufacturer_id, &manufacturer_id), TAG, "Failed to read Manufacturer ID");
    uint16_t die_id = 0;
    ESP_RETURN_ON_ERROR(read_register(reg_die_id, &die_id), TAG, "Failed to read Die ID");

    if (manufacturer_id == 0x5449 && die_id == 0x3220)
        return ESP_OK;
    ESP_LOGE(TAG, "Unknown device: MID=0x%04X, DID=0x%04X. Expected MID=0x5449, DID=0x3220", manufacturer_id, die_id);
    return ESP_ERR_INA3221_UNKNOWN_DEVICE;
}

esp_err_t ina3221::setup()
{
    return setup(
        op_mode::shunt_bus_continuous, {{true, true, true}}, avg_sample_count::n_16, voltage_conv_time::ms_2_116,
        voltage_conv_time::ms_2_116
    );
}

esp_err_t ina3221::setup(
    op_mode mode_val, const std::array<bool, 3>& channels_enabled, avg_sample_count avg_smp,
    voltage_conv_time bus_vol_conv_time, voltage_conv_time shunt_vol_conv_time
)
{
    _dev->assert_device_present();
    ESP_ERROR_CHECK(verify_device_id());
    uint16_t cfg = 0;
    if (channels_enabled[0])
        cfg |= 1U << 14;
    if (channels_enabled[1])
        cfg |= 1U << 13;
    if (channels_enabled[2])
        cfg |= 1U << 12;
    cfg |= (static_cast<uint16_t>(to_raw(avg_smp)) & 0x07) << 9;
    cfg |= (static_cast<uint16_t>(to_raw(bus_vol_conv_time)) & 0x07) << 6;
    cfg |= (static_cast<uint16_t>(to_raw(shunt_vol_conv_time)) & 0x07) << 3;
    cfg |= (static_cast<uint16_t>(to_raw(mode_val)) & 0x07) << 0;

    ESP_RETURN_ON_ERROR(write_register(reg_config, cfg), TAG, "Failed to write configuration register");
    ESP_LOGI(TAG, "INA3221 set up finished.");
    return ESP_OK;
}

esp_err_t ina3221::read_shunt_voltage_uv(uint8_t channel, int32_t* value_uv)
{
    if (channel > 2)
    {
        ESP_LOGE(TAG, "Invalid channel %u for shunt voltage. Must be 0, 1, or 2.", channel);
        return ESP_ERR_INVALID_ARG;
    }
    if (!value_uv)
        return ESP_ERR_INVALID_ARG;

    uint8_t current_reg_addr;
    switch (channel)
    {
    case 0:
        current_reg_addr = reg_shunt_voltage_ch1;
        break;
    case 1:
        current_reg_addr = reg_shunt_voltage_ch2;
        break;
    case 2:
        current_reg_addr = reg_shunt_voltage_ch3;
        break;
    default:
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t raw_val = 0;
    ESP_RETURN_ON_ERROR(
        read_register(current_reg_addr, &raw_val), TAG, "Failed to read shunt voltage for channel %u", channel
    );

    *value_uv = shunt_raw_to_uv(raw_val);
    return ESP_OK;
}

esp_err_t ina3221::read_bus_voltage_mv(uint8_t channel, int32_t* value_mv)
{
    if (channel > 2)
    {
        ESP_LOGE(TAG, "Invalid channel %u for bus voltage. Must be 0, 1, or 2.", channel);
        return ESP_ERR_INVALID_ARG;
    }
    if (!value_mv)
        return ESP_ERR_INVALID_ARG;

    uint8_t current_reg_addr;
    switch (channel)
    {
    case 0:
        current_reg_addr = reg_bus_voltage_ch1;
        break;
    case 1:
        current_reg_addr = reg_bus_voltage_ch2;
        break;
    case 2:
        current_reg_addr = reg_bus_voltage_ch3;
        break;
    default:
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t raw_val = 0;
    ESP_RETURN_ON_ERROR(
        read_register(current_reg_addr, &raw_val), TAG, "Failed to read bus voltage for channel %u", channel
    );

    *value_mv = bus_raw_to_mv(raw_val);
    return ESP_OK;
}

esp_err_t ina3221::write_register(uint8_t reg_addr, uint16_t value_val)
{
    return _dev->write_reg_16(reg_addr, value_val);
}

esp_err_t ina3221::read_register(uint8_t reg_addr, uint16_t* value_val)
{
    if (!value_val)
        return ESP_ERR_INVALID_ARG;
    auto ret = _dev->read_reg_16(reg_addr, value_val);
    return ret;
}

esp_err_t ina3221::set_register_pointer(uint8_t reg_addr)
{
    return _dev->set_reg(reg_addr);
}

uint8_t ina3221::to_raw(op_mode mode_val)
{
    switch (mode_val)
    {
    case op_mode::power_down:
        return 0b000;
    case op_mode::shunt_single:
        return 0b001;
    case op_mode::bus_single:
        return 0b010;
    case op_mode::shunt_bus_single:
        return 0b011;
    case op_mode::shunt_continuous:
        return 0b101;
    case op_mode::bus_continuous:
        return 0b110;
    case op_mode::shunt_bus_continuous:
        return 0b111;
    default:
        return 0b000;
    }
}

std::optional<ina3221::op_mode> ina3221::mode_from_raw(const uint8_t raw_value)
{
    if (raw_value == 0b000 || raw_value == 0b100)
        return op_mode::power_down;
    switch (raw_value & 0x07)
    {
    case 0b001:
        return op_mode::shunt_single;
    case 0b010:
        return op_mode::bus_single;
    case 0b011:
        return op_mode::shunt_bus_single;
    case 0b101:
        return op_mode::shunt_continuous;
    case 0b110:
        return op_mode::bus_continuous;
    case 0b111:
        return op_mode::shunt_bus_continuous;
    default:
        return std::nullopt;
    }
}

uint8_t ina3221::to_raw(avg_sample_count count_val)
{
    return static_cast<uint8_t>(count_val);
}

std::optional<ina3221::avg_sample_count> ina3221::average_sample_count_from_raw(const uint8_t raw_value)
{
    switch (raw_value & 0x07)
    {
    case 0:
        return avg_sample_count::n_1;
    case 1:
        return avg_sample_count::n_4;
    case 2:
        return avg_sample_count::n_16;
    case 3:
        return avg_sample_count::n_64;
    case 4:
        return avg_sample_count::n_128;
    case 5:
        return avg_sample_count::n_256;
    case 6:
        return avg_sample_count::n_512;
    case 7:
        return avg_sample_count::n_1024;
    default:
        return std::nullopt;
    }
}

uint16_t ina3221::value(const avg_sample_count count_val)
{
    switch (count_val)
    {
    case avg_sample_count::n_1:
        return 1;
    case avg_sample_count::n_4:
        return 4;
    case avg_sample_count::n_16:
        return 16;
    case avg_sample_count::n_64:
        return 64;
    case avg_sample_count::n_128:
        return 128;
    case avg_sample_count::n_256:
        return 256;
    case avg_sample_count::n_512:
        return 512;
    case avg_sample_count::n_1024:
        return 1024;
    default:
        return 1;
    }
}

uint8_t ina3221::to_raw(voltage_conv_time time_val)
{
    return static_cast<uint8_t>(time_val);
}

std::optional<ina3221::voltage_conv_time> ina3221::voltage_conversion_time_from_raw(const uint8_t raw_value)
{
    if (uint8_t vct_bits = raw_value & 0x07; vct_bits <= static_cast<uint8_t>(voltage_conv_time::ms_8_244))
        return static_cast<voltage_conv_time>(vct_bits);
    return std::nullopt;
}

uint16_t ina3221::value_us(const voltage_conv_time time_val)
{
    switch (time_val)
    {
    case voltage_conv_time::us_140:
        return 140;
    case voltage_conv_time::us_204:
        return 204;
    case voltage_conv_time::us_332:
        return 332;
    case voltage_conv_time::us_588:
        return 588;
    case voltage_conv_time::ms_1_1:
        return 1100;
    case voltage_conv_time::ms_2_116:
        return 2116;
    case voltage_conv_time::ms_4_156:
        return 4156;
    case voltage_conv_time::ms_8_244:
        return 8244;
    default:
        return 0;
    }
}

int32_t ina3221::shunt_raw_to_uv(const uint16_t raw_value)
{
    return static_cast<int32_t>(static_cast<int16_t>(raw_value) >> 3) * 40;
}

int32_t ina3221::bus_raw_to_mv(const uint16_t raw_value)
{
    return static_cast<int32_t>(static_cast<int16_t>(raw_value) >> 3) * 8;
}
}  // namespace mengyu::periph