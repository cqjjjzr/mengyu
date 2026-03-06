#pragma once

#include <esp_err.h>
#include <driver/i2c_types.h>
#include <cstdint>
#include <optional>
#include <array>
#include <io.hpp>

#define ESP_ERR_INA3221_BASE (ESP_FAIL + 0x7500)  // Example base
#define ESP_ERR_INA3221_UNKNOWN_DEVICE (ESP_ERR_INA3221_BASE + 1)

namespace mengyu::periph
{

class ina3221
{
public:
    enum class op_mode : uint8_t
    {
        power_down = 0,
        shunt_single = 1,
        bus_single = 2,
        shunt_bus_single = 3,
        shunt_continuous = 5,  // Note: Raw 4 is power_down alias
        bus_continuous = 6,
        shunt_bus_continuous = 7,
    };

    static uint8_t to_raw(op_mode mode_val);
    static std::optional<op_mode> mode_from_raw(uint8_t raw_value);

    enum class avg_sample_count : uint8_t
    {
        n_1 = 0,    // Value: 1
        n_4 = 1,    // Value: 4
        n_16 = 2,   // Value: 16
        n_64 = 3,   // Value: 64
        n_128 = 4,  // Value: 128
        n_256 = 5,  // Value: 256
        n_512 = 6,  // Value: 512
        n_1024 = 7  // Value: 1024
    };

    static uint8_t to_raw(avg_sample_count count_val);
    static std::optional<avg_sample_count> average_sample_count_from_raw(uint8_t raw_value);
    static uint16_t value(avg_sample_count count_val);

    enum class voltage_conv_time : uint8_t
    {
        us_140 = 0,    // raw 0, 140 us
        us_204 = 1,    // raw 1, 204 us
        us_332 = 2,    // raw 2, 332 us
        us_588 = 3,    // raw 3, 588 us
        ms_1_1 = 4,    // raw 4, 1100 us
        ms_2_116 = 5,  // raw 5, 2116 us
        ms_4_156 = 6,  // raw 6, 4156 us
        ms_8_244 = 7   // raw 7, 8244 us
    };

    static uint8_t to_raw(voltage_conv_time time_val);
    static std::optional<voltage_conv_time> voltage_conversion_time_from_raw(uint8_t raw_value);
    static uint16_t value_us(voltage_conv_time time_val);

private:
    static constexpr uint8_t reg_config = 0x00;
    static constexpr uint8_t reg_shunt_voltage_ch1 = 0x01;
    static constexpr uint8_t reg_bus_voltage_ch1 = 0x02;
    static constexpr uint8_t reg_shunt_voltage_ch2 = 0x03;
    static constexpr uint8_t reg_bus_voltage_ch2 = 0x04;
    static constexpr uint8_t reg_shunt_voltage_ch3 = 0x05;
    static constexpr uint8_t reg_bus_voltage_ch3 = 0x06;
    static constexpr uint8_t reg_manufacturer_id = 0xFE;
    static constexpr uint8_t reg_die_id = 0xFF;

    io::i2c::i2c_device* _dev;

    esp_err_t write_register(uint8_t reg_addr, uint16_t value_val);
    esp_err_t read_register(uint8_t reg_addr, uint16_t* value_val);
    esp_err_t set_register_pointer(uint8_t reg_addr);
    static int32_t shunt_raw_to_uv(uint16_t raw_value);
    static int32_t bus_raw_to_mv(uint16_t raw_value);

public:
    explicit ina3221(io::i2c::i2c_device* dev);

    esp_err_t reset();
    esp_err_t verify_device_id();

    esp_err_t setup();
    esp_err_t setup(
        op_mode mode_val, const std::array<bool, 3>& channels_enabled, avg_sample_count avg_smp,
        voltage_conv_time bus_vol_conv_time, voltage_conv_time shunt_vol_conv_time
    );

    esp_err_t read_shunt_voltage_uv(uint8_t channel, int32_t* value_uv);
    esp_err_t read_bus_voltage_mv(uint8_t channel, int32_t* value_mv);
};

}  // namespace mengyu::periph