#include "io.hpp"

#include <driver/gpio.h>
#include <driver/uart.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include <esp_log.h>
#include <cassert>
#include <array>

static const char *TAG = "IO";

void mengyu::io::initialize_io()
{
    using namespace mengyu::io::pin;
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    // clang-format off
    auto io_configs = {
        gpio_config_t { .pin_bit_mask = 1 << i2c_scl, .mode = GPIO_MODE_OUTPUT_OD, },        // I2C SCL
        gpio_config_t { .pin_bit_mask = 1 << spi_mosi, .mode = GPIO_MODE_OUTPUT, },          // SPI1 MOSI
        gpio_config_t { .pin_bit_mask = 1 << i2c_sda, .mode = GPIO_MODE_INPUT_OUTPUT_OD, },  // I2C SDA
        gpio_config_t { .pin_bit_mask = 1 << uart1_txd, .mode = GPIO_MODE_OUTPUT, },         // UART1 TXD
        gpio_config_t { .pin_bit_mask = 1 << sdc_cs, .mode = GPIO_MODE_OUTPUT, },            // SDC CS
        gpio_config_t { .pin_bit_mask = 1 << epd_dc, .mode = GPIO_MODE_OUTPUT, },            // EPC DC
        gpio_config_t { .pin_bit_mask = 1 << spi_sclk, .mode = GPIO_MODE_OUTPUT, },          // SPI CLK
        gpio_config_t { .pin_bit_mask = 1 << spi_miso, .mode = GPIO_MODE_INPUT, },           // SPI MISO
        gpio_config_t { .pin_bit_mask = 1 << gpio_int, .mode = GPIO_MODE_INPUT, },           // GPIO INT
        gpio_config_t { .pin_bit_mask = 1 << epd_cs, .mode = GPIO_MODE_OUTPUT, },            // EPD CS
        gpio_config_t { .pin_bit_mask = 1 << uart1_rxd, .mode = GPIO_MODE_INPUT, },          // UART1 RXD
    };
    // clang-format on
#pragma GCC diagnostic pop
    for (auto &conf : io_configs)
        ESP_ERROR_CHECK(gpio_config(&conf));
    for (const auto pin : default_high_pins)
        ESP_ERROR_CHECK(gpio_set_level(pin, 1));
    ESP_LOGI(TAG, "Initialized GPIO Pins.");
    gpio_install_isr_service(0);
    gpio_dump_io_configuration(stdout, SOC_GPIO_VALID_GPIO_MASK);
}

mengyu::io::uart::uart_handler::~uart_handler() = default;

namespace mengyu::io
{
io_global_context::io_global_context()
    : _io_expander(_i2c_bus.handle(), addr::i2c_io_expander),
      _power_monitor(_i2c_bus.handle(), addr::i2c_power_monitor),
      _uart_bus(std::make_shared<uart::uart_bus>())
{
    initialize_spi_driver();
    _uart_bus->setup();
    ESP_LOGI(TAG, "Initialized I2C, SPI and UART drivers.");
}

io_global_context::~io_global_context() {}

std::variant<spi::spi_bus_guard, esp_err_t> spi::spi_bus_guard::acquire(spi_device_handle_t dev) noexcept
{
    auto r = spi_device_acquire_bus(dev, portMAX_DELAY);
    if (r == ESP_OK)
        return {spi_bus_guard(dev)};
    return r;
}

spi::spi_bus_guard::spi_bus_guard(spi_device_handle_t dev) noexcept
    : _dev(dev)
{
}

spi::spi_bus_guard::~spi_bus_guard()
{
    if (_dev)
        spi_device_release_bus(_dev);
    _dev = nullptr;
}

spi::spi_bus_guard::spi_bus_guard(spi_bus_guard &&other) noexcept
{
    _dev = other._dev;
    other._dev = nullptr;
}

spi::spi_bus_guard &spi::spi_bus_guard::operator=(spi_bus_guard &&other) noexcept
{
    if (_dev)
        spi_device_release_bus(_dev);
    _dev = other._dev;
    other._dev = nullptr;
    return *this;
}

void io_global_context::initialize_spi_driver()
{
    using namespace mengyu::io::pin;
    const spi_bus_config_t bus_config = {
        .mosi_io_num = spi_mosi,
        .miso_io_num = spi_miso,
        .sclk_io_num = spi_sclk,
        .data2_io_num = -1,
        .data3_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .data_io_default_level = true,
        .max_transfer_sz = 8100,  // required for SD Card and EPD
        .flags = 0,
        .isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO,
        .intr_flags = 0,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(addr::spi_num, &bus_config, SPI_DMA_CH_AUTO));
}
}  // namespace mengyu::io

namespace mengyu::io::i2c
{
i2c_master::i2c_master() noexcept
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = addr::i2c_num,
        .sda_io_num = pin::i2c_sda,
        .scl_io_num = pin::i2c_scl,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 2,
        .trans_queue_depth = 0,
        .flags = {.enable_internal_pullup = false, .allow_pd = false},
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &_i2c_bus));
}

i2c_master::~i2c_master()
{
    i2c_del_master_bus(_i2c_bus);
    _i2c_bus = nullptr;
}

i2c_device::i2c_device(i2c_master_bus_handle_t bus, i2c_addr_t addr) noexcept
    : _addr(addr),
      _bus(bus)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
        .scl_wait_us = 0,
        .flags = {.disable_ack_check = false},
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &cfg, &_dev));
}

i2c_device::~i2c_device()
{
    i2c_master_bus_rm_device(_dev);
    _dev = nullptr;
}

void i2c_device::assert_device_present()
{
    ESP_ERROR_CHECK(i2c_master_probe(_bus, _addr, xfer_timeout_ms_default));
}

esp_err_t i2c_device::set_reg(uint8_t reg)
{
    const std::array write_buffer = {reg};
    return i2c_master_transmit(_dev, write_buffer.data(), write_buffer.size(), xfer_timeout_ms_default);
}

esp_err_t i2c_device::read_reg_8(uint8_t reg, uint8_t *val)
{
    assert(val != nullptr);
    const std::array write_buf = {reg};
    std::array<uint8_t, 1> read_buf{};
    const esp_err_t err = i2c_master_transmit_receive(
        _dev, write_buf.data(), write_buf.size(), read_buf.data(), read_buf.size(), xfer_timeout_ms_default
    );
    if (err != ESP_OK)
        return err;
    *val = read_buf[0];
    return ESP_OK;
}

esp_err_t i2c_device::read_reg_16(uint8_t reg, uint16_t *val)
{
    assert(val != nullptr);
    const std::array write_buf = {reg};
    std::array<uint8_t, 2> read_buf{};
    const esp_err_t err = i2c_master_transmit_receive(
        _dev, write_buf.data(), write_buf.size(), read_buf.data(), read_buf.size(), xfer_timeout_ms_default
    );
    if (err != ESP_OK)
        return err;
    *val = static_cast<uint16_t>((static_cast<uint16_t>(read_buf[0]) << 8) | static_cast<uint16_t>(read_buf[1]));
    return ESP_OK;
}

esp_err_t i2c_device::write_reg_8(uint8_t reg, uint8_t val)
{
    const std::array write_buffer = {reg, val};
    return i2c_master_transmit(_dev, write_buffer.data(), write_buffer.size(), xfer_timeout_ms_default);
}

esp_err_t i2c_device::write_reg_16(uint8_t reg, uint16_t val)
{
    const std::array write_buffer = {reg, static_cast<uint8_t>(val >> 8), static_cast<uint8_t>(val & 0xFF)};
    return i2c_master_transmit(_dev, write_buffer.data(), write_buffer.size(), xfer_timeout_ms_default);
}
}  // namespace mengyu::io::i2c
