#pragma once

#include "pm.hpp"

#include <esp_err.h>
#include <driver/spi_master.h>
#include <driver/i2c_types.h>
#include <driver/uart.h>
#include <hal/spi_types.h>
#include <hal/uart_types.h>
#include <soc/gpio_num.h>

#include <array>
#include <atomic>
#include <vector>
#include <span>
#include <variant>
#include <memory>

namespace mengyu::io
{
static constexpr int xfer_timeout_ms_default = 50;
static constexpr UBaseType_t task_notify_idx_default = 1;
using i2c_addr_t = uint16_t;

void initialize_io();

namespace i2c
{
class i2c_device;
class i2c_master
{
    i2c_master_bus_handle_t _i2c_bus = nullptr;

public:
    i2c_master() noexcept;
    ~i2c_master();

    i2c_master_bus_handle_t handle() const { return _i2c_bus; }
    i2c_device make_device_on_bus(i2c_addr_t addr);

    i2c_master(const i2c_master &other) = delete;
    i2c_master(i2c_master &&other) noexcept = delete;
    i2c_master &operator=(const i2c_master &other) = delete;
    i2c_master &operator=(i2c_master &&other) noexcept = delete;
};

class i2c_device
{
    i2c_addr_t _addr;
    i2c_master_bus_handle_t _bus = nullptr;
    i2c_master_dev_handle_t _dev = nullptr;

public:
    i2c_device(i2c_master_bus_handle_t bus, i2c_addr_t addr) noexcept;
    ~i2c_device();

    void assert_device_present();
    esp_err_t set_reg(uint8_t reg);
    esp_err_t read_reg_8(uint8_t reg, uint8_t *val);
    esp_err_t read_reg_16(uint8_t reg, i2c_addr_t *val);
    esp_err_t write_reg_8(uint8_t reg, uint8_t val);
    esp_err_t write_reg_16(uint8_t reg, i2c_addr_t val);

    i2c_device(const i2c_device &other) = delete;
    i2c_device(i2c_device &&other) noexcept = delete;
    i2c_device &operator=(const i2c_device &other) = delete;
    i2c_device &operator=(i2c_device &&other) noexcept = delete;
};
}  // namespace i2c

namespace spi
{
class spi_bus_guard
{
    spi_device_handle_t _dev = nullptr;

public:
    static std::variant<spi_bus_guard, esp_err_t> acquire(spi_device_handle_t dev) noexcept;

    /// The caller must ALREADY hold the bus !!!!! (error may occur when acquiring)
    explicit spi_bus_guard(spi_device_handle_t dev) noexcept;
    ~spi_bus_guard();

    spi_bus_guard(const spi_bus_guard &other) = delete;
    spi_bus_guard(spi_bus_guard &&other) noexcept;
    spi_bus_guard &operator=(const spi_bus_guard &other) = delete;
    spi_bus_guard &operator=(spi_bus_guard &&other) noexcept;
};
}  // namespace spi

namespace uart
{
class uart_handler
{
public:
    virtual ~uart_handler();
    virtual void on_recv(std::span<uint8_t> rcvd) = 0;
};

class uart_bus : public std::enable_shared_from_this<uart_bus>
{
protected:
    static constexpr UBaseType_t max_wait_time_ms = 50;
    static constexpr size_t uart_buffer_size = 1024;

    std::vector<uint8_t> _recv_buffer;
    std::atomic<TaskHandle_t> _task;
    std::atomic<uart_handler *> _handler;
    QueueHandle_t _uart_queue = nullptr;
    pm::pm_lock _pm_lock;

    static void run_trampoline(void *args);
    void tick_recv();

public:
    uart_bus();
    ~uart_bus();

    void setup();
    void set_baudrate(int baudrate);
    int send(std::span<uint8_t> data);
    void set_handler(uart_handler *handler) { _handler.store(handler, std::memory_order_relaxed); }

    uart_bus(const uart_bus &other) = delete;
    uart_bus(uart_bus &&other) noexcept = delete;
    uart_bus &operator=(const uart_bus &other) = delete;
    uart_bus &operator=(uart_bus &&other) noexcept = delete;
};
}  // namespace uart

class io_global_context
{
    i2c::i2c_master _i2c_bus;
    i2c::i2c_device _io_expander;
    i2c::i2c_device _power_monitor;
    std::shared_ptr<uart::uart_bus> _uart_bus;

    static void initialize_spi_driver();

public:
    io_global_context() noexcept;
    ~io_global_context();
    io_global_context(const io_global_context &other) = delete;
    io_global_context(io_global_context &&other) noexcept = delete;
    io_global_context &operator=(const io_global_context &other) = delete;
    io_global_context &operator=(io_global_context &&other) noexcept = delete;

    i2c::i2c_device *io_expander_dev() { return &_io_expander; };
    i2c::i2c_device *power_monitor_dev() { return &_power_monitor; };
    uart::uart_bus *uart_bus() { return _uart_bus.get(); };
};

namespace pin
{
// clang-format off
const gpio_num_t i2c_scl   = GPIO_NUM_0;
const gpio_num_t i2c_sda   = GPIO_NUM_2;
const gpio_num_t spi_mosi  = GPIO_NUM_1;
const gpio_num_t spi_miso  = GPIO_NUM_7;
const gpio_num_t spi_sclk  = GPIO_NUM_6;
const gpio_num_t uart1_txd = GPIO_NUM_3;
const gpio_num_t uart1_rxd = GPIO_NUM_10;
const gpio_num_t gpio_int  = GPIO_NUM_8;
const gpio_num_t sdc_cs    = GPIO_NUM_4;
const gpio_num_t epd_cs    = GPIO_NUM_9;
const gpio_num_t epd_dc    = GPIO_NUM_5;

constexpr std::array spi_cs_pins = {sdc_cs, epd_cs};
constexpr std::array default_high_pins = {i2c_scl, uart1_txd, sdc_cs, epd_cs};

const uint8_t ex_nc_1         = 000;
const uint8_t ex_nc_2         = 014;
const uint8_t ex_nc_3         = 015;
const uint8_t ex_btn_1        = 001;
const uint8_t ex_btn_2        = 002;
const uint8_t ex_btn_3        = 003;
const uint8_t ex_btn_4        = 004;
const uint8_t ex_sdc_pwrctl   = 005;
const uint8_t ex_epd_pwrctl   = 006;
const uint8_t ex_epd_rst      = 007;
const uint8_t ex_gnss0_rst    = 010;
const uint8_t ex_sdc_present  = 011;
const uint8_t ex_gnss0_pwrctl = 012;
const uint8_t ex_gnss1_pwrctl = 013;
const uint8_t ex_epd_busy     = 016;
const uint8_t ex_gnss_cs      = 017;

constexpr std::array ex_input_pins = {ex_btn_1, ex_btn_2, ex_btn_3, ex_btn_4, ex_sdc_present, ex_epd_busy};
constexpr std::array ex_output_pins = {ex_sdc_pwrctl, ex_epd_pwrctl, ex_epd_rst, ex_gnss0_rst,
                                       ex_gnss0_pwrctl, ex_gnss1_pwrctl, ex_gnss_cs, ex_nc_1, ex_nc_2, ex_nc_3};
// clang-format on
}  // namespace pin

namespace addr
{
const i2c_port_num_t i2c_num = 0;
const spi_host_device_t spi_num = SPI2_HOST;
const uart_port_t uart_num = UART_NUM_1;
const i2c_addr_t i2c_power_monitor = 0b01000000;
const i2c_addr_t i2c_io_expander = 0b00100001;
}  // namespace addr
}  // namespace mengyu::io