#pragma once

#include <esp_err.h>
#include <atomic>

struct ble_gatt_register_ctxt;
struct ble_store_status_event;

namespace mengyu::ble
{
class bluetooth_context
{
    std::atomic_bool _port_init = false;
    std::atomic_bool _configured = false;

    static void on_stack_sync_cb();
    static void on_stack_reset_cb(int reason);
    static int on_store_status_cb(ble_store_status_event* evt, void* arg);
    static void on_gatts_register_cb(ble_gatt_register_ctxt* ctxt, void* arg);

public:
    bluetooth_context();
    ~bluetooth_context();

    esp_err_t setup();
    esp_err_t teardown();

    bluetooth_context(const bluetooth_context& other) = delete;
    bluetooth_context(bluetooth_context&& other) noexcept = delete;
    bluetooth_context& operator=(const bluetooth_context& other) = delete;
    bluetooth_context& operator=(bluetooth_context&& other) noexcept = delete;
};
}  // namespace mengyu::ble