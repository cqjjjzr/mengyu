#include "ble.hpp"

#include <esp_check.h>
#include <host/ble_hs.h>
#include <nimble/nimble_port.h>
#include <nimble/nimble_port_freertos.h>
#include <services/gap/ble_svc_gap.h>

namespace mengyu::ble
{

static const char* TAG = "BLE";
static const char* device_name = "mengyu";

void bluetooth_context::on_stack_reset_cb(int reason)
{
    ESP_LOGI(TAG, "nimble stack reset, reset reason: %d", reason);
}

bluetooth_context::bluetooth_context() {}
bluetooth_context::~bluetooth_context()
{
    teardown();
}

void ble_store_config_init(void);
esp_err_t bluetooth_context::setup()
{
    ESP_RETURN_ON_ERROR(nimble_port_init(), TAG, "Failed to initialize Nimble");
    _port_init.store(true, std::memory_order_relaxed);

    // Initialize GAP
    ble_svc_gap_init();
    auto ret = ble_svc_gap_device_name_set(device_name);
    assert(ret == 0);
    ret = ble_svc_gap_device_appearance_set(BLE_SVC_GAP_APPEARANCE_GEN_COMPUTER);
    assert(ret == 0);

    // Initialize GATT


    // Initialize NimBLE host
    ble_hs_cfg.sync_cb = on_stack_sync_cb;
    ble_hs_cfg.reset_cb = on_stack_reset_cb;
    ble_hs_cfg.store_status_cb = on_store_status_cb;
    ble_hs_cfg.gatts_register_cb = on_gatts_register_cb;
    ble_store_config_init();

    // Start tasks

    return ESP_OK;
}

esp_err_t bluetooth_context::teardown()
{
    if (_port_init.load(std::memory_order_relaxed))
        ESP_RETURN_ON_ERROR(nimble_port_deinit(), TAG, "Failed to deinitialize Nimble");
    return ESP_OK;
}
}  // namespace mengyu::ble
