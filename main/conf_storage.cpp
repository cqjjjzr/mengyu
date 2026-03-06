#include "conf_storage.hpp"

#include <nvs_flash.h>

namespace mengyu::conf
{
conf_storage::conf_storage()
{
    auto err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        // NVS partition was truncated and needs to be erased
        // Retry nvs_flash_init
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(nvs_open("settings", NVS_READWRITE, &_nvs));

    // upgrade
}

conf_storage::~conf_storage()
{
    nvs_close(_nvs);
}

int32_t conf_storage::read_conf(key::type const* k)
{
    int32_t res = 0;
    auto err = nvs_get_i32(_nvs, k->first, &res);
    if (err == ESP_ERR_NVS_NOT_FOUND)
        write_conf(k, k->second);
    else if (err != ESP_OK)
        ESP_ERROR_CHECK(err);
    return res;
}

void conf_storage::write_conf(key::type const* k, int32_t value)
{
    ESP_ERROR_CHECK(nvs_set_i32(_nvs, k->first, value));
    ESP_ERROR_CHECK(nvs_commit(_nvs));
}

}  // namespace mengyu::conf