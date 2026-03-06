#pragma once

#include <nvs_flash.h>
#include <cstdint>
#include <utility>

namespace mengyu::conf
{

namespace key
{
    using type = std::pair<const char*, int32_t>;
    constexpr std::pair<const char*, int32_t> version = {"v", 1};
    constexpr std::pair<const char*, int32_t> active_gnss = {"ag", 0};
};

class conf_storage
{
    static constexpr int32_t conf_version = 0x1;
    nvs_handle_t _nvs;

public:
    conf_storage();
    ~conf_storage();

    int32_t read_conf(key::type const* k);
    void write_conf(key::type const* k, int32_t value);

    conf_storage(const conf_storage& other) = delete;
    conf_storage(conf_storage&& other) noexcept = delete;
    conf_storage& operator=(const conf_storage& other) = delete;
    conf_storage& operator=(conf_storage&& other) noexcept = delete;
};

}  // namespace mengyu::conf