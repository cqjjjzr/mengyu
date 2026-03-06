#pragma once

#include "io.hpp"
#include "message_log.hpp"

#include <functional>
#include <vector>
#include <string>
#include <memory>
#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/sdspi_host.h>

namespace mengyu::storage {

class sdcard_storage : public std::enable_shared_from_this<sdcard_storage> {
public:
    using presence_func_t = std::function<bool()>;
    using power_ctrl_t = std::function<void(bool)>;

    enum class status_t {
        no_card,     // no card is physically present
        ejected,     // unmounted and ejected, and not allowed to power on until next physical eject-insert
        valid_idle,  // unmounted and ejected, but is allowed to power on and perform IO
        active,      // mounted
    };
    struct FileInfo {
        std::string name;
        size_t size;
    };

private:
    static constexpr UBaseType_t task_notify_idx = io::task_notify_idx_default;
    static constexpr uint32_t task_notify_bit = 1 << 0;
    static constexpr UBaseType_t max_wait_ms = 1000;
    static constexpr int max_mount_retries = 10;
    static constexpr size_t max_cache_size = 8192;
    static constexpr size_t cache_flush_threshold = 8192 - 512;

    presence_func_t _presence_func;
    power_ctrl_t _power_ctrl;
    pm::update_message_func_t _update_message_func;

    std::atomic<TaskHandle_t> _task;
    std::atomic<status_t> _status;
    std::atomic_bool _eject_requested { false };
    std::atomic_int _keep_active_requested { 0 };
    SemaphoreHandle_t _cache_mutex;
    std::string _current_path = {};
    std::string _current_cache = {};

    sdspi_device_config_t _slot_cfg;
    sdmmc_host_t _host = {};
    sdmmc_card_t* _card = nullptr;

    const std::string _mount_path = "/sdcard";

    static void run_task_trampoline(void* arg);
    void task_tick();
    esp_err_t do_mount();
    esp_err_t do_mount_with_reset();
    void do_unmount();

public:
    sdcard_storage(presence_func_t presence_cb, power_ctrl_t power_cb, pm::update_message_func_t update_message_func);
    ~sdcard_storage();

    void setup();
    std::vector<FileInfo> list_files();
    int read_chunk(std::string_view path, long offset, void* buffer, size_t capacity);
    void check_and_flush(bool force);
    bool append_chunk(std::string_view path, const void* data, size_t size);
    void append_chunk_later(std::string_view path, const char* data, size_t size);
    void eject();
    TaskHandle_t task() const;
    status_t status() const;

    sdcard_storage(const sdcard_storage& other) = delete;
    sdcard_storage(sdcard_storage&& other) noexcept = delete;
    sdcard_storage& operator=(const sdcard_storage& other) = delete;
    sdcard_storage& operator=(sdcard_storage&& other) noexcept = delete;

    struct keep_active_guard
    {
        sdcard_storage* _storage;
        explicit keep_active_guard(sdcard_storage* storage);
        ~keep_active_guard();

        keep_active_guard(const keep_active_guard& other) = delete;
        keep_active_guard(keep_active_guard&& other) noexcept = delete;
        keep_active_guard& operator=(const keep_active_guard& other) = delete;
        keep_active_guard& operator=(keep_active_guard&& other) noexcept = delete;
    };
};

} // namespace mengyu::storage