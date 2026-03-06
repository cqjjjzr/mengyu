#include "sdcard.hpp"

#include "io.hpp"

#include <memory>
#include <esp_log.h>
#include <esp_vfs_fat.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sdmmc_cmd.h>

namespace mengyu::storage
{

static const char* TAG = "STOR/sdcard";
static constexpr int debounce_delay_ms = 200;

sdcard_storage::sdcard_storage(
    presence_func_t presence_cb, power_ctrl_t power_cb, pm::update_message_func_t update_message_func
)
    : _presence_func(std::move(presence_cb)),
      _power_ctrl(std::move(power_cb)),
      _update_message_func(std::move(update_message_func)),
      _task(nullptr),
      _status(status_t::no_card),
      _cache_mutex(xSemaphoreCreateMutex()),
      _slot_cfg(SDSPI_DEVICE_CONFIG_DEFAULT()),
      _host(SDSPI_HOST_DEFAULT())
{
    // Configure SDSPI device
    _slot_cfg.gpio_cs = io::pin::sdc_cs;
    _slot_cfg.host_id = io::addr::spi_num;
    _host.slot = io::addr::spi_num;

    _current_cache.reserve(max_cache_size);
}

sdcard_storage::~sdcard_storage()
{
    if (const auto t = _task.exchange(nullptr, std::memory_order_relaxed))
        xTaskNotifyIndexed(t, task_notify_idx, task_notify_bit, eSetBits);
    if (_cache_mutex)
    {
        vSemaphoreDelete(_cache_mutex);
        _cache_mutex = nullptr;
    }
}

void sdcard_storage::setup()
{
    auto weak = new std::weak_ptr(weak_from_this());
    TaskHandle_t task_h;
    if (const auto ret = xTaskCreate(run_task_trampoline, "sdcard_worker", 8192, weak, 1, &task_h); ret != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create SD card worker task");
        delete weak;
        abort();
    }
    _task.store(task_h);
}

void sdcard_storage::run_task_trampoline(void* arg)
{
    auto* weak = static_cast<std::weak_ptr<sdcard_storage>*>(arg);
    ESP_LOGI(TAG, "SD card worker task starting");
    if (auto _this = weak->lock())
        _this->task_tick();
    else
        goto exit;

    while (true)
    {
        xTaskNotifyWaitIndexed(task_notify_idx, 0x00, 0x00, nullptr, pdMS_TO_TICKS(max_wait_ms));
        const auto _this = weak->lock();
        if (!_this)
            break;
        _this->task_tick();
    }

exit:
    ESP_LOGI(TAG, "SD card worker task exiting");
    delete weak;
    vTaskDelete(nullptr);
}

void sdcard_storage::task_tick()
{
    const bool is_present = _presence_func();
    status_t current_status = status();
    const bool eject_requested = _eject_requested.load(std::memory_order_relaxed);

    // Phase 1: Mount on demand
    if (is_present)
    {
        if (current_status == status_t::no_card)
        {
            ESP_LOGI(TAG, "Card inserted. Debouncing and attempting to mount for checking.");
            vTaskDelay(pdMS_TO_TICKS(debounce_delay_ms));
            if (_presence_func())
                do_mount_with_reset();
            else
                ESP_LOGW(TAG, "Card removed during debounce period.");
        }
    }
    else
    {
        // Card is not present
        if (current_status == status_t::active)
        {
            ESP_LOGI(TAG, "Card removed or ejected while active. Unmounting.");
            do_unmount();
            _status.store(status_t::no_card, std::memory_order_relaxed);
        }
        else if (current_status != status_t::no_card)
            _status.store(status_t::no_card, std::memory_order_relaxed);
    }

    // Phase 2: Do the actual work
    if (xSemaphoreTake(_cache_mutex, portMAX_DELAY) == pdTRUE)
    {
        check_and_flush(false);
        xSemaphoreGive(_cache_mutex);
    }

    // Phase 3: Unmount on demand
    current_status = status();
    const int keep_active_requested = _keep_active_requested.load(std::memory_order_seq_cst);
    if (current_status == status_t::active && (!keep_active_requested || eject_requested))
    {
        ESP_LOGI(TAG, "Card ejected due to inactivity or requested eject. Unmounting.");
        do_unmount();
        if (eject_requested)
            _status.store(status_t::ejected, std::memory_order_relaxed);
        else
            _status.store(status_t::valid_idle, std::memory_order_relaxed);
    }
}

esp_err_t sdcard_storage::do_mount()
{
    ESP_LOGI(TAG, "Powering on SD card.");
    _power_ctrl(true);
    usleep(5 * 1000);

    ESP_LOGI(TAG, "Mounting filesystem via VFS...");
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,  // Reject card if not formatted
        .max_files = 12,
        .allocation_unit_size = 16 * 1024
    };
#pragma GCC diagnostic pop
    auto ret = esp_vfs_fat_sdspi_mount(_mount_path.c_str(), &_host, &_slot_cfg, &mount_config, &_card);

    if (ret != ESP_OK)
    {
        if (ret == ESP_FAIL)
        {
            ESP_LOGE(
                TAG,
                "Failed to mount filesystem. If you want the card to be formatted, set format_if_mount_failed = true."
            );
        }
        else
        {
            ESP_LOGE(
                TAG, "Failed to initialize the card (%s). Make sure SD card lines have pull-up resistors in place.",
                esp_err_to_name(ret)
            );
        }
        goto fail;
    }

    ESP_LOGI(TAG, "SD card mounted successfully at %s", _mount_path.c_str());
    if (_update_message_func)
        _update_message_func("SD Card Mounted.");
    sdmmc_card_print_info(stdout, _card);
    _status.store(status_t::active, std::memory_order_relaxed);
    return ESP_OK;

fail:
    ESP_LOGE(TAG, "Mount sequence failed. Cleaning up.");
    _power_ctrl(false);  // Power off on failure
    _status.store(status_t::ejected, std::memory_order_relaxed);
    if (_update_message_func)
        _update_message_func("SD Card Mounting Failed.");
    return ret;
}

esp_err_t sdcard_storage::do_mount_with_reset()
{
    auto retries = max_mount_retries;
    esp_err_t ret = ESP_OK;
    while (retries > 0)
    {
        if ((ret = do_mount()) == ESP_OK)
            return ret;
        retries--;
    }
    return ret;
}

void sdcard_storage::do_unmount()
{
    ESP_LOGI(TAG, "Starting unmount sequence.");

    if (_card)
    {
        if (auto ret = esp_vfs_fat_sdcard_unmount(_mount_path.c_str(), _card); ret != ESP_OK)
            ESP_LOGE(TAG, "Failed to unmount VFS FAT filesystem (%s)", esp_err_to_name(ret));
        else
            ESP_LOGI(TAG, "Filesystem unmounted successfully.");
        _card = nullptr;
    }

    sleep(1);
    ESP_LOGI(TAG, "Powering off SD card.");
    _power_ctrl(false);
    _eject_requested.store(false, std::memory_order_relaxed);
    if (_update_message_func)
        _update_message_func("SD Card Ejected.");
    // _the caller should maintain status since there are multiple situations do_umount is called
}

void sdcard_storage::check_and_flush(bool force)
{
    // Check if the cache is full
    auto current_status = status();
    if (_current_path.empty() || (current_status != status_t::valid_idle && current_status != status_t::active))
    {
        if (force)
            _current_cache = {};
        return;
    }
    if (!force && _current_cache.size() < cache_flush_threshold)
        return;
    if (current_status == status_t::valid_idle)
        do_mount_with_reset();
    ESP_LOGI(
        TAG, "Flushing %.*s with %lu bytes", _current_path.size(), _current_path.data(),
        static_cast<unsigned long>(_current_cache.size())
    );
    append_chunk(_current_path, _current_cache.data(), _current_cache.size());
    _current_cache = {};
}

std::vector<sdcard_storage::FileInfo> sdcard_storage::list_files()
{
    keep_active_guard guard(this);
    if (status() != status_t::active)
    {
        ESP_LOGW(TAG, "list_files called but card not mounted.");
        return {};
    }

    std::vector<FileInfo> files;
    auto d = opendir(_mount_path.c_str());
    if (!d)
    {
        ESP_LOGE(TAG, "Failed to open root directory");
        return {};
    }

    dirent* dir;
    while ((dir = readdir(d)))
    {
        if (dir->d_type == DT_REG)
        {  // Regular file
            struct stat st = {};
            std::string full_path = _mount_path + "/" + dir->d_name;
            if (stat(full_path.c_str(), &st) == 0)
                files.push_back({.name = std::string(dir->d_name), .size = static_cast<size_t>(st.st_size)});
            else
                ESP_LOGW(TAG, "Failed to get stat for file: %s", dir->d_name);
        }
    }

    closedir(d);
    return files;
}

int sdcard_storage::read_chunk(std::string_view path, long offset, void* buffer, size_t capacity)
{
    keep_active_guard guard(this);
    if (status() != status_t::active)
    {
        ESP_LOGW(TAG, "read_chunk called but card not mounted.");
        return -1;
    }

    std::string full_path = _mount_path + "/";
    full_path += path;
    auto f = fopen(full_path.c_str(), "r");
    if (!f)
    {
        ESP_LOGE(TAG, "Failed to open file for reading: %s", full_path.c_str());
        return -2;
    }

    if (fseek(f, offset, SEEK_SET) != 0)
    {
        ESP_LOGE(TAG, "Failed to seek in file: %s", full_path.c_str());
        fclose(f);
        return -3;
    }

    size_t bytes_read = fread(buffer, 1, capacity, f);
    if (int err = ferror(f))
        ESP_LOGE(TAG, "fread failed for file: %s, %d", full_path.c_str(), err);

    fclose(f);
    return static_cast<int>(bytes_read);
}

bool sdcard_storage::append_chunk(std::string_view path, const void* data, size_t size)
{
    keep_active_guard guard(this);
    if (status() != status_t::active)
    {
        ESP_LOGW(TAG, "append_chunk called but card not mounted.");
        return false;
    }

    auto full_path = _mount_path + "/";
    full_path += path;
    auto f = fopen(full_path.c_str(), "a");
    if (!f)
    {
        ESP_LOGE(TAG, "Failed to open file for appending: %s", full_path.c_str());
        return false;
    }

    if (auto written = fwrite(data, 1, size, f); written != size)
    {
        ESP_LOGE(TAG, "fwrite failed, wrote %d of %d bytes to %s", written, size, full_path.c_str());
        fclose(f);
        return false;
    }

    fflush(f);  // Ensure data is written to disk
    fclose(f);
    return true;
}

void sdcard_storage::append_chunk_later(std::string_view path, const char* data, size_t size)
{
    ESP_LOGI(TAG, "Enqueueing: %.*s", size, data);
    if (xSemaphoreTake(_cache_mutex, portMAX_DELAY) != pdTRUE)
        return;

    if (!_current_path.empty() && (_current_path != path || _current_cache.size() + size > max_cache_size))
    {
        // Flush the current cache, we have to do it in the current thread.
        // This is unlikely except logging across dates.
        keep_active_guard guard(this);
        check_and_flush(true);
        _current_path = path;
    }
    else if (_current_path.empty())
    {
        _current_cache.clear();
        _current_path = path;
    }
    _current_cache.append(std::string_view(data, size));

    xSemaphoreGive(_cache_mutex);
}

void sdcard_storage::eject()
{
    ESP_LOGI(TAG, "Eject requested by application.");
    _eject_requested.store(true, std::memory_order_relaxed);
    if (TaskHandle_t t = task())
        xTaskNotifyIndexed(t, task_notify_idx, task_notify_bit, eSetBits);
}

TaskHandle_t sdcard_storage::task() const
{
    return _task.load(std::memory_order_relaxed);
}

sdcard_storage::status_t sdcard_storage::status() const
{
    return _status.load(std::memory_order_relaxed);
}

sdcard_storage::keep_active_guard::keep_active_guard(sdcard_storage* storage)
    : _storage(storage)
{
    storage->_keep_active_requested.fetch_add(1, std::memory_order_seq_cst);
}

sdcard_storage::keep_active_guard::~keep_active_guard()
{
    _storage->_keep_active_requested.fetch_sub(1, std::memory_order_seq_cst);
}

}  // namespace mengyu::storage