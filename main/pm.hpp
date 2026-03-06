#pragma once

#include <esp_pm.h>
#include <atomic>
#include <memory>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace mengyu::pm
{
class pm_timer;
extern std::shared_ptr<pm_timer> g_pm_timer;

struct pm_lock_guard
{
    esp_pm_lock_handle_t lock;
    explicit pm_lock_guard(esp_pm_lock_handle_t l)
        : lock(l)
    {
        ESP_ERROR_CHECK(esp_pm_lock_acquire(l));
    }
    ~pm_lock_guard() { ESP_ERROR_CHECK(esp_pm_lock_release(lock)); }

    pm_lock_guard(const pm_lock_guard& other) = delete;
    pm_lock_guard(pm_lock_guard&& other) noexcept = delete;
    pm_lock_guard& operator=(const pm_lock_guard& other) = delete;
    pm_lock_guard& operator=(pm_lock_guard&& other) noexcept = delete;
};

struct pm_lock
{
    esp_pm_lock_handle_t _lock;
    explicit pm_lock(esp_pm_lock_type_t type, const char* name)
    {
        ESP_ERROR_CHECK(esp_pm_lock_create(type, 0, name, &_lock));
    }
    ~pm_lock() { ESP_ERROR_CHECK(esp_pm_lock_delete(_lock)); }
    pm_lock_guard lock() const { return pm_lock_guard(_lock); }

    pm_lock(const pm_lock& other) = delete;
    pm_lock(pm_lock&& other) noexcept = delete;
    pm_lock& operator=(const pm_lock& other) = delete;
    pm_lock& operator=(pm_lock&& other) noexcept = delete;
};

class pm_timer : public std::enable_shared_from_this<pm_timer>
{
    static constexpr UBaseType_t task_notify_idx = 1;
    bool _holding_lock = true;      // 当前是否持有 PM lock
    std::atomic_int _threshold_ms = 1000;
    std::atomic_uint64_t _last_fire = 0;
    int64_t _last_fire_processed_us = 0;
    std::atomic<TaskHandle_t> _task = nullptr;
    pm_lock _pm_lock;

    void run_tick();
    static void run_trampoline(void* arg);

public:
    pm_timer();
    ~pm_timer();

    void setup();
    void set_threshold(int threshold_ms) { _threshold_ms.store(threshold_ms, std::memory_order_relaxed); }
    void fire();
};

}  // namespace mengyu::pm