#include "pm.hpp"

#include <esp_timer.h>
#include <esp_log.h>

namespace mengyu::pm
{

static const char* TAG = "PM";

std::shared_ptr<pm_timer> g_pm_timer = nullptr;

void pm_timer::run_tick()
{
    // possibilities:
    // 1. spurious wakeup (new fire): still need to wait
    // 2. correct wakeup & no new fire: between th-500 to 5th -> hold the lock and set to locked monitoring
    // 3. delayed wakeup & no new fire: > 5th: release the lock
    // first we check if we need to sleep rn.
    const auto last_fire_time = _last_fire.load(std::memory_order_relaxed);
    const auto since_last_fire_us = esp_timer_get_time() - last_fire_time;
    const auto cooldown_period_us = (_threshold_ms.load(std::memory_order_relaxed) - 200) * 1000LL;
    const auto long_timeout_us = _threshold_ms.load(std::memory_order_relaxed) * 5000LL;

    if (since_last_fire_us < cooldown_period_us)
    {
        // Enter the unlock+wait status
        xTaskNotifyWaitIndexed(
            task_notify_idx, 0, 0, nullptr, pdMS_TO_TICKS((cooldown_period_us - since_last_fire_us) / 1000)
        );
    }
    else if (since_last_fire_us >= cooldown_period_us && since_last_fire_us < long_timeout_us)
    {
        // Enter the lock+wait status
        ESP_LOGI(TAG, "Acquire global PM lock");
        esp_pm_lock_acquire(_pm_lock._lock);
        xTaskNotifyWaitIndexed(
            task_notify_idx, 0, 0, nullptr, pdMS_TO_TICKS((long_timeout_us - since_last_fire_us) / 1000)
        );
        ESP_LOGI(TAG, "Release global PM lock");
        esp_pm_lock_release(_pm_lock._lock);
    }
    else
    {
        // since_last_fire_us > long_timeout_us
        // Enter the unlock-inf status
        xTaskNotifyWaitIndexed(task_notify_idx, 0, 0, nullptr, portMAX_DELAY);
    }
}

void pm_timer::run_trampoline(void* arg)
{
    ESP_LOGI(TAG, "Entering PM Timer worker");
    auto weak = static_cast<std::weak_ptr<pm_timer>*>(arg);
    while (true)
    {
        auto bus = weak->lock();
        if (!bus)
            break;
        bus->run_tick();
    }

    ESP_LOGI(TAG, "Exiting PM Timer worker");
    delete weak;
    vTaskDelete(nullptr);
}

pm_timer::pm_timer()
    : _pm_lock(ESP_PM_NO_LIGHT_SLEEP, "pmtimer")
{
}

pm_timer::~pm_timer() = default;

void pm_timer::setup()
{
    TaskHandle_t task = nullptr;
    if (auto ret =
            xTaskCreate(run_trampoline, "pm_timer", 4096, new std::weak_ptr(std::move(weak_from_this())), 2, &task);
        ret != pdPASS)
    {
        ESP_LOGE(TAG, "Error creating pm timer task");
        abort();
    }
    _task.store(task, std::memory_order_relaxed);
}

void pm_timer::fire()
{
    _last_fire.store(esp_timer_get_time(), std::memory_order_relaxed);
    if (auto task = _task.load(std::memory_order_relaxed))
        xTaskNotifyIndexed(task, task_notify_idx, 0, eNoAction);
}

}  // namespace mengyu::pm