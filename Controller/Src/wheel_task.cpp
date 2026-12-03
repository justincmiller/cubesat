#include "wheel_task.h"
#include "WheelControl.hpp"
#include "power_guard.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "main.h"
#include <type_traits>

namespace {
constexpr unsigned stack_words = 256;
constexpr UBaseType_t priority = 25;
constexpr auto cycle = pdMS_TO_TICKS(20);
StaticTask_t task_control;
StackType_t stack[stack_words];
StaticQueue_t queue_control;
std::uint8_t queue_storage[sizeof(wheel::Request)];
QueueHandle_t requests;
TaskHandle_t task;
WheelDriver driver;
wheel::WheelControl control{{}, false};
bool reservation;
static_assert(std::is_trivially_copyable_v<wheel::Request>);

// All callers hold the same critical section as final PWM writes.
void Disable() {
    driver.Disable();
    control.Applied(0, HAL_GetTick());
    if (reservation) {
        power::Poll();
        if (power::GetStatus().fault != power::Fault::None && control.GetStatus().fault == wheel::Fault::None)
            control.LatchFault(wheel::Fault::Power);
        power::ConfirmStopped(power::Load::Wheel); reservation = false;
    }
}
void Step() {
    wheel::Request request{};
    const auto now = HAL_GetTick();
    if (xQueueReceive(requests, &request, 0) == pdPASS) (void)control.Submit(request, now);
    // Check the existing lease before allowing a replacement/stop request to release it.
    if (reservation && !power::CanContinue(power::Load::Wheel)) {
        if (power::GetStatus().fault != power::Fault::None) control.LatchFault(wheel::Fault::Power);
        else { control.Discard(); control.SetPowerDenied(true); }
        Disable(); return;
    }
    const auto duty = control.Advance(now);
    if (duty == 0) { control.SetWaitingForPower(false); Disable(); return; }
    if (!reservation) {
        const auto result = power::RequestStart(power::Load::Wheel);
        if (result == power::StartResult::Waiting) {
            // Keep the original command deadline while waiting for another load or gap.
            control.SetWaitingForPower(true); Disable(); return;
        }
        control.SetWaitingForPower(false);
        if (result == power::StartResult::Denied) {
            control.Discard(); control.SetPowerDenied(true);
            if (power::GetStatus().fault != power::Fault::None) control.LatchFault(wheel::Fault::Power);
            Disable(); return;
        }
        reservation = true;
    }
    // This permission check and hardware write are atomic against EmergencyDisable,
    // SetPermission and power-guard revocation. No blocking HAL calls in this section.
    if (!power::CanContinue(power::Load::Wheel)) {
        control.Discard(); control.SetPowerDenied(true); Disable(); return;
    }
    if (!driver.SetDrive(duty)) { control.LatchFault(wheel::Fault::Driver); Disable(); return; }
    control.Applied(duty, now);
}
void Run(void*) {
    auto wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        Step();
        const bool enabled = control.Enabled();
        taskEXIT_CRITICAL();
        if (!enabled) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            wake = xTaskGetTickCount();
        } else {
            // Do not apply several ramp steps back-to-back after a scheduling overrun.
            const auto now = xTaskGetTickCount();
            if (now - wake >= cycle) wake = now;
            vTaskDelayUntil(&wake, cycle);
        }
    }
}
}
namespace wheel {
void Init(const Config& config) {
    const bool ready = driver.Init(config.driver);
    control = WheelControl(config, ready);
    requests = xQueueCreateStatic(1, sizeof(Request), queue_storage, &queue_control);
    task = xTaskCreateStatic(Run, "wheel", stack_words, nullptr, priority, stack, &task_control);
    if (!requests || !task) Error_Handler();
}
bool Submit(const Request& request) {
    if (!requests) return false;
    taskENTER_CRITICAL();
    const bool accepted = control.Validate(request, HAL_GetTick()) && xQueueOverwrite(requests, &request) == pdPASS;
    taskEXIT_CRITICAL();
    return accepted;
}
void SetPermission(bool enabled, std::uint32_t generation) {
    if (!requests) return;
    taskENTER_CRITICAL();
    const bool changed = control.SetPermission(enabled, generation);
    if (changed) { Disable(); xQueueReset(requests); }
    taskEXIT_CRITICAL();
    if (changed && enabled) xTaskNotifyGive(task);
}
void EmergencyDisable() {
    if (!requests) { driver.Disable(); return; }
    taskENTER_CRITICAL();
    control.LatchFault(Fault::Emergency); Disable(); xQueueReset(requests);
    taskEXIT_CRITICAL();
}
Status GetStatus() {
    taskENTER_CRITICAL(); const auto status = control.GetStatus(); taskEXIT_CRITICAL(); return status;
}
bool ClearFault() {
    taskENTER_CRITICAL();
    const bool ok = power::GetStatus().fault == power::Fault::None && control.ClearFault();
    if (ok && requests) xQueueReset(requests);
    taskEXIT_CRITICAL(); return ok;
}
}
