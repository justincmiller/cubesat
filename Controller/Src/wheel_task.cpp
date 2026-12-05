#include "wheel_task.h"
#include "WheelControl.hpp"
#include "power_guard.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "main.h"
#include <type_traits>

namespace {
constexpr unsigned stackWords = 256;
constexpr UBaseType_t priority = 25;
constexpr auto cycle = pdMS_TO_TICKS(20);
StaticTask_t taskControl;
StackType_t stack[stackWords];
StaticQueue_t queueControl;
std::uint8_t queueStorage[sizeof(wheel::Request)];
QueueHandle_t requests;
TaskHandle_t task;
WheelDriver driver;
wheel::WheelControl control{{}, false};
bool reservation;
static_assert(std::is_trivially_copyable_v<wheel::Request>);

// All callers hold the same critical section as final PWM writes.
void disable() {
    driver.disable();
    control.applied(0, HAL_GetTick());
    if (reservation) {
        power::poll();
        if (power::getStatus().fault != power::Fault::None && control.getStatus().fault == wheel::Fault::None) {
            control.latchFault(wheel::Fault::Power);
        }
        power::confirmStopped(power::Load::Wheel);
        reservation = false;
    }
}

void step() {
    wheel::Request request{};
    const auto now = HAL_GetTick();
    if (xQueueReceive(requests, &request, 0) == pdPASS) {
        (void)control.submit(request, now);
    }
    // Check the existing lease before allowing a replacement/stop request to release it.
    if (reservation && !power::canContinue(power::Load::Wheel)) {
        if (power::getStatus().fault != power::Fault::None) {
            control.latchFault(wheel::Fault::Power);
        } else {
            control.discard();
            control.setPowerDenied(true);
        }
        disable();
        return;
    }
    const auto duty = control.advance(now);
    if (duty == 0) {
        control.setWaitingForPower(false);
        disable();
        return;
    }
    if (!reservation) {
        const auto result = power::requestStart(power::Load::Wheel);
        if (result == power::StartResult::Waiting) {
            // Keep the original command deadline while waiting for another load or gap.
            control.setWaitingForPower(true);
            disable();
            return;
        }
        control.setWaitingForPower(false);
        if (result == power::StartResult::Denied) {
            control.discard();
            control.setPowerDenied(true);
            if (power::getStatus().fault != power::Fault::None) {
                control.latchFault(wheel::Fault::Power);
            }
            disable();
            return;
        }
        reservation = true;
    }
    // This permission check and hardware write are atomic against emergencyDisable,
    // setPermission and power-guard revocation. No blocking HAL calls in this section.
    if (!power::canContinue(power::Load::Wheel)) {
        control.discard();
        control.setPowerDenied(true);
        disable();
        return;
    }
    if (!driver.setDrive(duty)) {
        control.latchFault(wheel::Fault::Driver);
        disable();
        return;
    }
    control.applied(duty, now);
}

void run(void*) {
    auto wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        step();
        const bool enabled = control.enabled();
        taskEXIT_CRITICAL();
        if (!enabled) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            wake = xTaskGetTickCount();
        } else {
            // Do not apply several ramp steps back-to-back after a scheduling overrun.
            const auto now = xTaskGetTickCount();
            if (now - wake >= cycle) {
                wake = now;
            }
            vTaskDelayUntil(&wake, cycle);
        }
    }
}
} // namespace

namespace wheel {
void init(const Config& config) {
    const bool ready = driver.init(config.driver);
    control = WheelControl(config, ready);
    requests = xQueueCreateStatic(1, sizeof(Request), queueStorage, &queueControl);
    task = xTaskCreateStatic(run, "wheel", stackWords, nullptr, priority, stack, &taskControl);
    if (!requests || !task) {
        Error_Handler();
    }
}

bool submit(const Request& request) {
    if (!requests) {
        return false;
    }
    taskENTER_CRITICAL();
    const bool accepted = control.validate(request, HAL_GetTick()) && xQueueOverwrite(requests, &request) == pdPASS;
    taskEXIT_CRITICAL();
    return accepted;
}

void setPermission(bool enabled, std::uint32_t generation) {
    if (!requests) {
        return;
    }
    taskENTER_CRITICAL();
    const bool changed = control.setPermission(enabled, generation);
    if (changed) {
        disable();
        xQueueReset(requests);
    }
    taskEXIT_CRITICAL();
    if (changed && enabled) {
        xTaskNotifyGive(task);
    }
}

void emergencyDisable() {
    if (!requests) {
        driver.disable();
        return;
    }
    taskENTER_CRITICAL();
    control.latchFault(Fault::Emergency);
    disable();
    xQueueReset(requests);
    taskEXIT_CRITICAL();
}

Status getStatus() {
    taskENTER_CRITICAL();
    const auto status = control.getStatus();
    taskEXIT_CRITICAL();
    return status;
}

bool clearFault() {
    taskENTER_CRITICAL();
    const bool ok = power::getStatus().fault == power::Fault::None && control.clearFault();
    if (ok && requests) {
        xQueueReset(requests);
    }
    taskEXIT_CRITICAL();
    return ok;
}
} // namespace wheel
