#include "power_guard.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

namespace {
power::PowerBudget budget;
}

namespace power {
void init(const Config& config) {
    budget = PowerBudget(config);
}

void setMotionAllowed(bool allowed) {
    taskENTER_CRITICAL();
    budget.setMotionAllowed(allowed);
    taskEXIT_CRITICAL();
}

bool tryStart(Load load) {
    return requestStart(load) == StartResult::Granted;
}

StartResult requestStart(Load load) {
    taskENTER_CRITICAL();
    const auto result = budget.requestStart(load, HAL_GetTick());
    taskEXIT_CRITICAL();
    return result;
}

bool canContinue(Load load) {
    taskENTER_CRITICAL();
    const bool ok = budget.canContinue(load, HAL_GetTick());
    taskEXIT_CRITICAL();
    return ok;
}

void confirmStopped(Load load) {
    taskENTER_CRITICAL();
    budget.confirmStopped(load, HAL_GetTick());
    taskEXIT_CRITICAL();
}

void poll() {
    taskENTER_CRITICAL();
    budget.poll(HAL_GetTick());
    taskEXIT_CRITICAL();
}

bool clearFault() {
    taskENTER_CRITICAL();
    const bool ok = budget.clearFault();
    taskEXIT_CRITICAL();
    return ok;
}

Status getStatus() {
    taskENTER_CRITICAL();
    const auto status = budget.getStatus();
    taskEXIT_CRITICAL();
    return status;
}
} // namespace power
