#include "power_guard.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

namespace {
power::PowerBudget budget;
}
namespace power {
void Init(const Config& config) { budget = PowerBudget(config); }
void SetMotionAllowed(bool allowed) {
    taskENTER_CRITICAL(); budget.SetMotionAllowed(allowed); taskEXIT_CRITICAL();
}
bool TryStart(Load load) {
    taskENTER_CRITICAL(); const bool ok = budget.TryStart(load, HAL_GetTick()); taskEXIT_CRITICAL(); return ok;
}
StartResult RequestStart(Load load) {
    taskENTER_CRITICAL(); const auto result = budget.RequestStart(load, HAL_GetTick()); taskEXIT_CRITICAL(); return result;
}
bool CanContinue(Load load) {
    taskENTER_CRITICAL(); const bool ok = budget.CanContinue(load, HAL_GetTick()); taskEXIT_CRITICAL(); return ok;
}
void ConfirmStopped(Load load) {
    taskENTER_CRITICAL(); budget.ConfirmStopped(load, HAL_GetTick()); taskEXIT_CRITICAL();
}
void Poll() { taskENTER_CRITICAL(); budget.Poll(HAL_GetTick()); taskEXIT_CRITICAL(); }
bool ClearFault() {
    taskENTER_CRITICAL(); const bool ok = budget.ClearFault(); taskEXIT_CRITICAL(); return ok;
}
Status GetStatus() {
    taskENTER_CRITICAL(); const auto status = budget.GetStatus(); taskEXIT_CRITICAL(); return status;
}
}
