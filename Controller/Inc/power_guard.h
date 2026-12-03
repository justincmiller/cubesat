#pragma once
#include "PowerBudget.hpp"

namespace power {
// Task-only, nonblocking APIs serialized by short FreeRTOS critical sections.
// Defaults stagger one actuator at a time, with a gap after each activity.
void Init(const Config& config = {});
void SetMotionAllowed(bool allowed);
[[nodiscard]] bool TryStart(Load load);
[[nodiscard]] StartResult RequestStart(Load load);
// In a driver, serialize this check AND the final bounded register write with
// revocation (a surrounding task critical section); never block in that section.
[[nodiscard]] bool CanContinue(Load load);
void ConfirmStopped(Load load);
void Poll();
[[nodiscard]] bool ClearFault();
[[nodiscard]] Status GetStatus();
}
