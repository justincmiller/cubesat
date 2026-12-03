#pragma once
#include "PowerBudget.hpp"

namespace power {
// Task-only, nonblocking APIs serialized by short FreeRTOS critical sections.
// Defaults stagger one actuator at a time, with a gap after each activity.
void init(const Config& config = {});
void setMotionAllowed(bool allowed);
[[nodiscard]] bool tryStart(Load load);
[[nodiscard]] StartResult requestStart(Load load);
// In a driver, serialize this check AND the final bounded register write with
// revocation (a surrounding task critical section); never block in that section.
[[nodiscard]] bool canContinue(Load load);
void confirmStopped(Load load);
void poll();
[[nodiscard]] bool clearFault();
[[nodiscard]] Status getStatus();
}
