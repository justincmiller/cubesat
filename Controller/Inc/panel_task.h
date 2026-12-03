#pragma once
#include "PanelControl.hpp"

namespace panels {
// Static task/command storage, initialized once before scheduler startup.
void init(const Config& config = {});
// Nonblocking task-only API; per-panel latest target wins. Accepted != reached.
[[nodiscard]] bool submit(const Request& request);
// Supervisor only; changed permission/generation cancels both pending targets.
// Retains last PWM and settling reservation on normal cancellation.
void setPermission(bool enabled, std::uint32_t modeGeneration);
[[nodiscard]] Status getStatus(Panel panel);
// Immediate PWM disable and latched fault, no guarantee of mechanical holding.
void emergencyDisable();
// Supervisor only, permission off, no active slots and no power fault.
[[nodiscard]] bool clearFault();
}
