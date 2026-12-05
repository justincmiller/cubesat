#include "panel_task.h"
#include "PanelDriver.hpp"
#include "power_guard.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include <type_traits>

namespace {
constexpr unsigned stackWords = 256;
constexpr auto cycle = pdMS_TO_TICKS(20);
StaticTask_t taskControl;
StackType_t stack[stackWords];
TaskHandle_t task;
PanelDriver driver;
std::array<panels::PanelControl, 2> controls;
std::array<bool, 2> reservations{};
unsigned nextPanel{};
bool initialized{};
bool permitted{};
std::uint32_t permissionGeneration{};

constexpr power::Load load(unsigned i) {
    return i == 0 ? power::Load::LeftServo : power::Load::RightServo;
}

static_assert(std::is_trivially_copyable_v<panels::Request>);

// All callers hold the same short exclusion as submit, permission and power revocation.
void fault(panels::Fault reason) {
    driver.disable();
    for (unsigned i = 0; i < 2; ++i) {
        controls[i].latchFault(reason);
        if (reservations[i]) {
            power::confirmStopped(load(i));
            reservations[i] = false;
        }
    }
}

void step() {
    const auto now = HAL_GetTick();
    power::poll();
    if (power::getStatus().fault != power::Fault::None) {
        fault(panels::Fault::Power);
        return;
    }
    // Round robin gives each panel an opportunity after a completed activity.
    for (unsigned offset = 0; offset < 2; ++offset) {
        const unsigned i = (nextPanel + offset) % 2;
        auto& control = controls[i];
        control.update(now);
        if (reservations[i] && !power::canContinue(load(i))) {
            control.cancel();
        }
        const auto angle = control.nextAngle();
        if (angle) {
            if (!reservations[i]) {
                const auto result = power::requestStart(load(i));
                if (result == power::StartResult::Waiting) {
                    control.setState(panels::State::Waiting);
                    continue;
                }
                if (result == power::StartResult::Denied) {
                    control.denyPower();
                    continue;
                }
                reservations[i] = true;
            }
            if (!power::canContinue(load(i))) {
                control.cancel();
                continue;
            }
            if (!driver.setPosition(static_cast<panels::Panel>(i), *angle)) {
                fault(panels::Fault::Driver);
                return;
            }
            control.applied(*angle, now);
        } else if (control.settled(now)) {
            // Keep the last pulse and release the movement reservation after settling.
            if (reservations[i]) {
                power::confirmStopped(load(i));
                reservations[i] = false;
            }
            const auto status = control.getStatus();
            control.setState(status.outputActive
                ? panels::State::Holding
                : (control.enabled() ? panels::State::Ready : panels::State::Disabled));
        } else {
            control.setState(panels::State::Moving);
        }
    }
    nextPanel = (nextPanel + 1) % 2;
}

void run(void*) {
    auto wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        step();
        const bool active = controls[0].enabled() || controls[1].enabled() || reservations[0] || reservations[1];
        taskEXIT_CRITICAL();
        if (!active) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            wake = xTaskGetTickCount();
        } else {
            const auto now = xTaskGetTickCount();
            if (now - wake >= cycle) {
                wake = now;
            }
            vTaskDelayUntil(&wake, cycle);
        }
    }
}
} // namespace

namespace panels {
void init(const Config& config) {
    const bool ready = driver.init(config);
    for (unsigned i = 0; i < 2; ++i) {
        controls[i] = PanelControl(static_cast<Panel>(i), config, ready);
    }
    reservations = {};
    nextPanel = 0;
    initialized = true;
    permitted = false;
    permissionGeneration = 0;
    task = xTaskCreateStatic(run, "panels", stackWords, nullptr, 24, stack, &taskControl);
    if (!task) {
        Error_Handler();
    }
}

bool submit(const Request& request) {
    const auto i = static_cast<unsigned>(request.panel);
    if (!initialized || i >= 2) {
        return false;
    }
    taskENTER_CRITICAL();
    const bool accepted = controls[i].submit(request, HAL_GetTick());
    taskEXIT_CRITICAL();
    return accepted;
}

void setPermission(bool enabled, std::uint32_t generation) {
    if (!initialized) {
        return;
    }
    taskENTER_CRITICAL();
    const bool changed = permitted != enabled || permissionGeneration != generation;
    permitted = enabled;
    permissionGeneration = generation;
    for (auto& control : controls) {
        control.setPermission(enabled, generation);
    }
    taskEXIT_CRITICAL();
    // Also wake to drain settling reservations after inhibition.
    if (changed) {
        xTaskNotifyGive(task);
    }
}

Status getStatus(Panel panel) {
    const auto i = static_cast<unsigned>(panel);
    if (i >= 2) {
        Status status;
        status.state = State::Fault;
        status.fault = Fault::Driver;
        return status;
    }
    taskENTER_CRITICAL();
    const auto status = controls[i].getStatus();
    taskEXIT_CRITICAL();
    return status;
}

void emergencyDisable() {
    taskENTER_CRITICAL();
    fault(Fault::Emergency);
    taskEXIT_CRITICAL();
}

bool clearFault() {
    taskENTER_CRITICAL();
    bool ok = initialized && !reservations[0] && !reservations[1] && power::getStatus().fault == power::Fault::None;
    for (const auto& control : controls) {
        ok = ok && control.canClearFault();
    }
    if (ok) {
        const bool left = controls[0].clearFault();
        const bool right = controls[1].clearFault();
        ok = left && right;
    }
    taskEXIT_CRITICAL();
    return ok;
}
} // namespace panels
