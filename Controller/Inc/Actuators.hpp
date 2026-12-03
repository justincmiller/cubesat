#pragma once
#include "Controller.hpp"
#include "panel_task.h"
#include "wheel_task.h"
#include "power_guard.h"
#include "ActuatorDiagnostics.hpp"

namespace actuators {
struct Config {
    wheel::Config wheel;
    panels::Config panels;
    power::Config power;
};
// Central startup configuration. Values remain provisional until measured.
[[nodiscard]] Config calibratedConfig() noexcept;
struct Status {
    Controller::Mode mode{Controller::Mode::Hibernation};
    wheel::Status wheel;
    std::array<panels::Status, 2> panels;
    power::Status power;
    std::uint32_t capturedAtMs{};
    std::uint32_t modeGeneration{};
};
// Task-only synchronized copy of the last supervisor snapshot (normally every 100 ms).
[[nodiscard]] Status getStatus();
[[nodiscard]] cubeSatLink::ActuatorDiagnostics diagnostics(const Status& status) noexcept;
enum class Action : std::uint8_t { StopMotion, EmergencyDisable, ClearFaults };

// One instance, used only by the controller task. Controller remains the mode owner.
class Supervisor {
public:
    explicit Supervisor(Controller& controller) noexcept : mController(controller) {}
    [[nodiscard]] bool handleCommand(const cubeSatLink::CommandPayload& command,
                                     std::uint32_t receivedAtMs, std::uint32_t nowMs);
    void poll(std::uint32_t nowMs);
private:
    void inhibit();
    [[nodiscard]] bool apply(Action action, std::uint32_t nowMs);
    void capture(std::uint32_t nowMs);
    Controller& mController;
    std::uint32_t mModeGeneration{};
    std::optional<std::uint32_t> mCommandBarrier;
    std::optional<Controller::ManualYawSetpoint> mForwardedYaw;
    std::array<std::optional<panels::Request>, 2> mForwardedPanels{};
};
}
