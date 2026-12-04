#pragma once
#include "Controller.hpp"
#include "AutoYawControl.hpp"
#include "AutoPanelControl.hpp"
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
[[nodiscard]] AutoPanelConfig calibratedAutoPanelConfig(const panels::Config& panels) noexcept;
struct Status {
    Controller::Mode mode{Controller::Mode::Hibernation};
    wheel::Status wheel;
    std::array<panels::Status, 2> panels;
    power::Status power;
    std::uint32_t capturedAtMs{};
    std::uint32_t modeGeneration{};
    AutoYawState autoYawState{AutoYawState::Inactive};
};
// Task-only synchronized copy of the last supervisor snapshot (normally every 20 ms).
[[nodiscard]] Status getStatus();
[[nodiscard]] cubeSatLink::ActuatorDiagnostics diagnostics(const Status& status) noexcept;
enum class Action : std::uint8_t { StopMotion, EmergencyDisable, ClearFaults };

// One instance, used only by the controller task. Controller remains the mode owner.
class Supervisor {
public:
    explicit Supervisor(Controller& controller,
                        const AutoPanelConfig& autoPanelConfig = calibratedAutoPanelConfig(calibratedConfig().panels),
                        bool useYawRate = false) noexcept
        : mController(controller), mAutoYaw(useYawRate), mAutoPanels(autoPanelConfig), mUseYawRate(useYawRate) {}
    [[nodiscard]] bool handleCommand(const cubeSatLink::CommandPayload& command,
                                     std::uint32_t receivedAtMs, std::uint32_t nowMs);
    void poll(std::uint32_t nowMs, const light::Sample* lightSample = nullptr,
              const YawRateSample* yawRate = nullptr);
private:
    void inhibit();
    [[nodiscard]] bool apply(Action action, std::uint32_t nowMs);
    void capture(std::uint32_t nowMs);
    void pollFusedManualYaw(std::uint32_t nowMs, const YawRateSample* yawRate);
    Controller& mController;
    AutoYawControl mAutoYaw;
    AutoPanelControl mAutoPanels;
    bool mUseYawRate;
    AutoYawState mAutoYawState{AutoYawState::Inactive};
    bool mAutoArmed{};
    std::optional<std::uint32_t> mAutoArmedAtMs;
    std::optional<std::uint32_t> mForwardedAutoFrame;
    std::uint32_t mModeGeneration{};
    std::optional<std::uint32_t> mCommandBarrier;
    std::optional<Controller::ManualYawSetpoint> mForwardedYaw;
    std::optional<std::uint32_t> mManualYawStopAtMs;
    std::array<std::optional<panels::Request>, 2> mForwardedPanels{};
};
}
