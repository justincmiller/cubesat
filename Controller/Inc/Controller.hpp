#pragma once

#include "CubeSatLink_defs.h"
#include "PanelControl.hpp"

#include <cstdint>
#include <optional>

// The controller task owns this state. All timestamps use the same millisecond clock.
class Controller {
public:
    using Mode = cubeSatLink::SatMode;

    struct ManualSetpoints {
        std::int16_t rollCdeg;
        std::int16_t pitchCdeg;
    };
    struct ManualYawSetpoint {
        std::int16_t dutyPermille;
        std::uint32_t receivedAtMs;
        std::uint32_t validForMs;
    };

    // Bench timeout for decoded commands. Actuator timing requires separate verification.
    static constexpr std::uint32_t commandTimeoutMs = cubeSatLink::manualCommandTimeoutMs;

    [[nodiscard]] bool handleCommand(const cubeSatLink::CommandPayload& command,
                                     std::uint32_t receivedAtMs, std::uint32_t nowMs) noexcept;
    void enterSafe(std::uint32_t nowMs) noexcept;
    void cancelMotion(std::uint32_t nowMs) noexcept;
    [[nodiscard]] Mode getMode() const noexcept { return mMode; }
    [[nodiscard]] std::optional<ManualSetpoints> readManualSetpoints(std::uint32_t nowMs) noexcept;
    [[nodiscard]] std::optional<ManualYawSetpoint> readManualYaw(std::uint32_t nowMs) noexcept;
    // Generation is supplied by the supervisor when forwarding to the actuator task.
    [[nodiscard]] std::optional<panels::Request> readManualPanel(panels::Panel panel, std::uint32_t nowMs) noexcept;

private:
    [[nodiscard]] bool setMode(Mode requestedMode, std::uint32_t nowMs) noexcept;
    void expireCommands(std::uint32_t nowMs) noexcept;

    Mode mMode{Mode::Hibernation};
    std::optional<ManualSetpoints> mManualSetpoints{};
    std::optional<std::uint32_t> mManualEntryMs{};
    std::uint32_t mManualReceivedAtMs{};
    std::optional<ManualYawSetpoint> mManualYaw{};
    std::array<std::optional<panels::Request>, 2> mManualPanels{};
    std::array<std::optional<std::uint32_t>, 2> mPanelLastIssued{};
};
