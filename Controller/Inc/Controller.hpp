#pragma once

#include "CubeSatLink_defs.h"

#include <cstdint>
#include <optional>

// The controller task owns this state. All timestamps use the same millisecond clock.
class Controller {
public:
    using Mode = CubeSatLink::SatMode;

    struct ManualSetpoints {
        std::int16_t roll_cdeg;
        std::int16_t pitch_cdeg;
    };

    // Bench timeout for decoded commands. Actuator timing requires separate verification.
    static constexpr std::uint32_t kCommandTimeoutMs = 500U;

    [[nodiscard]] bool HandleCommand(const CubeSatLink::CommandPayload& command,
                                     std::uint32_t received_at_ms, std::uint32_t now_ms) noexcept;
    void EnterSafe(std::uint32_t now_ms) noexcept;
    [[nodiscard]] Mode GetMode() const noexcept { return mode_; }
    [[nodiscard]] std::optional<ManualSetpoints> ReadManualSetpoints(std::uint32_t now_ms) noexcept;

private:
    [[nodiscard]] bool SetMode(Mode requested_mode, std::uint32_t now_ms) noexcept;
    void ExpireCommands(std::uint32_t now_ms) noexcept;

    Mode mode_{Mode::Hibernation};
    std::optional<ManualSetpoints> manual_setpoints_{};
    std::optional<std::uint32_t> manual_entry_ms_{};
    std::uint32_t manual_received_at_ms_{};
};
