#pragma once
#include "CubeSatLink_defs.h"
#include <span>
#include <optional>

namespace cubeSatLink {
// Wheel flags bits 4–5 carry AutoYawState; zero is also emitted by older firmware.
inline constexpr unsigned autoYawStateShift = 4U;
inline constexpr unsigned autoYawStateMask = 3U;
// Older consoles still decode exhausted as inhibited from bits 4–5.
inline constexpr std::uint8_t autoYawBudgetExhaustedFlag = 1U << 6;
// Explicit versioned little-endian encoding; no C++ padding/bool/enum on the wire.
inline constexpr std::size_t actuatorStatusLength = 42;
static_assert(actuatorStatusLength <= maxPayloadLen);
using ActuatorStatusPayload = std::array<std::uint8_t, actuatorStatusLength>;
using CommandResultPayload = std::array<std::uint8_t, 2>; // command ID, Result
enum class Result : std::uint8_t { Accepted, Rejected };
struct PanelDiagnostics {
    std::uint8_t state{}, fault{}, flags{}; // ready=1, PWM active=2, expired=4, denied=8
    std::int16_t targetAngleCdeg{}, commandedAngleCdeg{};
};
struct ActuatorDiagnostics {
    std::uint8_t mode{};
    std::uint32_t capturedAtMs{}, modeGeneration{};
    std::uint8_t wheelState{}, wheelFault{}, wheelFlags{}; // ready=1, waiting=2, expired=4, denied=8
    std::int16_t wheelDutyPermille{};
    std::array<PanelDiagnostics, 2> panels{};
    std::uint8_t powerPolicy{}, powerFault{}, powerFlags{}; // configured=1, permitted=2, estimate valid=4
    std::uint8_t activeMask{}, revokedMask{};
    std::uint32_t reservedMa{}, deniedRequests{};
};
[[nodiscard]] ActuatorStatusPayload encodeActuatorStatus(const ActuatorDiagnostics& status) noexcept;
[[nodiscard]] std::optional<ActuatorDiagnostics> decodeActuatorStatus(std::span<const std::byte> bytes) noexcept;
}
