/**
 * @file ActuatorDiagnostics.hpp
 * @brief Actuator diagnostics payload types and versioned wire-format codecs.
 */
#pragma once

#include "CubeSatLink_defs.h"
#include <optional>
#include <span>

namespace cubeSatLink {

// Wheel flags bits 4–5 carry AutoYawState; zero is also emitted by older firmware.
inline constexpr unsigned autoYawStateShift = 4U;
inline constexpr unsigned autoYawStateMask  = 3U;

// Older consoles still decode exhausted as inhibited from bits 4–5.
inline constexpr std::uint8_t autoYawBudgetExhaustedFlag = 1U << 6;

// Explicit versioned little-endian encoding; no C++ padding/bool/enum on the wire.
inline constexpr std::size_t actuatorStatusLength = 42;
static_assert(actuatorStatusLength <= maxPayloadLen);

using ActuatorStatusPayload = std::array<std::uint8_t, actuatorStatusLength>;
using CommandResultPayload  = std::array<std::uint8_t, 2>; // [0]: command ID, [1]: Result

/** @brief Execution outcome reported in CommandResult frames. */
enum class Result : std::uint8_t {
    Accepted,
    Rejected,
};

/** @brief Per-panel actuator diagnostics snapshot. */
struct PanelDiagnostics {
    std::uint8_t state{};
    std::uint8_t fault{};
    std::uint8_t flags{};              // ready=1, PWM active=2, expired=4, denied=8
    std::int16_t targetAngleCdeg{};
    std::int16_t commandedAngleCdeg{};
};

/** @brief Aggregated actuator and power-budget diagnostics snapshot. */
struct ActuatorDiagnostics {
    std::uint8_t                    mode{};
    std::uint32_t                   capturedAtMs{};
    std::uint32_t                   modeGeneration{};
    std::uint8_t                    wheelState{};
    std::uint8_t                    wheelFault{};
    std::uint8_t                    wheelFlags{}; // ready=1, waiting=2, expired=4, denied=8
    std::int16_t                    wheelDutyPermille{};
    std::array<PanelDiagnostics, 2> panels{};
    std::uint8_t                    powerPolicy{};
    std::uint8_t                    powerFault{};
    std::uint8_t                    powerFlags{}; // configured=1, permitted=2, estimate valid=4
    std::uint8_t                    activeMask{};
    std::uint8_t                    revokedMask{};
    std::uint32_t                   reservedMa{};
    std::uint32_t                   deniedRequests{};
};

/** @brief Encodes ActuatorDiagnostics into the 42-byte versioned little-endian wire format. */
[[nodiscard]] ActuatorStatusPayload encodeActuatorStatus(const ActuatorDiagnostics& status) noexcept;

/** @brief Decodes a 42-byte versioned ActuatorStatus frame, returning std::nullopt on size or version mismatch. */
[[nodiscard]] std::optional<ActuatorDiagnostics> decodeActuatorStatus(std::span<const std::byte> bytes) noexcept;

} // namespace cubeSatLink

