#pragma once

#include "CubeSatLink_defs.h"
#include <optional>
#include <span>

namespace cubeSatLink {

// Mode at byte 0, reserved byte 1, signed little-endian angles at bytes
// 2–7, and eight unsigned little-endian LDR readings at bytes 8–23.
inline constexpr std::size_t telemetryWireLength = 24;
using TelemetryWirePayload = std::array<std::uint8_t, telemetryWireLength>;

[[nodiscard]] TelemetryWirePayload encodeTelemetry(const TelemetryPayload& telemetry) noexcept;
[[nodiscard]] std::optional<TelemetryPayload> decodeTelemetry(std::span<const std::byte> payload) noexcept;

}
