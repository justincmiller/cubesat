/**
 * @file Telemetry.hpp
 * @brief Fixed-layout wire-format encoder and decoder for TelemetryPayload.
 */
#pragma once

#include "CubeSatLink_defs.h"
#include <optional>
#include <span>

namespace cubeSatLink {

// Wire layout (24 bytes): byte 0 mode, byte 1 reserved, bytes 2–7 signed LE
// pitch/roll/yaw angles (Cdeg), bytes 8–23 eight unsigned LE LDR readings.
inline constexpr std::size_t telemetryWireLength = 24;
using TelemetryWirePayload = std::array<std::uint8_t, telemetryWireLength>;

/** @brief Encodes a TelemetryPayload into its 24-byte little-endian wire representation. */
[[nodiscard]] TelemetryWirePayload encodeTelemetry(const TelemetryPayload& telemetry) noexcept;

/** @brief Decodes a 24-byte TelemetryPayload frame, returning std::nullopt on size mismatch. */
[[nodiscard]] std::optional<TelemetryPayload> decodeTelemetry(std::span<const std::byte> payload) noexcept;

} // namespace cubeSatLink

