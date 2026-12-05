/**
 * @file Telemetry.cpp
 * @brief Little-endian wire-format encoder and decoder for TelemetryPayload.
 */
#include "Telemetry.hpp"
#include <bit>

namespace cubeSatLink {

/* telemetry offsets */
namespace {
constexpr std::size_t angleOffset = 2;
constexpr std::size_t ldrOffset   = 8;
constexpr std::size_t fieldWidth  = 2;
static_assert(ldrOffset + numLDR * fieldWidth == telemetryWireLength);

} // namespace

TelemetryWirePayload encodeTelemetry(const TelemetryPayload& telemetry) noexcept {
    TelemetryWirePayload payload{};
    const auto put16 = [&](std::size_t offset, std::uint16_t value) {
        payload[offset]      = static_cast<std::uint8_t>(value);
        payload[offset + 1U] = static_cast<std::uint8_t>(value >> 8U);
    };

    payload[0] = telemetry.mode;
    put16(angleOffset, static_cast<std::uint16_t>(telemetry.pitchCdeg));
    put16(angleOffset + fieldWidth, static_cast<std::uint16_t>(telemetry.rollCdeg));
    put16(angleOffset + 2U * fieldWidth, static_cast<std::uint16_t>(telemetry.yawCdeg));

    for (std::size_t i = 0; i < numLDR; ++i) {
        put16(ldrOffset + i * fieldWidth, telemetry.ldrFront[i]);
    }
    return payload;
}

std::optional<TelemetryPayload> decodeTelemetry(std::span<const std::byte> payload) noexcept {
    if (payload.size() != telemetryWireLength) {
        return std::nullopt;
    }

    // Ignore the reserved byte because older senders copied compiler padding.
    const auto get16 = [&](std::size_t offset) -> std::uint16_t {
        return static_cast<std::uint16_t>(
            std::to_integer<unsigned>(payload[offset]) |
            (std::to_integer<unsigned>(payload[offset + 1U]) << 8U)
        );
    };

    TelemetryPayload telemetry{};
    telemetry.mode      = std::to_integer<std::uint8_t>(payload[0]);
    telemetry.pitchCdeg = std::bit_cast<std::int16_t>(get16(angleOffset));
    telemetry.rollCdeg  = std::bit_cast<std::int16_t>(get16(angleOffset + fieldWidth));
    telemetry.yawCdeg   = std::bit_cast<std::int16_t>(get16(angleOffset + 2U * fieldWidth));

    for (std::size_t i = 0; i < numLDR; ++i) {
        telemetry.ldrFront[i] = get16(ldrOffset + i * fieldWidth);
    }
    return telemetry;
}

} // namespace cubeSatLink

