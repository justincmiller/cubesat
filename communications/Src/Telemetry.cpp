/**
 * @file Telemetry.cpp
 * @brief Little-endian wire-format encoder and decoder for TelemetryPayload.
 */
#include "Telemetry.hpp"
#include "LittleEndian.hpp"

namespace cubeSatLink {

namespace {
constexpr std::size_t angleOffset = 2;
static_assert(angleOffset + 3 * sizeof(std::int16_t) + numLDR * sizeof(std::uint16_t) == telemetryWireLength);

} // namespace

TelemetryWirePayload encodeTelemetry(const TelemetryPayload& telemetry) noexcept {
    TelemetryWirePayload payload{};
    payload[0] = telemetry.mode;
    auto* next = payload.data() + angleOffset;
    writeLittleEndian(next, telemetry.pitchCdeg);
    writeLittleEndian(next, telemetry.rollCdeg);
    writeLittleEndian(next, telemetry.yawCdeg);

    for (const auto reading : telemetry.ldrFront) {
        writeLittleEndian(next, reading);
    }
    return payload;
}

std::optional<TelemetryPayload> decodeTelemetry(std::span<const std::byte> payload) noexcept {
    if (payload.size() != telemetryWireLength) {
        return std::nullopt;
    }

    // Ignore the reserved byte because older senders copied compiler padding.
    auto* next = payload.data() + angleOffset;
    TelemetryPayload telemetry{};
    telemetry.mode      = std::to_integer<std::uint8_t>(payload[0]);
    telemetry.pitchCdeg = readLittleEndian<std::int16_t>(next);
    telemetry.rollCdeg  = readLittleEndian<std::int16_t>(next);
    telemetry.yawCdeg   = readLittleEndian<std::int16_t>(next);

    for (auto& reading : telemetry.ldrFront) {
        reading = readLittleEndian<std::uint16_t>(next);
    }
    return telemetry;
}

} // namespace cubeSatLink

