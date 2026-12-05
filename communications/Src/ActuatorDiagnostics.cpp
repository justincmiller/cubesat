/**
 * @file ActuatorDiagnostics.cpp
 * @brief Little-endian wire-format encoder and decoder for ActuatorDiagnostics.
 */
#include "ActuatorDiagnostics.hpp"
#include <bit>

namespace cubeSatLink {
namespace {

constexpr std::uint8_t wireFormatVersion = 1U;

} // namespace

ActuatorStatusPayload encodeActuatorStatus(const ActuatorDiagnostics& status) noexcept {
    ActuatorStatusPayload bytes{};
    std::size_t offset = 0U;

    const auto putLe = [&](std::uint32_t value, std::size_t length) {
        for (std::size_t i = 0U; i < length; ++i) {
            bytes[offset++] = static_cast<std::uint8_t>(value >> (i * 8U));
        }
    };
    const auto putU8  = [&](std::uint8_t value) { putLe(value, 1U); };
    const auto putI16 = [&](std::int16_t value) { putLe(static_cast<std::uint16_t>(value), 2U); };
    const auto putU32 = [&](std::uint32_t value) { putLe(value, 4U); };

    // Header
    putU8(wireFormatVersion);
    putU8(status.mode);
    putU32(status.capturedAtMs);
    putU32(status.modeGeneration);

    // Wheel
    putU8(status.wheelState);
    putU8(status.wheelFault);
    putU8(status.wheelFlags);
    putI16(status.wheelDutyPermille);

    // Panels
    for (const auto& panel : status.panels) {
        putU8(panel.state);
        putU8(panel.fault);
        putU8(panel.flags);
        putI16(panel.targetAngleCdeg);
        putI16(panel.commandedAngleCdeg);
    }

    // Power budget
    putU8(status.powerPolicy);
    putU8(status.powerFault);
    putU8(status.powerFlags);
    putU8(status.activeMask);
    putU8(status.revokedMask);
    putU32(status.reservedMa);
    putU32(status.deniedRequests);

    return bytes;
}

std::optional<ActuatorDiagnostics> decodeActuatorStatus(std::span<const std::byte> bytes) noexcept {
    if ((bytes.size() != actuatorStatusLength) || (bytes[0] != std::byte{wireFormatVersion})) {
        return std::nullopt;
    }

    std::size_t offset = 1U;
    const auto getLe = [&](std::size_t length) -> std::uint32_t {
        std::uint32_t value = 0U;
        for (std::size_t i = 0U; i < length; ++i) {
            value |= std::to_integer<std::uint32_t>(bytes[offset++]) << (i * 8U);
        }
        return value;
    };
    const auto getU8  = [&]() -> std::uint8_t { return static_cast<std::uint8_t>(getLe(1U)); };
    const auto getI16 = [&]() -> std::int16_t {
        return std::bit_cast<std::int16_t>(static_cast<std::uint16_t>(getLe(2U)));
    };
    const auto getU32 = [&]() -> std::uint32_t { return getLe(4U); };

    ActuatorDiagnostics status{};

    // Header
    status.mode           = getU8();
    status.capturedAtMs   = getU32();
    status.modeGeneration = getU32();

    // Wheel
    status.wheelState        = getU8();
    status.wheelFault        = getU8();
    status.wheelFlags        = getU8();
    status.wheelDutyPermille = getI16();

    // Panels
    for (auto& panel : status.panels) {
        panel.state              = getU8();
        panel.fault              = getU8();
        panel.flags              = getU8();
        panel.targetAngleCdeg    = getI16();
        panel.commandedAngleCdeg = getI16();
    }

    // Power budget
    status.powerPolicy    = getU8();
    status.powerFault     = getU8();
    status.powerFlags     = getU8();
    status.activeMask     = getU8();
    status.revokedMask    = getU8();
    status.reservedMa     = getU32();
    status.deniedRequests = getU32();

    return status;
}

} // namespace cubeSatLink

