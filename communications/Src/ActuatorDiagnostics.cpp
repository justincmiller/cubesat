/**
 * @file ActuatorDiagnostics.cpp
 * @brief Little-endian wire-format encoder and decoder for ActuatorDiagnostics.
 */
#include "ActuatorDiagnostics.hpp"
#include "LittleEndian.hpp"

namespace cubeSatLink {
namespace {

constexpr std::uint8_t wireFormatVersion = 1U;

// Both codecs traverse the fields in wire order after the version byte.
template <typename Status, typename Field>
void forEachField(Status& status, Field field) noexcept {
    field(status.mode);
    field(status.capturedAtMs);
    field(status.modeGeneration);
    field(status.wheelState);
    field(status.wheelFault);
    field(status.wheelFlags);
    field(status.wheelDutyPermille);

    for (auto& panel : status.panels) {
        field(panel.state);
        field(panel.fault);
        field(panel.flags);
        field(panel.targetAngleCdeg);
        field(panel.commandedAngleCdeg);
    }

    field(status.powerPolicy);
    field(status.powerFault);
    field(status.powerFlags);
    field(status.activeMask);
    field(status.revokedMask);
    field(status.reservedMa);
    field(status.deniedRequests);
}

} // namespace

ActuatorStatusPayload encodeActuatorStatus(const ActuatorDiagnostics& status) noexcept {
    ActuatorStatusPayload bytes{};
    bytes[0] = wireFormatVersion;
    auto* next = bytes.data() + 1U;
    forEachField(status, [&](auto value) { writeLittleEndian(next, value); });
    return bytes;
}

std::optional<ActuatorDiagnostics> decodeActuatorStatus(std::span<const std::byte> bytes) noexcept {
    if ((bytes.size() != actuatorStatusLength) || (bytes[0] != std::byte{wireFormatVersion})) {
        return std::nullopt;
    }

    auto* next = bytes.data() + 1U;
    ActuatorDiagnostics status{};
    forEachField(status, [&]<typename T>(T& value) { value = readLittleEndian<T>(next); });
    return status;
}

} // namespace cubeSatLink

