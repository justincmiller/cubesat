#include "ActuatorDiagnostics.hpp"
#include <bit>

namespace cubeSatLink {
ActuatorStatusPayload encodeActuatorStatus(const ActuatorDiagnostics& s) noexcept {
    ActuatorStatusPayload bytes{}; unsigned offset = 0;
    const auto put = [&](std::uint32_t value, unsigned length) {
        for (unsigned i = 0; i < length; ++i) bytes[offset++] = static_cast<std::uint8_t>(value >> (i * 8U));
    };
    put(1, 1); put(s.mode, 1); put(s.capturedAtMs, 4); put(s.modeGeneration, 4);
    put(s.wheelState, 1); put(s.wheelFault, 1); put(s.wheelFlags, 1); put(static_cast<std::uint16_t>(s.wheelDutyPermille), 2);
    for (const auto& p : s.panels) {
        put(p.state, 1); put(p.fault, 1); put(p.flags, 1);
        put(static_cast<std::uint16_t>(p.targetAngleCdeg), 2); put(static_cast<std::uint16_t>(p.commandedAngleCdeg), 2);
    }
    put(s.powerPolicy, 1); put(s.powerFault, 1); put(s.powerFlags, 1); put(s.activeMask, 1); put(s.revokedMask, 1);
    put(s.reservedMa, 4); put(s.deniedRequests, 4);
    return bytes;
}
std::optional<ActuatorDiagnostics> decodeActuatorStatus(std::span<const std::byte> bytes) noexcept {
    if (bytes.size() != actuatorStatusLength || bytes[0] != std::byte{1}) return std::nullopt;
    unsigned offset = 1;
    const auto get = [&](unsigned length) {
        std::uint32_t value = 0;
        for (unsigned i = 0; i < length; ++i) value |= std::to_integer<std::uint32_t>(bytes[offset++]) << (i * 8U);
        return value;
    };
    const auto signed16 = [&]() { return std::bit_cast<std::int16_t>(static_cast<std::uint16_t>(get(2))); };
    ActuatorDiagnostics s{};
    s.mode = get(1); s.capturedAtMs = get(4); s.modeGeneration = get(4);
    s.wheelState = get(1); s.wheelFault = get(1); s.wheelFlags = get(1); s.wheelDutyPermille = signed16();
    for (auto& p : s.panels) {
        p.state = get(1); p.fault = get(1); p.flags = get(1);
        p.targetAngleCdeg = signed16(); p.commandedAngleCdeg = signed16();
    }
    s.powerPolicy = get(1); s.powerFault = get(1); s.powerFlags = get(1); s.activeMask = get(1); s.revokedMask = get(1);
    s.reservedMa = get(4); s.deniedRequests = get(4);
    return s;
}
}
