#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace cubeSatLink {

inline constexpr std::uint8_t startByte       = 0xAAU;
inline constexpr std::size_t  maxPayloadLen = 64U;
inline constexpr std::size_t  headerLen     = 3U; // start Byte + Type + Len
inline constexpr std::size_t  crcLen        = 2U;
inline constexpr std::size_t  maxFrameLen   = headerLen + maxPayloadLen + crcLen;
inline constexpr std::size_t  numLDR        = 8U;
enum class MsgType : std::uint8_t {
    Telemetry = 0x01U,
    Command   = 0x02U,
    Ack       = 0x03U,
    ActuatorStatus = 0x04U,
    CommandResult = 0x05U,
};

enum class CmdId : std::uint8_t {
    SetMode    = 0x10U,
    ManualCtrl = 0x11U,
    Ping       = 0x12U,
    ManualYaw  = 0x13U,
    ManualPanel = 0x14U,
    StopMotion = 0x15U,
    EmergencyDisable = 0x16U,
    ClearFaults = 0x17U,
    GetStatus = 0x18U,
};

inline constexpr std::int16_t manualYawLimitPermille = 1000;
inline constexpr std::uint32_t manualCommandTimeoutMs = 3000U;
inline constexpr std::int16_t manualPanelLimitCdeg = 4500; // provisional command envelope

enum class SatMode : std::uint8_t {
    Safe        = 0U,
    Auto        = 1U,
    Manual      = 2U,
    Hibernation = 3U,

};

struct TelemetryPayload {
    std::uint8_t  mode;
    std::int16_t  pitchCdeg;
    std::int16_t  rollCdeg;
    std::int16_t  yawCdeg;
    std::uint16_t ldrFront[numLDR];
};

struct CommandPayload {
    std::uint8_t cmdId;
    std::uint8_t arg0;
    std::int16_t arg1;
};

struct DecodedPacket {
    MsgType type{MsgType::Telemetry};
    std::uint8_t len{0U};
    std::array<std::byte, maxPayloadLen> payload{};
};

} // namespace cubeSatLink
