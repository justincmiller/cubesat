#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace CubeSatLink {

inline constexpr std::uint8_t startByte       = 0xAAU;
inline constexpr std::size_t  maxPayloadLen = 64U;
inline constexpr std::size_t  headerLen     = 3U; // Start Byte + Type + Len
inline constexpr std::size_t  CRCLen        = 2U;
inline constexpr std::size_t  maxFrameLen   = headerLen + maxPayloadLen + CRCLen;

enum class MsgType : std::uint8_t {
    Telemetry = 0x01U,
    Command   = 0x02U,
    Ack       = 0x03U,
};

enum class CmdId : std::uint8_t {
    SetMode    = 0x10U,
    ManualCtrl = 0x11U,
    Ping       = 0x12U,
};

enum class SatMode : std::uint8_t {
    Safe        = 0U,
    Auto        = 1U,
    Manual      = 2U,
    Hibernation = 3U,

};

struct TelemetryPayload {
    std::uint8_t  mode;
    std::int16_t  pitch_cdeg;
    std::int16_t  roll_cdeg;
    std::int16_t  yaw_cdeg;
    std::uint16_t ldr_front[4];
    std::uint16_t bus_mv;
};

struct CommandPayload {
    std::uint8_t cmd_id;
    std::uint8_t arg0;
    std::int16_t arg1;
};

struct DecodedPacket {
    MsgType type{MsgType::Telemetry};
    std::uint8_t len{0U};
    std::array<std::byte, maxPayloadLen> payload{};
};

} // namespace CubeSatLink