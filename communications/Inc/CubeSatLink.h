#pragma once

#include "CubeSatLink_defs.h"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace CubeSatLink {

constexpr std::uint16_t crc16_ccitt(std::span<const std::byte> data) noexcept {
    std::uint16_t crc = 0xFFFFU;
    for (std::byte b : data) {
        crc ^= static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(b)) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<std::uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::size_t encode_packet(
    MsgType type,
    std::span<const std::byte> payload,
    std::span<std::byte> out_buf
) noexcept;

template <typename T>
std::size_t encode_struct(
    MsgType type,
    const T& payload_obj,
    std::span<std::byte> out_buf
) noexcept {
    static_assert(sizeof(T) <= maxPayloadLen, "Payload exceeds maxPayloadLen");
    const auto* bytes = reinterpret_cast<const std::byte*>(&payload_obj);
    return encode_packet(type, std::span<const std::byte>{bytes, sizeof(T)}, out_buf);
}

class FrameParser {
public:
    enum class State : std::uint8_t {
        Idle,
        WaitType,
        WaitLen,
        ReadPayload,
        ReadCrcHi,
        ReadCrcLo,
    };

    void reset() noexcept;

    std::optional<DecodedPacket> feed(
        std::byte byte,
        std::uint32_t now_ticks,
        std::uint32_t timeout_ticks
    ) noexcept;

private:
    State state_{State::Idle};
    MsgType type_{MsgType::Telemetry};
    std::uint8_t len_{0U};
    std::uint8_t idx_{0U};
    std::uint16_t rx_crc_{0U};
    std::uint32_t last_byte_tick_{0U};
    std::array<std::byte, maxPayloadLen> payload_{};
};

} // namespace CubeSatLink