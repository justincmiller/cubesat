#pragma once

#include "CubeSatLink_defs.h"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace cubeSatLink {

constexpr std::uint16_t crc16Ccitt(std::span<const std::byte> data) noexcept {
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

std::size_t encodePacket(
    MsgType type,
    std::span<const std::byte> payload,
    std::span<std::byte> outBuf
) noexcept;

template <typename T>
std::size_t encodeStruct(
    MsgType type,
    const T& payloadObj,
    std::span<std::byte> outBuf
) noexcept {
    static_assert(sizeof(T) <= maxPayloadLen, "Payload exceeds maxPayloadLen");
    const auto* bytes = reinterpret_cast<const std::byte*>(&payloadObj);
    return encodePacket(type, std::span<const std::byte>{bytes, sizeof(T)}, outBuf);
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
        std::uint32_t nowTicks,
        std::uint32_t timeoutTicks
    ) noexcept;

private:
    State mState{State::Idle};
    MsgType mType{MsgType::Telemetry};
    std::uint8_t mLen{0U};
    std::uint8_t mIdx{0U};
    std::uint16_t mRxCrc{0U};
    std::uint32_t mLastByteTick{0U};
    std::array<std::byte, maxPayloadLen> mPayload{};
};

} // namespace cubeSatLink