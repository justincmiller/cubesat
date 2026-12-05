/**
 * @file CubeSatLink.h
 * @brief Packet framing, CRC-16/CCITT-FALSE calculation, and byte-stream parser.
 */
#pragma once

#include "CubeSatLink_defs.h"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace cubeSatLink {

/**
 * @brief Computes CRC-16/CCITT-FALSE (polynomial 0x1021, initial value 0xFFFF).
 */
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

/**
 * @brief Encodes a frame as [startByte][type][len][payload...][crcHi][crcLo].
 * @return Total frame byte length, or 0 if payload exceeds maxPayloadLen or outBuf is too small.
 */
std::size_t encodePacket(
    MsgType type,
    std::span<const std::byte> payload,
    std::span<std::byte> outBuf
) noexcept;

/**
 * @brief Encodes a trivially copyable payload object into a framed packet.
 */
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

/**
 * @brief Incremental state machine that extracts CRC-verified packets from an incoming byte stream.
 */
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

    /** @brief Resets the parser to Idle and clears partial frame state. */
    void reset() noexcept;

    /**
     * @brief Feeds one received byte into the parser, resetting partial frames if timeoutTicks elapsed.
     * @return A complete DecodedPacket when a valid CRC frame finishes, or std::nullopt otherwise.
     */
    std::optional<DecodedPacket> feed(
        std::byte byte,
        std::uint32_t nowTicks,
        std::uint32_t timeoutTicks
    ) noexcept;

private:
    State                                mState{State::Idle};
    MsgType                              mType{MsgType::Telemetry};
    std::uint8_t                         mLen{0U};
    std::uint8_t                         mIdx{0U};
    std::uint16_t                        mRxCrc{0U};
    std::uint32_t                        mLastByteTick{0U};
    std::array<std::byte, maxPayloadLen> mPayload{};
};

} // namespace cubeSatLink
