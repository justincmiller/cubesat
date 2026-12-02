#include "CubeSatLink.h"
#include <array>
#include <cstring>

namespace CubeSatLink {

void FrameParser::reset() noexcept {
    state_ = State::Idle;
    type_ = MsgType::Telemetry;
    len_ = 0U;
    idx_ = 0U;
    rx_crc_ = 0U;
}

std::size_t encode_packet(
    MsgType type,
    std::span<const std::byte> payload,
    std::span<std::byte> out_buf
) noexcept {
    if (payload.size() > maxPayloadLen) {
        return 0U;
    }

    const std::size_t payload_len = payload.size();
    const std::size_t frame_len = headerLen + payload_len + CRCLen;
    if (out_buf.size() < frame_len) {
        return 0U;
    }

    out_buf[0] = static_cast<std::byte>(startByte);
    out_buf[1] = static_cast<std::byte>(type);
    out_buf[2] = static_cast<std::byte>(payload_len);

    if (payload_len > 0U) {
        std::memcpy(out_buf.data() + headerLen, payload.data(), payload_len);
    }

    const std::uint16_t crc = crc16_ccitt(out_buf.subspan(1U, 2U + payload_len));
    out_buf[headerLen + payload_len]      = static_cast<std::byte>((crc >> 8) & 0xFFU);
    out_buf[headerLen + payload_len + 1U] = static_cast<std::byte>(crc & 0xFFU);

    return frame_len;
}

std::optional<DecodedPacket> FrameParser::feed(
    std::byte byte,
    std::uint32_t now_ticks,
    std::uint32_t timeout_ticks
) noexcept {
    if ((state_ != State::Idle) && ((now_ticks - last_byte_tick_) > timeout_ticks)) {
        reset();
    }
    last_byte_tick_ = now_ticks;

    const auto raw = std::to_integer<std::uint8_t>(byte);

    switch (state_) {
        case State::Idle:
            if (raw == startByte) {
                idx_ = 0U;
                state_ = State::WaitType;
            }
            break;

        case State::WaitType:
            type_ = static_cast<MsgType>(raw);
            state_ = State::WaitLen;
            break;

        case State::WaitLen:
            if (raw > maxPayloadLen) {
                state_ = (raw == startByte) ? State::WaitType : State::Idle;
            } else {
                len_ = raw;
                idx_ = 0U;
                state_ = (len_ > 0U) ? State::ReadPayload : State::ReadCrcHi;
            }
            break;

        case State::ReadPayload:
            payload_[idx_++] = byte;
            if (idx_ >= len_) {
                state_ = State::ReadCrcHi;
            }
            break;

        case State::ReadCrcHi:
            rx_crc_ = static_cast<std::uint16_t>(raw) << 8;
            state_ = State::ReadCrcLo;
            break;

        case State::ReadCrcLo: {
            rx_crc_ |= static_cast<std::uint16_t>(raw);
            state_ = State::Idle;

            std::array<std::byte, 2U + maxPayloadLen> crc_buf{};
            crc_buf[0] = static_cast<std::byte>(type_);
            crc_buf[1] = static_cast<std::byte>(len_);
            if (len_ > 0U) {
                std::memcpy(crc_buf.data() + 2U, payload_.data(), len_);
            }

            const std::uint16_t calc_crc =
                crc16_ccitt(std::span<const std::byte>{crc_buf.data(), 2U + len_});

            if (calc_crc == rx_crc_) {
                DecodedPacket pkt{};
                pkt.type = type_;
                pkt.len = len_;
                if (len_ > 0U) {
                    std::memcpy(pkt.payload.data(), payload_.data(), len_);
                }
                return pkt;
            }
            break;
        }
    }

    return std::nullopt;
}

} // namespace CubeSatLink