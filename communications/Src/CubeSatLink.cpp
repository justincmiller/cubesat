#include "CubeSatLink.h"
#include <array>
#include <cstring>

namespace cubeSatLink {

void FrameParser::reset() noexcept {
    mState = State::Idle;
    mType = MsgType::Telemetry;
    mLen = 0U;
    mIdx = 0U;
    mRxCrc = 0U;
}

std::size_t encodePacket(
    MsgType type,
    std::span<const std::byte> payload,
    std::span<std::byte> outBuf
) noexcept {
    if (payload.size() > maxPayloadLen) {
        return 0U;
    }

    const std::size_t payloadLen = payload.size();
    const std::size_t frameLen = headerLen + payloadLen + crcLen;
    if (outBuf.size() < frameLen) {
        return 0U;
    }

    outBuf[0] = static_cast<std::byte>(startByte);
    outBuf[1] = static_cast<std::byte>(type);
    outBuf[2] = static_cast<std::byte>(payloadLen);

    if (payloadLen > 0U) {
        std::memcpy(outBuf.data() + headerLen, payload.data(), payloadLen);
    }

    const std::uint16_t crc = crc16Ccitt(outBuf.subspan(1U, 2U + payloadLen));
    outBuf[headerLen + payloadLen]      = static_cast<std::byte>((crc >> 8) & 0xFFU);
    outBuf[headerLen + payloadLen + 1U] = static_cast<std::byte>(crc & 0xFFU);

    return frameLen;
}

std::optional<DecodedPacket> FrameParser::feed(
    std::byte byte,
    std::uint32_t nowTicks,
    std::uint32_t timeoutTicks
) noexcept {
    if ((mState != State::Idle) && ((nowTicks - mLastByteTick) > timeoutTicks)) {
        reset();
    }
    mLastByteTick = nowTicks;

    const auto raw = std::to_integer<std::uint8_t>(byte);

    switch (mState) {
        case State::Idle:
            if (raw == startByte) {
                mIdx = 0U;
                mState = State::WaitType;
            }
            break;

        case State::WaitType:
            mType = static_cast<MsgType>(raw);
            mState = State::WaitLen;
            break;

        case State::WaitLen:
            if (raw > maxPayloadLen) {
                mState = (raw == startByte) ? State::WaitType : State::Idle;
            } else {
                mLen = raw;
                mIdx = 0U;
                mState = (mLen > 0U) ? State::ReadPayload : State::ReadCrcHi;
            }
            break;

        case State::ReadPayload:
            mPayload[mIdx++] = byte;
            if (mIdx >= mLen) {
                mState = State::ReadCrcHi;
            }
            break;

        case State::ReadCrcHi:
            mRxCrc = static_cast<std::uint16_t>(raw) << 8;
            mState = State::ReadCrcLo;
            break;

        case State::ReadCrcLo: {
            mRxCrc |= static_cast<std::uint16_t>(raw);
            mState = State::Idle;

            std::array<std::byte, 2U + maxPayloadLen> crcBuf{};
            crcBuf[0] = static_cast<std::byte>(mType);
            crcBuf[1] = static_cast<std::byte>(mLen);
            if (mLen > 0U) {
                std::memcpy(crcBuf.data() + 2U, mPayload.data(), mLen);
            }

            const std::uint16_t calcCrc =
                crc16Ccitt(std::span<const std::byte>{crcBuf.data(), 2U + mLen});

            if (calcCrc == mRxCrc) {
                DecodedPacket pkt{};
                pkt.type = mType;
                pkt.len = mLen;
                if (mLen > 0U) {
                    std::memcpy(pkt.payload.data(), mPayload.data(), mLen);
                }
                return pkt;
            }
            break;
        }
    }

    return std::nullopt;
}

} // namespace cubeSatLink