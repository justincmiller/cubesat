#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace cubeSatLink {

// The codec checks the frame size before using these byte cursors.
template <typename T>
void writeLittleEndian(std::uint8_t*& next, T value) noexcept {
    static_assert(sizeof(T) <= sizeof(std::uint32_t));
    const auto bits = static_cast<std::uint32_t>(static_cast<std::make_unsigned_t<T>>(value));
    for (std::size_t i = 0; i < sizeof(T); ++i) {
        *next++ = static_cast<std::uint8_t>(bits >> (i * 8U));
    }
}

template <typename T>
T readLittleEndian(const std::byte*& next) noexcept {
    static_assert(sizeof(T) <= sizeof(std::uint32_t));
    std::uint32_t bits = 0;
    for (std::size_t i = 0; i < sizeof(T); ++i) {
        bits |= std::to_integer<std::uint32_t>(*next++) << (i * 8U);
    }
    return std::bit_cast<T>(static_cast<std::make_unsigned_t<T>>(bits));
}

} // namespace cubeSatLink
