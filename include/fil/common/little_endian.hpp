#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fil {
/** Decode a validated byte range without assuming host alignment or byte order. */
template <std::unsigned_integral T>
[[nodiscard]] constexpr T readLittle(std::span<const std::uint8_t> bytes, std::size_t offset = 0) noexcept {
    std::uint64_t value = 0;
    static_assert(sizeof(T) <= sizeof(value));
    for (std::size_t i = 0; i < sizeof(T); ++i) value |= std::uint64_t{bytes[offset + i]} << (8 * i);
    return static_cast<T>(value);
}

/** Encode a field into a validated byte range. */
template <std::unsigned_integral T>
constexpr void writeLittle(std::span<std::uint8_t> bytes, std::size_t offset, T value) noexcept {
    for (std::size_t i = 0; i < sizeof(T); ++i) bytes[offset + i] = static_cast<std::uint8_t>(value >> (8 * i));
}
} // namespace fil
