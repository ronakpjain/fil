#pragma once

/** @file format.hpp
 *  @brief Stable formatting helpers shared by diagnostics and traces.
 */

#include <cstdint>
#include <iosfwd>
#include <span>
#include <string>
#include <string_view>

namespace fil {

/** @brief Formats an unsigned value as lowercase hexadecimal with a `0x` prefix. */
[[nodiscard]] std::string hexValue(
    std::uint64_t value,
    std::uint32_t minimum_digits = 0U
);

/** @brief Formats a 32-bit target value as eight lowercase hexadecimal digits. */
[[nodiscard]] std::string hex32(std::uint32_t value);

/**
 * @brief Writes `text` with JSON string escaping but without surrounding quotes.
 * @details Escapes quote, backslash, and ASCII control bytes; the caller supplies quotes.
 */
void writeJsonEscaped(std::ostream& output, std::string_view text);

/** @brief Encodes bytes as stable lowercase hexadecimal without separators. */
[[nodiscard]] std::string bytesToHex(std::span<const std::uint8_t> bytes);

} // namespace fil
