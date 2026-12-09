#include "fil/common/format.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdint>
#include <ostream>
#include <system_error>

namespace fil {
namespace {

/// Lowercase hexadecimal digits shared by the byte and escape formatters.
constexpr char kHexDigits[] = "0123456789abcdef";

} // namespace

std::string hexValue(
    const std::uint64_t value,
    const std::uint32_t minimum_digits
) {
    std::array<char, 16> digits{};
    const auto [end, error] = std::to_chars(
        digits.data(), digits.data() + digits.size(), value, 16
    );
    if (error != std::errc{}) return "0x0";

    const std::size_t digit_count = static_cast<std::size_t>(end - digits.data());
    const std::size_t width = std::min<std::size_t>(minimum_digits, digits.size());
    std::string result;
    result.reserve(2U + std::max(width, digit_count));
    result = "0x";
    if (width > digit_count) result.append(width - digit_count, '0');
    result.append(digits.data(), digit_count);
    return result;
}

std::string hex32(const std::uint32_t value) {
    return hexValue(value, 8U);
}

void writeJsonEscaped(std::ostream& output, const std::string_view text) {
    for (const char value : text) {
        const auto byte = static_cast<std::uint8_t>(value);
        switch (byte) {
        case '"': output << "\\\""; break;
        case '\\': output << "\\\\"; break;
        case '\b': output << "\\b"; break;
        case '\f': output << "\\f"; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default:
            if (byte < 0x20U) {
                // Fixed-width \u00NN form; no stream flags or padding involved.
                output.put('\\');
                output.put('u');
                output.put('0');
                output.put('0');
                output.put(kHexDigits[byte >> 4U]);
                output.put(kHexDigits[byte & 0x0fU]);
            } else {
                output.put(static_cast<char>(byte));
            }
            break;
        }
    }
}

std::string bytesToHex(const std::span<const std::uint8_t> bytes) {
    std::string result;
    result.reserve(bytes.size() * 2U);
    for (const std::uint8_t byte : bytes) {
        result.push_back(kHexDigits[byte >> 4U]);
        result.push_back(kHexDigits[byte & 0x0fU]);
    }
    return result;
}

} // namespace fil
