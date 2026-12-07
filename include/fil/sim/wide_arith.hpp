#pragma once

/** @file wide_arith.hpp
 *  @brief Exact 128-bit multiply/divide from 64-bit halves (portable ISO C++).
 *
 *  The timer models convert between counter ticks and nanoseconds with
 *  products like ticks * 1'000'000'000 that overflow 64 bits, so this code
 *  historically used unsigned __int128. That extension is rejected by GCC's
 *  -Wpedantic while Clang accepts it silently, so the two compilers could
 *  never report the same diagnostics under -Werror. These helpers compute
 *  bit-identical results with only standard 64-bit operations, keeping both
 *  compilers warning-free alike.
 */

#include <cstdint>

namespace fil::sim {

/** @brief Unsigned 128-bit product split into halves (high * 2^64 + low). */
struct WideProduct {
    std::uint64_t high;
    std::uint64_t low;
};

/** @brief Quotient and remainder of a 128-bit dividend.
 *
 *  high is nonzero exactly when the true quotient does not fit in 64 bits;
 *  callers saturate on that condition. rem is always the exact remainder.
 */
struct WideQuotient {
    std::uint64_t high;
    std::uint64_t low;
    std::uint64_t rem;
};

/** @brief Exact a * b as (high:low). Schoolbook 32-bit limbs; every partial
 *  product fits in 64 bits and the final recombination wraps mod 2^64 to
 *  the true high word (a * b < 2^128, so no information is lost).
 */
[[nodiscard]] constexpr WideProduct wideMultiply(
    const std::uint64_t a,
    const std::uint64_t b
) noexcept {
    constexpr std::uint64_t limb_mask = 0xffffffffULL;
    const std::uint64_t a_lo = a & limb_mask;
    const std::uint64_t a_hi = a >> 32U;
    const std::uint64_t b_lo = b & limb_mask;
    const std::uint64_t b_hi = b >> 32U;
    const std::uint64_t p0 = a_lo * b_lo;
    const std::uint64_t p1 = a_lo * b_hi;
    const std::uint64_t p2 = a_hi * b_lo;
    const std::uint64_t p3 = a_hi * b_hi;
    const std::uint64_t mid = p1 + p2;
    const std::uint64_t carry_mid = (mid < p1) ? 1U : 0U;
    const std::uint64_t low = p0 + (mid << 32U);
    const std::uint64_t carry_low = (low < p0) ? 1U : 0U;
    const std::uint64_t high =
        p3 + (mid >> 32U) + (carry_mid << 32U) + carry_low;
    return {high, low};
}

/** @brief Exact (high:low) / divisor with divisor > 0.
 *
 *  Bit-at-a-time long division, MSB first. The remainder stays below the
 *  divisor, and divisors below 2^63 keep every intermediate (rem * 2 + bit)
 *  inside 64 bits. A divisor of exactly 2^63 is an exact shift. Divisors
 *  above 2^63 cannot be a clock rate or counter divisor (that would be a
 *  sub-attosecond period); they saturate the quotient instead of widening
 *  beyond 64-bit operations.
 */
[[nodiscard]] constexpr WideQuotient wideDivide(
    const WideProduct value,
    const std::uint64_t divisor
) noexcept {
    constexpr std::uint64_t two_to_63 = std::uint64_t{1} << 63U;
    constexpr std::uint64_t all_ones = ~std::uint64_t{0};
    if (divisor == 0U) return {all_ones, all_ones, 0U}; // Unreachable contract.
    if (divisor == 1U) return {value.high, value.low, 0U};
    if (divisor == two_to_63) {
        return {value.high >> 63U,
                (value.high << 1U) | (value.low >> 63U),
                value.low & (two_to_63 - 1U)};
    }
    if (divisor > two_to_63) return {all_ones, all_ones, 0U}; // Non-physical.
    std::uint64_t rem = 0U;
    std::uint64_t quot_high = 0U;
    std::uint64_t quot_low = 0U;
    for (std::uint64_t i = 128U; i-- > 0U;) {
        const std::uint64_t bit =
            (i >= 64U) ? ((value.high >> (i - 64U)) & 1U) : ((value.low >> i) & 1U);
        const std::uint64_t cur = rem * 2U + bit;
        const std::uint64_t take = (cur >= divisor) ? 1U : 0U;
        rem = cur - take * divisor;
        const std::uint64_t shifted_out = quot_low >> 63U;
        quot_low = quot_low * 2U + take;
        quot_high = quot_high * 2U + shifted_out;
    }
    return {quot_high, quot_low, rem};
}

/** @brief Exact (a * b) / divisor with divisor > 0; see wideDivide. */
[[nodiscard]] constexpr WideQuotient wideMulDiv(
    const std::uint64_t a,
    const std::uint64_t b,
    const std::uint64_t divisor
) noexcept {
    return wideDivide(wideMultiply(a, b), divisor);
}

} // namespace fil::sim
