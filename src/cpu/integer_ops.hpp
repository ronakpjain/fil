#pragma once

#include "fil/cpu/cortex_m4.hpp"

#include <bit>
#include <limits>

namespace fil::cpu::detail {

[[nodiscard]] inline bool carryFlag(const CpuState& state) noexcept {
    return (state.xpsr & xpsr_c) != 0U;
}

inline void setNz(CpuState& state, const std::uint32_t value) noexcept {
    state.xpsr = (state.xpsr & ~(xpsr_n | xpsr_z))
        | (value & xpsr_n) | (value == 0U ? xpsr_z : 0U);
}

inline void setNzc(CpuState& state, const std::uint32_t value, const bool carry) noexcept {
    state.xpsr = (state.xpsr & ~(xpsr_n | xpsr_z | xpsr_c))
        | (value & xpsr_n) | (value == 0U ? xpsr_z : 0U) | (carry ? xpsr_c : 0U);
}

[[nodiscard]] inline ShiftResult shiftedRegister(const CpuState& state,
    const DecodedInstruction& op) noexcept {
    return shiftC(state.readRegister(op.rm), op.shift_type, op.shift_amount, carryFlag(state));
}

[[nodiscard]] inline ShiftResult shiftInstruction(const CpuState& state,
    const DecodedInstruction& op) noexcept {
    if (op.form == OperandForm::immediate) return shiftedRegister(state, op);
    return shiftC(state.readRegister(op.rn), op.shift_type, state.readRegister(op.rm) & 0xffU,
                  carryFlag(state));
}

[[nodiscard]] constexpr std::uint32_t logicResult(const InstrKind kind,
    const std::uint32_t left, const std::uint32_t right) noexcept {
    switch (kind) {
    case InstrKind::and_: return left & right;
    case InstrKind::orr: return left | right;
    case InstrKind::eor: return left ^ right;
    case InstrKind::bic: return left & ~right;
    case InstrKind::mvn: return ~right;
    case InstrKind::orn: return left | ~right;
    default: return 0U;
    }
}

inline void multiplyAccumulate(CpuState& state, const DecodedInstruction& op) noexcept {
    const auto product = state.readRegister(op.rn) * state.readRegister(op.rm);
    const auto addend = state.readRegister(op.ra);
    state.writeRegister(op.rd, op.kind == InstrKind::mla ? product + addend : addend - product);
}

inline void multiplyWide(CpuState& state, const DecodedInstruction& op, const bool signed_op) noexcept {
    const auto left = state.readRegister(op.rn);
    const auto right = state.readRegister(op.rm);
    const auto product = signed_op
        ? static_cast<std::uint64_t>(static_cast<std::int64_t>(std::bit_cast<std::int32_t>(left))
            * std::bit_cast<std::int32_t>(right))
        : static_cast<std::uint64_t>(left) * right;
    state.writeRegister(op.rd, static_cast<std::uint32_t>(product));
    state.writeRegister(op.ra, static_cast<std::uint32_t>(product >> 32U));
}

inline void divide(CpuState& state, const DecodedInstruction& op, const bool signed_op) noexcept {
    const auto divisor = state.readRegister(op.rm);
    std::uint32_t quotient = 0U;
    if (divisor != 0U) {
        const auto dividend = state.readRegister(op.rn);
        if (signed_op) {
            const auto left = std::bit_cast<std::int32_t>(dividend);
            const auto right = std::bit_cast<std::int32_t>(divisor);
            // Cortex-M4 wraps INT_MIN / -1; C++ signed division would be undefined.
            quotient = left == std::numeric_limits<std::int32_t>::min() && right == -1
                ? dividend : static_cast<std::uint32_t>(left / right);
        } else {
            quotient = dividend / divisor;
        }
    }
    state.writeRegister(op.rd, quotient);
}

inline void addPackedBytes(CpuState& state, const DecodedInstruction& op) noexcept {
    const auto left = state.readRegister(op.rn);
    const auto right = state.readRegister(op.rm);
    std::uint32_t value = 0U;
    std::uint32_t ge = 0U;
    for (std::uint32_t lane = 0; lane < 4U; ++lane) {
        const auto shift = lane * 8U;
        const auto sum = ((left >> shift) & 0xffU) + ((right >> shift) & 0xffU);
        value |= (sum & 0xffU) << shift;
        if (sum >= 0x100U) ge |= 1U << (16U + lane);
    }
    state.writeRegister(op.rd, value);
    state.xpsr = (state.xpsr & ~xpsr_ge_mask) | ge;
}

inline void selectPackedBytes(CpuState& state, const DecodedInstruction& op) noexcept {
    const auto left = state.readRegister(op.rn);
    const auto right = state.readRegister(op.rm);
    std::uint32_t value = 0U;
    for (std::uint32_t lane = 0; lane < 4U; ++lane) {
        const auto shift = lane * 8U;
        const bool use_left = (state.xpsr & (1U << (16U + lane))) != 0U;
        value |= ((use_left ? left : right) >> shift & 0xffU) << shift;
    }
    state.writeRegister(op.rd, value);
}

inline void reverseRegister(CpuState& state, const DecodedInstruction& op) noexcept {
    const auto source = state.readRegister(op.rm);
    std::uint32_t value = source;
    if (op.kind == InstrKind::rev) {
        value = ((source & 0x000000ffU) << 24U) | ((source & 0x0000ff00U) << 8U)
            | ((source & 0x00ff0000U) >> 8U) | ((source & 0xff000000U) >> 24U);
    } else if (op.kind == InstrKind::rev16) {
        value = ((source & 0x00ff00ffU) << 8U) | ((source & 0xff00ff00U) >> 8U);
    } else {
        value = ((source & 0xffU) << 8U) | ((source >> 8U) & 0xffU);
        if ((value & 0x8000U) != 0U) value |= 0xffff0000U;
    }
    state.writeRegister(op.rd, value);
}

inline void extendRegister(CpuState& state, const DecodedInstruction& op) noexcept {
    const auto rotated = std::rotr(
        state.readRegister(op.rm), static_cast<std::int32_t>(op.shift_amount));
    const bool byte = op.kind == InstrKind::uxtb || op.kind == InstrKind::sxtb;
    const bool signed_extend = op.kind == InstrKind::sxtb || op.kind == InstrKind::sxth;
    std::uint32_t value = byte ? rotated & 0xffU : rotated & 0xffffU;
    const std::uint32_t sign = byte ? 0x80U : 0x8000U;
    if (signed_extend && (value & sign) != 0U) {
        value |= byte ? 0xffffff00U : 0xffff0000U;
    }
    state.writeRegister(op.rd, value);
}

inline void clearBitfield(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t field_mask = op.imm == 32U
        ? 0xffffffffU : ((std::uint32_t{1} << op.imm) - 1U) << op.shift_amount;
    state.writeRegister(op.rd, state.readRegister(op.rd) & ~field_mask);
}

inline void extractBitfield(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t mask = op.imm == 32U
        ? 0xffffffffU : (std::uint32_t{1} << op.imm) - 1U;
    state.writeRegister(
        op.rd, (state.readRegister(op.rn) >> op.shift_amount) & mask);
}

inline void signExtractBitfield(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t shifted = state.readRegister(op.rn) >> op.shift_amount;
    const std::uint32_t mask = op.imm == 32U
        ? 0xffffffffU : (std::uint32_t{1} << op.imm) - 1U;
    std::uint32_t value = shifted & mask;
    if (op.imm < 32U && (value & (std::uint32_t{1} << (op.imm - 1U))) != 0U) {
        value |= ~mask;
    }
    state.writeRegister(op.rd, value);
}

inline void insertBitfield(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t field_mask = op.imm == 32U
        ? 0xffffffffU : ((std::uint32_t{1} << op.imm) - 1U) << op.shift_amount;
    const std::uint32_t source = state.readRegister(op.rn) << op.shift_amount;
    state.writeRegister(
        op.rd, (state.readRegister(op.rd) & ~field_mask) | (source & field_mask));
}

inline void multiplyLongAccumulate(
    CpuState& state, const DecodedInstruction& op, const bool signed_op
) noexcept {
    const auto left = state.readRegister(op.rn);
    const auto right = state.readRegister(op.rm);
    const auto product = signed_op
        ? static_cast<std::uint64_t>(static_cast<std::int64_t>(
            std::bit_cast<std::int32_t>(left)) * std::bit_cast<std::int32_t>(right))
        : static_cast<std::uint64_t>(left) * right;
    const std::uint64_t accumulator =
        (static_cast<std::uint64_t>(state.readRegister(op.ra)) << 32U)
        | state.readRegister(op.rd);
    const std::uint64_t sum = accumulator + product;
    state.writeRegister(op.rd, static_cast<std::uint32_t>(sum));
    state.writeRegister(op.ra, static_cast<std::uint32_t>(sum >> 32U));
}

[[nodiscard]] inline std::uint32_t signedSaturate(
    const std::int64_t value, const std::uint32_t bits, bool* saturated = nullptr
) noexcept {
    if (bits >= 32U) {
        if (saturated != nullptr) *saturated = false;
        return static_cast<std::uint32_t>(value);
    }
    const std::int64_t maximum = (std::int64_t{1} << (bits - 1U)) - 1;
    const std::int64_t minimum = -(std::int64_t{1} << (bits - 1U));
    if (value > maximum) {
        if (saturated != nullptr) *saturated = true;
        return static_cast<std::uint32_t>(maximum);
    }
    if (value < minimum) {
        if (saturated != nullptr) *saturated = true;
        return static_cast<std::uint32_t>(minimum);
    }
    if (saturated != nullptr) *saturated = false;
    return static_cast<std::uint32_t>(value);
}

[[nodiscard]] inline std::uint32_t unsignedSaturate(
    const std::int64_t value, const std::uint32_t bits, bool* saturated = nullptr
) noexcept {
    if (bits >= 32U) {
        if (saturated != nullptr) *saturated = false;
        return static_cast<std::uint32_t>(value);
    }
    const std::int64_t maximum = (std::int64_t{1} << bits) - 1;
    if (value < 0) {
        if (saturated != nullptr) *saturated = true;
        return 0U;
    }
    if (value > maximum) {
        if (saturated != nullptr) *saturated = true;
        return static_cast<std::uint32_t>(maximum);
    }
    if (saturated != nullptr) *saturated = false;
    return static_cast<std::uint32_t>(value);
}

inline void saturateRegister(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::int64_t shifted = static_cast<std::int64_t>(
        static_cast<std::int32_t>(std::bit_cast<std::int32_t>(
            shiftC(state.readRegister(op.rn), op.shift_type, op.shift_amount,
                   carryFlag(state)).value)));
    bool saturated = false;
    if (op.kind == InstrKind::ssat) {
        state.writeRegister(op.rd, signedSaturate(shifted, op.imm, &saturated));
    } else {
        state.writeRegister(op.rd, unsignedSaturate(shifted, op.imm, &saturated));
    }
    if (saturated) state.xpsr |= xpsr_q;
}

inline void saturateRegister16(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t source = state.readRegister(op.rn);
    bool saturated = false;
    const std::int64_t low = static_cast<std::int16_t>(source & 0xffffU);
    const std::int64_t high = static_cast<std::int16_t>((source >> 16U) & 0xffffU);
    std::uint32_t result = 0U;
    if (op.kind == InstrKind::ssat16) {
        result = signedSaturate(low, op.imm, &saturated);
        bool high_saturated = false;
        result |= signedSaturate(high, op.imm, &high_saturated) << 16U;
        saturated = saturated || high_saturated;
    } else {
        result = unsignedSaturate(low, op.imm, &saturated);
        bool high_saturated = false;
        result |= unsignedSaturate(high, op.imm, &high_saturated) << 16U;
        saturated = saturated || high_saturated;
    }
    state.writeRegister(op.rd, result);
    if (saturated) state.xpsr |= xpsr_q;
}

inline void packHalfwords(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t shifted = op.shift_amount == 32U
        ? static_cast<std::uint32_t>(
            static_cast<std::int32_t>(state.readRegister(op.rm)) >> 31)
        : static_cast<std::uint32_t>(shiftC(
            state.readRegister(op.rm), op.shift_type, op.shift_amount,
            carryFlag(state)).value);
    const std::uint32_t value = op.add
        ? (state.readRegister(op.rn) & 0xffff0000U) | (shifted & 0x0000ffffU)
        : (state.readRegister(op.rn) & 0x0000ffffU) | (shifted & 0xffff0000U);
    state.writeRegister(op.rd, value);
}

inline void setGeLane(CpuState& state, const std::uint32_t lane, const bool ge) noexcept {
    const std::uint32_t bit = 1U << (16U + lane);
    state.xpsr = ge ? (state.xpsr | bit) : (state.xpsr & ~bit);
}

inline void setGeHalfwordPair(
    CpuState& state, const std::uint32_t lane, const bool ge
) noexcept {
    setGeLane(state, lane * 2U, ge);
    setGeLane(state, lane * 2U + 1U, ge);
}

inline void parallelAddSubtract(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t left = state.readRegister(op.rn);
    const std::uint32_t right = state.readRegister(op.rm);
    const bool subtract = op.kind == InstrKind::ssub8
        || op.kind == InstrKind::ssub16 || op.kind == InstrKind::usub8
        || op.kind == InstrKind::usub16;
    const bool unsigned_op = op.kind == InstrKind::uadd16
        || op.kind == InstrKind::usub8 || op.kind == InstrKind::usub16;
    const bool exchange = op.kind == InstrKind::sasx || op.kind == InstrKind::ssax
        || op.kind == InstrKind::uasx || op.kind == InstrKind::usax;
    const bool halfword = op.kind == InstrKind::sadd16 || op.kind == InstrKind::ssub16
        || op.kind == InstrKind::uadd16 || op.kind == InstrKind::usub16 || exchange;

    if (exchange) {
        const bool unsigned_exchange = op.kind == InstrKind::uasx || op.kind == InstrKind::usax;
        const bool asx_form = op.kind == InstrKind::sasx || op.kind == InstrKind::uasx;
        std::uint32_t low_result = 0U;
        std::uint32_t high_result = 0U;
        bool low_ge = false;
        bool high_ge = false;
        if (unsigned_exchange) {
            const std::int64_t top_left = (left >> 16U) & 0xffffU;
            const std::int64_t bottom_left = left & 0xffffU;
            const std::int64_t top_right = (right >> 16U) & 0xffffU;
            const std::int64_t bottom_right = right & 0xffffU;
            // A7.7.166/199/203: ASX subtracts low and adds high; SAX adds low
            // and subtracts high. GE flags are duplicated per halfword.
            const std::int64_t low = asx_form
                ? bottom_left - top_right : bottom_left + top_right;
            const std::int64_t high = asx_form
                ? top_left + bottom_right : top_left - bottom_right;
            low_result = static_cast<std::uint32_t>(low) & 0xffffU;
            high_result = static_cast<std::uint32_t>(high) & 0xffffU;
            low_ge = asx_form ? (low >= 0) : (low >= 0x10000);
            high_ge = asx_form ? (high >= 0x10000) : (high >= 0);
        } else {
            const std::int32_t top_left = static_cast<std::int32_t>(left) >> 16;
            const std::int32_t bottom_left = static_cast<std::int32_t>(left << 16) >> 16;
            const std::int32_t top_right = static_cast<std::int32_t>(right) >> 16;
            const std::int32_t bottom_right = static_cast<std::int32_t>(right << 16) >> 16;
            const std::int32_t low = asx_form
                ? bottom_left - top_right : bottom_left + top_right;
            const std::int32_t high = asx_form
                ? top_left + bottom_right : top_left - bottom_right;
            low_result = static_cast<std::uint32_t>(low) & 0xffffU;
            high_result = static_cast<std::uint32_t>(high) & 0xffffU;
            low_ge = low >= 0;
            high_ge = high >= 0;
        }
        state.writeRegister(op.rd, (high_result << 16U) | low_result);
        setGeHalfwordPair(state, 0U, low_ge);
        setGeHalfwordPair(state, 1U, high_ge);
        return;
    }

    if (!halfword) {
        std::uint32_t value = 0U;
        for (std::uint32_t lane = 0; lane < 4U; ++lane) {
            const std::uint32_t shift = lane * 8U;
            const std::uint32_t a = (left >> shift) & 0xffU;
            const std::uint32_t b = (right >> shift) & 0xffU;
            if (unsigned_op) {
                const std::uint32_t result = subtract ? a - b : a + b;
                value |= (result & 0xffU) << shift;
                // A7.7.166/200: UADD GE means carry out; USUB GE means no borrow.
                setGeLane(state, lane, subtract
                    ? (result & 0xffffff00U) == 0U : result >= 0x100U);
            } else {
                const std::int32_t signed_a = static_cast<std::int8_t>(a);
                const std::int32_t signed_b = static_cast<std::int8_t>(b);
                const std::int32_t result = subtract
                    ? signed_a - signed_b : signed_a + signed_b;
                value |= (static_cast<std::uint32_t>(result) & 0xffU) << shift;
                // A7.7.122: GE[i] is set iff the full-precision signed sum >= 0.
                setGeLane(state, lane, result >= 0);
            }
        }
        state.writeRegister(op.rd, value);
        return;
    }

    std::uint32_t value = 0U;
    for (std::uint32_t lane = 0; lane < 2U; ++lane) {
        const std::uint32_t shift = lane * 16U;
        const std::uint32_t a = (left >> shift) & 0xffffU;
        const std::uint32_t b = (right >> shift) & 0xffffU;
        if (unsigned_op) {
            const std::uint32_t result = subtract ? a - b : a + b;
            value |= (result & 0xffffU) << shift;
            setGeHalfwordPair(state, lane, subtract
                ? (result & 0xffff0000U) == 0U : result >= 0x10000U);
        } else {
            const std::int32_t signed_a = static_cast<std::int16_t>(a);
            const std::int32_t signed_b = static_cast<std::int16_t>(b);
            const std::int32_t result = subtract
                ? signed_a - signed_b : signed_a + signed_b;
            value |= (static_cast<std::uint32_t>(result) & 0xffffU) << shift;
            setGeHalfwordPair(state, lane, result >= 0);
        }
    }
    state.writeRegister(op.rd, value);
}

[[nodiscard]] inline std::uint32_t sumAbsoluteDifferences(
    const std::uint32_t left, const std::uint32_t right
) noexcept {
    std::uint32_t sum = 0U;
    for (std::uint32_t lane = 0; lane < 4U; ++lane) {
        const std::uint32_t shift = lane * 8U;
        const auto a = static_cast<std::int32_t>((left >> shift) & 0xffU);
        const auto b = static_cast<std::int32_t>((right >> shift) & 0xffU);
        sum += static_cast<std::uint32_t>(a > b ? a - b : b - a);
    }
    return sum;
}

inline void saturatedAddSubtract(CpuState& state, const DecodedInstruction& op) noexcept {
    const auto saturate = [](const std::int64_t value, bool& saturated) {
        constexpr std::int64_t maximum = std::numeric_limits<std::int32_t>::max();
        constexpr std::int64_t minimum = std::numeric_limits<std::int32_t>::min();
        if (value > maximum) { saturated = true; return static_cast<std::int32_t>(maximum); }
        if (value < minimum) { saturated = true; return static_cast<std::int32_t>(minimum); }
        return static_cast<std::int32_t>(value);
    };
    const std::int64_t rn = std::bit_cast<std::int32_t>(state.readRegister(op.rn));
    const std::int64_t rm = std::bit_cast<std::int32_t>(state.readRegister(op.rm));
    bool saturated = false;
    std::int64_t value = 0;
    switch (op.kind) {
    case InstrKind::qadd: value = rm + rn; break;
    case InstrKind::qsub: value = rm - rn; break;
    case InstrKind::qdadd: {
        // A7.7.106: Rd = SignedSat(Rm + SignedSat(2 * Rn)).
        const std::int32_t doubled = saturate(2 * rn, saturated);
        value = rm + doubled;
        break;
    }
    case InstrKind::qdsub: {
        // A7.7.107: Rd = SignedSat(Rm - SignedSat(2 * Rn)).
        const std::int32_t doubled = saturate(2 * rn, saturated);
        value = rm - doubled;
        break;
    }
    default: return;
    }
    const std::uint32_t result = static_cast<std::uint32_t>(saturate(value, saturated));
    if (saturated) state.xpsr |= xpsr_q;
    state.writeRegister(op.rd, result);
}

inline void parallelSaturatingHalving(CpuState& state, const DecodedInstruction& op) noexcept {
    // imm = family * 6 + operation, where family is Q/SH/UQ/UH and operation
    // selects add8/add16/asx/sub8/sub16/sax. Per A7.7.102/103 and the
    // UQ/SH/UH sections, these forms do not update APSR.Q or APSR.GE.
    const std::uint32_t family = op.imm / 6U;
    const std::uint32_t operation = op.imm % 6U;
    const bool signed_op = family < 2U;
    const bool saturating = family == 0U || family == 2U;
    const bool halving = family == 1U || family == 3U;
    const bool add8 = operation == 0U;
    const bool add16 = operation == 1U;
    const bool asx = operation == 2U;
    const bool sub8 = operation == 3U;
    const bool sub16 = operation == 4U;
    const bool sax = operation == 5U;
    const std::uint32_t left = state.readRegister(op.rn);
    const std::uint32_t right = state.readRegister(op.rm);

    const auto combine = [&](const std::int64_t value, const std::uint32_t bits) -> std::uint32_t {
        if (halving) {
            return static_cast<std::uint32_t>(signed_op
                ? static_cast<std::uint64_t>(value >> 1)
                : (static_cast<std::uint64_t>(value) >> 1));
        }
        if (saturating) {
            return signed_op
                ? signedSaturate(value, bits)
                : unsignedSaturate(value, bits);
        }
        return static_cast<std::uint32_t>(value);
    };

    if (add8 || sub8) {
        std::uint32_t result = 0U;
        for (std::uint32_t lane = 0; lane < 4U; ++lane) {
            const std::uint32_t shift = lane * 8U;
            const std::int64_t a = signed_op
                ? static_cast<std::int8_t>((left >> shift) & 0xffU)
                : static_cast<std::int64_t>((left >> shift) & 0xffU);
            const std::int64_t b = signed_op
                ? static_cast<std::int8_t>((right >> shift) & 0xffU)
                : static_cast<std::int64_t>((right >> shift) & 0xffU);
            const std::int64_t value = add8 ? a + b : a - b;
            result |= (combine(value, 8U) & 0xffU) << shift;
        }
        state.writeRegister(op.rd, result);
    } else if (add16 || sub16) {
        std::uint32_t result = 0U;
        for (std::uint32_t lane = 0; lane < 2U; ++lane) {
            const std::uint32_t shift = lane * 16U;
            const std::int64_t a = signed_op
                ? static_cast<std::int16_t>((left >> shift) & 0xffffU)
                : static_cast<std::int64_t>((left >> shift) & 0xffffU);
            const std::int64_t b = signed_op
                ? static_cast<std::int16_t>((right >> shift) & 0xffffU)
                : static_cast<std::int64_t>((right >> shift) & 0xffffU);
            const std::int64_t value = add16 ? a + b : a - b;
            result |= (combine(value, 16U) & 0xffffU) << shift;
        }
        state.writeRegister(op.rd, result);
    } else if (asx || sax) {
        const std::int64_t top_left = signed_op
            ? static_cast<std::int16_t>(left >> 16U)
            : static_cast<std::int64_t>(left >> 16U);
        const std::int64_t bottom_left = signed_op
            ? static_cast<std::int16_t>(left & 0xffffU)
            : static_cast<std::int64_t>(left & 0xffffU);
        const std::int64_t top_right = signed_op
            ? static_cast<std::int16_t>(right >> 16U)
            : static_cast<std::int64_t>(right >> 16U);
        const std::int64_t bottom_right = signed_op
            ? static_cast<std::int16_t>(right & 0xffffU)
            : static_cast<std::int64_t>(right & 0xffffU);
        const std::int64_t top = asx
            ? top_left + bottom_right : top_left - bottom_right;
        const std::int64_t bottom = asx
            ? bottom_left - top_right : bottom_left + top_right;
        const std::uint32_t result = ((combine(top, 16U) & 0xffffU) << 16U)
            | (combine(bottom, 16U) & 0xffffU);
        state.writeRegister(op.rd, result);
    }
}

[[nodiscard]] inline std::int64_t halfword(const std::uint32_t value, const bool high) noexcept {
    return high ? static_cast<std::int16_t>(value >> 16U)
                : static_cast<std::int16_t>(value & 0xffffU);
}

inline void dspMultiply(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t rn_word = state.readRegister(op.rn);
    std::uint32_t rm_word = state.readRegister(op.rm);
    const std::int64_t rn = std::bit_cast<std::int32_t>(rn_word);
    const std::int64_t rm = std::bit_cast<std::int32_t>(rm_word);
    const std::uint32_t operation = op.imm;
    std::uint32_t result = 0U;

    if (operation <= 3U || (operation >= 4U && operation <= 7U)) {
        const bool multiply_only = operation >= 4U;
        const std::uint32_t select = multiply_only ? operation - 4U : operation;
        const bool x = (select >> 1U) != 0U;
        const bool y = (select & 1U) != 0U;
        const std::int64_t product = halfword(rn_word, x) * halfword(rm_word, y);
        if (multiply_only) {
            result = static_cast<std::uint32_t>(product);
        } else {
            const std::int64_t sum = static_cast<std::int64_t>(
                std::bit_cast<std::int32_t>(state.readRegister(op.ra))) + product;
            result = static_cast<std::uint32_t>(sum);
            // A7.7.136: Q is set if the 32-bit accumulate addition overflows.
            if (sum != static_cast<std::int64_t>(
                    std::bit_cast<std::int32_t>(result))) {
                state.xpsr |= xpsr_q;
            }
        }
    } else if (operation == 8U || operation == 9U) {
        const std::int64_t product = rn * halfword(rm_word, operation == 9U);
        const std::int64_t sum = (static_cast<std::int64_t>(
            std::bit_cast<std::int32_t>(state.readRegister(op.ra))) << 16U) + product;
        result = static_cast<std::uint32_t>(sum >> 16U);
        // A7.7.141: Q is set if the 48-bit accumulate result overflows.
        if ((sum >> 16U) != static_cast<std::int64_t>(
                std::bit_cast<std::int32_t>(result))) {
            state.xpsr |= xpsr_q;
        }
    } else if (operation == 10U || operation == 11U) {
        const std::int64_t product = rn * halfword(rm_word, operation == 11U);
        result = static_cast<std::uint32_t>(product >> 16U);
    } else if (operation >= 12U && operation <= 19U) {
        const bool multiply_only = (operation >= 14U && operation <= 15U)
            || operation >= 18U;
        const bool subtract = operation >= 16U;
        const bool exchange = (operation & 1U) != 0U;
        const std::uint32_t swapped = exchange
            ? (rm_word << 16U) | (rm_word >> 16U) : rm_word;
        const std::int64_t low_product = halfword(rn_word, false) * halfword(swapped, false);
        const std::int64_t high_product = halfword(rn_word, true) * halfword(swapped, true);
        const std::int64_t value = subtract
            ? low_product - high_product : low_product + high_product;
        const std::int64_t wide = value + (multiply_only ? 0
            : static_cast<std::int64_t>(
                std::bit_cast<std::int32_t>(state.readRegister(op.ra))));
        result = static_cast<std::uint32_t>(wide);
        // A7.7.135/140 and the SMUAD/SMUSD aliases: Q is set when the
        // 32-bit accumulation overflows.
        if (wide != static_cast<std::int64_t>(
                std::bit_cast<std::int32_t>(result))) {
            state.xpsr |= xpsr_q;
        }
    } else if (operation >= 20U && operation <= 25U) {
        const bool subtract = operation >= 24U;
        const bool rounding = (operation & 1U) != 0U;
        std::int64_t addend = op.ra == 15U ? 0
            : static_cast<std::int64_t>(
                std::bit_cast<std::int32_t>(state.readRegister(op.ra))) << 32U;
        const std::int64_t product = rn * rm;
        std::int64_t sum = subtract ? addend - product : addend + product;
        if (rounding) sum += std::int64_t{1} << 31U;
        result = static_cast<std::uint32_t>(sum >> 32U);
    }
    state.writeRegister(op.rd, result);
}

inline void dspLongMultiply(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t rn_word = state.readRegister(op.rn);
    const std::uint32_t rm_word = state.readRegister(op.rm);
    const std::uint64_t accumulator =
        (static_cast<std::uint64_t>(state.readRegister(op.ra)) << 32U)
        | state.readRegister(op.rd);
    std::int64_t value = 0;
    if (op.imm <= 3U) {
        const bool x = (op.imm >> 1U) != 0U;
        const bool y = (op.imm & 1U) != 0U;
        value = halfword(rn_word, x) * halfword(rm_word, y);
    } else {
        const bool subtract = op.imm >= 6U;
        const bool exchange = (op.imm & 1U) != 0U;
        const std::uint32_t swapped = exchange
            ? (rm_word << 16U) | (rm_word >> 16U) : rm_word;
        const std::int64_t low_product = halfword(rn_word, false) * halfword(swapped, false);
        const std::int64_t high_product = halfword(rn_word, true) * halfword(swapped, true);
        value = subtract ? low_product - high_product : low_product + high_product;
    }
    const std::uint64_t sum = accumulator + static_cast<std::uint64_t>(value);
    state.writeRegister(op.rd, static_cast<std::uint32_t>(sum));
    state.writeRegister(op.ra, static_cast<std::uint32_t>(sum >> 32U));
}

inline void extendAccumulate(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::uint32_t rotated = std::rotr(
        state.readRegister(op.rm), static_cast<std::int32_t>(op.shift_amount));
    const std::uint32_t addend = op.rn == 15U ? 0U : state.readRegister(op.rn);
    if (op.imm == 2U || op.imm == 3U) {
        const bool signed_extend = op.imm == 2U;
        std::uint32_t low = rotated & 0xffU;
        std::uint32_t high = (rotated >> 16U) & 0xffU;
        if (signed_extend) {
            if ((low & 0x80U) != 0U) low |= 0xffffff00U;
            if ((high & 0x80U) != 0U) high |= 0xffffff00U;
        }
        const std::uint32_t packed = (low & 0xffffU) | (high << 16U);
        state.writeRegister(op.rd, addend + packed);
        return;
    }
    const bool byte = op.imm == 4U || op.imm == 5U;
    const bool signed_extend = op.imm == 0U || op.imm == 4U;
    std::uint32_t value = byte ? rotated & 0xffU : rotated & 0xffffU;
    if (signed_extend) {
        const std::uint32_t sign = byte ? 0x80U : 0x8000U;
        if ((value & sign) != 0U) value |= byte ? 0xffffff00U : 0xffff0000U;
    }
    state.writeRegister(op.rd, addend + value);
}

[[nodiscard]] inline std::uint32_t reverseBits(const std::uint32_t value) noexcept {    std::uint32_t result = 0U;
    for (std::uint32_t bit = 0; bit < 32U; ++bit) {
        result |= ((value >> bit) & 1U) << (31U - bit);
    }
    return result;
}


} // namespace fil::cpu::detail
