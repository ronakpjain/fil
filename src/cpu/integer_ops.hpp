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
    const std::int64_t value, const std::uint32_t bits
) noexcept {
    if (bits >= 32U) return static_cast<std::uint32_t>(value);
    const std::int64_t maximum = (std::int64_t{1} << (bits - 1U)) - 1;
    const std::int64_t minimum = -(std::int64_t{1} << (bits - 1U));
    if (value > maximum) return static_cast<std::uint32_t>(maximum);
    if (value < minimum) return static_cast<std::uint32_t>(minimum);
    return static_cast<std::uint32_t>(value);
}

[[nodiscard]] inline std::uint32_t unsignedSaturate(
    const std::int64_t value, const std::uint32_t bits
) noexcept {
    if (bits >= 32U) return static_cast<std::uint32_t>(value);
    const std::int64_t maximum = (std::int64_t{1} << bits) - 1;
    if (value < 0) return 0U;
    if (value > maximum) return static_cast<std::uint32_t>(maximum);
    return static_cast<std::uint32_t>(value);
}

inline void saturateRegister(CpuState& state, const DecodedInstruction& op) noexcept {
    const std::int64_t shifted = static_cast<std::int64_t>(
        static_cast<std::int32_t>(std::bit_cast<std::int32_t>(
            shiftC(state.readRegister(op.rn), op.shift_type, op.shift_amount,
                   carryFlag(state)).value)));
    if (op.kind == InstrKind::ssat) {
        state.writeRegister(op.rd, signedSaturate(shifted, op.imm));
    } else {
        state.writeRegister(op.rd, unsignedSaturate(shifted, op.imm));
    }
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
        const bool subtract_top = op.kind == InstrKind::sasx || op.kind == InstrKind::uasx;
        if (unsigned_exchange) {
            const std::uint32_t top_left = (left >> 16U) & 0xffffU;
            const std::uint32_t bottom_right = right & 0xffffU;
            const std::uint32_t bottom_left = left & 0xffffU;
            const std::uint32_t top_right = (right >> 16U) & 0xffffU;
            const std::uint32_t top = subtract_top
                ? top_left - bottom_right : top_left + bottom_right;
            const std::uint32_t bottom = subtract_top
                ? bottom_left + top_right : bottom_left - top_right;
            state.writeRegister(op.rd, (top << 16U) | (bottom & 0xffffU));
            setGeHalfwordPair(state, 0U, bottom <= 0xffffU);
            setGeHalfwordPair(state, 1U, top <= 0xffffU);
        } else {
            const std::int32_t top = static_cast<std::int32_t>(left) >> 16;
            const std::int32_t bottom = static_cast<std::int32_t>(left << 16) >> 16;
            const std::int32_t right_top = static_cast<std::int32_t>(right) >> 16;
            const std::int32_t right_bottom =
                static_cast<std::int32_t>(right << 16) >> 16;
            const std::int32_t top_result = subtract_top
                ? top - right_bottom : top + right_bottom;
            const std::int32_t bottom_result = subtract_top
                ? bottom + right_top : bottom - right_top;
            state.writeRegister(op.rd,
                (static_cast<std::uint32_t>(top_result) << 16U)
                | (static_cast<std::uint32_t>(bottom_result) & 0xffffU));
            setGeHalfwordPair(state, 0U, bottom_result >= 0);
            setGeHalfwordPair(state, 1U, top_result >= 0);
        }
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
                setGeLane(state, lane, (result & 0xffffff00U) == 0U);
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
            setGeHalfwordPair(state, lane, (result & 0xffff0000U) == 0U);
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
    const auto saturate = [](const std::int64_t value) {
        return static_cast<std::uint32_t>(value > std::numeric_limits<std::int32_t>::max()
            ? std::numeric_limits<std::int32_t>::max()
            : value < std::numeric_limits<std::int32_t>::min()
                ? std::numeric_limits<std::int32_t>::min() : value);
    };
    const std::int64_t rn = std::bit_cast<std::int32_t>(state.readRegister(op.rn));
    const std::int64_t rm = std::bit_cast<std::int32_t>(state.readRegister(op.rm));
    std::int64_t value = 0;
    switch (op.kind) {
    case InstrKind::qadd: value = rm + rn; break;
    case InstrKind::qsub: value = rm - rn; break;
    case InstrKind::qdadd:
        value = static_cast<std::int32_t>(saturate(2 * rm)) + rn;
        break;
    case InstrKind::qdsub:
        value = rn - static_cast<std::int32_t>(saturate(2 * rm));
        break;
    default: return;
    }
    const std::uint32_t result = saturate(value);
    if (result != static_cast<std::uint32_t>(value)) state.xpsr |= xpsr_q;
    state.writeRegister(op.rd, result);
}

[[nodiscard]] inline std::uint32_t reverseBits(const std::uint32_t value) noexcept {
    std::uint32_t result = 0U;
    for (std::uint32_t bit = 0; bit < 32U; ++bit) {
        result |= ((value >> bit) & 1U) << (31U - bit);
    }
    return result;
}


} // namespace fil::cpu::detail
