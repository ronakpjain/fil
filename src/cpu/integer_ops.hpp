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

} // namespace fil::cpu::detail
