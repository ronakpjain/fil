#pragma once

#include "fil/cpu/cortex_m4.hpp"

namespace fil::cpu::detail {

struct TransferAddress {
    std::uint32_t effective;
    std::uint32_t writeback;
};

[[nodiscard]] inline TransferAddress indexedAddress(const DecodedInstruction& op,
    const std::uint32_t base, const std::uint32_t offset) noexcept {
    const auto adjusted = op.add ? base + offset : base - offset;
    return {op.index ? adjusted : base, adjusted};
}

[[nodiscard]] inline std::uint32_t transferOffset(const CpuState& state,
                                                   const DecodedInstruction& op) noexcept {
    if (op.form != OperandForm::register_value) return op.imm;
    return shiftC(state.readRegister(op.rm), op.shift_type, op.shift_amount,
                  (state.xpsr & xpsr_c) != 0U).value;
}

[[nodiscard]] inline TransferAddress singleTransferAddress(const CpuState& state,
                                                           const DecodedInstruction& op) noexcept {
    const auto base = op.rn == 15U ? state.architecturalPcForRead() & ~3U
                                  : state.readRegister(op.rn);
    return indexedAddress(op, base, transferOffset(state, op));
}

[[nodiscard]] inline TransferAddress registerListAddress(const CpuState& state,
    const DecodedInstruction& op, const std::uint32_t words) noexcept {
    const auto base = state.readRegister(op.rn);
    const auto bytes = words * 4U;
    if (!op.add && op.index) return {base - bytes, base - bytes};
    return {base, base + bytes};
}

} // namespace fil::cpu::detail
