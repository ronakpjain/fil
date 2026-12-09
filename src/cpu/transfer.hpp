#pragma once

#include "integer_ops.hpp"

namespace fil::cpu::detail {

struct ScalarTransfer {
    std::uint8_t width{0U};
    bool load{true};
    bool sign_extend{false};
};

[[nodiscard]] constexpr ScalarTransfer scalarTransfer(const InstrKind kind) noexcept {
    switch (kind) {
    case InstrKind::ldr:   return {4U, true, false};
    case InstrKind::ldrh:  return {2U, true, false};
    case InstrKind::ldrsh: return {2U, true, true};
    case InstrKind::ldrb:  return {1U, true, false};
    case InstrKind::ldrsb: return {1U, true, true};
    case InstrKind::str:   return {4U, false, false};
    case InstrKind::strh:  return {2U, false, false};
    case InstrKind::strb:  return {1U, false, false};
    default:              return {};
    }
}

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
    return shiftedRegister(state, op).value;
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
