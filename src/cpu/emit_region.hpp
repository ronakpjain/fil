#pragma once

#include "fil/cpu/native_jit.hpp"

namespace fil::cpu::detail {
constexpr std::uint32_t packedFetch(const JitBlockOp& op) noexcept {
    return op.pc | (op.size == 4U ? 1U : 0U);
}

// Both hosts retire the same paths. Only condition evaluation, LR storage
// and the actual transfers depend on host registers and flags.
inline void emitDirectExit(const JitBasicBlock& block, auto& assembler, auto retire, auto jump,
                           auto publish, auto writeLink, auto branchIfTaken) {
    const auto fallthrough = [&] {
        retire(block.seq_cycles);
        jump(block.fall_block, block.end_pc, true);
    };
    switch (block.end) {
    case JitBlockEnd::fallback:
        retire(block.seq_cycles);
        return publish(block.end_pc, NativeExitReason::fallback);
    case JitBlockEnd::fallthrough: return fallthrough();
    case JitBlockEnd::conditional: {
        const auto taken = assembler.makeLabel();
        branchIfTaken(block.ops.back().decoded, taken);
        fallthrough();
        assembler.bind(taken);
        break;
    }
    case JitBlockEnd::call: writeLink(block.end_pc | 1U); break;
    case JitBlockEnd::jump: break;
    case JitBlockEnd::indirect: return; // Handled by the host's register/stack transfer.
    }
    retire(block.taken_cycles);
    jump(block.target_block, block.target_pc, block.target_pc == block.end_pc);
}
} // namespace fil::cpu::detail
