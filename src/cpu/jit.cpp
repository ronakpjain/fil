#include "fil/cpu/jit.hpp"

#include "instruction_info.hpp"

#include <algorithm>
#include <cstdint>

namespace fil::cpu {

JitBoundary classifyJitBoundary(const DecodedInstruction& instruction) noexcept {
    using detail::InstructionRole;
    switch (detail::instructionInfo(instruction.kind).role) {
    case InstructionRole::pc_destination:
        return instruction.rd == 15U ? JitBoundary::control_flow : JitBoundary::none;
    case InstructionRole::integer:
        return JitBoundary::none;
    case InstructionRole::load_list:
        if ((instruction.register_list & 0x8000U) != 0U) return JitBoundary::control_flow;
        [[fallthrough]];
    case InstructionRole::transfer:
        // Loads/stores run inside a block with a pre-instruction checkpoint:
        // backed RAM stays in the block, MMIO trapping aborts precisely.
        // PC-writing forms terminate the block as control flow.
        return instruction.rd == 15U ? JitBoundary::control_flow : JitBoundary::memory_may_trap;
    case InstructionRole::branch:
        return JitBoundary::control_flow;
    case InstructionRole::system:
        return JitBoundary::exception_or_system;
    case InstructionRole::fp_register:
    case InstructionRole::fp_status:
        return JitBoundary::floating_point;
    case InstructionRole::unsupported:
        return JitBoundary::unsupported;
    }
    return JitBoundary::unsupported;
}

JitBlockPlan planJitBlock(
    const std::span<const DecodedInstruction> instructions,
    const std::size_t maximum_instructions
) noexcept {
    JitBlockPlan plan;
    const std::size_t limit = std::min(instructions.size(), maximum_instructions);
    while (plan.translated_instructions < limit) {
        const JitBoundary boundary = classifyJitBoundary(
            instructions[plan.translated_instructions]
        );
        if (boundary == JitBoundary::control_flow) {
            // Terminating branch is included, then the block ends.
            ++plan.translated_instructions;
            plan.ends_with_branch = true;
            plan.boundary = JitBoundary::control_flow;
            return plan;
        }
        if (boundary == JitBoundary::memory_may_trap
            || boundary == JitBoundary::none) {
            ++plan.translated_instructions;
            continue;
        }
        plan.boundary = boundary;
        return plan;
    }
    return plan;
}

} // namespace fil::cpu
