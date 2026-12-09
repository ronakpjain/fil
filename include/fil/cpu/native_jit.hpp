#pragma once

/** @file native_jit.hpp
 *  @brief Unified basic-block/region native JIT for Cortex-M4 Thumb execution.
 *
 *  Compiles reachable Thumb-16/32 basic blocks directly to host machine code
 *  (AArch64 or x86-64) with compile-time flash fetch-stall and pipeline cycle
 *  accounting, direct bounds-checked SRAM/Flash/CCM access, O(1) pure-idle
 *  self-loop retirement, and exact architectural fallback for unsupported ops,
 *  MMIO, faults, and partial budget cuts.
 */

#include "fil/cpu/instruction.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace fil::mem {
class MemoryBus;
}

namespace fil::cpu {

struct CpuState;

/** @brief Reason a native JIT invocation returned control to the caller. */
enum class NativeExitReason : std::uint8_t {
    budget = 0U,      ///< Instruction or cycle budget exhausted before the next block.
    fallback = 1U,    ///< Unsupported instruction, MMIO, IT block, fault, or EXC_RETURN.
    uncompiled = 2U,  ///< Branched to a valid code address not yet compiled.
    invalid = 3U,     ///< Entry CPU state cannot run natively (halted, IT, pending, odd PC).
};

/** @brief Runtime context shared between C++ and generated native code. */
struct NativeRunContext {
    CpuState* cpu{nullptr};
    const std::uint8_t* flash_bytes{nullptr};
    std::uint32_t flash_base{0U};
    std::uint32_t flash_size{0U};
    std::uint8_t* sram_bytes{nullptr};
    std::uint32_t sram_base{0U};
    std::uint32_t sram_size{0U};
    std::uint8_t* ccm_bytes{nullptr};
    std::uint32_t ccm_base{0U};
    std::uint32_t ccm_size{0U};
    void* const* dispatch_table{nullptr};
    std::uint32_t code_base{0U};
    std::uint32_t code_size{0U};
    std::uint64_t instruction_budget{0U};
    std::uint64_t cycle_budget{0U};
    std::uint64_t retired_instructions{0U};
    std::uint64_t retired_cycles{0U};
    std::uint32_t next_pc{0U};
    std::uint32_t last_instr_addr{0U};
    std::uint32_t last_fetch_end{0U};
    std::uint8_t entry_sequential{0U};
    std::uint8_t sp_dirty{0U};
    std::uint8_t exit_reason{0U};
    std::uint8_t reserved{0U};
};

/** @brief Summary of one bounded native JIT execution call. */
struct NativeRunResult {
    NativeExitReason reason{NativeExitReason::invalid};
    std::uint64_t instructions{0U};
    std::uint64_t cycles{0U};
    std::uint32_t last_instr_addr{0U};
    std::uint32_t last_fetch_end{0U};
    bool retired_any{false};
};

/** @brief Basic JIT diagnostic counters. */
struct NativeJitStats {
    std::uint64_t compilations{0U};
    std::uint64_t executions{0U};
    std::uint64_t instructions{0U};
    std::uint64_t folded_idle_instructions{0U};
    std::uint64_t bytes_emitted{0U};
};

/** @brief One decoded Thumb instruction inside a compiled basic block. */
struct JitBlockOp {
    DecodedInstruction decoded{};
    std::uint32_t pc{0U};
    std::uint8_t size{2U};
    std::uint16_t base_cycles{1U};
    std::uint16_t taken_penalty{0U};
    bool is_literal_load{false};
    std::uint32_t literal_value{0U};
};

/** @brief Control-flow kind at the end of a basic block. */
enum class JitBlockEnd : std::uint8_t {
    fallthrough,  ///< Falls through to next_pc (or fallback stub).
    jump,         ///< Unconditional direct branch to target_pc.
    conditional,  ///< Conditional branch (b.cond / cbz / cbnz) to target_pc or next_pc.
    call,         ///< Direct BL to target_pc with LR = next_pc | 1.
    indirect,     ///< BX / BLX / POP PC indirect dispatch.
    fallback,     ///< Block ends at an unsupported instruction at next_pc.
};

/** @brief One straight-line Thumb basic block in a compiled region. */
struct JitBasicBlock {
    std::uint32_t start_pc{0U};
    std::uint32_t end_pc{0U};
    std::uint32_t target_pc{0U};
    std::vector<JitBlockOp> ops;
    JitBlockEnd end{JitBlockEnd::fallback};
    std::uint32_t seq_cycles{0U};    ///< Total cycles if entered sequentially and not taken.
    std::uint32_t taken_cycles{0U};  ///< Total cycles if entered sequentially and taken.
    std::int32_t target_block{-1};   ///< Region block index for target_pc (-1 = external).
    std::int32_t fall_block{-1};     ///< Region block index for end_pc (-1 = external).
    bool pure_idle_loop{false};      ///< True for effect-free self-loop (nop/wfi/barriers + b).
};

/** @brief Unified native JIT compiler and execution cache. */
class NativeJit {
public:
    NativeJit();
    ~NativeJit();
    NativeJit(const NativeJit&) = delete;
    NativeJit& operator=(const NativeJit&) = delete;

    /** @brief True when the host architecture has a native code emitter. */
    [[nodiscard]] static bool hostSupported() noexcept;

    /** @brief True when `op` has a form eligible for native compilation on at least one backend. */
    [[nodiscard]] static bool supportsInstruction(const DecodedInstruction& op) noexcept;

    /** @brief Discards all compiled regions (e.g. after reset or flash write). */
    void invalidate() noexcept;

    /**
     * @brief Executes compiled native code from `cpu.r[15]` within budgets.
     *
     * Lazily compiles reachable blocks from Flash for the current
     * `(exec_generation, flash_generation, seq_stall, nonseq_stall)` key.
     * The caller must use checked execution when architectural alignment
     * traps or detailed data-bus timing are enabled.
     * Always leaves `cpu` at an exact architectural instruction boundary.
     */
    [[nodiscard]] NativeRunResult execute(
        CpuState& cpu,
        mem::MemoryBus& memory,
        std::uint64_t instruction_budget,
        std::uint64_t cycle_budget,
        std::uint64_t flash_generation,
        std::uint32_t seq_stall,
        std::uint32_t nonseq_stall,
        bool have_last_fetch,
        std::uint32_t last_fetch_end
    );

    /**
     * @brief Reports true if `pc` is the start of a compiled pure-idle self-loop
     *        (zero side effects, zero memory/MMIO, unconditional branch to self).
     */
    [[nodiscard]] bool isPureIdleLoop(
        std::uint32_t pc,
        const mem::MemoryBus& memory,
        std::uint64_t flash_generation,
        std::uint32_t seq_stall,
        std::uint32_t nonseq_stall
    ) const noexcept;

    [[nodiscard]] const NativeJitStats& stats() const noexcept { return stats_; }
    void resetStats() noexcept { stats_ = {}; }

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    NativeJitStats stats_{};
};

} // namespace fil::cpu
