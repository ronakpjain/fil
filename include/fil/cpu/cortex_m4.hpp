#pragma once

/** @file cortex_m4.hpp
 *  @brief Cortex-M4 architectural state and Thumb execution API.
 */

#include "fil/cpu/instruction.hpp"
#include "fil/cpu/native_jit.hpp"
#include "fil/mem/address.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace fil::elf {
class ElfImage;
}

namespace fil::mem {
class MemoryBus;
}

namespace fil::cortexm {
class SystemControl;
}

namespace fil::cpu {

inline constexpr std::uint32_t xpsr_n = 1U << 31U;
inline constexpr std::uint32_t xpsr_z = 1U << 30U;
inline constexpr std::uint32_t xpsr_c = 1U << 29U;
inline constexpr std::uint32_t xpsr_v = 1U << 28U;
inline constexpr std::uint32_t xpsr_q = 1U << 27U;
inline constexpr std::uint32_t xpsr_t = 1U << 24U;
inline constexpr std::uint32_t xpsr_ge_mask = 0x000f0000U;
inline constexpr std::uint32_t xpsr_ipsr_mask = 0x1ffU;
inline constexpr std::uint32_t xpsr_it_mask = (0x3U << 25U) | (0x3fU << 10U);

/** @brief Complete integer and FPv4-SP-D16 architectural state. */
struct CpuState {
    std::array<std::uint32_t, 16> r{};
    std::uint32_t xpsr{xpsr_t};

    std::uint32_t msp{0};
    std::uint32_t psp{0};
    std::uint32_t primask{0};
    std::uint32_t basepri{0};
    std::uint32_t faultmask{0};
    std::uint32_t control{0};

    bool thumb{true};
    bool halted{false};

    /** @brief Exception request raised by the just-executed instruction. */
    std::optional<std::uint16_t> pending_exception;
    /** @brief Architectural EXC_RETURN requested by BX/POP/LDM. */
    std::optional<std::uint32_t> pending_exc_return;

    std::array<float, 32> s{};
    std::uint32_t fpscr{0};
    std::uint8_t it_state{0};

    /** @brief Local exclusive monitor for LDREX/STREX. */
    bool exclusive_valid{false};
    std::uint32_t exclusive_address{0};
    std::uint8_t exclusive_size{0};

    /** @brief Local event register consumed by WFE and set by SEV. */
    bool event_register{false};

    /** @brief Pending lazy FP stacking reservation (LSPEN-style). */
    bool fp_lazy_active{false};
    std::uint32_t fp_lazy_base{0};

    std::uint32_t instruction_address{0};

    /** @brief Restores Cortex-M reset state from an already validated ELF image. */
    [[nodiscard]] bool reset(const elf::ElfImage& image) noexcept;
    [[nodiscard]] std::uint16_t ipsr() const noexcept;
    [[nodiscard]] bool inHandlerMode() const noexcept;
    [[nodiscard]] std::uint32_t& activeSp() noexcept;
    [[nodiscard]] const std::uint32_t& activeSp() const noexcept;
    [[nodiscard]] std::uint32_t readRegister(std::uint8_t index) const noexcept;
    void writeRegister(std::uint8_t index, std::uint32_t value) noexcept;
    [[nodiscard]] std::uint32_t currentInstrAddr() const noexcept;
    [[nodiscard]] std::uint32_t architecturalPcForRead() const noexcept;
    [[nodiscard]] bool branchWritePc(std::uint32_t target) noexcept;
    void setItState(std::uint8_t value) noexcept;
    void advanceIt() noexcept;
};

/** @brief Compares complete CPU state by stored representation, including FP bits. */
[[nodiscard]] bool bitwiseEqual(const CpuState& left, const CpuState& right) noexcept;

/** @brief Stable reason a one-step or bounded execution request stopped. */
enum class StopReason : std::uint8_t {
    step_complete,
    instruction_budget,
    breakpoint,
    halted,
    bus_fault,
    synchronization_required,
    undefined_instruction,
    invalid_state,
};

/** @brief Register and instruction snapshot captured at an execution boundary. */
struct DiagnosticSnapshot {
    std::uint32_t instruction_address{0};
    std::uint32_t next_pc{0};
    std::uint32_t raw{0};
    std::uint8_t instruction_size{0};
    std::array<std::uint32_t, 16> registers{};
    std::uint32_t xpsr{0};
    std::optional<mem::BusFault> bus_fault;
    std::string message;
};

/** @brief Result of one bounded CPU execution request. */
struct RunResult {
    StopReason reason{StopReason::instruction_budget};
    std::uint64_t instructions{0};
    std::uint64_t cycles{0};
    DiagnosticSnapshot diagnostic;

    [[nodiscard]] bool succeeded() const noexcept;
};

/** @brief Allocation-free result for one interpreted instruction step. */
struct FastStepResult {
    StopReason reason{StopReason::step_complete};
    bool suppress_loop_observation{false};
    std::uint8_t instruction_size{0};
    std::uint32_t instructions{0};
    std::uint32_t instruction_address{0};
    std::uint32_t raw{0};
    std::uint16_t cycles{0};
};

/** @brief Compact execution statistics reported by `--jit-stats`. */
struct JitStats {
    std::uint64_t native_compilations{0};
    std::uint64_t native_executions{0};
    std::uint64_t native_instructions{0};
    std::uint64_t folded_idle_instructions{0};
    std::uint64_t single_generic{0};
};

/** @brief Deterministic Cortex-M4 Thumb interpreter with unified NativeJit. */
class CortexM4 {
public:
    explicit CortexM4(mem::MemoryBus& memory);
    ~CortexM4();
    CortexM4(const CortexM4&) = delete;
    CortexM4& operator=(const CortexM4&) = delete;

    [[nodiscard]] CpuState& state() noexcept { return state_; }
    [[nodiscard]] const CpuState& state() const noexcept { return state_; }

    void setEventRegister() noexcept { state_.event_register = true; }
    [[nodiscard]] bool consumeEventRegister() noexcept {
        const bool set = state_.event_register;
        state_.event_register = false;
        return set;
    }
    void clearExclusiveMonitor() noexcept { state_.exclusive_valid = false; }

    /** @brief Resets the core from ELF vector metadata. */
    [[nodiscard]] bool reset(const elf::ElfImage& image) noexcept;

    /** @brief Fetches, decodes, and executes at most one instruction. */
    [[nodiscard]] RunResult step();

    /** @brief Executes one instruction without building a full success snapshot. */
    [[nodiscard]] FastStepResult stepFast();

    /** @brief Executes until budget exhaustion, breakpoint, halt, or a fault. */
    [[nodiscard]] RunResult run(std::uint64_t instruction_budget);

    /** @brief Gets the diagnostic captured by the most recent failed fast step. */
    [[nodiscard]] const DiagnosticSnapshot& lastDiagnostic() const noexcept {
        return last_diagnostic_;
    }

    /** @brief Copies current architectural state into a diagnostic snapshot. */
    void captureDiagnostic(DiagnosticSnapshot& diagnostic) const;

    /** @brief Peeks the exact pipeline cycles of the current instruction, if predictable. */
    [[nodiscard]] bool peekPredictableCycles(std::uint16_t& cycles_out) const noexcept;

    /** @brief Peeks a side-effect-free pipeline upper bound for the current instruction. */
    [[nodiscard]] bool peekCycleUpperBound(std::uint16_t& cycles_out) const noexcept;

    /** @brief Provides FPCCR (ASPEN) reads and fault-status writes. */
    void setSystemControl(cortexm::SystemControl* system) noexcept { system_ = system; }

    /** @brief Accesses the unified native JIT compiler owned by this core. */
    [[nodiscard]] NativeJit& nativeJit() noexcept { return native_jit_; }
    [[nodiscard]] const NativeJit& nativeJit() const noexcept { return native_jit_; }

    [[nodiscard]] JitStats jitStats() const noexcept;
    void resetJitStats() noexcept {
        native_jit_.resetStats();
        single_generic_ = 0U;
    }

private:
    [[nodiscard]] bool peekPipelineCycles(std::uint16_t& cycles_out, bool upper_bound) const noexcept;
    [[nodiscard]] std::optional<DecodedInstruction> fetchDecode(
        std::uint32_t pc, std::uint32_t& raw_out, std::uint8_t& size_out) const noexcept;
    [[nodiscard]] StopReason execute(
        const DecodedInstruction& instruction, DiagnosticSnapshot& diagnostic);
    void raiseUsageFault(std::uint32_t cfsr_bits, std::uint32_t stacked_pc) noexcept;
    void requestFault(std::uint16_t exception_number) noexcept;
    void enterLockup() noexcept;
    [[nodiscard]] bool faultCanPreempt(std::uint16_t exception_number) const noexcept;
    [[nodiscard]] bool escalateStopReason(
        StopReason reason, std::uint32_t pc, std::uint32_t instruction_size,
        const DiagnosticSnapshot& diagnostic) noexcept;
    void capture(DiagnosticSnapshot& diagnostic) const;

    mem::MemoryBus& memory_;
    cortexm::SystemControl* system_{nullptr};
    CpuState state_{};
    DiagnosticSnapshot last_diagnostic_{};
    NativeJit native_jit_;
    std::uint64_t single_generic_{0U};
};

/** @brief Stable lowercase name for diagnostics and tests. */
[[nodiscard]] const char* stopReasonName(StopReason reason) noexcept;

} // namespace fil::cpu
