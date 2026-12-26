#pragma once

/** @file system_control.hpp
 *  @brief Cortex-M4 SysTick, NVIC, SCB, DWT, and CoreDebug MMIO model.
 */

#include "fil/cpu/cpu_profiles.hpp"
#include "fil/mem/memory_bus.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

namespace fil::debug { class ItmStimulusPorts; }

namespace fil::cortexm {
/** @brief Architecturally visible exception numbers used by Cortex-M firmware. */
enum class ExceptionNumber : std::uint16_t {
    reset = 1,
    nmi = 2,
    hard_fault = 3,
    memory_management = 4,
    bus_fault = 5,
    usage_fault = 6,
    sv_call = 11,
    debug_monitor = 12,
    pend_sv = 14,
    sys_tick = 15,
};

/**
 * @brief Combined implementation of the private peripheral bus system window.
 *
 * The model intentionally omits timing details that firmware cannot observe in
 * the current interpreter. It retains interrupt enable/pending/priority state,
 * implements SCB pending side effects, advances SysTick deterministically in
 * target cycles, and exposes a monotonically wrapping DWT cycle counter.
 */
class SystemControl final : public mem::MmioDevice {
public:
    /** @brief Creates reset-state system control with the supplied VTOR value. */
    explicit SystemControl(std::uint32_t vector_base = 0x08000000U);

    /** @brief Restores all registers and pending/active state to reset values. */
    void reset(std::uint32_t vector_base);
    /** @brief Selects the Cortex-M profile used for CPUID and profile-specific registers. */
    void setProfile(cpu::MProfile profile) noexcept { profile_ = profile; }
    [[nodiscard]] cpu::MProfile profile() const noexcept { return profile_; }
    void attachItm(debug::ItmStimulusPorts& ports) noexcept { itm_ports_ = &ports; }

    /** @brief Advances SysTick and DWT by a deterministic number of CPU cycles. */
    void advanceCycles(std::uint64_t cycles);

    /** @brief Cycles until an enabled SysTick first pends, or none if it cannot. */
    [[nodiscard]] std::optional<std::uint64_t> cyclesUntilSysTickInterrupt() const noexcept;

    /** @brief Pends any architectural or external exception number. */
    void pend(std::uint16_t exception_number);

    /** @brief Drives an external NVIC IRQ input (0-239); deassertion preserves latched pending state. */
    void setInterruptLine(std::uint16_t irq, bool asserted);

    /** @brief Clears a pending exception, unless an inactive external IRQ remains asserted. */
    void clearPending(std::uint16_t exception_number);

    /** @brief Marks an exception active after CPU exception entry. */
    void enter(std::uint16_t exception_number);

    /** @brief Resumes an already-active preempted exception without accepting its pending state. */
    void resume(std::uint16_t exception_number) noexcept;

    /** @brief Clears active state after CPU exception return and re-pends asserted external IRQs. */
    void leave(std::uint16_t exception_number);

    /**
     * @brief Selects the highest-urgency unmasked pending exception.
     * @param primask Nonzero masks configurable-priority exceptions.
     * @param basepri Nonzero masks priorities numerically greater than or equal to it.
     * @param faultmask Nonzero masks every exception except NMI.
     * @return Exception number, or no value when nothing can preempt.
     */
    [[nodiscard]] std::optional<std::uint16_t> nextPending(
        std::uint32_t primask, std::uint32_t basepri, std::uint32_t faultmask ) const;

    /** @brief Gets the eight-bit programmed priority for one exception. */
    [[nodiscard]] std::uint8_t priority(std::uint16_t exception_number) const noexcept;

    /** @brief Gets the current vector-table base. */
    [[nodiscard]] std::uint32_t vectorBase() const noexcept { return vtor_; }

    /** @brief Gets whether firmware requested a system reset through AIRCR. */
    [[nodiscard]] bool resetRequested() const noexcept { return reset_requested_; }

    /** @brief Tests and clears the simulated system-reset request. */
    [[nodiscard]] bool consumeResetRequest() noexcept;

    /** @brief Gets whether CP10 and CP11 are both granted full FPU access. */
    [[nodiscard]] bool fpuEnabled() const noexcept;

    /** @brief Whether the interpreter may execute FP instructions (permissive until CPACR is written). */
    [[nodiscard]] bool fpuAccessAllowed() const noexcept;

    /** @brief Gets SCB CCR for alignment/fault policy checks. */
    [[nodiscard]] std::uint32_t ccr() const noexcept { return ccr_; }

    /** @brief Gets the Configurable Fault Status Register (CFSR). */
    [[nodiscard]] std::uint32_t cfsr() const noexcept { return cfsr_; }
    /** @brief Gets the HardFault Status Register (HFSR). */
    [[nodiscard]] std::uint32_t hfsr() const noexcept { return hfsr_; }
    /** @brief ORs architectural fault bits into CFSR. */
    void setCfsrBits(const std::uint32_t bits) noexcept { cfsr_ |= bits; }
    /** @brief ORs architectural fault bits into HFSR. */
    void setHfsrBits(const std::uint32_t bits) noexcept { hfsr_ |= bits; }
    /** @brief Records a precise bus-fault address and BFARVALID. */
    void setBfar(const std::uint32_t address) noexcept { bfar_ = address; cfsr_ |= cfsr_bfarvalid; }
    /** @brief True when UsageFault is enabled in SHCSR. */
    [[nodiscard]] bool usageFaultEnabled() const noexcept { return (shcsr_ & shcsr_usgfaultena) != 0U; }
    /** @brief True when BusFault is enabled in SHCSR. */
    [[nodiscard]] bool busFaultEnabled() const noexcept { return (shcsr_ & shcsr_busfaultena) != 0U; }
    /** @brief True when MemManage is enabled in SHCSR. */
    [[nodiscard]] bool memFaultEnabled() const noexcept { return (shcsr_ & shcsr_memfaultena) != 0U; }

    /**
     * @brief Architectural priority of one exception (-2 NMI, -1 HardFault).
     *
     * Returns the programmed 8-bit priority for configurable exceptions.
     */
    [[nodiscard]] std::int32_t exceptionPriority(std::uint16_t exception_number) const noexcept;

    /**
     * @brief Tests whether an exception can preempt now.
     *
     * NMI (priority -2) can only be blocked by being active. HardFault cannot
     * preempt NMI and cannot preempt itself. FAULTMASK blocks every exception
     * except NMI.
     */
    [[nodiscard]] bool canTake(
        std::uint16_t exception_number, std::uint32_t primask, std::uint32_t basepri, std::uint32_t faultmask ) const noexcept;

    /** @brief Fault-enable state for exception 4/5/6 (always true otherwise). */
    [[nodiscard]] bool faultEnabled(std::uint16_t exception_number) const noexcept;

    /// SHCSR fault-enable bits (ARMv7-M B3.2.13).
    static constexpr std::uint32_t shcsr_memfaultena = 1U << 16U;
    static constexpr std::uint32_t shcsr_busfaultena = 1U << 17U;
    static constexpr std::uint32_t shcsr_usgfaultena = 1U << 18U;
    /// CFSR bits used by the CPU fault-escalation path.
    static constexpr std::uint32_t cfsr_iaccviol = 1U << 0U;
    static constexpr std::uint32_t cfsr_mmarvalid = 1U << 7U;
    static constexpr std::uint32_t cfsr_ibuserr = 1U << 8U;
    static constexpr std::uint32_t cfsr_preciserr = 1U << 9U;
    static constexpr std::uint32_t cfsr_impreciserr = 1U << 10U;
    static constexpr std::uint32_t cfsr_bfarvalid = 1U << 15U;
    static constexpr std::uint32_t cfsr_undefinstr = 1U << 16U;
    static constexpr std::uint32_t cfsr_invstate = 1U << 17U;
    static constexpr std::uint32_t cfsr_invpc = 1U << 18U;
    static constexpr std::uint32_t cfsr_nocp = 1U << 19U;
    static constexpr std::uint32_t cfsr_unaligned = 1U << 24U;
    static constexpr std::uint32_t cfsr_divbyzero = 1U << 25U;
    static constexpr std::uint32_t cfsr_unstkerr = 1U << 11U;
    static constexpr std::uint32_t cfsr_stkerr = 1U << 12U;
    static constexpr std::uint32_t cfsr_lsperr = 1U << 13U;
    /// HFSR bits.
    static constexpr std::uint32_t hfsr_vecttbl = 1U << 1U;
    static constexpr std::uint32_t hfsr_forced = 1U << 30U;

    /** @brief Reads the FP context control register (ASPEN/LSPEN/LSPACT). */
    [[nodiscard]] std::uint32_t fpccr() const noexcept { return fpccr_; }

    /** @brief Reads the FP context address register. */
    [[nodiscard]] std::uint32_t fpcar() const noexcept { return fpcar_; }
    /** @brief Reads the default FP status control register. */
    [[nodiscard]] std::uint32_t fpdcsr() const noexcept { return fpdcsr_; }
    /** @brief Sets/clears FPCCR.LSPACT. */
    void setLspact(const bool active) noexcept { fpccr_ = active ? (fpccr_ | fpccr_lspact) : (fpccr_ & ~fpccr_lspact); }
    /** @brief Sets FPCAR to the S0 slot of a reserved lazy frame. */
    void setFpcar(const std::uint32_t address) noexcept { fpcar_ = address & ~7U; }
    /** @brief Sets FPCCR.THREAD (read-only status bit). */
    void setFpccrThread(const bool handler) noexcept { fpccr_ = handler ? (fpccr_ | fpccr_thread) : (fpccr_ & ~fpccr_thread); }

    /**
     * @brief Directly loads FPCCR (simulation control for tests/setup).
     * Firmware uses the MMIO write path; this bypass exists because the
     * register block's word accessors stay private to the memory bus.
     */
    void setFpccr(const std::uint32_t value) noexcept { fpccr_ = (value & fpccr_writable_mask) | (fpccr_ & (fpccr_lspact | fpccr_thread)); }

    /// FPCCR bit positions (automatic and lazy FP state preservation).
    static constexpr std::uint32_t fpccr_lspact = 1U << 0U;
    static constexpr std::uint32_t fpccr_user = 1U << 1U;
    static constexpr std::uint32_t fpccr_thread = 1U << 3U;
    static constexpr std::uint32_t fpccr_hfrdy = 1U << 4U;
    static constexpr std::uint32_t fpccr_mmrdy = 1U << 5U;
    static constexpr std::uint32_t fpccr_bfrdy = 1U << 6U;
    static constexpr std::uint32_t fpccr_monrdy = 1U << 8U;
    static constexpr std::uint32_t fpccr_aspen = 1U << 31U;
    static constexpr std::uint32_t fpccr_lspen = 1U << 30U;
    static constexpr std::uint32_t fpccr_writable_mask = fpccr_aspen | fpccr_lspen
        | fpccr_user | fpccr_hfrdy | fpccr_mmrdy | fpccr_bfrdy | fpccr_monrdy;

    /** @brief Read-only diagnostic snapshot of SysTick, SCB, DWT, FPU, and NVIC state. */
    struct Snapshot {
        std::uint32_t systick_ctrl{0};
        std::uint32_t systick_load{0};
        std::uint32_t systick_value{0};
        std::uint32_t systick_cycles_to_wrap{0};
        bool systick_count_flag{false};
        bool systick_pending{false};
        bool nmi_pending{false};
        bool pendsv_pending{false};
        std::uint16_t active_exception{0};
        std::uint32_t vtor{0};
        std::uint32_t ccr{0};
        std::uint32_t shcsr{0};
        std::uint32_t cfsr{0};
        std::uint32_t hfsr{0};
        std::uint32_t mmfar{0};
        std::uint32_t bfar{0};
        std::uint32_t cpacr{0};
        bool cpacr_configured{false};
        std::uint32_t fpccr{0};
        std::uint32_t fpcar{0};
        std::uint32_t dwt_ctrl{0};
        std::uint32_t dwt_cyccnt{0};
        std::array<std::uint32_t, 8> nvic_enable{};
        std::array<std::uint32_t, 8> nvic_pending{};
        std::array<std::uint32_t, 8> nvic_active{};
        std::array<std::uint32_t, 8> nvic_lines{};
    };

    /** @brief Captures a side-effect-free snapshot of system control state. */
    [[nodiscard]] Snapshot snapshot() const noexcept {
        return Snapshot{
            systick_ctrl_, systick_load_, systick_value_, systick_cycles_to_wrap_, systick_count_flag_,
            systick_pending_, nmi_pending_, pendsv_pending_, active_exception_, vtor_, ccr_, shcsr_, cfsr_,
            hfsr_, mmfar_, bfar_, cpacr_, cpacr_configured_, fpccr_, fpcar_, dwt_ctrl_, dwt_cyccnt_,
            nvic_enable_, nvic_pending_, nvic_active_, nvic_lines_,
        };
    }

    /** @brief Gets the currently active exception number, or zero in thread mode. */
    [[nodiscard]] std::uint16_t activeException() const noexcept { return active_exception_; }

    /** @brief Fast conservative test for any enabled pending exception. */
    [[nodiscard]] bool hasEnabledPending() const noexcept {
        return nmi_pending_ || pendsv_pending_ || systick_pending_ || external_pending_enabled_;
    }

    /** @brief Exact test for an enabled exception that can preempt now. */
    [[nodiscard]] bool hasTakablePending(
        std::uint32_t primask, std::uint32_t basepri, std::uint32_t faultmask ) const {
        return nextPending(primask, basepri, faultmask).has_value();
    }

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(
        std::uint32_t offset, mem::AccessSize size, const mem::AccessContext& context ) override;

    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(
        std::uint32_t offset, mem::AccessSize size, std::uint64_t value, const mem::AccessContext& context ) override;

    [[nodiscard]] std::string_view name() const noexcept override { return "cortexm-system"; }

private:
    [[nodiscard]] bool itmPortEnabled(std::uint32_t offset) const noexcept;
    [[nodiscard]] std::uint32_t readWord(std::uint32_t aligned_offset);
    void writeWord(std::uint32_t aligned_offset, std::uint32_t value, std::uint32_t lane_mask);
    [[nodiscard]] static mem::BusFault accessFault(
        std::uint32_t offset, mem::AccessSize size, const mem::AccessContext& context, std::string message );
    [[nodiscard]] bool isPending(std::uint16_t exception_number) const noexcept;
    [[nodiscard]] bool isEnabled(std::uint16_t exception_number) const noexcept;
    void refreshPendingSummary() noexcept;
    std::array<std::uint32_t, 8> nvic_enable_{};
    std::array<std::uint32_t, 8> nvic_pending_{};
    std::array<std::uint32_t, 8> nvic_active_{};
    std::array<std::uint32_t, 8> nvic_lines_{};
    std::array<std::uint8_t, 240> nvic_priority_{};
    std::array<std::uint8_t, 12> system_priority_{};

    std::uint32_t systick_ctrl_{0};
    std::uint32_t systick_load_{0};
    std::uint32_t systick_value_{0};
    std::uint32_t systick_cycles_to_wrap_{0};
    std::uint32_t systick_cycle_remainder_{0};
    bool systick_count_flag_{false};

    std::uint32_t vtor_{0x08000000U};
    debug::ItmStimulusPorts* itm_ports_{nullptr};
    std::uint32_t aircr_{0};
    std::uint32_t scr_{0};
    std::uint32_t ccr_{0x00000200U};
    std::uint32_t shcsr_{0};
    std::uint32_t cfsr_{0};
    std::uint32_t hfsr_{0};
    std::uint32_t mmfar_{0};
    std::uint32_t bfar_{0};
    std::uint32_t cpacr_{0};
    bool cpacr_configured_{false};
    std::uint32_t demcr_{0};
    std::uint32_t itm_trace_enable_{0};
    std::uint32_t itm_trace_control_{0};
    std::uint32_t fpccr_{fpccr_aspen | fpccr_lspen};
    std::uint32_t fpcar_{0};
    std::uint32_t fpdcsr_{0};
    std::uint32_t dfsr_{0};
    std::uint32_t afsr_{0};
    std::uint32_t fpb_ctrl_{0x00000150U};
    std::array<std::uint32_t, 8> fpb_comparators_{};
    std::uint32_t dwt_ctrl_{0x40000000U};
    std::uint32_t dwt_cyccnt_{0};
    std::uint16_t active_exception_{0};
    bool nmi_pending_{false};
    bool pendsv_pending_{false};
    bool systick_pending_{false};
    bool external_pending_enabled_{false};
    bool reset_requested_{false};
    cpu::MProfile profile_{cpu::MProfile::m4};
    std::uint32_t csselr_{0};
    std::array<std::uint32_t, 3> m33_rbar_{};
    std::array<std::uint32_t, 3> m33_rlar_{};
    std::uint32_t m33_mpu_ctrl_{0};
    std::uint32_t m33_mpu_rnr_{0};
    std::uint32_t m33_mpu_rbar_{0};
    std::uint32_t m33_mpu_rlar_{0};
    std::uint32_t m33_mair0_{0};
    std::uint32_t m33_mair1_{0};
    std::uint32_t m33_sau_ctrl_{0};
    std::uint32_t m33_sau_rnr_{0};
    std::uint32_t m33_sau_rbar_{0};
    std::uint32_t m33_sau_rlar_{0};
};
} // namespace fil::cortexm
