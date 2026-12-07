#include "fil/cortexm/exceptions.hpp"

#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/mem/memory_bus.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>

namespace fil::cortexm {
namespace {

Error runtimeError(std::string message) {
    return Error{ErrorCategory::runtime, std::move(message), std::nullopt};
}

constexpr std::uint32_t basic_frame_size = 32U;
constexpr std::uint32_t fp_frame_size = 72U;

// ARMv7-M B1.5.6 exception frame layout for the extended FP frame:
//   SP+0x00 R0..R3, R12, LR, PC, xPSR (basic frame, xPSR at +0x1C)
//   SP+0x20 S0..S15
//   SP+0x60 FPSCR
//   SP+0x64 reserved
constexpr std::uint32_t fp_s0_offset = 32U;
constexpr std::uint32_t fp_fpscr_offset = 96U;
constexpr std::uint32_t fp_reserved_offset = 100U;

void enterLockup(cpu::CpuState& state) {
    state.pending_exception.reset();
    state.pending_exc_return.reset();
    state.halted = true;
    state.r[15] = 0xfffffffeU;
    state.instruction_address = state.r[15];
    state.thumb = true;
}

[[nodiscard]] bool canTake(const cpu::CpuState& state, SystemControl& system,
                           const std::uint16_t exception_number) {
    return system.canTake(
        exception_number, state.primask, state.basepri, state.faultmask);
}

/**
 * @brief Requests a synchronous fault from the exception-controller path.
 *
 * Applies enabled/priority escalation to HardFault, then lockup. Returns true
 * when a fault exception was requested or lockup was entered (so the caller
 * must not report a host error).
 */
bool requestFault(cpu::CpuState& state, SystemControl& system,
                  const std::uint16_t exception_number,
                  const std::uint32_t cfsr_bits) {
    system.setCfsrBits(cfsr_bits);
    if (system.faultEnabled(exception_number) && canTake(state, system, exception_number)) {
        state.pending_exception = exception_number;
        return true;
    }
    if (canTake(state, system, static_cast<std::uint16_t>(ExceptionNumber::hard_fault))) {
        system.setHfsrBits(SystemControl::hfsr_forced);
        state.pending_exception =
            static_cast<std::uint16_t>(ExceptionNumber::hard_fault);
        return true;
    }
    enterLockup(state);
    return true;
}

} // namespace

ExceptionController::ExceptionController(mem::MemoryBus& memory, SystemControl& system) noexcept
    : memory_(memory), system_(system) {}

Result<void> ExceptionController::validateStackRange(
    const std::uint32_t address,
    const std::uint32_t size
) const {
    if (memory_.containsWritableRange(address, size)) return {};
    return runtimeError("exception stack frame is outside writable memory");
}

Result<void> ExceptionController::enter(cpu::CpuState& state, const std::uint16_t exception_number) {
    if (exception_number == 0 || exception_number >= 256U) {
        return runtimeError("invalid Cortex-M exception number");
    }
    const bool from_handler = state.inHandlerMode();
    // Exception entry clears the local exclusive monitor and sets the event
    // register (ARMv7-M B1.5.6).
    state.exclusive_valid = false;
    state.event_register = true;
    const bool used_psp = !from_handler && (state.control & 2U) != 0;
    const bool extended_fp_frame = (state.control & 4U) != 0U;
    std::uint32_t& stack_pointer = used_psp ? state.psp : state.msp;
    const std::uint32_t old_sp = stack_pointer;
    // The extended FP frame is always 8-byte aligned; the basic frame only
    // when CCR.STKALIGN is set.
    const bool force_align = extended_fp_frame
        || (system_.ccr() & (1U << 9U)) != 0U;
    const bool add_padding = force_align && (old_sp & 7U) != 0;
    const std::uint32_t frame_size = basic_frame_size
        + (extended_fp_frame ? fp_frame_size : 0U)
        + (add_padding ? 4U : 0U);
    if (old_sp < frame_size) {
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
            SystemControl::cfsr_stkerr);
        return {};
    }
    const std::uint32_t new_sp = old_sp - frame_size;
    if (!memory_.containsWritableRange(new_sp, frame_size)) {
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
            SystemControl::cfsr_stkerr);
        return {};
    }

    const std::uint64_t vector_address = static_cast<std::uint64_t>(system_.vectorBase())
        + static_cast<std::uint64_t>(exception_number) * 4U;
    if (vector_address > 0xffffffffULL) {
        return runtimeError("exception vector address wraps target space");
    }
    auto handler = memory_.read32(
        static_cast<std::uint32_t>(vector_address),
        {mem::AccessType::data_read, state.currentInstrAddr()}
    );
    if (!handler) {
        // HFSR.VECTTBL and a HardFault (or lockup when HardFault cannot be
        // taken or its own vector also faults).
        system_.setHfsrBits(SystemControl::hfsr_vecttbl);
        if (exception_number != static_cast<std::uint16_t>(ExceptionNumber::hard_fault)
            && canTake(state, system_,
                       static_cast<std::uint16_t>(ExceptionNumber::hard_fault))) {
            return enter(state, static_cast<std::uint16_t>(ExceptionNumber::hard_fault));
        }
        enterLockup(state);
        return {};
    }

    // Lazy FP stacking (LSPEN): reserve the FP area but defer pushing
    // S0-S15/FPSCR until handler code first touches the FPU.
    const bool lazy_fp = extended_fp_frame
        && (system_.fpccr() & SystemControl::fpccr_lspen) != 0U
        && !state.fp_lazy_active;
    if (extended_fp_frame) {
        system_.setFpcar(new_sp + fp_s0_offset);
    }
    if (extended_fp_frame && !lazy_fp) {
        for (std::size_t index = 0; index < 16U; ++index) {
            auto written = memory_.write32(
                new_sp + fp_s0_offset + static_cast<std::uint32_t>(index * 4U),
                std::bit_cast<std::uint32_t>(state.s[index]),
                {mem::AccessType::data_write, state.currentInstrAddr()}
            );
            if (!written) {
                (void)requestFault(state, system_,
                    static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
                    SystemControl::cfsr_stkerr);
                return {};
            }
        }
        auto fpscr_written = memory_.write32(
            new_sp + fp_fpscr_offset, state.fpscr,
            {mem::AccessType::data_write, state.currentInstrAddr()}
        );
        if (!fpscr_written) {
            (void)requestFault(state, system_,
                static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
                SystemControl::cfsr_stkerr);
            return {};
        }
        auto reserved_written = memory_.write32(
            new_sp + fp_reserved_offset, 0U,
            {mem::AccessType::data_write, state.currentInstrAddr()}
        );
        if (!reserved_written) {
            (void)requestFault(state, system_,
                static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
                SystemControl::cfsr_stkerr);
            return {};
        }
    }
    if (lazy_fp) {
        state.fp_lazy_active = true;
        state.fp_lazy_base = new_sp + fp_s0_offset;
        system_.setLspact(true);
    } else if (extended_fp_frame && state.fp_lazy_active) {
        // A nested extended entry while one reservation is pending abandons
        // the outer reservation: this level wrote (or will use only) its own
        // frame, so subsequent returns unstack eagerly.
        state.fp_lazy_active = false;
        system_.setLspact(false);
    }

    const std::array<std::uint32_t, 8> frame{
        state.r[0], state.r[1], state.r[2], state.r[3], state.r[12], state.r[14],
        state.r[15] | 1U,
        state.xpsr | cpu::xpsr_t | (add_padding ? (1U << 9U) : 0U),
    };
    // Stack the eight-word core frame with one bulk probe. The bulk helper
    // journals and footprints every word exactly like sequential write32
    // calls, but performs a single region lookup instead of eight.
    bool core_stacked = memory_.tryFastWriteWords(new_sp,
        static_cast<std::uint32_t>(frame.size()), frame.data(),
        {mem::AccessType::data_write, state.currentInstrAddr()});
    if (!core_stacked) {
        core_stacked = true;
        for (std::size_t index = 0; index < frame.size(); ++index) {
            auto written = memory_.write32(
                new_sp + static_cast<std::uint32_t>(index * 4U),
                frame[index],
                {mem::AccessType::data_write, state.currentInstrAddr()}
            );
            if (!written) {
                core_stacked = false;
                break;
            }
        }
    }
    if (!core_stacked) {
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
            SystemControl::cfsr_stkerr);
        return {};
    }

    stack_pointer = new_sp;
    state.r[13] = state.msp;
    state.r[14] = extended_fp_frame
        ? (from_handler ? 0xffffffe1U : (used_psp ? 0xffffffedU : 0xffffffe9U))
        : (from_handler ? 0xfffffff1U : (used_psp ? 0xfffffffdU : 0xfffffff9U));
    // A vector with bit[0] = 0 leaves EPSR.T clear; INVSTATE is taken on the
    // next instruction fetch.
    state.r[15] = handler.value() & ~1U;
    state.instruction_address = state.r[15];
    state.thumb = (handler.value() & 1U) != 0U;
    state.xpsr = (state.xpsr & ~cpu::xpsr_ipsr_mask) | exception_number;
    if (state.thumb) state.xpsr |= cpu::xpsr_t;
    else state.xpsr &= ~cpu::xpsr_t;
    // Exception entry clears CONTROL.FPCA and CONTROL.SPSEL.
    state.control &= ~std::uint32_t{6};
    state.setItState(0);
    active_stack_.push_back(exception_number);
    system_.enter(exception_number);
    return {};
}

Result<bool> ExceptionController::enterPending(cpu::CpuState& state) {
    const auto pending = system_.nextPending(state.primask, state.basepri, state.faultmask);
    if (!pending) return false;
    auto entered = enter(state, *pending);
    if (!entered) return entered.error();
    return true;
}

bool ExceptionController::isExceptionReturn(const std::uint32_t value) noexcept {
    return cpu::isExceptionReturn(value);
}

Result<void> ExceptionController::exceptionReturn(
    cpu::CpuState& state,
    const std::uint32_t exc_return
) {
    if (!isExceptionReturn(exc_return)) {
        // Reserved EXC_RETURN => UsageFault INVPC, stacked PC at the return
        // instruction.
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::usage_fault),
            SystemControl::cfsr_invpc);
        return {};
    }
    if (active_stack_.empty() || !state.inHandlerMode()) {
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::usage_fault),
            SystemControl::cfsr_invpc);
        return {};
    }
    const bool use_psp = (exc_return & (1U << 2U)) != 0;
    const bool return_to_thread = (exc_return & (1U << 3U)) != 0;
    const bool extended_fp_frame = (exc_return & (1U << 4U)) == 0U;
    // Exception-return integrity (B1.5.8): a return to handler mode needs an
    // outer active exception; a return to thread mode cannot coexist with a
    // still-preempted handler.
    if ((!return_to_thread && active_stack_.size() <= 1U)
        || (return_to_thread && active_stack_.size() > 1U)) {
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::usage_fault),
            SystemControl::cfsr_invpc);
        return {};
    }
    const std::uint32_t core_frame_offset = 0U;
    std::uint32_t& stack_pointer = use_psp ? state.psp : state.msp;

    // A pending lazy reservation means this level never pushed FP state:
    // skip the reads, deallocate the reserved area via the SP advance below,
    // and clear the reservation. A nested basic frame return leaves an outer
    // reservation intact.
    const bool owns_lazy_reservation = state.fp_lazy_active
        && stack_pointer + fp_s0_offset == state.fp_lazy_base;
    if (extended_fp_frame && !owns_lazy_reservation) {
        for (std::size_t index = 0; index < 16U; ++index) {
            auto value = memory_.read32(
                stack_pointer + fp_s0_offset + static_cast<std::uint32_t>(index * 4U),
                {mem::AccessType::data_read, state.currentInstrAddr()}
            );
            if (!value) {
                (void)requestFault(state, system_,
                    static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
                    SystemControl::cfsr_unstkerr);
                return {};
            }
            state.s[index] = std::bit_cast<float>(value.value());
        }
        auto fpscr = memory_.read32(
            stack_pointer + fp_fpscr_offset,
            {mem::AccessType::data_read, state.currentInstrAddr()}
        );
        if (!fpscr) {
            (void)requestFault(state, system_,
                static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
                SystemControl::cfsr_unstkerr);
            return {};
        }
        state.fpscr = fpscr.value();
    }
    if (owns_lazy_reservation) {
        state.fp_lazy_active = false;
        system_.setLspact(false);
    }

    std::array<std::uint32_t, 8> frame{};
    bool core_unstacked = memory_.tryFastReadWords(stack_pointer,
        static_cast<std::uint32_t>(frame.size()), frame.data(),
        {mem::AccessType::data_read, state.currentInstrAddr()});
    if (!core_unstacked) {
        core_unstacked = true;
        for (std::size_t index = 0; index < frame.size(); ++index) {
            auto value = memory_.read32(
                stack_pointer + core_frame_offset + static_cast<std::uint32_t>(index * 4U),
                {mem::AccessType::data_read, state.currentInstrAddr()}
            );
            if (!value) {
                core_unstacked = false;
                break;
            }
            frame[index] = value.value();
        }
    }
    if (!core_unstacked) {
        (void)requestFault(state, system_,
            static_cast<std::uint16_t>(ExceptionNumber::bus_fault),
            SystemControl::cfsr_unstkerr);
        return {};
    }

    const bool had_padding = (frame[7] & (1U << 9U)) != 0;
    const std::uint16_t leaving = active_stack_.back();
    active_stack_.pop_back();
    system_.leave(leaving);

    state.r[0] = frame[0];
    state.r[1] = frame[1];
    state.r[2] = frame[2];
    state.r[3] = frame[3];
    state.r[12] = frame[4];
    state.r[14] = frame[5];
    state.r[15] = frame[6] & ~1U;
    state.xpsr = frame[7] & ~(1U << 9U);
    state.thumb = (state.xpsr & cpu::xpsr_t) != 0U;
    stack_pointer += basic_frame_size
        + (extended_fp_frame ? fp_frame_size : 0U)
        + (had_padding ? 4U : 0U);
    if (return_to_thread) {
        state.control = (state.control & ~std::uint32_t{2U})
            | (use_psp ? 2U : 0U);
    }
    // CONTROL.FPCA = NOT(EXC_RETURN[4]) for every return, Handler or Thread.
    state.control = (state.control & ~std::uint32_t{4U})
        | (extended_fp_frame ? 4U : 0U);
    // FAULTMASK is cleared by an exception return unless returning from NMI.
    if (leaving != static_cast<std::uint16_t>(ExceptionNumber::nmi)) {
        state.faultmask = 0U;
    }
    state.r[13] = state.inHandlerMode() ? state.msp
        : (((state.control & 2U) != 0) ? state.psp : state.msp);
    state.instruction_address = state.r[15];
    state.setItState(static_cast<std::uint8_t>(
        ((state.xpsr >> 8U) & 0xfcU) | ((state.xpsr >> 25U) & 0x03U)
    ));
    if (!active_stack_.empty()) system_.resume(active_stack_.back());
    return {};
}

} // namespace fil::cortexm
