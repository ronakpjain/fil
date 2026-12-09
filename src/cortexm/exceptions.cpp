#include "fil/cortexm/exceptions.hpp"

#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/mem/memory_bus.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>

namespace fil::cortexm {
namespace {

constexpr std::uint32_t kBasicFrameSize = 32U;
constexpr std::uint32_t kFpFrameSize = 72U;
constexpr std::uint32_t kFpS0Offset = 32U;
constexpr std::uint32_t kFpFpscrOffset = 96U;
constexpr std::uint32_t kFpReservedOffset = 100U;

Error runtimeError(std::string msg) { return {ErrorCategory::runtime, std::move(msg), std::nullopt}; }

void enterLockup(cpu::CpuState& s) {
    s.pending_exception.reset();
    s.pending_exc_return.reset();
    s.halted = true;
    s.instruction_address = s.r[15] = 0xfffffffeU;
    s.thumb = true;
}

bool canTake(const cpu::CpuState& s, SystemControl& sys, const std::uint16_t n) {
    return sys.canTake(n, s.primask, s.basepri, s.faultmask);
}

void requestFault(cpu::CpuState& s, SystemControl& sys, const ExceptionNumber ex, const std::uint32_t cfsr) {
    const auto n = static_cast<std::uint16_t>(ex);
    sys.setCfsrBits(cfsr);
    if (sys.faultEnabled(n) && canTake(s, sys, n)) { s.pending_exception = n; return; }
    const auto hf = static_cast<std::uint16_t>(ExceptionNumber::hard_fault);
    if (canTake(s, sys, hf)) { sys.setHfsrBits(SystemControl::hfsr_forced); s.pending_exception = hf; return; }
    enterLockup(s);
}

} // namespace

ExceptionController::ExceptionController(mem::MemoryBus& memory, SystemControl& system) noexcept
    : memory_(memory), system_(system) {}

Result<void> ExceptionController::validateStackRange(const std::uint32_t addr, const std::uint32_t size) const {
    if (memory_.containsWritableRange(addr, size)) return {};
    return runtimeError("exception stack frame is outside writable memory");
}

Result<void> ExceptionController::enter(cpu::CpuState& state, const std::uint16_t exc) {
    if (exc == 0U || exc >= 256U) return runtimeError("invalid Cortex-M exception number");
    const bool from_handler = state.inHandlerMode();
    state.exclusive_valid = false;
    state.event_register = true;
    const bool used_psp = !from_handler && (state.control & 2U) != 0U;
    const bool ext_fp = (state.control & 4U) != 0U;
    std::uint32_t& sp = used_psp ? state.psp : state.msp;
    const bool force_align = ext_fp || (system_.ccr() & (1U << 9U)) != 0U;
    const bool pad = force_align && (sp & 7U) != 0U;
    const std::uint32_t frame_size = kBasicFrameSize + (ext_fp ? kFpFrameSize : 0U) + (pad ? 4U : 0U);
    if (sp < frame_size || !memory_.containsWritableRange(sp - frame_size, frame_size)) {
        requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_stkerr);
        return {};
    }
    const std::uint32_t new_sp = sp - frame_size;

    const std::uint64_t vec_addr = static_cast<std::uint64_t>(system_.vectorBase()) + static_cast<std::uint64_t>(exc) * 4U;
    if (vec_addr > 0xffffffffULL) return runtimeError("exception vector address wraps target space");
    const mem::AccessContext rctx{mem::AccessType::data_read, state.currentInstrAddr()};
    const mem::AccessContext wctx{mem::AccessType::data_write, state.currentInstrAddr()};
    auto handler = memory_.read32(static_cast<std::uint32_t>(vec_addr), rctx);
    if (!handler) {
        system_.setHfsrBits(SystemControl::hfsr_vecttbl);
        const auto hf = static_cast<std::uint16_t>(ExceptionNumber::hard_fault);
        if (exc != hf && canTake(state, system_, hf)) return enter(state, hf);
        enterLockup(state);
        return {};
    }

    const bool lazy_fp = ext_fp && (system_.fpccr() & SystemControl::fpccr_lspen) != 0U && !state.fp_lazy_active;
    if (ext_fp) system_.setFpcar(new_sp + kFpS0Offset);
    if (ext_fp && !lazy_fp) {
        for (std::uint32_t i = 0U; i < 16U; ++i) {
            if (!memory_.write32(new_sp + kFpS0Offset + i * 4U, std::bit_cast<std::uint32_t>(state.s[i]), wctx)) {
                requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_stkerr);
                return {};
            }
        }
        if (!memory_.write32(new_sp + kFpFpscrOffset, state.fpscr, wctx)
            || !memory_.write32(new_sp + kFpReservedOffset, 0U, wctx)) {
            requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_stkerr);
            return {};
        }
    }
    if (lazy_fp) {
        state.fp_lazy_active = true;
        state.fp_lazy_base = new_sp + kFpS0Offset;
        system_.setLspact(true);
    } else if (ext_fp && state.fp_lazy_active) {
        state.fp_lazy_active = false;
        system_.setLspact(false);
    }

    const std::array<std::uint32_t, 8> frame{
        state.r[0], state.r[1], state.r[2], state.r[3], state.r[12], state.r[14],
        state.r[15] | 1U, state.xpsr | cpu::xpsr_t | (pad ? (1U << 9U) : 0U),
    };
    for (std::uint32_t i = 0U; i < 8U; ++i) {
        if (!memory_.write32(new_sp + i * 4U, frame[i], wctx)) {
            requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_stkerr);
            return {};
        }
    }

    sp = new_sp;
    state.r[13] = state.msp;
    state.r[14] = ext_fp ? (from_handler ? 0xffffffe1U : (used_psp ? 0xffffffedU : 0xffffffe9U))
                         : (from_handler ? 0xfffffff1U : (used_psp ? 0xfffffffdU : 0xfffffff9U));
    state.instruction_address = state.r[15] = handler.value() & ~1U;
    state.thumb = (handler.value() & 1U) != 0U;
    state.xpsr = (state.xpsr & ~(cpu::xpsr_ipsr_mask | cpu::xpsr_t)) | exc | (state.thumb ? cpu::xpsr_t : 0U);
    state.control &= ~std::uint32_t{6U};
    state.setItState(0);
    active_stack_.push_back(exc);
    system_.enter(exc);
    return {};
}

Result<bool> ExceptionController::enterPending(cpu::CpuState& state) {
    const auto p = system_.nextPending(state.primask, state.basepri, state.faultmask);
    if (!p) return false;
    if (auto r = enter(state, *p); !r) return r.error();
    return true;
}

bool ExceptionController::isExceptionReturn(const std::uint32_t v) noexcept { return cpu::isExceptionReturn(v); }

Result<void> ExceptionController::exceptionReturn(cpu::CpuState& state, const std::uint32_t exc_return) {
    const bool use_psp = (exc_return & (1U << 2U)) != 0U;
    const bool to_thread = (exc_return & (1U << 3U)) != 0U;
    const bool ext_fp = (exc_return & (1U << 4U)) == 0U;
    if (!isExceptionReturn(exc_return) || active_stack_.empty() || !state.inHandlerMode()
        || (!to_thread && active_stack_.size() <= 1U) || (to_thread && active_stack_.size() > 1U)) {
        requestFault(state, system_, ExceptionNumber::usage_fault, SystemControl::cfsr_invpc);
        return {};
    }

    std::uint32_t& sp = use_psp ? state.psp : state.msp;
    const mem::AccessContext rctx{mem::AccessType::data_read, state.currentInstrAddr()};
    const bool owns_lazy = state.fp_lazy_active && sp + kFpS0Offset == state.fp_lazy_base;
    if (ext_fp && !owns_lazy) {
        for (std::uint32_t i = 0U; i < 16U; ++i) {
            auto v = memory_.read32(sp + kFpS0Offset + i * 4U, rctx);
            if (!v) { requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_unstkerr); return {}; }
            state.s[i] = std::bit_cast<float>(v.value());
        }
        auto fpscr = memory_.read32(sp + kFpFpscrOffset, rctx);
        if (!fpscr) { requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_unstkerr); return {}; }
        state.fpscr = fpscr.value();
    }
    if (owns_lazy) { state.fp_lazy_active = false; system_.setLspact(false); }

    std::array<std::uint32_t, 8> frame{};
    for (std::uint32_t i = 0U; i < 8U; ++i) {
        auto v = memory_.read32(sp + i * 4U, rctx);
        if (!v) { requestFault(state, system_, ExceptionNumber::bus_fault, SystemControl::cfsr_unstkerr); return {}; }
        frame[i] = v.value();
    }

    const bool pad = (frame[7] & (1U << 9U)) != 0U;
    const std::uint16_t leaving = active_stack_.back();
    active_stack_.pop_back();
    system_.leave(leaving);

    state.r[0] = frame[0]; state.r[1] = frame[1]; state.r[2] = frame[2]; state.r[3] = frame[3];
    state.r[12] = frame[4]; state.r[14] = frame[5];
    state.instruction_address = state.r[15] = frame[6] & ~1U;
    state.xpsr = frame[7] & ~(1U << 9U);
    state.thumb = (state.xpsr & cpu::xpsr_t) != 0U;
    sp += kBasicFrameSize + (ext_fp ? kFpFrameSize : 0U) + (pad ? 4U : 0U);
    if (to_thread) state.control = (state.control & ~2U) | (use_psp ? 2U : 0U);
    state.control = (state.control & ~4U) | (ext_fp ? 4U : 0U);
    if (leaving != static_cast<std::uint16_t>(ExceptionNumber::nmi)) state.faultmask = 0U;
    state.r[13] = state.inHandlerMode() ? state.msp : ((state.control & 2U) ? state.psp : state.msp);
    state.setItState(static_cast<std::uint8_t>(((state.xpsr >> 8U) & 0xfcU) | ((state.xpsr >> 25U) & 0x03U)));
    if (!active_stack_.empty()) system_.resume(active_stack_.back());
    return {};
}

} // namespace fil::cortexm
