#include "fil/cpu/cortex_m4.hpp"

#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/decoder.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/mem/memory_bus.hpp"

#include <cstring>
#include <iomanip>
#include <limits>
#include <sstream>

namespace fil::cpu {
namespace {

bool isStoreKind(const InstrKind k) noexcept {
    switch (k) {
    case InstrKind::str: case InstrKind::strb: case InstrKind::strh: case InstrKind::strd:
    case InstrKind::stm: case InstrKind::push: case InstrKind::vstr: case InstrKind::vstm:
        return true;
    default: return false;
    }
}

bool suppressImplicitFlagsInIt(const InstrKind k) noexcept {
    switch (k) {
    case InstrKind::mov: case InstrKind::add: case InstrKind::adc: case InstrKind::sub:
    case InstrKind::sbc: case InstrKind::rsb: case InstrKind::and_: case InstrKind::orr:
    case InstrKind::eor: case InstrKind::bic: case InstrKind::mvn: case InstrKind::orn:
    case InstrKind::mul: case InstrKind::lsl: case InstrKind::lsr: case InstrKind::asr:
    case InstrKind::ror: case InstrKind::rrx:
        return true;
    default: return false;
    }
}

std::string undefinedMessage(const std::uint32_t pc, const std::uint32_t raw, const std::uint8_t size) {
    std::ostringstream out;
    out << "unimplemented instruction pc=0x" << std::hex << std::setw(8) << std::setfill('0') << pc
        << " raw" << std::dec << static_cast<std::uint32_t>(size * 8U)
        << "=0x" << std::hex << std::setw(size == 2U ? 4 : 8) << raw;
    return out.str();
}

} // namespace

bool CpuState::reset(const elf::ElfImage& image) noexcept {
    *this = CpuState{};
    msp = r[13] = image.initialMsp();
    const std::uint32_t rh = image.resetHandler();
    thumb = (rh & 1U) != 0U;
    instruction_address = r[15] = rh & ~std::uint32_t{1};
    xpsr = thumb ? xpsr_t : 0U;
    halted = !thumb;
    return thumb;
}

std::uint16_t CpuState::ipsr() const noexcept { return static_cast<std::uint16_t>(xpsr & xpsr_ipsr_mask); }
bool CpuState::inHandlerMode() const noexcept { return ipsr() != 0U; }
std::uint32_t& CpuState::activeSp() noexcept { return (inHandlerMode() || (control & 2U) == 0U) ? msp : psp; }
const std::uint32_t& CpuState::activeSp() const noexcept { return (inHandlerMode() || (control & 2U) == 0U) ? msp : psp; }

std::uint32_t CpuState::readRegister(const std::uint8_t i) const noexcept {
    if (i == 13U) return activeSp();
    if (i == 15U) return architecturalPcForRead();
    return i < r.size() ? r[i] : 0U;
}

void CpuState::writeRegister(const std::uint8_t i, const std::uint32_t v) noexcept {
    if (i >= r.size()) return;
    if (i == 13U) { activeSp() = v; r[13] = v; return; }
    r[i] = v;
}

std::uint32_t CpuState::currentInstrAddr() const noexcept { return instruction_address; }
std::uint32_t CpuState::architecturalPcForRead() const noexcept { return instruction_address + 4U; }

bool CpuState::branchWritePc(const std::uint32_t target) noexcept {
    if ((target & 1U) == 0U) return false;
    r[15] = target & ~std::uint32_t{1};
    thumb = true;
    xpsr |= xpsr_t;
    return true;
}

void CpuState::setItState(const std::uint8_t v) noexcept {
    it_state = v;
    xpsr = (xpsr & ~xpsr_it_mask)
        | (static_cast<std::uint32_t>(v & 0x03U) << 25U)
        | (static_cast<std::uint32_t>(v & 0xfcU) << 8U);
}

void CpuState::advanceIt() noexcept { setItState(advanceItState(it_state)); }

bool bitwiseEqual(const CpuState& a, const CpuState& b) noexcept {
    return a.r == b.r && a.xpsr == b.xpsr && a.msp == b.msp && a.psp == b.psp
        && a.primask == b.primask && a.basepri == b.basepri && a.faultmask == b.faultmask
        && a.control == b.control && a.thumb == b.thumb && a.halted == b.halted
        && a.fpscr == b.fpscr && a.it_state == b.it_state
        && a.fp_lazy_active == b.fp_lazy_active && a.fp_lazy_base == b.fp_lazy_base
        && a.exclusive_valid == b.exclusive_valid && a.exclusive_address == b.exclusive_address
        && a.exclusive_size == b.exclusive_size && a.event_register == b.event_register
        && a.pending_exception == b.pending_exception && a.pending_exc_return == b.pending_exc_return
        && a.instruction_address == b.instruction_address
        && std::memcmp(a.s.data(), b.s.data(), sizeof(a.s)) == 0;
}

bool RunResult::succeeded() const noexcept {
    return reason != StopReason::bus_fault && reason != StopReason::undefined_instruction
        && reason != StopReason::invalid_state;
}

CortexM4::CortexM4(mem::MemoryBus& memory) : memory_(memory) {}
CortexM4::~CortexM4() = default;

bool CortexM4::reset(const elf::ElfImage& image) noexcept {
    native_jit_.invalidate();
    return state_.reset(image);
}

JitStats CortexM4::jitStats() const noexcept {
    const auto& s = native_jit_.stats();
    return {s.compilations, s.executions, s.instructions, s.folded_idle_instructions, single_generic_};
}

void CortexM4::capture(DiagnosticSnapshot& d) const {
    d.next_pc = state_.r[15];
    d.registers = state_.r;
    d.registers[13] = state_.activeSp();
    d.xpsr = state_.xpsr;
}

void CortexM4::captureDiagnostic(DiagnosticSnapshot& d) const { capture(d); }

bool CortexM4::faultCanPreempt(const std::uint16_t n) const noexcept {
    return !system_ || system_->canTake(n, state_.primask, state_.basepri, state_.faultmask);
}

void CortexM4::enterLockup() noexcept {
    state_.pending_exception.reset();
    state_.pending_exc_return.reset();
    state_.halted = true;
    state_.instruction_address = state_.r[15] = 0xfffffffeU;
    state_.thumb = true;
}

void CortexM4::requestFault(const std::uint16_t n) noexcept {
    if (!system_ || (system_->faultEnabled(n) && faultCanPreempt(n))) {
        state_.pending_exception = n;
        return;
    }
    const auto hf = static_cast<std::uint16_t>(cortexm::ExceptionNumber::hard_fault);
    if (faultCanPreempt(hf)) {
        system_->setHfsrBits(cortexm::SystemControl::hfsr_forced);
        state_.pending_exception = hf;
    } else {
        enterLockup();
    }
}

void CortexM4::raiseUsageFault(const std::uint32_t cfsr, const std::uint32_t stacked_pc) noexcept {
    if (system_) system_->setCfsrBits(cfsr);
    requestFault(static_cast<std::uint16_t>(cortexm::ExceptionNumber::usage_fault));
    if (!state_.halted) state_.instruction_address = state_.r[15] = stacked_pc & ~1U;
}

bool CortexM4::escalateStopReason(
    const StopReason reason, const std::uint32_t pc,
    const std::uint32_t /*size*/, const DiagnosticSnapshot& diag) noexcept {
    if (!system_) return false;
    if (reason == StopReason::undefined_instruction) {
        raiseUsageFault(cortexm::SystemControl::cfsr_undefinstr, pc);
        return true;
    }
    if (reason == StopReason::invalid_state) {
        raiseUsageFault(cortexm::SystemControl::cfsr_invstate, pc);
        return true;
    }
    if (reason == StopReason::bus_fault) {
        const bool fetch = diag.bus_fault && diag.bus_fault->context.type == mem::AccessType::instruction_fetch;
        if (fetch) system_->setCfsrBits(cortexm::SystemControl::cfsr_ibuserr);
        else {
            system_->setCfsrBits(cortexm::SystemControl::cfsr_preciserr);
            if (diag.bus_fault) system_->setBfar(diag.bus_fault->address);
        }
        requestFault(static_cast<std::uint16_t>(cortexm::ExceptionNumber::bus_fault));
        if (!state_.halted) state_.instruction_address = state_.r[15] = pc & ~1U;
        return true;
    }
    return false;
}

std::optional<DecodedInstruction> CortexM4::fetchDecode(
    const std::uint32_t pc, std::uint32_t& raw_out, std::uint8_t& size_out) const noexcept {
    const mem::AccessContext ctx{mem::AccessType::instruction_fetch, pc};
    std::uint64_t lo = 0U, hi = 0U;
    if (!memory_.tryFastRead(pc, mem::AccessSize::halfword, lo, ctx)) return std::nullopt;
    const bool wide = is32BitThumbPrefix(static_cast<std::uint16_t>(lo));
    if (wide && (pc > std::numeric_limits<std::uint32_t>::max() - 2U
        || !memory_.tryFastRead(pc + 2U, mem::AccessSize::halfword, hi, ctx))) return std::nullopt;
    const auto d = wide ? decode32(static_cast<std::uint16_t>(lo), static_cast<std::uint16_t>(hi))
                        : decode16(static_cast<std::uint16_t>(lo));
    if (!d) return std::nullopt;
    raw_out = wide ? (static_cast<std::uint32_t>(lo) << 16U) | static_cast<std::uint32_t>(hi)
                   : static_cast<std::uint32_t>(lo);
    size_out = wide ? 4U : 2U;
    return d;
}

FastStepResult CortexM4::stepFast() {
    FastStepResult res;
    auto failDiag = [&](const StopReason reason, const std::uint32_t pc, const std::uint32_t raw,
                        const std::uint8_t sz, std::string msg, std::optional<mem::BusFault> bf,
                        const bool try_escalate) {
        res.reason = reason; res.raw = raw; res.instruction_size = sz;
        last_diagnostic_.instruction_address = pc; last_diagnostic_.raw = raw;
        last_diagnostic_.instruction_size = sz; last_diagnostic_.message = std::move(msg);
        last_diagnostic_.bus_fault = std::move(bf);
        if (try_escalate && escalateStopReason(reason, pc, sz, last_diagnostic_)) {
            res.reason = StopReason::step_complete; res.instructions = 1U; res.cycles = 1U;
        }
        capture(last_diagnostic_);
        return res;
    };

    if (state_.halted) [[unlikely]] {
        res.instruction_address = state_.r[15];
        return failDiag(StopReason::halted, state_.r[15], 0U, 0U, "CPU is halted", std::nullopt, false);
    }
    const std::uint32_t pc = state_.r[15];
    res.instruction_address = pc;
    if (!state_.thumb || (state_.xpsr & xpsr_t) == 0U || (pc & 1U) != 0U) [[unlikely]] {
        if (system_) {
            raiseUsageFault(cortexm::SystemControl::cfsr_invstate, pc);
            if (!state_.halted) {
                res.reason = StopReason::step_complete; res.instructions = 1U; res.cycles = 1U;
                capture(last_diagnostic_);
                return res;
            }
        }
        state_.halted = true;
        return failDiag(StopReason::invalid_state, pc, 0U, 0U, "invalid Cortex-M Thumb execution state", std::nullopt, false);
    }

    const mem::AccessContext fctx{mem::AccessType::instruction_fetch, pc};
    const auto first = memory_.read16(pc, fctx);
    if (!first) return failDiag(StopReason::bus_fault, pc, 0U, 0U, "instruction fetch failed", first.fault(), true);

    const bool wide = is32BitThumbPrefix(first.value());
    const std::uint8_t sz = wide ? 4U : 2U;
    std::uint16_t second_hw = 0U;
    if (wide) {
        const std::uint32_t partial = static_cast<std::uint32_t>(first.value()) << 16U;
        if (pc > std::numeric_limits<std::uint32_t>::max() - 2U) {
            mem::BusFault f{mem::BusFaultReason::address_overflow, pc, mem::AccessSize::word, fctx, {},
                            "32-bit instruction fetch wraps target address space"};
            return failDiag(StopReason::bus_fault, pc, partial, sz, "second instruction halfword fetch failed", f, false);
        }
        const auto second = memory_.read16(pc + 2U, fctx);
        if (!second) return failDiag(StopReason::bus_fault, pc, partial, sz, "second instruction halfword fetch failed", second.fault(), true);
        second_hw = second.value();
    }

    res.raw = wide ? (static_cast<std::uint32_t>(first.value()) << 16U) | second_hw : first.value();
    res.instruction_size = sz;
    auto dec = wide ? decode32(first.value(), second_hw) : decode16(first.value());
    if (!dec) {
        if (inItBlock(state_.it_state) && !conditionPasses(currentItCondition(state_.it_state), state_.xpsr)) {
            state_.instruction_address = pc;
            state_.r[15] = pc + sz;
            state_.advanceIt();
            res.reason = StopReason::step_complete; res.instructions = 1U; res.cycles = 1U;
            return res;
        }
        return failDiag(StopReason::undefined_instruction, pc, res.raw, sz, undefinedMessage(pc, res.raw, sz), std::nullopt, true);
    }

    const bool div_op = dec->kind == InstrKind::udiv || dec->kind == InstrKind::sdiv;
    res.suppress_loop_observation = dec->kind == InstrKind::bl || dec->kind == InstrKind::blx
        || (dec->kind == InstrKind::bx && dec->rm == 14U)
        || (dec->kind == InstrKind::mov && dec->rd == 15U && dec->rm == 14U)
        || ((dec->kind == InstrKind::pop || dec->kind == InstrKind::ldm) && (dec->register_list & (1U << 15U)) != 0U);

    const bool was_in_it = inItBlock(state_.it_state);
    const Condition cond = dec->kind == InstrKind::it ? Condition::al
        : (was_in_it ? currentItCondition(state_.it_state) : dec->condition);
    const bool passed = cond == Condition::al || conditionPasses(cond, state_.xpsr);
    const std::uint16_t base_cyc = !passed ? std::uint16_t{1U}
        : (div_op ? divideCycles(state_.readRegister(dec->rm)) : basePipelineCycles(*dec));

    std::optional<CpuState> restart;
    if (memory_.mmioTrapping()) restart.emplace(state_);
    state_.instruction_address = pc;
    state_.r[15] = pc + sz;
    const bool had_exc = state_.pending_exception.has_value();
    if (was_in_it && dec->set_flags && suppressImplicitFlagsInIt(dec->kind)) dec->set_flags = false;

    StopReason stop = StopReason::step_complete;
    if (passed) {
        if (isStoreKind(dec->kind)) state_.exclusive_valid = false;
        stop = execute(*dec, last_diagnostic_);
        ++single_generic_;
    }

    const bool precise_fault = !had_exc && state_.pending_exception
        && *state_.pending_exception >= 3U && *state_.pending_exception <= 6U;
    res.reason = stop;
    res.instructions = 1U;
    res.cycles = base_cyc;
    if (passed && stop == StopReason::step_complete && state_.r[15] != pc + sz) {
        res.cycles = static_cast<std::uint16_t>(res.cycles + takenBranchPenalty(dec->kind));
    }
    if (stop != StopReason::step_complete) [[unlikely]] {
        last_diagnostic_.instruction_address = pc;
        last_diagnostic_.raw = res.raw;
        last_diagnostic_.instruction_size = sz;
        if (stop == StopReason::synchronization_required && restart) {
            state_ = *restart; res.instructions = 0U; res.cycles = 0U;
        } else if (stop != StopReason::synchronization_required
                   && escalateStopReason(stop, pc, sz, last_diagnostic_)) {
            stop = res.reason = StopReason::step_complete;
            res.instructions = 1U; res.cycles = base_cyc;
        }
        capture(last_diagnostic_);
    }
    if (dec->kind != InstrKind::it && was_in_it
        && (!passed || (stop == StopReason::step_complete && !precise_fault && res.instructions != 0U))) {
        state_.advanceIt();
    }
    return res;
}

RunResult CortexM4::step() {
    const FastStepResult f = stepFast();
    RunResult r{f.reason, f.instructions, f.cycles, {}};
    if (f.reason == StopReason::step_complete) {
        r.diagnostic.instruction_address = f.instruction_address;
        r.diagnostic.raw = f.raw;
        r.diagnostic.instruction_size = f.instruction_size;
        capture(r.diagnostic);
    } else {
        r.diagnostic = last_diagnostic_;
    }
    return r;
}

RunResult CortexM4::run(const std::uint64_t budget) {
    RunResult agg;
    agg.reason = StopReason::instruction_budget;
    agg.diagnostic.instruction_address = state_.r[15];
    capture(agg.diagnostic);
    FastStepResult one;
    for (std::uint64_t i = 0U; i < budget; ++i) {
        one = stepFast();
        agg.instructions += one.instructions;
        agg.cycles += one.cycles;
        if (one.reason != StopReason::step_complete) {
            agg.reason = one.reason;
            agg.diagnostic = last_diagnostic_;
            return agg;
        }
    }
    if (budget != 0U) {
        agg.diagnostic.instruction_address = one.instruction_address;
        agg.diagnostic.raw = one.raw;
        agg.diagnostic.instruction_size = one.instruction_size;
    }
    capture(agg.diagnostic);
    return agg;
}

const char* stopReasonName(const StopReason r) noexcept {
    switch (r) {
    case StopReason::step_complete: return "step-complete";
    case StopReason::instruction_budget: return "instruction-budget";
    case StopReason::breakpoint: return "breakpoint";
    case StopReason::halted: return "halted";
    case StopReason::bus_fault: return "bus-fault";
    case StopReason::synchronization_required: return "synchronization-required";
    case StopReason::undefined_instruction: return "undefined-instruction";
    case StopReason::invalid_state: return "invalid-state";
    }
    return "unknown";
}

} // namespace fil::cpu
