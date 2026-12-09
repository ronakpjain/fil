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

[[nodiscard]] bool isStoreKind(const InstrKind kind) noexcept {
    switch (kind) {
    case InstrKind::str:
    case InstrKind::strb:
    case InstrKind::strh:
    case InstrKind::strd:
    case InstrKind::stm:
    case InstrKind::push:
    case InstrKind::vstr:
    case InstrKind::vstm:
        return true;
    default:
        return false;
    }
}

[[nodiscard]] bool suppressImplicitFlagsInIt(const InstrKind kind) noexcept {
    switch (kind) {
    case InstrKind::mov:
    case InstrKind::add:
    case InstrKind::adc:
    case InstrKind::sub:
    case InstrKind::sbc:
    case InstrKind::rsb:
    case InstrKind::and_:
    case InstrKind::orr:
    case InstrKind::eor:
    case InstrKind::bic:
    case InstrKind::mvn:
    case InstrKind::orn:
    case InstrKind::mul:
    case InstrKind::lsl:
    case InstrKind::lsr:
    case InstrKind::asr:
    case InstrKind::ror:
    case InstrKind::rrx:
        return true;
    default:
        return false;
    }
}

[[nodiscard]] std::string undefinedMessage(
    const std::uint32_t pc, const std::uint32_t raw, const std::uint8_t size
) {
    std::ostringstream output;
    output << "unimplemented instruction pc=0x" << std::hex << std::setw(8)
           << std::setfill('0') << pc << " raw" << std::dec
           << static_cast<std::uint32_t>(size * 8U) << "=0x" << std::hex
           << std::setw(size == 2U ? 4 : 8) << raw;
    return output.str();
}

} // namespace

bool CpuState::reset(const elf::ElfImage& image) noexcept {
    *this = CpuState{};
    msp = image.initialMsp();
    r[13] = msp;
    const std::uint32_t reset_handler = image.resetHandler();
    thumb = (reset_handler & 1U) != 0U;
    r[15] = reset_handler & ~std::uint32_t{1};
    instruction_address = r[15];
    xpsr = thumb ? xpsr_t : 0U;
    halted = !thumb;
    return thumb;
}

std::uint16_t CpuState::ipsr() const noexcept {
    return static_cast<std::uint16_t>(xpsr & xpsr_ipsr_mask);
}

bool CpuState::inHandlerMode() const noexcept { return ipsr() != 0U; }

std::uint32_t& CpuState::activeSp() noexcept {
    return (inHandlerMode() || (control & 0x2U) == 0U) ? msp : psp;
}

const std::uint32_t& CpuState::activeSp() const noexcept {
    return (inHandlerMode() || (control & 0x2U) == 0U) ? msp : psp;
}

std::uint32_t CpuState::readRegister(const std::uint8_t index) const noexcept {
    if (index == 13U) return activeSp();
    if (index == 15U) return architecturalPcForRead();
    return index < r.size() ? r[index] : 0U;
}

void CpuState::writeRegister(const std::uint8_t index, const std::uint32_t value) noexcept {
    if (index >= r.size()) return;
    if (index == 13U) {
        activeSp() = value;
        r[13] = value;
        return;
    }
    r[index] = value;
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

void CpuState::setItState(const std::uint8_t value) noexcept {
    it_state = value;
    xpsr &= ~xpsr_it_mask;
    xpsr |= (static_cast<std::uint32_t>(value & 0x03U) << 25U)
        | (static_cast<std::uint32_t>(value & 0xfcU) << 8U);
}

void CpuState::advanceIt() noexcept { setItState(advanceItState(it_state)); }

bool bitwiseEqual(const CpuState& left, const CpuState& right) noexcept {
    if (left.r != right.r || left.xpsr != right.xpsr || left.msp != right.msp
        || left.psp != right.psp || left.primask != right.primask
        || left.basepri != right.basepri || left.faultmask != right.faultmask
        || left.control != right.control || left.thumb != right.thumb
        || left.halted != right.halted || left.fpscr != right.fpscr
        || left.it_state != right.it_state || left.fp_lazy_active != right.fp_lazy_active
        || left.fp_lazy_base != right.fp_lazy_base
        || left.exclusive_valid != right.exclusive_valid
        || left.exclusive_address != right.exclusive_address
        || left.exclusive_size != right.exclusive_size
        || left.event_register != right.event_register
        || left.pending_exception != right.pending_exception
        || left.pending_exc_return != right.pending_exc_return
        || left.instruction_address != right.instruction_address) {
        return false;
    }
    return std::memcmp(left.s.data(), right.s.data(), sizeof(left.s)) == 0;
}

bool RunResult::succeeded() const noexcept {
    return reason != StopReason::bus_fault
        && reason != StopReason::undefined_instruction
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
    return JitStats{
        s.compilations,
        s.executions,
        s.instructions,
        s.folded_idle_instructions,
        single_generic_,
    };
}

void CortexM4::capture(DiagnosticSnapshot& diagnostic) const {
    diagnostic.next_pc = state_.r[15];
    diagnostic.registers = state_.r;
    diagnostic.registers[13] = state_.activeSp();
    diagnostic.xpsr = state_.xpsr;
}

void CortexM4::captureDiagnostic(DiagnosticSnapshot& diagnostic) const { capture(diagnostic); }

bool CortexM4::faultCanPreempt(const std::uint16_t exception_number) const noexcept {
    return system_ == nullptr
        || system_->canTake(exception_number, state_.primask, state_.basepri, state_.faultmask);
}

void CortexM4::enterLockup() noexcept {
    state_.pending_exception.reset();
    state_.pending_exc_return.reset();
    state_.halted = true;
    state_.r[15] = 0xfffffffeU;
    state_.instruction_address = state_.r[15];
    state_.thumb = true;
}

void CortexM4::requestFault(const std::uint16_t exception_number) noexcept {
    if (system_ == nullptr) {
        state_.pending_exception = exception_number;
        return;
    }
    if (system_->faultEnabled(exception_number) && faultCanPreempt(exception_number)) {
        state_.pending_exception = exception_number;
        return;
    }
    if (faultCanPreempt(static_cast<std::uint16_t>(cortexm::ExceptionNumber::hard_fault))) {
        system_->setHfsrBits(cortexm::SystemControl::hfsr_forced);
        state_.pending_exception = static_cast<std::uint16_t>(cortexm::ExceptionNumber::hard_fault);
    } else {
        enterLockup();
    }
}

void CortexM4::raiseUsageFault(
    const std::uint32_t cfsr_bits, const std::uint32_t stacked_pc
) noexcept {
    if (system_ != nullptr) system_->setCfsrBits(cfsr_bits);
    requestFault(static_cast<std::uint16_t>(cortexm::ExceptionNumber::usage_fault));
    if (!state_.halted) {
        state_.r[15] = stacked_pc & ~std::uint32_t{1};
        state_.instruction_address = state_.r[15];
    }
}

bool CortexM4::escalateStopReason(
    const StopReason reason, const std::uint32_t pc,
    const std::uint32_t /*instruction_size*/, const DiagnosticSnapshot& diagnostic
) noexcept {
    if (system_ == nullptr) return false;
    switch (reason) {
    case StopReason::undefined_instruction:
        raiseUsageFault(cortexm::SystemControl::cfsr_undefinstr, pc);
        return true;
    case StopReason::invalid_state:
        raiseUsageFault(cortexm::SystemControl::cfsr_invstate, pc);
        return true;
    case StopReason::bus_fault: {
        const bool fetch = diagnostic.bus_fault
            && diagnostic.bus_fault->context.type == mem::AccessType::instruction_fetch;
        if (fetch) {
            system_->setCfsrBits(cortexm::SystemControl::cfsr_ibuserr);
        } else {
            system_->setCfsrBits(cortexm::SystemControl::cfsr_preciserr);
            if (diagnostic.bus_fault) system_->setBfar(diagnostic.bus_fault->address);
        }
        requestFault(static_cast<std::uint16_t>(cortexm::ExceptionNumber::bus_fault));
        if (!state_.halted) {
            state_.r[15] = pc & ~std::uint32_t{1};
            state_.instruction_address = state_.r[15];
        }
        return true;
    }
    default:
        return false;
    }
}

std::optional<DecodedInstruction> CortexM4::fetchDecode(
    const std::uint32_t pc, std::uint32_t& raw_out, std::uint8_t& size_out
) const noexcept {
    const mem::AccessContext context{mem::AccessType::instruction_fetch, pc};
    std::uint64_t first = 0U;
    if (!memory_.tryFastRead(pc, mem::AccessSize::halfword, first, context)) return std::nullopt;
    const bool wide = is32BitThumbPrefix(static_cast<std::uint16_t>(first));
    std::uint64_t second = 0U;
    if (wide && (pc > std::numeric_limits<std::uint32_t>::max() - 2U
        || !memory_.tryFastRead(pc + 2U, mem::AccessSize::halfword, second, context))) {
        return std::nullopt;
    }
    const auto decoded = wide
        ? decode32(static_cast<std::uint16_t>(first), static_cast<std::uint16_t>(second))
        : decode16(static_cast<std::uint16_t>(first));
    if (!decoded) return std::nullopt;
    raw_out = wide ? (static_cast<std::uint32_t>(first) << 16U) | static_cast<std::uint32_t>(second)
                   : static_cast<std::uint32_t>(first);
    size_out = wide ? 4U : 2U;
    return decoded;
}

FastStepResult CortexM4::stepFast() {
    FastStepResult result;
    if (state_.halted) [[unlikely]] {
        result.reason = StopReason::halted;
        result.instruction_address = state_.r[15];
        last_diagnostic_.instruction_address = state_.r[15];
        last_diagnostic_.message = "CPU is halted";
        last_diagnostic_.bus_fault.reset();
        capture(last_diagnostic_);
        return result;
    }

    const std::uint32_t pc = state_.r[15];
    result.instruction_address = pc;
    if (!state_.thumb || (state_.xpsr & xpsr_t) == 0U || (pc & 1U) != 0U) [[unlikely]] {
        if (system_ != nullptr) {
            raiseUsageFault(cortexm::SystemControl::cfsr_invstate, pc);
            if (!state_.halted) {
                result.reason = StopReason::step_complete;
                result.instructions = 1U;
                result.cycles = 1U;
                capture(last_diagnostic_);
                return result;
            }
        }
        state_.halted = true;
        result.reason = StopReason::invalid_state;
        last_diagnostic_.instruction_address = pc;
        last_diagnostic_.message = "invalid Cortex-M Thumb execution state";
        last_diagnostic_.bus_fault.reset();
        capture(last_diagnostic_);
        return result;
    }

    const mem::AccessContext fetch_context{mem::AccessType::instruction_fetch, pc};
    const auto first = memory_.read16(pc, fetch_context);
    if (!first) {
        result.reason = StopReason::bus_fault;
        last_diagnostic_.instruction_address = pc;
        last_diagnostic_.raw = 0U;
        last_diagnostic_.instruction_size = 0U;
        last_diagnostic_.bus_fault = first.fault();
        last_diagnostic_.message = "instruction fetch failed";
        if (escalateStopReason(StopReason::bus_fault, pc, 0U, last_diagnostic_)) {
            result.reason = StopReason::step_complete;
            result.instructions = 1U;
            result.cycles = 1U;
        }
        capture(last_diagnostic_);
        return result;
    }

    const bool wide = is32BitThumbPrefix(first.value());
    const std::uint8_t instruction_size = wide ? 4U : 2U;
    std::uint16_t second_halfword = 0U;
    if (wide) {
        if (pc > std::numeric_limits<std::uint32_t>::max() - 2U) {
            mem::BusFault fault;
            fault.reason = mem::BusFaultReason::address_overflow;
            fault.address = pc;
            fault.size = mem::AccessSize::word;
            fault.context = fetch_context;
            fault.message = "32-bit instruction fetch wraps target address space";
            result.reason = StopReason::bus_fault;
            result.raw = static_cast<std::uint32_t>(first.value()) << 16U;
            result.instruction_size = instruction_size;
            last_diagnostic_.instruction_address = pc;
            last_diagnostic_.raw = result.raw;
            last_diagnostic_.instruction_size = instruction_size;
            last_diagnostic_.bus_fault = std::move(fault);
            last_diagnostic_.message = "second instruction halfword fetch failed";
            capture(last_diagnostic_);
            return result;
        }
        const auto second = memory_.read16(pc + 2U, fetch_context);
        if (!second) {
            result.reason = StopReason::bus_fault;
            result.raw = static_cast<std::uint32_t>(first.value()) << 16U;
            result.instruction_size = instruction_size;
            last_diagnostic_.instruction_address = pc;
            last_diagnostic_.raw = result.raw;
            last_diagnostic_.instruction_size = instruction_size;
            last_diagnostic_.bus_fault = second.fault();
            last_diagnostic_.message = "second instruction halfword fetch failed";
            if (escalateStopReason(StopReason::bus_fault, pc, instruction_size, last_diagnostic_)) {
                result.reason = StopReason::step_complete;
                result.instructions = 1U;
                result.cycles = 1U;
            }
            capture(last_diagnostic_);
            return result;
        }
        second_halfword = second.value();
    }

    result.raw = wide
        ? (static_cast<std::uint32_t>(first.value()) << 16U) | second_halfword
        : first.value();
    result.instruction_size = instruction_size;
    auto decoded = wide ? decode32(first.value(), second_halfword) : decode16(first.value());
    if (!decoded) {
        if (inItBlock(state_.it_state)
            && !conditionPasses(currentItCondition(state_.it_state), state_.xpsr)) {
            state_.instruction_address = pc;
            state_.r[15] = pc + instruction_size;
            state_.advanceIt();
            result.reason = StopReason::step_complete;
            result.instructions = 1U;
            result.cycles = 1U;
            return result;
        }
        result.reason = StopReason::undefined_instruction;
        last_diagnostic_.instruction_address = pc;
        last_diagnostic_.raw = result.raw;
        last_diagnostic_.instruction_size = instruction_size;
        last_diagnostic_.message = undefinedMessage(pc, result.raw, instruction_size);
        last_diagnostic_.bus_fault.reset();
        if (escalateStopReason(StopReason::undefined_instruction, pc, instruction_size, last_diagnostic_)) {
            result.reason = StopReason::step_complete;
            result.instructions = 1U;
            result.cycles = 1U;
        }
        capture(last_diagnostic_);
        return result;
    }

    const bool divide_form = decoded->kind == InstrKind::udiv || decoded->kind == InstrKind::sdiv;
    result.suppress_loop_observation = decoded->kind == InstrKind::bl
        || decoded->kind == InstrKind::blx
        || (decoded->kind == InstrKind::bx && decoded->rm == 14U)
        || (decoded->kind == InstrKind::mov && decoded->rd == 15U && decoded->rm == 14U)
        || ((decoded->kind == InstrKind::pop || decoded->kind == InstrKind::ldm)
            && (decoded->register_list & (std::uint16_t{1U} << 15U)) != 0U);

    const bool was_in_it = inItBlock(state_.it_state);
    const Condition effective_condition = decoded->kind == InstrKind::it
        ? Condition::al
        : (was_in_it ? currentItCondition(state_.it_state) : decoded->condition);
    const bool condition_passed = effective_condition == Condition::al
        || conditionPasses(effective_condition, state_.xpsr);
    const std::uint16_t base_cycles = !condition_passed ? std::uint16_t{1U}
        : (divide_form ? divideCycles(state_.readRegister(decoded->rm))
                       : basePipelineCycles(*decoded));

    std::optional<CpuState> restart_state;
    if (memory_.mmioTrapping()) restart_state.emplace(state_);
    state_.instruction_address = pc;
    state_.r[15] = pc + instruction_size;
    const bool had_pending_exception = state_.pending_exception.has_value();
    if (was_in_it && decoded->set_flags && suppressImplicitFlagsInIt(decoded->kind)) {
        decoded->set_flags = false;
    }

    StopReason stop = StopReason::step_complete;
    if (condition_passed) {
        if (isStoreKind(decoded->kind)) state_.exclusive_valid = false;
        stop = execute(*decoded, last_diagnostic_);
        ++single_generic_;
    }

    const bool raised_precise_fault = !had_pending_exception
        && state_.pending_exception.has_value()
        && *state_.pending_exception >= 3U && *state_.pending_exception <= 6U;
    result.reason = stop;
    result.instructions = 1U;
    result.cycles = base_cycles;
    if (condition_passed && stop == StopReason::step_complete && state_.r[15] != pc + instruction_size) {
        result.cycles = static_cast<std::uint16_t>(result.cycles + takenBranchPenalty(decoded->kind));
    }
    if (stop != StopReason::step_complete) [[unlikely]] {
        last_diagnostic_.instruction_address = pc;
        last_diagnostic_.raw = result.raw;
        last_diagnostic_.instruction_size = instruction_size;
        if (stop == StopReason::synchronization_required && restart_state) {
            state_ = *restart_state;
            result.instructions = 0U;
            result.cycles = 0U;
        }
        if (stop != StopReason::synchronization_required
            && escalateStopReason(stop, pc, instruction_size, last_diagnostic_)) {
            stop = StopReason::step_complete;
            result.reason = StopReason::step_complete;
            result.instructions = 1U;
            result.cycles = base_cycles;
        }
        capture(last_diagnostic_);
    }
    const bool slot_completed = !condition_passed
        || (stop == StopReason::step_complete && !raised_precise_fault && result.instructions != 0U);
    if (decoded->kind != InstrKind::it && was_in_it && slot_completed) {
        state_.advanceIt();
    }
    return result;
}

bool CortexM4::peekPredictableCycles(std::uint16_t& cycles_out) const noexcept {
    return peekPipelineCycles(cycles_out, false);
}

bool CortexM4::peekCycleUpperBound(std::uint16_t& cycles_out) const noexcept {
    return peekPipelineCycles(cycles_out, true);
}

bool CortexM4::peekPipelineCycles(std::uint16_t& cycles_out, const bool upper_bound) const noexcept {
    if (state_.halted) return false;
    const std::uint32_t pc = state_.r[15];
    if (!state_.thumb || (state_.xpsr & xpsr_t) == 0U || (pc & 1U) != 0U) return false;
    std::uint32_t raw = 0U;
    std::uint8_t size = 0U;
    const auto instruction = fetchDecode(pc, raw, size);
    if (!instruction) return false;
    const auto& d = *instruction;
    const std::uint32_t fallthrough = pc + size;
    bool loaded_target = d.kind == InstrKind::tbb || d.kind == InstrKind::tbh
        || ((d.kind == InstrKind::ldm || d.kind == InstrKind::pop)
            && (d.register_list & (std::uint16_t{1U} << 15U)) != 0U)
        || (d.rd == 15U && (d.kind == InstrKind::mov || d.kind == InstrKind::ldr
            || d.kind == InstrKind::ldrb || d.kind == InstrKind::ldrh
            || d.kind == InstrKind::ldrsb || d.kind == InstrKind::ldrsh
            || d.kind == InstrKind::ldrd));
    if (loaded_target && !upper_bound) return false;
    const Condition effective = d.kind == InstrKind::it ? Condition::al
        : (inItBlock(state_.it_state) ? currentItCondition(state_.it_state) : d.condition);
    if (!conditionPasses(effective, state_.xpsr)) {
        cycles_out = 1U;
        return true;
    }
    if (d.kind == InstrKind::udiv || d.kind == InstrKind::sdiv) {
        cycles_out = divideCycles(state_.readRegister(d.rm));
        return true;
    }
    if (upper_bound && (loaded_target || d.rd == 15U || d.ra == 15U || (d.writeback && d.rn == 15U))) {
        cycles_out = static_cast<std::uint16_t>(basePipelineCycles(d) + takenBranchPenalty(d.kind));
        return true;
    }
    std::uint16_t base = basePipelineCycles(d);
    bool branch_taken = false;
    switch (d.kind) {
    case InstrKind::b:
    case InstrKind::bl: {
        const auto target = static_cast<std::uint32_t>(
            static_cast<std::int64_t>(pc) + 4 + d.branch_offset) & ~1U;
        branch_taken = target != fallthrough;
        break;
    }
    case InstrKind::bx:
    case InstrKind::blx: {
        const std::uint32_t target = state_.readRegister(d.rm);
        if (d.kind == InstrKind::bx && isExceptionReturn(target)) break;
        if ((target & 1U) == 0U) {
            if (!upper_bound) return false;
            cycles_out = static_cast<std::uint16_t>(base + takenBranchPenalty(d.kind));
            return true;
        }
        branch_taken = (target & ~1U) != fallthrough;
        break;
    }
    case InstrKind::cbz:
    case InstrKind::cbnz: {
        const bool zero = state_.readRegister(d.rn) == 0U;
        const bool take = d.kind == InstrKind::cbz ? zero : !zero;
        branch_taken = take && ((state_.architecturalPcForRead() + d.imm) & ~1U) != fallthrough;
        break;
    }
    default:
        break;
    }
    cycles_out = static_cast<std::uint16_t>(base + (branch_taken ? takenBranchPenalty(d.kind) : 0U));
    return true;
}

RunResult CortexM4::step() {
    const FastStepResult fast = stepFast();
    RunResult result;
    result.reason = fast.reason;
    result.instructions = fast.instructions;
    result.cycles = fast.cycles;
    if (fast.reason == StopReason::step_complete) {
        result.diagnostic.instruction_address = fast.instruction_address;
        result.diagnostic.raw = fast.raw;
        result.diagnostic.instruction_size = fast.instruction_size;
        capture(result.diagnostic);
    } else {
        result.diagnostic = last_diagnostic_;
    }
    return result;
}

RunResult CortexM4::run(const std::uint64_t instruction_budget) {
    RunResult aggregate;
    aggregate.reason = StopReason::instruction_budget;
    aggregate.diagnostic.instruction_address = state_.r[15];
    capture(aggregate.diagnostic);
    FastStepResult one;
    for (std::uint64_t count = 0U; count < instruction_budget; ++count) {
        one = stepFast();
        aggregate.instructions += one.instructions;
        aggregate.cycles += one.cycles;
        if (one.reason != StopReason::step_complete) {
            aggregate.reason = one.reason;
            aggregate.diagnostic = last_diagnostic_;
            return aggregate;
        }
    }
    if (instruction_budget != 0U) {
        aggregate.diagnostic.instruction_address = one.instruction_address;
        aggregate.diagnostic.raw = one.raw;
        aggregate.diagnostic.instruction_size = one.instruction_size;
    }
    capture(aggregate.diagnostic);
    return aggregate;
}

const char* stopReasonName(const StopReason reason) noexcept {
    switch (reason) {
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
