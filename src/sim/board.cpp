#include "fil/sim/board.hpp"

#include "fil/common/format.hpp"
#include "fil/common/numeric.hpp"
#include "fil/cortexm/exceptions.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/debug/itm.hpp"
#include "fil/debug/watchpoints.hpp"
#include "fil/mem/mcu_map.hpp"
#include "fil/sim/wide_arith.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <utility>

namespace fil::sim {
namespace {
constexpr std::uint64_t nanoseconds_per_second = 1'000'000'000ULL;

SimTimeNs cycleTimeQuotient(const std::uint64_t numerator, const std::uint64_t frequency) noexcept {
    switch (frequency) {
    case 16'000'000U: return numerator / 16'000'000U;
    case 170'000'000U: return numerator / 170'000'000U;
    default: return numerator / frequency;
    }
}

Error runtimeError(std::string message) { return Error{ErrorCategory::runtime, std::move(message), std::nullopt}; }
} // namespace

bool BoardRunResult::succeeded() const noexcept {
    return reason == BoardStopReason::target_reached || reason == BoardStopReason::breakpoint
        || reason == BoardStopReason::halted || reason == BoardStopReason::instruction_budget
        || reason == BoardStopReason::time_budget || reason == BoardStopReason::synchronization_required;
}

Board::Board(
    config::BoardConfig config, config::McuConfig mcu, elf::ElfImage image, EventLoop* shared_event_loop,
    TraceRecorder* shared_trace ) : config_(std::move(config)), mcu_config_(std::move(mcu)), image_(std::move(image)) {
    if (shared_event_loop == nullptr) {
        owned_event_loop_ = std::make_unique<EventLoop>();
        event_loop_ = owned_event_loop_.get();
    } else { event_loop_ = shared_event_loop; }
    if (shared_trace == nullptr) {
        owned_trace_ = std::make_unique<TraceRecorder>();
        trace_ = owned_trace_.get();
    } else { trace_ = shared_trace; }
}

Board::~Board() = default;

Result<std::unique_ptr<Board>> Board::load(
    const config::BoardConfig& config, const bool strict_mmio, EventLoop* shared_event_loop, TraceRecorder* shared_trace ) {
    auto mcu = config::loadMcuConfig(config.mcu_path);
    if (!mcu) return mcu.error();
    if (!mcu.value().isSingleCortexM()) {
        return Error{ErrorCategory::config,
                     "MCU '" + mcu.value().name + "' requires the heterogeneous SoC runtime; the STM32G4 board supports one Cortex-M core",
                     std::nullopt};
    }
    auto image = elf::load(config.elf_path, config.vector_base);
    if (!image) return image.error();
    auto board = std::unique_ptr<Board>(new Board(
        config, std::move(mcu).value(), std::move(image).value(), shared_event_loop, shared_trace));
    auto initialized = board->initialize(strict_mmio);
    if (!initialized) return initialized.error();
    return board;
}

Result<void> Board::initialize(const bool strict_mmio) {
    system_ = std::make_unique<cortexm::SystemControl>(image_.vectorBase());
    itm_ = std::make_unique<debug::ItmStimulus>(config_.name + ".itm", trace_);
    itm_ports_ = std::make_unique<debug::ItmStimulusPorts>(*itm_, event_loop_);
    system_->attachItm(*itm_ports_);
    auto peripherals = stm32g4::Stm32G4::create(
        *event_loop_, *trace_, *system_, true, mcu_config_.hse_hz);
    if (!peripherals) return peripherals.error();
    peripherals_ = std::move(peripherals).value();
    peripherals_->setTraceSourcePrefix(config_.name);
    peripherals_->router().setLenient(!strict_mmio);
    return reset();
}

std::vector<cpu::JitSpan> Board::recentJitSpans() const {
    std::vector<cpu::JitSpan> spans;
    spans.reserve(jit_span_count_);
    const auto start = (jit_span_head_ + jit_spans_.size() - jit_span_count_) % jit_spans_.size();
    for (std::size_t i = 0; i < jit_span_count_; ++i) {
        spans.push_back(jit_spans_[(start + i) % jit_spans_.size()]);
    }
    return spans;
}

Result<void> Board::reset() {
    if (!system_ || !peripherals_) return runtimeError("board reset before peripheral initialization");
    profile_.clear();
    jit_span_head_ = jit_span_count_ = 0U;
    if (owned_event_loop_) event_loop_->clear();
    itm_->clear();
    system_->reset(image_.vectorBase());
    peripherals_->reset();
    auto mapped = mem::buildMcuMemoryMap(mcu_config_, image_, {peripherals_->mmio(), *system_});
    if (!mapped) return mapped.error();
    memory_ = std::move(mapped).value();
    peripherals_->attachMemory(memory_);
    auto configured = peripherals_->configure(config_);
    if (!configured) return configured.error();
    return resetCore(false);
}

Result<void> Board::resetCore(const bool use_live_vectors) {
    cpu_ = std::make_unique<cpu::CortexM4>(memory_);
    cpu_->setSystemControl(system_.get());
    cpu_->setProfile(mcu_config_.cpus.front().m_profile);
    if (!cpu_->reset(image_)) return runtimeError("CPU rejected validated reset vectors");
    if (use_live_vectors) {
        const mem::AccessContext debug_read{mem::AccessType::debug};
        const auto sp = memory_.read32(image_.vectorBase(), debug_read);
        const auto pc = memory_.read32(image_.vectorBase() + 4U, debug_read);
        if (!sp || !pc || (pc.value() & 1U) == 0U) { cpu_->state().halted = true; return runtimeError("CPU rejected live reset vectors"); }
        auto& state = cpu_->state();
        state.msp = state.r[13] = sp.value();
        state.instruction_address = state.r[15] = pc.value() & ~std::uint32_t{1};
    }
    exceptions_ = std::make_unique<cortexm::ExceptionController>(memory_, *system_);
    clock_ = {};
    loop_observations_.reset();
    loop_observation_generation_ = 1U;
    have_last_fetch_ = false;
    last_fetch_end_ = 0U;
    return {};
}

SimTimeNs Board::accountCycles(const std::uint64_t cycles) {
    system_->advanceCycles(cycles);
    return clock_.account(cycles, peripherals_->rcc().systemClockHz());
}

SimTimeNs CycleClock::account(const std::uint64_t cycles, const std::uint64_t frequency) noexcept {
    if (frequency == 0U) { time_fraction_ = 0U; return 0U; }
    if (cycles <= (std::numeric_limits<std::uint64_t>::max() - time_fraction_) / nanoseconds_per_second) {
        const std::uint64_t numerator = cycles * nanoseconds_per_second + time_fraction_;
        const SimTimeNs elapsed = cycleTimeQuotient(numerator, frequency);
        time_fraction_ = numerator - elapsed * frequency;
        return elapsed;
    }
    const auto q = wideMulDiv(cycles, nanoseconds_per_second, frequency);
    const std::uint64_t rem_sum = q.rem + time_fraction_;
    const std::uint64_t carry = rem_sum / frequency;
    time_fraction_ = rem_sum - carry * frequency;
    if (q.high != 0U || carry > std::numeric_limits<SimTimeNs>::max() - q.low) { return std::numeric_limits<SimTimeNs>::max(); }
    return q.low + carry;
}

SimTimeNs Board::advanceTime(const std::uint64_t cycles) {
    const SimTimeNs elapsed = accountCycles(cycles);
    if (elapsed != 0U) { advanceEvents(*event_loop_, elapsed, owner_slice_active_); }
    return elapsed;
}

SimTimeNs Board::elapsedForCycles(const std::uint64_t cycles) const noexcept {
    return clock_.elapsed(cycles, peripherals_->rcc().systemClockHz());
}

std::uint64_t Board::cyclesBeforeHorizon(
    const SimTimeNs now, const std::optional<SimTimeNs> horizon ) const noexcept {
    return clock_.before(peripherals_->rcc().systemClockHz(), now, horizon, system_->cyclesUntilSysTickInterrupt());
}

std::uint64_t CycleClock::before(const std::uint64_t frequency, const SimTimeNs now,
                                 const std::optional<SimTimeNs> horizon,
                                 const std::optional<std::uint64_t> interrupt) const noexcept {
    if (frequency == 0U || time_fraction_ >= frequency) return 0U;
    if (interrupt && *interrupt == 0U) return 0U;
    std::uint64_t credit = interrupt ? *interrupt - 1U : std::numeric_limits<std::uint64_t>::max();
    if (horizon) {
        if (*horizon <= now) return 0U;
        const std::uint64_t delta_ns = *horizon - now;
        if (delta_ns <= std::numeric_limits<std::uint64_t>::max() / frequency) {
            const std::uint64_t numerator = delta_ns * frequency - 1U;
            credit = std::min(credit, numerator >= time_fraction_ ? (numerator - time_fraction_) / nanoseconds_per_second : 0U);
        } else {
            const auto q = wideMulDiv(delta_ns, frequency, nanoseconds_per_second);
            if (q.high == 0U) credit = std::min(credit, q.low > 0U ? q.low - 1U : 0U);
        }
    }
    return credit;
}

bool Board::isAtPureIdleLoop() const noexcept {
    if (boundaryWorkPending() || data_bus_timing_enabled_) return false;
    const auto& state = cpu_->state();
    if (state.halted || !state.thumb || state.it_state != 0U || state.exclusive_valid || (system_->ccr() & (1U << 3U)) != 0U) {
        return false;
    }
    const auto& flash = peripherals_->flash();
    const std::uint32_t pc = state.r[15];
    return cpu_->nativeJit().isPureIdleLoop(
        pc, memory_, flash.acrGeneration(), flash.fetchStallCycles(pc, true), flash.fetchStallCycles(pc, false));
}

std::optional<SimTimeNs> Board::nextLocalWakeTime(
    const SimTimeNs now, const EventOwner owner ) const noexcept {
    std::optional<SimTimeNs> wake = event_loop_->nextScheduledTime(owner);
    if (const auto systick = system_->cyclesUntilSysTickInterrupt()) {
        const SimTimeNs at = saturatingAdd(now, elapsedForCycles(*systick));
        if (!wake || at < *wake) wake = at;
    }
    return wake;
}

std::optional<cpu::NativeRunResult> Board::runNativeSpan(
    const std::uint64_t max_instructions, const SimTimeNs now, const std::optional<SimTimeNs> horizon ) {
    if (data_bus_timing_enabled_ || max_instructions == 0U || boundaryWorkPending() || (system_->ccr() & (1U << 3U)) != 0U) {
        return std::nullopt;
    }
    const std::uint64_t cycle_credit = cyclesBeforeHorizon(now, horizon);
    if (cycle_credit == 0U) return std::nullopt;
    const auto& flash = peripherals_->flash();
    const std::uint32_t pc = cpu_->state().r[15];
    const auto res = cpu_->nativeJit().execute(
        cpu_->state(), memory_, max_instructions, cycle_credit, flash.acrGeneration(),
        flash.fetchStallCycles(pc, true), flash.fetchStallCycles(pc, false), have_last_fetch_, last_fetch_end_);
    if (!res.retired_any) return std::nullopt;
    const auto reason = res.reason == cpu::NativeExitReason::fallback
        ? cpu::JitSpanReason::fallback
        : res.reason == cpu::NativeExitReason::uncompiled
            ? cpu::JitSpanReason::uncompiled
            : res.reason == cpu::NativeExitReason::budget ? cpu::JitSpanReason::budget : cpu::JitSpanReason::invalid;
    jit_spans_[jit_span_head_] = cpu::JitSpan{res.entry_pc, res.next_pc, res.last_instr_addr, res.instructions,
                                              res.cycles, reason, res.folded_idle};
    jit_span_head_ = (jit_span_head_ + 1U) % jit_spans_.size();
    jit_span_count_ = std::min(jit_span_count_ + 1U, jit_spans_.size());
    have_last_fetch_ = true;
    last_fetch_end_ = res.last_fetch_end;
    return res;
}

cpu::FastStepResult Board::stepSingleWithFetchTiming() {
    const auto& flash = peripherals_->flash();
    std::optional<mem::MemoryBus::DataTimingScope> data_timing;
    if (data_bus_timing_enabled_) {
        memory_.setFlashDataLatency(static_cast<std::uint8_t>(flash.waitStates()));
        data_timing.emplace(memory_);
    }
    auto result = cpu_->stepFast();
    if (result.instructions == 0U || result.instruction_size == 0U) return result;
    const bool sequential = have_last_fetch_ && result.instruction_address == last_fetch_end_;
    last_fetch_end_ = result.instruction_address + result.instruction_size;
    have_last_fetch_ = true;
    const std::uint32_t stall = flash.fetchStallCycles(result.instruction_address, sequential);
    const std::uint32_t data_stall = data_timing ? data_timing->cycles() : 0U;
    result.cycles = static_cast<std::uint16_t>(result.cycles + stall + data_stall);
    return result;
}

Board::ConcurrentStepResult Board::beginConcurrentStep(const bool trace_instructions) {
    const cpu::FastStepResult result = stepSingleWithFetchTiming();
    if (trace_instructions && result.instructions != 0U) {
        trace_->record(event_loop_->now(), config_.name, "instr",
            {{"pc", hex32(result.instruction_address)}, {"raw", hex32(result.raw)}});
    }
    if (result.instructions == 0U) return ConcurrentStepResult{result, 0U};
    return ConcurrentStepResult{result, accountCycles(result.cycles)};
}

bool Board::boundaryWorkPending() const noexcept {
    const auto& state = cpu_->state();
    if (state.pending_exc_return || state.pending_exception || system_->resetRequested() || peripherals_->resetRequested()) { return true; }
    return system_->hasTakablePending(state.primask, state.basepri, state.faultmask);
}

/** @brief Debugger stop message for the current PC, if it hits the selected stop set. */
std::optional<std::string> Board::debugStopMessage(const BoardRunOptions& run) const {
    return run.debugStop(cpu_->state().r[15], 1U);
}

void Board::stopAtWatchpoint(BoardRunResult& result, const WatchpointStop& hit) {
    result.reason = BoardStopReason::watchpoint;
    result.watchpoint = hit;
    result.message = "watchpoint hit at " + hex32(hit.address) + (hit.write ? " (write)" : " (read)");
}

std::optional<WatchpointStop> Board::watchpointHit(
    const std::span<const Watchpoint> watchpoints, const std::span<const mem::MemoryBus::AccessWatchEntry> accesses ) const {
    for (const auto& access : accesses) {
        const std::uint64_t access_end = static_cast<std::uint64_t>(access.address) + access.width;
        for (const auto& wp : watchpoints) {
            const std::uint64_t wp_end = static_cast<std::uint64_t>(wp.address) + wp.length;
            if (wp.length == 0U || access.address >= wp_end || wp.address >= access_end) continue;
            if (wp.access == Watchpoint::Access::write && !access.write) continue;
            if (wp.access == Watchpoint::Access::read && access.write) continue;
            return WatchpointStop{wp.address, access.write};
        }
    }
    return std::nullopt;
}

std::optional<Board::BoundaryStop> Board::settleInstructionBoundary() {
    if (!boundaryWorkPending()) [[likely]] return std::nullopt;
    return settleInstructionBoundarySlow();
}

std::optional<Board::BoundaryStop> Board::settleInstructionBoundarySlow() {
    if (const auto watchdog = peripherals_->takeWatchdogResetRequest()) {
        system_->reset(image_.vectorBase());
        peripherals_->reset();
        const bool window = *watchdog == stm32g4::WatchdogReset::window;
        peripherals_->rcc().setWatchdogResetCause(window);
        if (const auto restarted = resetCore(true); !restarted) {
            return BoundaryStop{BoardStopReason::architectural_fault, restarted.error().message};
        }
        trace_->record(event_loop_->now(), config_.name, "watchdog_reset",
            {{"source", window ? "WWDG" : "IWDG"}});
        return std::nullopt;
    }

    if (cpu_->state().pending_exc_return) {
        const std::uint32_t exc_return = *cpu_->state().pending_exc_return;
        cpu_->state().pending_exc_return.reset();
        auto returned = exceptions_->exceptionReturn(cpu_->state(), exc_return);
        if (!returned) { return BoundaryStop{BoardStopReason::architectural_fault, returned.error().message}; }
        if (trace_->records("exception_return")) {
            trace_->record(event_loop_->now(), config_.name, "exception_return",
                {{"exc_return", hex32(exc_return)}});
        }
        invalidateLoopObservations();
    }

    if (cpu_->state().pending_exception) {
        const std::uint16_t exception_number = *cpu_->state().pending_exception;
        cpu_->state().pending_exception.reset();
        auto entered = exceptions_->enter(cpu_->state(), exception_number);
        if (!entered) { return BoundaryStop{BoardStopReason::architectural_fault, entered.error().message}; }
        if (trace_->records("exception_enter")) {
            trace_->record(event_loop_->now(), config_.name, "exception_enter",
                {{"exception", std::to_string(exception_number)}});
        }
        invalidateLoopObservations();
    }

    if (system_->hasEnabledPending()) {
        auto pending = exceptions_->enterPending(cpu_->state());
        if (!pending) { return BoundaryStop{BoardStopReason::architectural_fault, pending.error().message}; }
        if (pending.value()) {
            if (trace_->records("exception_enter")) {
                trace_->record(event_loop_->now(), config_.name, "exception_enter",
                    {{"exception", std::to_string(cpu_->state().ipsr())}});
            }
            invalidateLoopObservations();
        }
    }

    if (system_->consumeResetRequest()) { return BoundaryStop{BoardStopReason::reset_requested, "firmware requested reset"}; }
    return std::nullopt;
}

std::optional<Board::ProvenLoop> Board::detectSpin(
    const cpu::FastStepResult& step, const BoardRunResult& run, SpinProgress& progress, std::uint64_t threshold) {
    const auto logical_instructions = run.instructions;
    const auto logical_cycles = run.cycles;
    const std::uint32_t boundary_pc = cpu_->state().r[15];
    if (step.reason != cpu::StopReason::step_complete || step.suppress_loop_observation || boundary_pc > step.instruction_address) {
        return std::nullopt;
    }
    if (!loop_observations_) loop_observations_ = std::make_unique<std::array<LoopObservation, 64>>();
    auto& obs = (*loop_observations_)[(boundary_pc >> 1U) % loop_observations_->size()];
    const std::uint64_t side_gen = memory_.sideEffectGeneration();
    const std::uint64_t clock_hz = peripherals_->rcc().systemClockHz();
    const std::uint64_t flash_gen = peripherals_->flash().acrGeneration();
    if (obs.valid && obs.generation == loop_observation_generation_ && obs.boundary_pc == boundary_pc && obs.clock_hz == clock_hz
        && obs.flash_acr_generation == flash_gen && obs.side_effect_generation == side_gen && cpu::bitwiseEqual(obs.state, cpu_->state())
        && logical_instructions > obs.instructions && logical_cycles > obs.cycles) {
        ProvenLoop loop{
            boundary_pc, logical_instructions - obs.instructions, logical_cycles - obs.cycles};
        obs.instructions = logical_instructions;
        obs.cycles = logical_cycles;
        if (progress.pc != boundary_pc) progress = {boundary_pc, 0U};
        progress.instructions += loop.instructions_per_iteration;
        if (progress.instructions < threshold) return std::nullopt;
        return loop;
    }
    obs.valid = true;
    obs.generation = loop_observation_generation_;
    obs.boundary_pc = boundary_pc;
    obs.state = cpu_->state();
    obs.side_effect_generation = side_gen;
    obs.instructions = logical_instructions;
    obs.cycles = logical_cycles;
    obs.clock_hz = clock_hz;
    obs.flash_acr_generation = flash_gen;
    return std::nullopt;
}

void Board::addRetiredInstructions(const std::uint64_t instructions) noexcept {
    retired_instructions_ = saturatingAdd(retired_instructions_, instructions);
}

void Board::invalidateLoopObservations() noexcept {
    ++loop_observation_generation_;
    if (loop_observation_generation_ == 0U) { loop_observations_.reset(); loop_observation_generation_ = 1U; }
}

BoardRunResult Board::cpuFailure(const cpu::FastStepResult& result) const {
    cpu::RunResult detailed;
    detailed.reason = result.reason;
    detailed.instructions = result.instructions;
    detailed.cycles = result.cycles;
    detailed.diagnostic = cpu_->lastDiagnostic();
    return cpuFailure(detailed);
}

BoardRunResult Board::cpuFailure(const cpu::RunResult& result) const {
    BoardRunResult board;
    board.cycles = result.cycles;
    board.instructions = result.instructions;
    board.time_ns = event_loop_->now();
    board.diagnostic = result.diagnostic;
    board.message = result.diagnostic.message;
    if (const elf::ElfSymbol* symbol = image_.symbolAtOrBefore(result.diagnostic.instruction_address)) {
        const std::uint32_t offset = result.diagnostic.instruction_address - symbol->address;
        board.message += " symbol=" + symbol->name + "+" + hex32(offset);
    }
    switch (result.reason) {
    case cpu::StopReason::breakpoint: board.reason = BoardStopReason::breakpoint; break;
    case cpu::StopReason::halted: board.reason = BoardStopReason::halted; break;
    case cpu::StopReason::undefined_instruction: board.reason = BoardStopReason::unimplemented_instruction; break;
    case cpu::StopReason::bus_fault:
    case cpu::StopReason::invalid_state: board.reason = BoardStopReason::architectural_fault; break;
    case cpu::StopReason::synchronization_required: board.reason = BoardStopReason::synchronization_required; break;
    case cpu::StopReason::instruction_budget: board.reason = BoardStopReason::instruction_budget; break;
    case cpu::StopReason::step_complete: board.reason = BoardStopReason::host_error; break;
    }
    return board;
}

BoardRunResult Board::runOwnerSlice(const BoardRunOptions& options) {
    struct Scope {
        bool& active;
        bool previous;
        explicit Scope(bool& value) : active(value), previous(value) { active = true; }
        ~Scope() { active = previous; }
    } scope(owner_slice_active_);
    if (options.max_instructions != 0U) {
        if (auto boundary = settleInstructionBoundary()) {
            BoardRunResult result;
            result.reason = boundary->reason;
            result.message = std::move(boundary->message);
            result.time_ns = event_loop_->now();
            cpu_->captureDiagnostic(result.diagnostic);
            return result;
        }
    }
    return run(options);
}

BoardRunResult Board::run(const BoardRunOptions& options) {
    const auto exclusive_execution = event_loop_->useExclusiveExecution();
    static_cast<void>(exclusive_execution);
    BoardRunResult aggregate;
    aggregate.reason = BoardStopReason::instruction_budget;
    SpinProgress spin;
    profiling_enabled_ = options.profile;
    peripherals_->setAdcDecimation(options.adc_decimation);
    const ExecutionWindow window(*event_loop_, options, owner_slice_active_);

    auto* const watchpoint_controller = options.watchpoint_controller;
    const bool watch_accesses_enabled = !options.watchpoints.empty() || (watchpoint_controller != nullptr && !watchpoint_controller->empty());
    AccessWatchGuard access_watch(memory_, watch_accesses_enabled);
    const bool native_eligible = options.canBatch() && cpu::NativeJit::hostSupported()
        && !options.detect_spin && !watch_accesses_enabled;

    while (window.remaining(aggregate.instructions)) {
        if (watchpoint_controller != nullptr && watchpoint_controller->stopped()) {
            aggregate.reason = BoardStopReason::watchpoint;
            aggregate.message = "watchpoint controller is stopped";
            break;
        }
        if (peripherals_->resetRequested()) {
            if (const auto boundary = settleInstructionBoundarySlow()) {
                aggregate.reason = boundary->reason;
                aggregate.message = boundary->message;
                break;
            }
        }
        if (auto message = debugStopMessage(options)) {
            aggregate.reason = BoardStopReason::target_reached;
            aggregate.message = std::move(*message);
            break;
        }
        if (window.expired()) {
            aggregate.reason = BoardStopReason::time_budget;
            aggregate.message = "simulated-time budget exhausted";
            break;
        }

        // Unified native JIT fast path: retires entire basic blocks / loops up to the
        // earliest event, SysTick, or deadline boundary, then falls through for 1 exact step.
        if (native_eligible) {
            const auto horizon = window.horizon();
            const auto native = runNativeSpan(
                window.remaining(aggregate.instructions), event_loop_->now(), horizon);
            if (native) {
                aggregate.instructions += native->instructions;
                aggregate.cycles += native->cycles;
                aggregate.diagnostic.instruction_address = native->last_instr_addr;
                recordProfile(native->last_instr_addr, native->instructions);
                static_cast<void>(advanceTime(native->cycles));
                if (auto boundary = settleInstructionBoundary()) {
                    aggregate.reason = boundary->reason;
                    aggregate.message = std::move(boundary->message);
                    break;
                }
                if (native->reason == cpu::NativeExitReason::uncompiled) continue;
                if (aggregate.instructions >= options.max_instructions) break;
                if (window.expired()) {
                    aggregate.reason = BoardStopReason::time_budget;
                    aggregate.message = "simulated-time budget exhausted";
                    break;
                }
            }
        }

        if (watch_accesses_enabled) memory_.clearAccessWatchLog();
        const auto result = stepSingleWithFetchTiming();
        aggregate.instructions += result.instructions;
        aggregate.cycles += result.cycles;
        aggregate.diagnostic.instruction_address = result.instruction_address;
        aggregate.diagnostic.raw = result.raw;
        aggregate.diagnostic.instruction_size = result.instruction_size;
        recordProfile(result.instruction_address, result.instructions);
        if (options.trace_instructions) {
            window.instruction(*trace_, config_.name, result.instruction_address, result.raw);
        }
        static_cast<void>(advanceTime(result.cycles));
        if (result.reason != cpu::StopReason::step_complete) {
            BoardRunResult failure = cpuFailure(result);
            failure.instructions = aggregate.instructions;
            failure.cycles = aggregate.cycles;
            return failure;
        }

        const auto watch_count = watch_accesses_enabled ? memory_.accessWatchLog().size() : 0U;
        if (auto boundary = settleInstructionBoundary()) {
            aggregate.reason = boundary->reason;
            aggregate.message = std::move(boundary->message);
            break;
        }
        if (watch_count != 0U) {
            const auto accesses = memory_.accessWatchLog().first(watch_count);
            auto hit = watchpointHit(options.watchpoints, accesses);
            if (watchpoint_controller != nullptr) {
                for (const auto& access : accesses) {
                    const auto trigger = watchpoint_controller->observe({
                        event_loop_->now(), access.pc, access.address, access.width, access.write, access.old_value, access.value});
                    if (!trigger) continue;
                    debug::recordWatchpoint(*trace_, config_.name, *trigger);
                    if (!trigger->stopped) continue;
                    if (!hit) hit = WatchpointStop{trigger->address, trigger->write};
                    break;
                }
            }
            if (hit) {
                stopAtWatchpoint(aggregate, *hit);
                break;
            }
        }

        if (!options.detect_spin) continue;
        const auto loop = detectSpin(result, aggregate, spin, options.spin_threshold);
        if (!loop) continue;
        aggregate.reason = BoardStopReason::spin_detected;
        aggregate.message = "exact-state loop at " + hex32(loop->boundary_pc)
            + " period_instructions=" + std::to_string(loop->instructions_per_iteration)
            + " period_cycles=" + std::to_string(loop->cycles_per_iteration);
        trace_->record(event_loop_->now(), config_.name, "spin_detected",
            {{"pc", hex32(loop->boundary_pc)}, {"period_instructions", std::to_string(loop->instructions_per_iteration)},
             {"period_cycles", std::to_string(loop->cycles_per_iteration)}});
        break;
    }

    aggregate.time_ns = event_loop_->now();
    cpu_->captureDiagnostic(aggregate.diagnostic);
    if (aggregate.instructions == options.max_instructions && aggregate.message.empty()) {
        aggregate.reason = BoardStopReason::instruction_budget;
        aggregate.message = "instruction budget exhausted";
    }
    return aggregate;
}

std::string_view boardStopReasonName(const BoardStopReason reason) noexcept {
    switch (reason) {
    case BoardStopReason::target_reached: return "target-reached";
    case BoardStopReason::breakpoint: return "breakpoint";
    case BoardStopReason::watchpoint: return "watchpoint";
    case BoardStopReason::halted: return "halted";
    case BoardStopReason::instruction_budget: return "instruction-budget";
    case BoardStopReason::time_budget: return "time-budget";
    case BoardStopReason::spin_detected: return "spin-detected";
    case BoardStopReason::unimplemented_instruction: return "unimplemented-instruction";
    case BoardStopReason::architectural_fault: return "architectural-fault";
    case BoardStopReason::reset_requested: return "reset-requested";
    case BoardStopReason::synchronization_required: return "synchronization-required";
    case BoardStopReason::host_error: return "host-error";
    }
    return "unknown";
}
} // namespace fil::sim
