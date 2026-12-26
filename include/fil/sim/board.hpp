#pragma once

/** @file board.hpp
 *  @brief One deterministic MCU/firmware instance and bounded execution loop.
 */

#include "fil/common/result.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/sim/event_loop.hpp"
#include "fil/sim/execution.hpp"
#include "fil/sim/profile.hpp"
#include "fil/sim/trace.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace fil::cortexm {
class ExceptionController;
class SystemControl;
}
namespace fil::debug {
class ItmStimulus;
class ItmStimulusPorts;
class WatchpointController;
}
namespace fil::stm32g4 {
class Stm32G4;
}

namespace fil::sim {
class World;

/** @brief One host-side data watchpoint checked after each guest instruction. */
struct Watchpoint {
    enum class Access : std::uint8_t { write, read, access };
    std::uint32_t address{0};
    std::uint32_t length{1};
    Access access{Access::write};
};

/** @brief Stable board-level reason a bounded simulation stopped. */
enum class BoardStopReason : std::uint8_t {
    target_reached,
    breakpoint,
    watchpoint,
    halted,
    instruction_budget,
    time_budget,
    spin_detected,
    unimplemented_instruction,
    architectural_fault,
    reset_requested,
    synchronization_required,
    host_error,
};

/** @brief User-selected run limits and optional diagnostics. */
struct BoardRunOptions : ExecutionOptions<std::uint32_t> {
    std::span<const Watchpoint> watchpoints;
    bool detect_spin{false};
    std::uint64_t spin_threshold{1'000'000};
    std::uint32_t adc_decimation{1};
    debug::WatchpointController* watchpoint_controller{nullptr};
};

/** @brief Matched data access reported by a watchpoint stop. */
struct WatchpointStop {
    std::uint32_t address{0};
    bool write{false};
};

/** @brief Aggregate result and final CPU diagnostic for a board run. */
struct BoardRunResult {
    BoardStopReason reason{BoardStopReason::instruction_budget};
    std::optional<WatchpointStop> watchpoint;
    std::uint64_t instructions{0};
    std::uint64_t cycles{0};
    SimTimeNs time_ns{0};
    cpu::DiagnosticSnapshot diagnostic;
    std::string message;

    [[nodiscard]] bool succeeded() const noexcept;
};

/** @brief Loaded and wired firmware board instance. */
class Board {
public:
    /** @brief Result of executing and charging one board step or native span. */
    struct ConcurrentStepResult {
        cpu::FastStepResult cpu_result;
        SimTimeNs elapsed_ns{0};
    };

    /** @brief Loads config references, ELF, MCU map, CPU, and peripherals. */
    [[nodiscard]] static Result<std::unique_ptr<Board>> load(
        const config::BoardConfig& config, bool strict_mmio = false, EventLoop* shared_event_loop = nullptr, TraceRecorder* shared_trace = nullptr );

    ~Board();
    Board(const Board&) = delete;
    Board& operator=(const Board&) = delete;

    /** @brief Rebuilds reset memory and resets CPU/system/peripheral state. */
    [[nodiscard]] Result<void> reset();

    /** @brief Charge data-bus stalls during checked execution. Set between runs. */
    void setDataBusTimingEnabled(bool enabled) noexcept { data_bus_timing_enabled_ = enabled; }

    /** @brief Runs until a configured boundary or architectural failure. */
    [[nodiscard]] BoardRunResult run(const BoardRunOptions& options);

    [[nodiscard]] cpu::CortexM4& cpu() noexcept { return *cpu_; }
    [[nodiscard]] const cpu::CortexM4& cpu() const noexcept { return *cpu_; }
    [[nodiscard]] mem::MemoryBus& memory() noexcept { return memory_; }
    [[nodiscard]] const mem::MemoryBus& memory() const noexcept { return memory_; }
    [[nodiscard]] const elf::ElfImage& image() const noexcept { return image_; }
    [[nodiscard]] EventLoop& eventLoop() noexcept { return *event_loop_; }
    [[nodiscard]] TraceRecorder& trace() noexcept { return *trace_; }
    [[nodiscard]] debug::ItmStimulus& itm() noexcept { return *itm_; }
    [[nodiscard]] stm32g4::Stm32G4& peripherals() noexcept { return *peripherals_; }
    [[nodiscard]] const stm32g4::Stm32G4& peripherals() const noexcept { return *peripherals_; }
    [[nodiscard]] const cortexm::SystemControl& systemControl() const noexcept { return *system_; }
    [[nodiscard]] const cortexm::ExceptionController& exceptions() const noexcept { return *exceptions_; }
    [[nodiscard]] const config::BoardConfig& config() const noexcept { return config_; }
    [[nodiscard]] const config::McuConfig& mcuConfig() const noexcept { return mcu_config_; }

    /**
     * @brief Instructions committed for this board across World runs since load.
     *
     * Charged by the scheduler where a committed slice enters the per-board run
     * totals. Inspect at a scheduler boundary, e.g. in a window callback.
     */
    [[nodiscard]] std::uint64_t retiredInstructions() const noexcept { return retired_instructions_; }

    /** @brief Enables or disables weighted PC profile recording for subsequent steps. */
    void setProfilingEnabled(bool enabled) noexcept { profiling_enabled_ = enabled; }
    void recordProfile(std::uint64_t pc, std::uint64_t instructions) noexcept {
        if (profiling_enabled_) profile_.record(pc, instructions);
    }
    [[nodiscard]] const ProfileSampler& profile() const noexcept { return profile_; }
    [[nodiscard]] ProfileSummary profileSummary(std::size_t top = 8U) const { return profile_.summary(top); }
    /** @brief Recent native JIT spans, oldest to newest. */
    [[nodiscard]] std::vector<cpu::JitSpan> recentJitSpans() const;

private:
    friend class World;

    struct BoundaryStop {
        BoardStopReason reason{BoardStopReason::host_error};
        std::string message;
    };

    struct LoopObservation {
        bool valid{false};
        std::uint64_t generation{0};
        std::uint32_t boundary_pc{0};
        cpu::CpuState state{};
        std::uint64_t side_effect_generation{0};
        std::uint64_t instructions{0};
        std::uint64_t cycles{0};
        std::uint64_t clock_hz{0};
        std::uint64_t flash_acr_generation{0};
    };

    struct AccessWatchGuard {
        mem::MemoryBus& memory;
        bool previous;
        AccessWatchGuard(mem::MemoryBus& bus, const bool enabled) : memory(bus), previous(bus.accessWatchLogEnabled()) {
            memory.setAccessWatchLog(enabled);
        }
        ~AccessWatchGuard() { memory.setAccessWatchLog(previous); }
        AccessWatchGuard(const AccessWatchGuard&) = delete;
        AccessWatchGuard& operator=(const AccessWatchGuard&) = delete;
    };

    struct SpinProgress {
        std::optional<std::uint32_t> pc;
        std::uint64_t instructions{0};
    };

    struct ProvenLoop {
        std::uint32_t boundary_pc{0};
        std::uint64_t instructions_per_iteration{0};
        std::uint64_t cycles_per_iteration{0};
    };

    Board(
        config::BoardConfig config, config::McuConfig mcu, elf::ElfImage image, EventLoop* shared_event_loop, TraceRecorder* shared_trace );
    [[nodiscard]] Result<void> initialize(bool strict_mmio);
    [[nodiscard]] Result<void> resetCore(bool use_live_vectors);

    /** @brief Runs one owner-domain slice for World's bounded-window scheduler. */
    [[nodiscard]] BoardRunResult runOwnerSlice(const BoardRunOptions& options);

    /** @brief Executes one checked instruction and accrues cycles without moving shared time. */
    [[nodiscard]] ConcurrentStepResult beginConcurrentStep(bool trace_instructions);

    /** @brief True if the board is currently parked in a compiled pure-idle self-loop. */
    [[nodiscard]] bool isAtPureIdleLoop() const noexcept;

    /** @brief Earliest local time at which SysTick or an owner event can wake this board. */
    [[nodiscard]] std::optional<SimTimeNs> nextLocalWakeTime(SimTimeNs now, EventOwner owner) const noexcept;

    /** @brief Executes up to `max_instructions` natively without crossing `horizon` or SysTick. */
    [[nodiscard]] std::optional<cpu::NativeRunResult> runNativeSpan(
        std::uint64_t max_instructions, SimTimeNs now, std::optional<SimTimeNs> horizon);

    [[nodiscard]] SimTimeNs accountCycles(std::uint64_t cycles);
    [[nodiscard]] SimTimeNs advanceTime(std::uint64_t cycles);
    [[nodiscard]] SimTimeNs elapsedForCycles(std::uint64_t cycles) const noexcept;
    [[nodiscard]] std::uint64_t cyclesBeforeHorizon(
        SimTimeNs now, std::optional<SimTimeNs> horizon) const noexcept;
    [[nodiscard]] cpu::FastStepResult stepSingleWithFetchTiming();
    [[nodiscard]] bool boundaryWorkPending() const noexcept;
    [[nodiscard]] std::optional<BoundaryStop> settleInstructionBoundary();
    [[nodiscard]] std::optional<BoundaryStop> settleInstructionBoundarySlow();
    [[nodiscard]] std::optional<WatchpointStop> watchpointHit(
        std::span<const Watchpoint> watchpoints, std::span<const mem::MemoryBus::AccessWatchEntry> accesses) const;
    [[nodiscard]] std::optional<std::string> debugStopMessage(const BoardRunOptions& run) const;
    static void stopAtWatchpoint(BoardRunResult& result, const WatchpointStop& hit);
    [[nodiscard]] std::optional<ProvenLoop> detectSpin(const cpu::FastStepResult& step, const BoardRunResult& run,
                                                       SpinProgress& progress, std::uint64_t threshold);
    /** @brief Adds one committed instruction batch to the cumulative retirement count. */
    void addRetiredInstructions(std::uint64_t instructions) noexcept;
    void invalidateLoopObservations() noexcept;
    [[nodiscard]] BoardRunResult cpuFailure(const cpu::RunResult& result) const;
    [[nodiscard]] BoardRunResult cpuFailure(const cpu::FastStepResult& result) const;

    config::BoardConfig config_;
    config::McuConfig mcu_config_;
    elf::ElfImage image_;
    std::unique_ptr<EventLoop> owned_event_loop_;
    std::unique_ptr<TraceRecorder> owned_trace_;
    EventLoop* event_loop_{nullptr};
    TraceRecorder* trace_{nullptr};
    std::unique_ptr<cortexm::SystemControl> system_;
    std::unique_ptr<debug::ItmStimulus> itm_;
    std::unique_ptr<debug::ItmStimulusPorts> itm_ports_;
    std::unique_ptr<stm32g4::Stm32G4> peripherals_;
    mem::MemoryBus memory_;
    std::unique_ptr<cpu::CortexM4> cpu_;
    ProfileSampler profile_;
    bool profiling_enabled_{false};
    std::array<cpu::JitSpan, 64> jit_spans_{};
    std::size_t jit_span_head_{0};
    std::size_t jit_span_count_{0};
    std::unique_ptr<cortexm::ExceptionController> exceptions_;
    CycleClock clock_;
    std::uint64_t retired_instructions_{0};
    bool data_bus_timing_enabled_{false};
    bool owner_slice_active_{false};
    std::uint32_t last_fetch_end_{0};
    bool have_last_fetch_{false};
    std::unique_ptr<std::array<LoopObservation, 64>> loop_observations_;
    std::uint64_t loop_observation_generation_{1U};
};

/** @brief Stable lowercase stop-reason name for CLI/trace output. */
[[nodiscard]] std::string_view boardStopReasonName(BoardStopReason reason) noexcept;
} // namespace fil::sim
