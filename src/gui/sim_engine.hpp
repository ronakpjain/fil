#pragma once

/** @file sim_engine.hpp
 *  @brief Integrated in-process FIL simulation engine for the desktop visualizer.
 */

#include "thumb_disasm.hpp"

#include "cli/network_setup.hpp"
#include "fil/config/config.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/sim/profile.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/world.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace fil::gui {

/** @brief One 32-bit word read non-invasively from a board's active stack. */
struct StackWord {
    std::uint32_t address{0};
    std::uint32_t value{0};
    std::string symbol;
    bool is_exc_return{false};
};

/** @brief One profiled PC hotspot with a resolved symbol label. */
struct CpuHotspot {
    std::uint64_t pc{0};
    std::uint64_t instructions{0};
    std::string symbol;
};

/** @brief Complete side-effect-free snapshot of one running Cortex-M4 board. */
struct FullCpuSnapshot {
    std::uint64_t time_ns{0};
    std::uint64_t instructions{0};
    std::uint64_t cycles{0};
    std::uint64_t clock_hz{16'000'000U};
    double mips{0.0};
    double cpi{0.0};

    // Architectural integer + special registers.
    std::array<std::uint32_t, 16> regs{};
    std::uint32_t xpsr{0};
    std::uint32_t msp{0};
    std::uint32_t psp{0};
    std::uint32_t primask{0};
    std::uint32_t basepri{0};
    std::uint32_t faultmask{0};
    std::uint32_t control{0};
    std::uint8_t it_state{0};
    bool thumb{true};
    bool halted{false};
    bool exclusive_valid{false};
    std::uint32_t exclusive_address{0};
    bool event_register{false};
    bool fp_lazy_active{false};
    std::uint32_t fp_lazy_base{0};

    // FPv4-SP-D16 state.
    std::array<float, 32> s{};
    std::uint32_t fpscr{0};

    // Execution engine telemetry (JIT vs idle folding vs interpreter).
    cpu::JitStats jit{};
    double native_ratio{0.0};
    double idle_ratio{0.0};
    double interp_ratio{0.0};

    // System control (SysTick, NVIC, SCB, DWT) & exception nesting.
    cortexm::SystemControl::Snapshot sys{};
    std::vector<std::uint16_t> active_exceptions;
    std::array<std::uint8_t, 240> irq_priorities{};
    bool fpu_enabled{false};

    // Symbolized location, initial stack, disassembly around PC, and stack words.
    std::string symbol;
    std::string mcu_name;
    std::uint32_t initial_msp{0};
    std::vector<DisasmLine> disasm;
    std::vector<StackWord> stack;

    // Number of core/special register changes compared to the previous sample.
    unsigned changes{0};

    // Uniform CPU state snapshot, weighted PC profile and recent native spans.
    cpu::CpuStateSnapshot state;
    sim::ProfileSummary profile;
    std::vector<CpuHotspot> hotspots;
    std::vector<cpu::JitSpan> jit_spans;
};

/** @brief Direct read-only snapshot of one GPIO port. */
struct GpioPortState {
    std::uint32_t modes{0};
    std::uint16_t levels{0};
    std::uint16_t outputs{0};
    std::uint16_t external{0};
};

/** @brief Simulation pacing presets for the integrated desktop engine. */
enum class SimSpeed : std::uint8_t {
    slow_0_1x = 0,
    half_0_5x = 1,
    realtime_1x = 2,
    max_unpaced = 3,
};

/** @brief Owns a live fil::sim::World directly in-process for zero-latency visualization. */
class SimEngine {
public:
    using TraceCallback = std::function<void(const sim::TraceRecord&)>;

    SimEngine() = default;
    ~SimEngine();
    SimEngine(const SimEngine&) = delete;
    SimEngine& operator=(const SimEngine&) = delete;

    /** @brief Loads a board or network JSON configuration directly in-process. */
    Result<void> load(const std::filesystem::path& config_path, bool strict_mmio = false,
                      TraceCallback trace_callback = {});

    /** @brief Reloads the currently loaded configuration from reset state. */
    Result<void> reset();

    /** @brief Advances simulation time for one GUI frame (bounded wall budget). */
    void tick(double frame_wall_seconds);

    /** @brief Steps exact instructions across all boards (or one board) while paused. */
    void stepInstructions(std::uint64_t count, std::optional<std::size_t> only_board = std::nullopt);

    /** @brief Advances exact simulated nanoseconds (e.g. +1 ms) and captures samples. */
    void stepTimeNs(std::uint64_t delta_ns);

    /** @brief Captures a fresh snapshot for every board right now (appended to 128-sample history). */
    void sampleAllBoards();

    /** @brief Non-invasively reads one board's GPIO port state. */
    std::optional<GpioPortState> readGpio(std::size_t board_index, std::size_t port_index) const;

    /** @brief Non-invasively reads all cataloged registers for one peripheral on one board. */
    std::vector<std::uint32_t> readPeripheral(std::size_t board_index, std::size_t catalog_index) const;

    /** @brief Applies an external ADC input count (0..4095) directly on the target board. */
    Result<void> setAdc(std::size_t board_index, std::size_t adc_index, std::uint8_t channel, std::uint16_t value);

    /** @brief Drives or releases an external GPIO pin (action: 0=low, 1=high, 2=release). */
    Result<void> setGpio(std::size_t board_index, std::size_t port_index, std::uint8_t pin, std::uint8_t action);

    /** @brief Injects a CAN / CAN-FD frame directly onto a virtual CAN bus. */
    Result<void> injectCan(std::size_t bus_index, const devices::CanFrame& frame);

    void setPaused(bool paused) noexcept { paused_ = paused; }
    [[nodiscard]] bool paused() const noexcept { return paused_; }
    void setSpeed(SimSpeed speed) noexcept { speed_ = speed; }
    [[nodiscard]] SimSpeed speed() const noexcept { return speed_; }

    [[nodiscard]] bool loaded() const noexcept { return session_.has_value(); }
    [[nodiscard]] bool ended() const noexcept { return ended_; }
    [[nodiscard]] bool failed() const noexcept { return failed_; }
    [[nodiscard]] const std::string& endMessage() const noexcept { return end_message_; }

    [[nodiscard]] const std::filesystem::path& configPath() const noexcept { return config_path_; }
    [[nodiscard]] const std::string& networkName() const noexcept { return network_name_; }
    [[nodiscard]] const std::vector<std::string>& boards() const noexcept { return board_names_; }
    [[nodiscard]] const std::vector<std::string>& buses() const noexcept { return bus_names_; }

    [[nodiscard]] std::uint64_t simTimeNs() const noexcept;
    [[nodiscard]] double realtimeRatio() const noexcept { return realtime_ratio_; }
    [[nodiscard]] double aggregateMips() const noexcept;
    [[nodiscard]] std::size_t parallelLanes() const noexcept { return parallel_lanes_; }

    [[nodiscard]] const std::deque<FullCpuSnapshot>& cpuHistory(std::size_t board_index) const;
    [[nodiscard]] const FullCpuSnapshot* latestCpu(std::size_t board_index) const noexcept;

    /** @brief Direct read-only access to the underlying World (nullptr if not loaded). */
    [[nodiscard]] const sim::World* world() const noexcept {
        return session_ ? session_->world.get() : nullptr;
    }

private:
    struct BoardMetrics {
        std::uint64_t total_cycles{0};
        std::uint64_t prev_instructions{0};
        std::uint64_t prev_cycles{0};
        std::uint64_t prev_time_ns{0};
        cpu::JitStats prev_jit{};
        std::deque<FullCpuSnapshot> history;
    };

    Result<void> instantiateWorld();
    FullCpuSnapshot buildBoardSnapshot(std::size_t board_index, BoardMetrics& metrics) const;
    void applyRunResult(const Result<sim::WorldRunResult>& result);

    std::filesystem::path config_path_;
    bool strict_mmio_{false};
    TraceCallback trace_callback_;
    config::NetworkConfig network_config_;
    std::optional<cli::detail::NetworkSession> session_;
    std::unique_ptr<sim::ExpectationEvaluator> expectations_;

    std::string network_name_;
    std::vector<std::string> board_names_;
    std::vector<std::string> bus_names_;
    std::vector<BoardMetrics> board_metrics_;
    std::deque<FullCpuSnapshot> empty_history_;

    bool paused_{false};
    SimSpeed speed_{SimSpeed::realtime_1x};
    bool ended_{false};
    bool failed_{false};
    std::string end_message_;

    double sample_accum_sec_{0.0};
    double rate_wall_sec_{0.0};
    std::uint64_t rate_sim_ns_{0};
    double realtime_ratio_{0.0};
    std::size_t parallel_lanes_{0};
};

} // namespace fil::gui
