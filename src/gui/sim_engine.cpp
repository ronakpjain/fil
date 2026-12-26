#include "sim_engine.hpp"

#include "cli/peripheral_catalog.hpp"
#include "fil/cortexm/exceptions.hpp"
#include "fil/stm32g4/hrtim.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

namespace fil::gui {
namespace {

stm32g4::RegisterPeripheral* findPeripheral(stm32g4::Stm32G4& chip, const std::string_view name) noexcept {
    if (name == "RCC") return &chip.rcc();
    if (name == "FLASH") return &chip.flash();
    if (name == "CRC") return &chip.crc();
    if (name == "SYSCFG") return &chip.syscfg();
    if (name == "EXTI") return &chip.exti();
    if (name == "HRTIM1") return &chip.hrtim();
    if (name.starts_with("GPIO")) return chip.gpio(name);
    if (name.starts_with("USART")) return chip.usart(name);
    if (name.starts_with("SPI")) return chip.spi(name);
    if (name.starts_with("I2C")) return chip.i2c(name);
    if (name.starts_with("ADC")) return chip.adc(name);
    if (name.starts_with("FDCAN")) return chip.fdcan(name);
    return nullptr;
}

std::string portName(const std::size_t index) {
    if (index >= 7U) return {};
    return std::string("GPIO") + "ABCDEFG"[index];
}

std::string adcName(const std::size_t index) {
    return "ADC" + std::to_string(index + 1U);
}

bool readBackedWord(const mem::MemoryBus& memory, const std::uint32_t address, std::uint32_t& out) noexcept {
    mem::MemoryBus::DirectReadWindow win;
    if (!memory.directReadWindow(address, win)) return false;
    if (address < win.begin || address - win.begin + 4U > win.size) return false;
    const auto off = address - win.begin;
    out = static_cast<std::uint32_t>(win.bytes[off]) |
          (static_cast<std::uint32_t>(win.bytes[off + 1U]) << 8U) |
          (static_cast<std::uint32_t>(win.bytes[off + 2U]) << 16U) |
          (static_cast<std::uint32_t>(win.bytes[off + 3U]) << 24U);
    return true;
}

bool addressInExecutableSegment(const elf::ElfImage& image, const std::uint32_t value) noexcept {
    if ((value & 1U) == 0U) return false;
    const std::uint32_t addr = value & ~std::uint32_t{1U};
    for (const auto& seg : image.segments()) {
        if (!seg.executable) continue;
        if (addr >= seg.virtual_address && addr - seg.virtual_address < seg.memory_size) return true;
        if (addr >= seg.physical_address && addr - seg.physical_address < seg.file_size) return true;
    }
    return false;
}

double speedFactor(const SimSpeed speed) noexcept {
    switch (speed) {
    case SimSpeed::slow_0_1x: return 0.1;
    case SimSpeed::half_0_5x: return 0.5;
    case SimSpeed::realtime_1x: return 1.0;
    case SimSpeed::max_unpaced: return 0.0;
    }
    return 1.0;
}

} // namespace

SimEngine::~SimEngine() {
    if (session_ && session_->world) {
        session_->world->trace().setObserver({});
    }
}

Result<void> SimEngine::load(const std::filesystem::path& config_path, const bool strict_mmio,
                             TraceCallback trace_callback) {
    auto network = cli::detail::loadNetworkView(config_path);
    if (!network) return network.error();
    config_path_ = config_path;
    strict_mmio_ = strict_mmio;
    trace_callback_ = std::move(trace_callback);
    network_config_ = std::move(network).value();
    return instantiateWorld();
}

Result<void> SimEngine::reset() {
    if (config_path_.empty()) {
        return Error{ErrorCategory::runtime, "no configuration loaded", std::nullopt};
    }
    return instantiateWorld();
}

Result<void> SimEngine::instantiateWorld() {
    if (session_ && session_->world) {
        session_->world->trace().setObserver({});
    }
    expectations_.reset();
    session_.reset();
    ended_ = false;
    failed_ = false;
    end_message_.clear();
    sample_accum_sec_ = 0.0;
    rate_wall_sec_ = 0.0;
    rate_sim_ns_ = 0U;
    realtime_ratio_ = 0.0;
    parallel_lanes_ = 0U;

    std::ostringstream err;
    auto loaded = cli::detail::loadNetworkSession(network_config_, strict_mmio_, err);
    if (!loaded.session) {
        std::string msg = err.str();
        while (!msg.empty() && (msg.back() == '\n' || msg.back() == '\r')) msg.pop_back();
        return Error{ErrorCategory::runtime, msg.empty() ? "failed to load network" : std::move(msg), std::nullopt};
    }

    session_ = std::move(loaded.session);
    auto& world = *session_->world;
    world.enableStreamingDiagnostics();

    std::vector<std::string> types{"gpio_input", "gpio_output", "adc_sample", "can_tx", "can_rx", "clock_change"};
    if (!session_->expectations.empty()) {
        for (const auto& t : cli::detail::expectationRecordTypes(session_->expectations)) {
            if (std::ranges::find(types, t) == types.end()) types.push_back(t);
        }
        expectations_ = std::make_unique<sim::ExpectationEvaluator>(world.trace(), session_->expectations);
    }
    world.trace().setTypeAllowlist(std::move(types));
    world.trace().setObserver([this](const sim::TraceRecord& record) {
        if (trace_callback_) trace_callback_(record);
        if (expectations_) expectations_->observe(record);
    });
    if (expectations_) expectations_->begin(world.eventLoop().now(), world.eventLoop());

    network_name_ = network_config_.name;
    board_names_.clear();
    for (const auto name : world.boardNames()) board_names_.emplace_back(name);
    bus_names_.clear();
    for (const auto& bus : world.config().buses) bus_names_.push_back(bus.name);
    board_metrics_.assign(board_names_.size(), BoardMetrics{});

    sampleAllBoards();
    return {};
}

void SimEngine::applyRunResult(const Result<sim::WorldRunResult>& result) {
    if (!result) {
        ended_ = true;
        failed_ = true;
        end_message_ = formatError(result.error());
        return;
    }
    const auto& value = result.value();
    parallel_lanes_ = value.parallel_lanes;
    for (std::size_t i = 0U; i < value.boards.size() && i < board_metrics_.size(); ++i) {
        board_metrics_[i].total_cycles += value.boards[i].result.cycles;
    }
    if (!value.succeeded()) {
        ended_ = true;
        failed_ = true;
        end_message_ = "Stopped with " + std::string(sim::worldStopReasonName(value.reason));
        if (!value.message.empty()) end_message_ += ": " + value.message;
    } else if (value.reason == sim::WorldStopReason::all_boards_stopped) {
        ended_ = true;
        failed_ = false;
        end_message_ = "All boards reached terminal boundary";
    }
}

void SimEngine::tick(const double frame_wall_seconds) {
    if (!session_ || paused_ || ended_) return;
    const double clamped_dt = std::clamp(frame_wall_seconds, 0.001, 0.05);
    auto& world = *session_->world;
    const auto wall_begin = std::chrono::steady_clock::now();
    constexpr auto wall_budget = std::chrono::milliseconds(8);
    const std::uint64_t sim_before = world.eventLoop().now();

    const double factor = speedFactor(speed_);
    const bool unpaced = factor <= 0.0;
    const std::uint64_t target_sim_ns = unpaced
        ? 500'000'000ULL
        : std::max<std::uint64_t>(100'000ULL, static_cast<std::uint64_t>(clamped_dt * factor * 1'000'000'000.0));
    const std::uint64_t slice_ns = unpaced ? 5'000'000ULL : std::min<std::uint64_t>(target_sim_ns, 2'000'000ULL);

    std::uint64_t advanced = 0U;
    while (!ended_ && advanced < target_sim_ns) {
        sim::WorldRunOptions opts;
        opts.duration_ns = std::min(slice_ns, target_sim_ns - advanced);
        opts.max_instructions_per_board = 50'000'000ULL;
        opts.enable_jit = true;
        opts.profile = true;
        opts.enable_parallel_lanes = true;
        opts.cross_board_window_ns = std::min<std::uint64_t>(100'000ULL, opts.duration_ns);
        const std::uint64_t before_slice = world.eventLoop().now();
        applyRunResult(world.run(opts));
        const std::uint64_t after_slice = world.eventLoop().now();
        const std::uint64_t delta = after_slice > before_slice ? after_slice - before_slice : 0U;
        advanced += delta;
        if (delta == 0U) break;
        if (std::chrono::steady_clock::now() - wall_begin >= wall_budget) break;
    }

    const std::uint64_t sim_after = world.eventLoop().now();
    rate_sim_ns_ += sim_after > sim_before ? sim_after - sim_before : 0U;
    rate_wall_sec_ += clamped_dt;
    if (rate_wall_sec_ >= 0.25) {
        realtime_ratio_ = (static_cast<double>(rate_sim_ns_) / 1'000'000'000.0) / rate_wall_sec_;
        rate_sim_ns_ = 0U;
        rate_wall_sec_ = 0.0;
    }

    sample_accum_sec_ += clamped_dt;
    if (sample_accum_sec_ >= 0.08 || ended_) {
        sample_accum_sec_ = 0.0;
        sampleAllBoards();
    }
}

void SimEngine::stepInstructions(const std::uint64_t count, const std::optional<std::size_t> only_board) {
    if (!session_ || ended_ || count == 0U) return;
    paused_ = true;
    auto& world = *session_->world;
    sim::WorldRunOptions opts;
    opts.duration_ns = 0U;
    opts.max_instructions_per_board = count;
    opts.enable_jit = count > 16U;
    opts.profile = true;
    opts.enable_parallel_lanes = count > 100U && !only_board.has_value();
    opts.cross_board_window_ns = count <= 16U ? 0U : 100'000ULL;

    sim::BoardRunOptions debug_opts;
    if (only_board && *only_board < board_names_.size()) {
        if (auto* target = world.board(board_names_[*only_board])) {
            debug_opts.max_instructions = count;
            debug_opts.duration_ns = 0U;
            debug_opts.enable_jit = count > 16U;
            debug_opts.profile = true;
            opts.debug_board = target;
            opts.debug_run = &debug_opts;
        }
    }
    applyRunResult(world.run(opts));
    sampleAllBoards();
}

void SimEngine::stepTimeNs(const std::uint64_t delta_ns) {
    if (!session_ || ended_ || delta_ns == 0U) return;
    paused_ = true;
    auto& world = *session_->world;
    sim::WorldRunOptions opts;
    opts.duration_ns = delta_ns;
    opts.max_instructions_per_board = 50'000'000ULL;
    opts.enable_jit = true;
    opts.profile = true;
    opts.enable_parallel_lanes = true;
    opts.cross_board_window_ns = std::min<std::uint64_t>(100'000ULL, delta_ns);
    applyRunResult(world.run(opts));
    sampleAllBoards();
}

void SimEngine::sampleAllBoards() {
    if (!session_) return;
    for (std::size_t i = 0U; i < board_names_.size(); ++i) {
        auto& metrics = board_metrics_[i];
        FullCpuSnapshot snap = buildBoardSnapshot(i, metrics);
        if (metrics.history.size() == 128U) metrics.history.pop_front();
        metrics.history.push_back(std::move(snap));
    }
}

FullCpuSnapshot SimEngine::buildBoardSnapshot(const std::size_t board_index, BoardMetrics& metrics) const {
    FullCpuSnapshot snap;
    const auto& world = *session_->world;
    const auto* board = world.board(board_names_[board_index]);
    if (board == nullptr) return snap;

    const std::uint64_t now = world.eventLoop().now();
    const auto& cpu = board->cpu();
    const auto& state = cpu.state();
    const auto& sys_ctrl = board->systemControl();
    const auto& exc = board->exceptions();
    const auto& image = board->image();
    const auto jit = cpu.jitStats();

    snap.time_ns = now;
    snap.instructions = board->retiredInstructions();
    snap.cycles = metrics.total_cycles;
    snap.clock_hz = board->peripherals().rcc().systemClockHz();
    snap.regs = state.r;
    snap.regs[13] = state.activeSp();
    snap.xpsr = state.xpsr;
    snap.msp = state.msp;
    snap.psp = state.psp;
    snap.primask = state.primask;
    snap.basepri = state.basepri;
    snap.faultmask = state.faultmask;
    snap.control = state.control;
    snap.it_state = state.it_state;
    snap.thumb = state.thumb;
    snap.halted = state.halted;
    snap.exclusive_valid = state.exclusive_valid;
    snap.exclusive_address = state.exclusive_address;
    snap.event_register = state.event_register;
    snap.fp_lazy_active = state.fp_lazy_active;
    snap.fp_lazy_base = state.fp_lazy_base;
    snap.s = state.s;
    snap.fpscr = state.fpscr;
    snap.jit = jit;
    snap.sys = sys_ctrl.snapshot();
    snap.active_exceptions = exc.activeStack();
    snap.fpu_enabled = sys_ctrl.fpuEnabled();
    for (std::uint16_t irq = 0U; irq < 240U; ++irq) {
        snap.irq_priorities[irq] = sys_ctrl.priority(static_cast<std::uint16_t>(irq + 16U));
    }

    const std::uint32_t pc = state.r[15] & ~std::uint32_t{1U};
    snap.symbol = std::string(currentFunctionName(image, pc));
    snap.mcu_name = board->mcuConfig().name;
    snap.initial_msp = image.initialMsp();
    snap.state = cpu::snapshotCortexM(cpu);
    snap.profile = board->profileSummary(8U);
    snap.jit_spans = board->recentJitSpans();
    snap.hotspots.clear();
    snap.hotspots.reserve(snap.profile.top.size());
    for (const auto& bucket : snap.profile.top) {
        std::string label = std::string(currentFunctionName(image, static_cast<std::uint32_t>(bucket.pc)));
        snap.hotspots.push_back(CpuHotspot{bucket.pc, bucket.instructions, std::move(label)});
    }

    // Compute delta metrics (MIPS, CPI, execution engine mix) since last sample.
    if (!metrics.history.empty()) {
        const auto& prev = metrics.history.back();
        const std::uint64_t d_instr = snap.instructions >= metrics.prev_instructions
                                          ? snap.instructions - metrics.prev_instructions : 0U;
        const std::uint64_t d_cycles = snap.cycles >= metrics.prev_cycles
                                           ? snap.cycles - metrics.prev_cycles : 0U;
        const std::uint64_t d_ns = now >= metrics.prev_time_ns ? now - metrics.prev_time_ns : 0U;
        if (d_ns > 0U) {
            snap.mips = static_cast<double>(d_instr) / (static_cast<double>(d_ns) / 1'000'000'000.0) / 1'000'000.0;
        }
        if (d_instr > 0U && d_cycles > 0U) {
            snap.cpi = static_cast<double>(d_cycles) / static_cast<double>(d_instr);
        }

        const std::uint64_t d_native = jit.native_instructions >= metrics.prev_jit.native_instructions
                                           ? jit.native_instructions - metrics.prev_jit.native_instructions : 0U;
        const std::uint64_t d_idle = jit.folded_idle_instructions >= metrics.prev_jit.folded_idle_instructions
                                         ? jit.folded_idle_instructions - metrics.prev_jit.folded_idle_instructions : 0U;
        const std::uint64_t d_interp = jit.single_generic >= metrics.prev_jit.single_generic
                                           ? jit.single_generic - metrics.prev_jit.single_generic : 0U;
        const std::uint64_t total_mix = d_native + d_idle + d_interp;
        if (total_mix > 0U) {
            snap.native_ratio = static_cast<double>(d_native) / static_cast<double>(total_mix);
            snap.idle_ratio = static_cast<double>(d_idle) / static_cast<double>(total_mix);
            snap.interp_ratio = static_cast<double>(d_interp) / static_cast<double>(total_mix);
        } else {
            snap.native_ratio = prev.native_ratio;
            snap.idle_ratio = prev.idle_ratio;
            snap.interp_ratio = prev.interp_ratio;
        }

        for (std::size_t r = 0U; r < 16U; ++r) snap.changes += snap.regs[r] != prev.regs[r] ? 1U : 0U;
        snap.changes += snap.xpsr != prev.xpsr ? 1U : 0U;
        snap.changes += snap.primask != prev.primask ? 1U : 0U;
        snap.changes += snap.control != prev.control ? 1U : 0U;
    }

    metrics.prev_instructions = snap.instructions;
    metrics.prev_cycles = snap.cycles;
    metrics.prev_time_ns = now;
    metrics.prev_jit = jit;

    // Live disassembly around PC (non-invasive).
    snap.disasm = disassembleWindow(board->memory(), image, pc, 12U, 14U);

    // Live stack frame words around active SP (non-invasive).
    const std::uint32_t sp = snap.regs[13] & ~std::uint32_t{3U};
    snap.stack.reserve(16U);
    for (std::uint32_t i = 0U; i < 16U; ++i) {
        if (sp > 0xffffffffU - i * 4U) break;
        const std::uint32_t addr = sp + i * 4U;
        std::uint32_t word = 0U;
        if (!readBackedWord(board->memory(), addr, word)) break;
        StackWord entry{addr, word, {}, false};
        if (const auto exc_desc = describeExcReturn(word); !exc_desc.empty()) {
            entry.symbol = std::string(exc_desc);
            entry.is_exc_return = true;
        } else if (addressInExecutableSegment(image, word)) {
            entry.symbol = symbolizeAddress(image, word, true);
        }
        snap.stack.push_back(std::move(entry));
    }

    return snap;
}

std::optional<GpioPortState> SimEngine::readGpio(const std::size_t board_index, const std::size_t port_index) const {
    if (!session_ || board_index >= board_names_.size()) return std::nullopt;
    auto* board = session_->world->board(board_names_[board_index]);
    if (board == nullptr) return std::nullopt;
    auto* port = board->peripherals().gpio(portName(port_index));
    if (port == nullptr) return std::nullopt;
    const auto state = port->pinState();
    return GpioPortState{state.modes, state.input_levels, state.output_latch, state.external_mask};
}

std::vector<std::uint32_t> SimEngine::readPeripheral(const std::size_t board_index,
                                                     const std::size_t catalog_index) const {
    if (!session_ || board_index >= board_names_.size() || catalog_index >= cli::detail::peripheralCatalog.size()) {
        return {};
    }
    auto* board = session_->world->board(board_names_[board_index]);
    if (board == nullptr) return {};
    const auto& info = cli::detail::peripheralCatalog[catalog_index];
    const auto* device = findPeripheral(board->peripherals(), info.name);
    if (device == nullptr) return {};
    std::vector<std::uint32_t> words;
    words.reserve(info.registers.size());
    for (const auto& reg : info.registers) words.push_back(device->peekRegister(reg.offset));
    return words;
}

Result<void> SimEngine::setAdc(const std::size_t board_index, const std::size_t adc_index,
                               const std::uint8_t channel, const std::uint16_t value) {
    if (!session_ || board_index >= board_names_.size()) {
        return Error{ErrorCategory::runtime, "unknown board", std::nullopt};
    }
    auto* board = session_->world->board(board_names_[board_index]);
    if (board == nullptr) return Error{ErrorCategory::runtime, "unknown board", std::nullopt};
    auto* adc = board->peripherals().adc(adcName(adc_index));
    if (adc == nullptr) return Error{ErrorCategory::runtime, "unknown ADC instance", std::nullopt};
    adc->setChannelValue(channel, value);
    return {};
}

Result<void> SimEngine::setGpio(const std::size_t board_index, const std::size_t port_index,
                                const std::uint8_t pin, const std::uint8_t action) {
    if (!session_ || board_index >= board_names_.size()) {
        return Error{ErrorCategory::runtime, "unknown board", std::nullopt};
    }
    auto* board = session_->world->board(board_names_[board_index]);
    if (board == nullptr) return Error{ErrorCategory::runtime, "unknown board", std::nullopt};
    auto* port = board->peripherals().gpio(portName(port_index));
    if (port == nullptr) return Error{ErrorCategory::runtime, "unknown GPIO port", std::nullopt};
    if (action == 2U) port->releaseInput(pin);
    else port->setInput(pin, action == 1U);
    return {};
}

Result<void> SimEngine::injectCan(const std::size_t bus_index, const devices::CanFrame& frame) {
    if (!session_ || bus_index >= bus_names_.size()) {
        return Error{ErrorCategory::runtime, "unknown CAN bus", std::nullopt};
    }
    auto* bus = session_->world->canBus(bus_names_[bus_index]);
    if (bus == nullptr) return Error{ErrorCategory::runtime, "unknown CAN bus", std::nullopt};
    return bus->inject(frame, session_->world->eventLoop().now());
}

std::uint64_t SimEngine::simTimeNs() const noexcept {
    return session_ && session_->world ? session_->world->eventLoop().now() : 0U;
}

double SimEngine::aggregateMips() const noexcept {
    double sum = 0.0;
    for (const auto& metrics : board_metrics_) {
        if (!metrics.history.empty()) sum += metrics.history.back().mips;
    }
    return sum;
}

const std::deque<FullCpuSnapshot>& SimEngine::cpuHistory(const std::size_t board_index) const {
    return board_index < board_metrics_.size() ? board_metrics_[board_index].history : empty_history_;
}

const FullCpuSnapshot* SimEngine::latestCpu(const std::size_t board_index) const noexcept {
    if (board_index >= board_metrics_.size() || board_metrics_[board_index].history.empty()) return nullptr;
    return &board_metrics_[board_index].history.back();
}

} // namespace fil::gui
