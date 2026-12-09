#include "fil/sim/world.hpp"
#include "lane_workers.hpp"

#include "fil/common/format.hpp"
#include "fil/common/inline_buffer.hpp"
#include "fil/common/numeric.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/stm32g4/fdcan.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>

namespace fil::sim {
namespace {

Error configError(std::string message, const std::filesystem::path& source = {}) {
    std::optional<SourceContext> context;
    if (!source.empty()) context = SourceContext{source, 0, 0};
    return Error{ErrorCategory::config, std::move(message), std::move(context)};
}

Error argumentError(std::string message) {
    return Error{ErrorCategory::invalid_argument, std::move(message), std::nullopt};
}

void initializeSnapshot(WorldBoardRunResult& output, const Board& board, const SimTimeNs now) {
    output.name = board.config().name;
    output.result.reason = BoardStopReason::instruction_budget;
    output.result.time_ns = now;
    board.cpu().captureDiagnostic(output.result.diagnostic);
}

void stopBoard(
    WorldBoardRunResult& output, const Board& board,
    const BoardStopReason reason, std::string message, const SimTimeNs now
) {
    output.result.reason = reason;
    output.result.time_ns = now;
    output.result.message = std::move(message);
    board.cpu().captureDiagnostic(output.result.diagnostic);
    output.terminal = true;
}

class DebugAccessWatchScope {
public:
    explicit DebugAccessWatchScope(mem::MemoryBus& memory)
        : memory_(memory), previous_(memory.accessWatchLogEnabled()) {
        memory_.clearAccessWatchLog();
        memory_.setAccessWatchLog(true);
    }
    ~DebugAccessWatchScope() { memory_.setAccessWatchLog(previous_); }
    DebugAccessWatchScope(const DebugAccessWatchScope&) = delete;
    DebugAccessWatchScope& operator=(const DebugAccessWatchScope&) = delete;
private:
    mem::MemoryBus& memory_;
    bool previous_;
};

class LaneTraceScope {
public:
    explicit LaneTraceScope(std::size_t lane) noexcept { TraceRecorder::setCurrentLane(lane); }
    ~LaneTraceScope() { TraceRecorder::clearCurrentLane(); }
    LaneTraceScope(const LaneTraceScope&) = delete;
    LaneTraceScope& operator=(const LaneTraceScope&) = delete;
};

void accumulate(WorldBoardRunResult& aggregate, const BoardRunResult& slice) {
    aggregate.result.reason = slice.reason;
    aggregate.result.instructions = saturatingAdd(aggregate.result.instructions, slice.instructions);
    aggregate.result.cycles = saturatingAdd(aggregate.result.cycles, slice.cycles);
    aggregate.result.time_ns = slice.time_ns;
    aggregate.result.diagnostic = slice.diagnostic;
    aggregate.result.message = slice.message;
    aggregate.result.watchpoint = slice.watchpoint;
}

} // namespace

struct World::BusEntry {
    std::string name;
    std::unique_ptr<devices::VirtualCanBus> bus;
};

struct World::BoardEntry {
    std::string name;
    std::unique_ptr<Board> board;
};

bool WorldRunResult::succeeded() const noexcept {
    return reason != WorldStopReason::board_failure;
}

World::World(config::NetworkConfig config) : config_(std::move(config)) {}
World::~World() = default;

Result<std::unique_ptr<World>> World::load(
    const config::NetworkConfig& config, const bool strict_mmio
) {
    auto world = std::unique_ptr<World>(new World(config));
    auto initialized = world->initialize(strict_mmio);
    if (!initialized) return initialized.error();
    return world;
}

Result<void> World::initialize(const bool strict_mmio) {
    if (config_.schema_version != config::current_schema_version) {
        return configError("unsupported network schema version", config_.source_path);
    }
    if (config_.name.empty()) {
        return configError("network name is empty", config_.source_path);
    }
    if (config_.board_paths.empty()) {
        return configError("network must contain at least one board", config_.source_path);
    }

    buses_.reserve(config_.buses.size());
    for (const config::CanBusConfig& bus_config : config_.buses) {
        if (bus_config.name.empty()) {
            return configError("CAN bus name is empty", config_.source_path);
        }
        if (bus_config.bitrate == 0U) {
            return configError("CAN bus '" + bus_config.name + "' has a zero bitrate", config_.source_path);
        }
        if (canBus(bus_config.name) != nullptr) {
            return configError("duplicate CAN bus name '" + bus_config.name + "'", config_.source_path);
        }

        auto entry = std::make_unique<BusEntry>();
        entry->name = bus_config.name;
        entry->bus = std::make_unique<devices::VirtualCanBus>(
            bus_config.name, bus_config.bitrate,
            bus_config.timed_delivery ? devices::VirtualCanBus::DeliveryMode::timed
                                      : devices::VirtualCanBus::DeliveryMode::immediate,
            bus_config.queue_capacity);
        entry->bus->setEventLoop(bus_config.timed_delivery ? &event_loop_ : nullptr);
        entry->bus->setTraceCallback(
            [this, bus_name = bus_config.name](const devices::CanTraceRecord& record) {
                CanTraceFrame frame;
                frame.id = record.frame.id;
                frame.extended = record.frame.extended;
                frame.fd = record.frame.fd;
                frame.brs = record.frame.brs;
                frame.dlc = record.frame.dlc;
                const std::size_t length = devices::dlcToLength(record.frame.dlc);
                frame.data.assign(record.frame.data.begin(), record.frame.data.begin() + length);
                if (record.direction == devices::CanTraceRecord::Direction::rejected) {
                    static_cast<void>(trace_.record(
                        record.time_ns, bus_name + "/" + record.node, "can_tx_rejected",
                        {{"id", std::to_string(record.frame.id)},
                         {"dlc", std::to_string(record.frame.dlc)},
                         {"reason", "queue_or_timing_rejection"},
                         {"bus", bus_name}, {"node", record.node}}));
                } else {
                    static_cast<void>(trace_.recordCanFrame(
                        record.time_ns, bus_name + "/" + record.node,
                        record.direction == devices::CanTraceRecord::Direction::transmit,
                        frame, bus_name, record.node));
                }
            });
        buses_.push_back(std::move(entry));
    }

    boards_.reserve(config_.board_paths.size());
    for (const std::filesystem::path& path : config_.board_paths) {
        auto board_config = config::loadBoardConfig(path);
        if (!board_config) {
            Error error = board_config.error();
            error.message = "cannot load network board '" + path.string() + "': " + error.message;
            return error;
        }
        if (board_config.value().name.empty()) return configError("board name is empty", path);
        if (board(board_config.value().name) != nullptr) {
            return configError("duplicate board name '" + board_config.value().name + "'", path);
        }

        for (std::size_t index = 0U; index < board_config.value().can.size(); ++index) {
            const config::CanControllerConfig& attachment = board_config.value().can[index];
            if (canBus(attachment.bus) == nullptr) {
                return configError("board '" + board_config.value().name + "' attaches "
                    + attachment.instance + " to undeclared CAN bus '" + attachment.bus + "'", path);
            }
            const auto duplicate = std::find_if(
                board_config.value().can.begin(),
                board_config.value().can.begin() + static_cast<std::ptrdiff_t>(index),
                [&](const config::CanControllerConfig& prior) {
                    return prior.instance == attachment.instance;
                });
            if (duplicate != board_config.value().can.begin() + static_cast<std::ptrdiff_t>(index)) {
                return configError("board '" + board_config.value().name
                    + "' attaches FDCAN instance '" + attachment.instance + "' more than once", path);
            }
        }

        auto owner_scope = event_loop_.useOwner(static_cast<EventOwner>(boards_.size()));
        auto loaded = Board::load(board_config.value(), strict_mmio, &event_loop_, &trace_);
        if (!loaded) {
            Error error = loaded.error();
            error.message = "cannot initialize network board '" + board_config.value().name
                + "': " + error.message;
            return error;
        }

        auto entry = std::make_unique<BoardEntry>();
        entry->name = board_config.value().name;
        entry->board = std::move(loaded).value();
        Board* loaded_board = entry->board.get();
        boards_.push_back(std::move(entry));

        for (const config::CanControllerConfig& attachment : board_config.value().can) {
            devices::VirtualCanBus* bus = canBus(attachment.bus);
            stm32g4::FdcanPeripheral* controller = loaded_board->peripherals().fdcan(attachment.instance);
            if (controller == nullptr) {
                return configError("board '" + board_config.value().name
                    + "' names unknown FDCAN instance '" + attachment.instance + "'", path);
            }
            auto attached = controller->attachBus(
                *bus, board_config.value().name + "." + attachment.instance, attachment.loopback);
            if (!attached) {
                Error error = attached.error();
                error.message = "cannot attach board '" + board_config.value().name + "' "
                    + attachment.instance + " to bus '" + attachment.bus + "': " + error.message;
                return error;
            }
        }
    }
    return {};
}

Result<WorldRunResult> World::runIndependent(const WorldRunOptions& options) {
    auto exclusive = event_loop_.useExclusiveExecution();
    WorldRunResult output;
    output.start_time_ns = event_loop_.now(shared_event_owner);
    const auto initial_callbacks = event_loop_.executedCallbacks();
    output.end_time_ns = output.start_time_ns;
    output.boards.resize(boards_.size());
    InlineBitset<64U> runnable(boards_.size(), options.max_instructions_per_board != 0U);
    InlineBuffer<std::uint64_t, 8U> lane_dispatches(boards_.size());
    InlineBuffer<devices::DeferredCanOutbox, 8U> outboxes(boards_.size());
    devices::DeferredCanOutbox pending;

    const bool parallel = options.enable_parallel_lanes && boards_.size() > 1U
        && boards_.size() <= 64U && std::thread::hardware_concurrency() > 1U
        && !event_loop_.hasObservationBarrier();

    for (std::size_t i = 0U; i < boards_.size(); ++i) {
        initializeSnapshot(output.boards[i], *boards_[i]->board, output.start_time_ns);
        boards_[i]->board->peripherals().setAdcDecimation(options.adc_decimation);
    }

    std::size_t debug_index = boards_.size();
    for (std::size_t i = 0U; i < boards_.size(); ++i) {
        if (boards_[i]->board.get() == options.debug_board) {
            debug_index = i;
            break;
        }
    }
    const bool debug_held = debug_index != boards_.size() && options.debug_run == nullptr;
    if (debug_held) {
        runnable.set(debug_index, false);
        auto& held = output.boards[debug_index];
        held.result.reason = BoardStopReason::halted;
        held.result.message = "CPU held by debugger";
        held.result.time_ns = output.start_time_ns;
        boards_[debug_index]->board->cpu().captureDiagnostic(held.result.diagnostic);
        held.terminal = false;
    }

    const SimTimeNs deadline = options.duration_ns == 0U
        ? 0U : saturatingAdd(output.start_time_ns, options.duration_ns);
    bool failed = false;
    bool control_yield = false;
    SimTimeNs now = output.start_time_ns;
    SimTimeNs end = now;

    auto domains = parallel ? std::unique_ptr<EventLoop::LaneDomainsScope>(
        new EventLoop::LaneDomainsScope(event_loop_.useLaneDomains(boards_.size()))) : nullptr;

    const auto execute_lane = [&](const std::size_t i) {
        const LaneTraceScope trace_lane(i);
        auto owner = event_loop_.useOwner(static_cast<EventOwner>(i));
        devices::DeferredCanScope communications(
            outboxes[i], static_cast<std::uint32_t>(i), event_loop_, static_cast<EventOwner>(i));
        SimTimeNs local_now = event_loop_.now();
        auto& board = *boards_[i]->board;
        const auto events = event_loop_.runOwnedEvents(static_cast<EventOwner>(i), local_now);
        if (events.same_time_limit_hit) throw std::runtime_error("owner event livelock");
        local_now = event_loop_.now();
        if (!runnable[i]) {
            if (local_now < end) {
                const auto idle_events = event_loop_.runOwnedEvents(static_cast<EventOwner>(i), end);
                if (idle_events.same_time_limit_hit) throw std::runtime_error("owner event livelock");
            }
            return;
        }
        if (local_now >= end) return;
        BoardRunOptions slice;
        const bool debug_budget = i == debug_index && options.debug_run != nullptr;
        const std::uint64_t lane_budget = debug_budget
            ? options.debug_run->max_instructions : options.max_instructions_per_board;
        const std::uint64_t lane_executed = output.boards[i].result.instructions;
        slice.max_instructions = lane_executed < lane_budget ? lane_budget - lane_executed : 0U;
        slice.duration_ns = end - local_now;
        slice.enable_jit = options.enable_jit;
        slice.adc_decimation = options.adc_decimation;
        if (debug_budget) {
            slice.stop_address = options.debug_run->stop_address;
            slice.breakpoints = options.debug_run->breakpoints;
            slice.watchpoints = options.debug_run->watchpoints;
        }
        auto result = board.runOwnerSlice(slice);
        accumulate(output.boards[i], result);
        ++lane_dispatches[i];
        if (result.reason != BoardStopReason::time_budget) {
            output.boards[i].terminal = result.reason != BoardStopReason::instruction_budget;
        }
    };

    if (parallel && !lane_workers_) {
        lane_workers_ = std::make_unique<detail::LaneWorkers>(
            boards_.size(), std::function<void(std::size_t)>{},
            std::min(boards_.size(), detail::laneExecutionSlots()) - 1U);
    }
    auto* workers = parallel ? lane_workers_.get() : nullptr;
    output.parallel_lanes = parallel ? boards_.size() : 0U;

    const auto drain_shared = [&](const SimTimeNs at) {
        const auto events = event_loop_.runSharedEvents(at);
        if (events.same_time_limit_hit) throw std::runtime_error("shared event livelock");
    };

    const bool can_widen_window = !options.window_control && debug_index == boards_.size();
    for (;;) {
        if (!runnable.any()) {
            if (!debug_held || deadline == 0U || now >= deadline) break;
        } else if (deadline != 0U && now >= deadline) {
            break;
        }
        end = saturatingAdd(now, options.cross_board_window_ns);
        // When no buses exist or every runnable board is parked in a pure-idle loop,
        // no cross-board interaction can occur before the earliest wake/shared event,
        // so widen the window directly to that horizon without empty rendezvous rounds.
        if (can_widen_window && pending.empty() && runnable.any()) {
            bool all_idle = buses_.empty();
            if (!all_idle && options.enable_jit) {
                all_idle = true;
                for (std::size_t i = 0U; i < boards_.size(); ++i) {
                    if (runnable[i] && !boards_[i]->board->isAtPureIdleLoop()) {
                        all_idle = false;
                        break;
                    }
                }
            }
            if (all_idle) {
                std::optional<SimTimeNs> wake = event_loop_.nextScheduledTime(shared_event_owner);
                if (!buses_.empty()) {
                    for (std::size_t i = 0U; i < boards_.size(); ++i) {
                        if (!runnable[i]) continue;
                        const SimTimeNs local_now = event_loop_.now(static_cast<EventOwner>(i));
                        const auto lw = boards_[i]->board->nextLocalWakeTime(
                            local_now, static_cast<EventOwner>(i));
                        if (lw && (!wake || *lw < *wake)) wake = lw;
                    }
                }
                if (deadline != 0U && (!wake || deadline < *wake)) wake = deadline;
                if (wake && *wake > end) end = *wake;
            }
        }
        if (deadline != 0U) end = std::min(end, deadline);
        if (end == now) return argumentError("independent scheduler clock overflow");
        ++output.rounds;
        if (workers) {
            const bool capture = trace_.enabled();
            if (capture) trace_.beginLaneCapture(boards_.size());
            workers->run([&](const std::size_t i) {
                auto lane = event_loop_.useLaneDomain(static_cast<EventOwner>(i));
                execute_lane(i);
            });
            if (capture) trace_.flushLaneCapture();
        } else {
            for (std::size_t i = 0U; i < boards_.size(); ++i) {
                execute_lane(i);
                if (!output.boards[i].result.succeeded() && options.stop_on_board_failure) break;
            }
        }

        for (std::size_t i = 0U; i < boards_.size(); ++i) {
            if (lane_dispatches[i] != 0U && output.boards[i].result.reason != BoardStopReason::time_budget) {
                runnable.set(i, false);
            }
        }
        failed = std::any_of(output.boards.begin(), output.boards.end(),
            [](const auto& b) { return !b.result.succeeded(); });
        for (auto& outbox : outboxes) {
            for (auto& cmd : outbox) pending.push_back(std::move(cmd));
            outbox.clear();
        }
        std::stable_sort(pending.begin(), pending.end(), [](const auto& a, const auto& b) {
            return std::tie(a.timestamp, a.board_index, a.lane_sequence)
                < std::tie(b.timestamp, b.board_index, b.lane_sequence);
        });
        if (!workers && failed && options.stop_on_board_failure) break;
        std::size_t consumed = 0U;
        while (consumed < pending.size() && pending[consumed].timestamp <= end) {
            const auto at = std::max(now, pending[consumed].timestamp);
            drain_shared(at);
            do {
                static_cast<void>(pending[consumed++].replay());
            } while (consumed < pending.size() && pending[consumed].timestamp <= at);
            drain_shared(at);
        }
        pending.erase(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(consumed));
        drain_shared(end);
        now = end;
        output.end_time_ns = now;
        if (debug_index != boards_.size() && !debug_held
            && output.boards[debug_index].result.reason != BoardStopReason::time_budget) break;
        if (failed && options.stop_on_board_failure) break;
        if (options.window_control && !options.window_control(now)) {
            control_yield = true;
            break;
        }
    }

    if (domains) domains->close();
    domains.reset();
    for (auto& command : pending) {
        auto owner = event_loop_.useOwner(shared_event_owner);
        const auto at = std::max(event_loop_.now(), command.timestamp);
        static_cast<void>(event_loop_.scheduleAt(at, [command = std::move(command)]() mutable {
            static_cast<void>(command.replay());
        }));
    }
    output.event_callbacks = event_loop_.executedCallbacks() - initial_callbacks;
    if (failed) output.reason = WorldStopReason::board_failure;
    else if (control_yield || (deadline != 0U && now >= deadline)) output.reason = WorldStopReason::time_budget;
    else {
        const bool budget = std::any_of(output.boards.begin(), output.boards.end(), [](const auto& entry) {
            return entry.result.reason == BoardStopReason::instruction_budget;
        });
        output.reason = budget ? WorldStopReason::instruction_budget : WorldStopReason::all_boards_stopped;
    }
    for (std::size_t i = 0U; i < boards_.size(); ++i) {
        auto& result = output.boards[i].result;
        if (runnable[i]) {
            result.reason = failed && options.stop_on_board_failure
                ? BoardStopReason::synchronization_required : BoardStopReason::time_budget;
            result.message = failed && options.stop_on_board_failure
                ? "world stopped after another board failed"
                : "bounded-skew simulated-time budget exhausted";
            result.time_ns = event_loop_.now(static_cast<EventOwner>(i));
        }
        boards_[i]->board->cpu().captureDiagnostic(result.diagnostic);
        output.instructions += result.instructions;
        output.cycles += result.cycles;
        output.dispatches += lane_dispatches[i];
    }
    output.exact_dispatches = output.instructions;
    return output;
}

Result<WorldRunResult> World::run(const WorldRunOptions& options) {
    if (options.debug_board && std::none_of(boards_.begin(), boards_.end(), [&](const auto& entry) {
            return entry->board.get() == options.debug_board;
        })) {
        return argumentError("debug board does not belong to this world");
    }
    if (options.debug_run && !options.debug_board) {
        return argumentError("debug run requires a selected board");
    }
    if (options.instruction_quantum == 0U) {
        return argumentError("world instruction quantum must be nonzero");
    }
    if (options.detect_spin && options.spin_threshold == 0U) {
        return argumentError("world spin threshold must be nonzero when spin detection is enabled");
    }
    if (options.cross_board_window_ns != 0U && !options.trace_instructions && !options.detect_spin) {
        return runIndependent(options);
    }
    if (options.window_control) {
        return argumentError("window controls require independent scheduling without diagnostics");
    }

    auto event_loop_exclusive = event_loop_.useExclusiveExecution();
    WorldRunResult output;
    output.start_time_ns = event_loop_.now();
    output.end_time_ns = output.start_time_ns;
    output.boards.resize(boards_.size());

    struct LaneState {
        bool runnable{true};
        bool in_flight{false};
        SimTimeNs ready_time_ns{0};
        Board::ConcurrentStepResult step{};
        std::uint64_t same_time_dispatches{0};
        std::optional<std::uint32_t> spin_pc;
        std::uint64_t spin_instructions{0};
    };
    std::vector<LaneState> states(boards_.size());
    std::size_t debug_index = boards_.size();
    for (std::size_t i = 0U; i < boards_.size(); ++i) {
        auto& board = *boards_[i]->board;
        initializeSnapshot(output.boards[i], board, output.start_time_ns);
        board.peripherals().setAdcDecimation(options.adc_decimation);
        states[i].ready_time_ns = output.start_time_ns;
        if (&board == options.debug_board) debug_index = i;
        const bool debug_held = i == debug_index && options.debug_run == nullptr;
        if (options.max_instructions_per_board == 0U || debug_held) {
            states[i].runnable = false;
            stopBoard(output.boards[i], board,
                debug_held ? BoardStopReason::halted : BoardStopReason::instruction_budget,
                debug_held ? "CPU held by debugger" : "instruction budget exhausted",
                output.start_time_ns);
            if (debug_held) output.boards[i].terminal = false;
        }
    }

    const SimTimeNs deadline = options.duration_ns == 0U
        ? 0U : saturatingAdd(output.start_time_ns, options.duration_ns);
    static_cast<void>(trace_.record(output.start_time_ns, config_.name, "world_start",
        {{"boards", std::to_string(boards_.size())},
         {"quantum", std::to_string(options.instruction_quantum)}}));
    const auto initial_events = event_loop_.runDueEvents(output.start_time_ns);
    output.event_callbacks = saturatingAdd(output.event_callbacks, initial_events.events_executed);
    if (initial_events.same_time_limit_hit) trace_.record(event_loop_.now(), config_.name, "event_livelock");

    const bool fast_exact_jit = options.enable_jit && cpu::NativeJit::hostSupported()
        && !options.trace_instructions && !options.detect_spin && debug_index == boards_.size();
    bool board_failed = false;
    bool stop_for_debug = false;

    auto settleCompleted = [&](const std::size_t i, const SimTimeNs at) -> bool {
        auto& state = states[i];
        auto& board = *boards_[i]->board;
        auto& out = output.boards[i];
        const auto& res = state.step.cpu_result;
        state.in_flight = false;
        out.result.instructions = saturatingAdd(out.result.instructions, res.instructions);
        out.result.cycles = saturatingAdd(out.result.cycles, res.cycles);
        out.result.time_ns = at;
        out.result.diagnostic.instruction_address = res.instruction_address;
        out.result.diagnostic.raw = res.raw;
        out.result.diagnostic.instruction_size = res.instruction_size;
        if (res.reason != cpu::StopReason::step_complete) {
            BoardRunResult fail = board.cpuFailure(res);
            fail.instructions = out.result.instructions;
            fail.cycles = out.result.cycles;
            out.result = std::move(fail);
            out.terminal = true;
            state.runnable = false;
            if (!out.result.succeeded()) board_failed = true;
            return board_failed;
        }
        auto owner = event_loop_.useOwner(static_cast<EventOwner>(i));
        if (auto boundary = board.settleInstructionBoundary()) {
            stopBoard(out, board, boundary->reason, std::move(boundary->message), at);
            state.runnable = false;
            if (!out.result.succeeded()) board_failed = true;
            return true;
        }
        const std::uint64_t limit = (i == debug_index && options.debug_run != nullptr)
            ? options.debug_run->max_instructions : options.max_instructions_per_board;
        if (out.result.instructions >= limit) {
            stopBoard(out, board, BoardStopReason::instruction_budget, "instruction budget exhausted", at);
            out.terminal = false;
            state.runnable = false;
            if (i == debug_index) stop_for_debug = true;
            return false;
        }
        if (options.detect_spin) {
            if (const auto loop = board.observeLoopBoundary(res, out.result.instructions, out.result.cycles)) {
                if (state.spin_pc && *state.spin_pc == loop->boundary_pc) {
                    state.spin_instructions += loop->instructions_per_iteration;
                } else {
                    state.spin_pc = loop->boundary_pc;
                    state.spin_instructions = loop->instructions_per_iteration;
                }
                if (state.spin_instructions >= options.spin_threshold) {
                    stopBoard(out, board, BoardStopReason::spin_detected,
                        "exact-state loop at " + hex32(loop->boundary_pc), at);
                    state.runnable = false;
                    board_failed = true;
                    return true;
                }
            }
        }
        return false;
    };

    for (;;) {
        const SimTimeNs now = event_loop_.now();
        bool any_runnable = false;
        bool any_in_flight = false;
        for (const auto& st : states) {
            if (st.runnable) any_runnable = true;
            if (st.in_flight) any_in_flight = true;
        }
        const bool time_exhausted = (deadline != 0U && now >= deadline);
        if (!any_in_flight && (!any_runnable || time_exhausted)) {
            if (!any_runnable && !time_exhausted && debug_index != boards_.size()
                && options.debug_run == nullptr && deadline != 0U) {
                const auto ev = event_loop_.runDueEvents(deadline);
                output.event_callbacks = saturatingAdd(output.event_callbacks, ev.events_executed);
            } else if (!any_runnable && !board_failed && !stop_for_debug) {
                SimTimeNs max_finished = now;
                for (const auto& st : states) max_finished = std::max(max_finished, st.ready_time_ns);
                if (max_finished > now) {
                    const auto ev = event_loop_.runDueEvents(max_finished);
                    output.event_callbacks = saturatingAdd(output.event_callbacks, ev.events_executed);
                }
            }
            break;
        }

        // Exact pure-idle / single-board NativeJit fast-forward:
        // When every runnable board is parked in a pure-idle loop (or there is 1 board),
        // settle any already-started in-flight steps that complete strictly before the
        // earliest event/wake/deadline horizon, then advance natively straight to that horizon.
        if (fast_exact_jit && !time_exhausted && any_runnable
            && now < std::numeric_limits<SimTimeNs>::max()) {
            bool all_eligible = (boards_.size() == 1U && !any_in_flight);
            if (!all_eligible) {
                all_eligible = true;
                for (std::size_t i = 0U; i < boards_.size(); ++i) {
                    if (!states[i].runnable) continue;
                    if (!boards_[i]->board->isAtPureIdleLoop()) {
                        all_eligible = false;
                        break;
                    }
                    if (states[i].in_flight
                        && states[i].step.cpu_result.reason != cpu::StopReason::step_complete) {
                        all_eligible = false;
                        break;
                    }
                }
            }
            if (all_eligible) {
                std::optional<SimTimeNs> horizon = event_loop_.nextScheduledTime();
                if (deadline != 0U && (!horizon || deadline < *horizon)) horizon = deadline;
                SimTimeNs max_ready = now;
                for (std::size_t i = 0U; i < boards_.size(); ++i) {
                    if (!states[i].runnable) continue;
                    max_ready = std::max(max_ready, states[i].ready_time_ns);
                    const auto lw = boards_[i]->board->nextLocalWakeTime(
                        now, static_cast<EventOwner>(i));
                    if (lw && (!horizon || *lw < *horizon)) horizon = lw;
                }
                if (!horizon || *horizon > max_ready) {
                    bool settled_failed = false;
                    for (std::size_t i = 0U; i < boards_.size(); ++i) {
                        if (states[i].in_flight) {
                            if (settleCompleted(i, states[i].ready_time_ns) && options.stop_on_board_failure) {
                                settled_failed = true;
                                break;
                            }
                        }
                    }
                    if (settled_failed) break;
                    bool advanced_any = false;
                    SimTimeNs earliest_after = std::numeric_limits<SimTimeNs>::max();
                    SimTimeNs latest_stopped = now;
                    for (std::size_t i = 0U; i < boards_.size(); ++i) {
                        if (!states[i].runnable) continue;
                        auto& board = *boards_[i]->board;
                        auto& out = output.boards[i];
                        const std::uint64_t rem_ins = options.max_instructions_per_board - out.result.instructions;
                        if (rem_ins == 0U) continue;
                        auto owner = event_loop_.useOwner(static_cast<EventOwner>(i));
                        const std::uint64_t cyc_budget = board.cyclesBeforeHorizon(states[i].ready_time_ns, horizon);
                        if (cyc_budget == 0U) {
                            earliest_after = std::min(earliest_after, states[i].ready_time_ns);
                            continue;
                        }
                        const auto& flash = board.peripherals().flash();
                        const std::uint32_t pc = board.cpu().state().r[15];
                        const auto native = board.cpu().nativeJit().execute(
                            board.cpu().state(), board.memory(), rem_ins, cyc_budget,
                            flash.acrGeneration(),
                            flash.fetchStallCycles(pc, true),
                            flash.fetchStallCycles(pc, false),
                            board.have_last_fetch_, board.last_fetch_end_);
                        if (native.retired_any) {
                            advanced_any = true;
                            board.have_last_fetch_ = true;
                            board.last_fetch_end_ = native.last_fetch_end;
                            out.result.instructions = saturatingAdd(out.result.instructions, native.instructions);
                            out.result.cycles = saturatingAdd(out.result.cycles, native.cycles);
                            output.dispatches = saturatingAdd(output.dispatches, 1U);
                            output.exact_dispatches = saturatingAdd(output.exact_dispatches, native.instructions);
                            const SimTimeNs elapsed = board.accountCycles(native.cycles);
                            states[i].ready_time_ns = saturatingAdd(states[i].ready_time_ns, elapsed);
                            out.result.time_ns = states[i].ready_time_ns;
                            if (out.result.instructions >= options.max_instructions_per_board) {
                                stopBoard(out, board, BoardStopReason::instruction_budget,
                                    "instruction budget exhausted", states[i].ready_time_ns);
                                out.terminal = false;
                                states[i].runnable = false;
                                latest_stopped = std::max(latest_stopped, states[i].ready_time_ns);
                            }
                        }
                        if (states[i].runnable) {
                            earliest_after = std::min(earliest_after, states[i].ready_time_ns);
                        }
                    }
                    if (advanced_any) {
                        ++output.rounds;
                        if (earliest_after == std::numeric_limits<SimTimeNs>::max()) {
                            for (const auto& st : states) {
                                latest_stopped = std::max(latest_stopped, st.ready_time_ns);
                            }
                        }
                        const SimTimeNs advance_to = earliest_after != std::numeric_limits<SimTimeNs>::max()
                            ? earliest_after : latest_stopped;
                        if (advance_to > now) {
                            const auto ev = event_loop_.runDueEvents(advance_to);
                            output.event_callbacks = saturatingAdd(output.event_callbacks, ev.events_executed);
                        }
                        continue;
                    }
                }
            }
        }

        // Start one exact instruction for every ready runnable board at `now`.
        bool started_any = false;
        if (!time_exhausted) {
            for (std::size_t i = 0U; i < boards_.size(); ++i) {
                auto& state = states[i];
                if (!state.runnable || state.in_flight || state.ready_time_ns > now) continue;
                auto& board = *boards_[i]->board;
                auto& out = output.boards[i];
                if (i == debug_index && options.debug_run != nullptr) {
                    const std::uint32_t pc = board.cpu().state().r[15];
                    const auto& dr = *options.debug_run;
                    if (dr.stop_address && pc == (*dr.stop_address & ~1U)) {
                        stopBoard(out, board, BoardStopReason::target_reached,
                            "target address reached at " + hex32(pc), now);
                        state.runnable = false;
                        stop_for_debug = true;
                        break;
                    }
                    if (std::find(dr.breakpoints.begin(), dr.breakpoints.end(), pc) != dr.breakpoints.end()) {
                        stopBoard(out, board, BoardStopReason::target_reached,
                            "breakpoint address reached at " + hex32(pc), now);
                        state.runnable = false;
                        stop_for_debug = true;
                        break;
                    }
                }
                if (state.same_time_dispatches >= options.instruction_quantum) continue;
                auto owner = event_loop_.useOwner(static_cast<EventOwner>(i));
                const bool watch_dbg = i == debug_index && options.debug_run != nullptr
                    && !options.debug_run->watchpoints.empty();
                std::optional<DebugAccessWatchScope> watch_scope;
                if (watch_dbg) watch_scope.emplace(board.memory());
                state.step = board.beginConcurrentStep(options.trace_instructions);
                ++output.dispatches;
                ++output.exact_dispatches;
                ++state.same_time_dispatches;
                started_any = true;
                if (watch_dbg) {
                    if (const auto hit = board.watchpointHit(
                            options.debug_run->watchpoints, board.memory().accessWatchLog())) {
                        state.in_flight = true;
                        settleCompleted(i, now);
                        out.result.reason = BoardStopReason::watchpoint;
                        out.result.watchpoint = *hit;
                        out.result.message = std::string("watchpoint hit at ")
                            + hex32(hit->address) + (hit->write ? " (write)" : " (read)");
                        out.terminal = true;
                        state.runnable = false;
                        stop_for_debug = true;
                        break;
                    }
                }
                state.ready_time_ns = saturatingAdd(now, state.step.elapsed_ns);
                state.in_flight = true;
                if (state.step.elapsed_ns == 0U) {
                    const bool failed_step = settleCompleted(i, now);
                    if (failed_step && options.stop_on_board_failure) break;
                    if (stop_for_debug) break;
                }
            }
        }
        if (started_any) ++output.rounds;
        if ((board_failed && options.stop_on_board_failure) || stop_for_debug) break;

        // Advance time to the earliest pending completion or scheduled event.
        bool have_next = false;
        SimTimeNs next_time = std::numeric_limits<SimTimeNs>::max();
        bool still_in_flight = false;
        for (const auto& st : states) {
            if (st.in_flight) {
                still_in_flight = true;
                next_time = have_next ? std::min(next_time, st.ready_time_ns) : st.ready_time_ns;
                have_next = true;
            } else if (st.runnable && !time_exhausted) {
                next_time = have_next ? std::min(next_time, st.ready_time_ns) : st.ready_time_ns;
                have_next = true;
            }
        }
        if (const auto next_ev = event_loop_.nextScheduledTime();
            next_ev && (!have_next || *next_ev < next_time)) {
            next_time = *next_ev;
            have_next = true;
        }
        if (!still_in_flight && deadline != 0U && (!have_next || deadline < next_time)) {
            next_time = deadline;
            have_next = true;
        }
        if (!have_next) break;

        if (next_time > now) {
            for (auto& st : states) st.same_time_dispatches = 0U;
            const auto ev = event_loop_.runDueEvents(next_time);
            output.event_callbacks = saturatingAdd(output.event_callbacks, ev.events_executed);
            if (ev.same_time_limit_hit) trace_.record(event_loop_.now(), config_.name, "event_livelock");
        } else {
            // Same-timestamp quantum rollover: drain any newly scheduled events and reset counts.
            const auto ev = event_loop_.runDueEvents(now);
            output.event_callbacks = saturatingAdd(output.event_callbacks, ev.events_executed);
            if (!started_any) {
                for (auto& st : states) st.same_time_dispatches = 0U;
            }
        }

        const SimTimeNs settled_now = event_loop_.now();
        for (std::size_t i = 0U; i < boards_.size(); ++i) {
            if (states[i].in_flight && states[i].ready_time_ns <= settled_now) {
                const bool failed_step = settleCompleted(i, settled_now);
                if (failed_step && options.stop_on_board_failure) break;
            }
        }
        if ((board_failed && options.stop_on_board_failure) || stop_for_debug) break;
    }

    output.end_time_ns = event_loop_.now();
    bool any_budget = false;
    bool any_still_runnable = false;
    for (std::size_t i = 0U; i < boards_.size(); ++i) {
        auto& out = output.boards[i];
        boards_[i]->board->cpu().captureDiagnostic(out.result.diagnostic);
        if (states[i].runnable) {
            any_still_runnable = true;
            if (board_failed && options.stop_on_board_failure) {
                out.result.reason = BoardStopReason::synchronization_required;
                out.result.message = "world stopped after another board failed";
            } else if (deadline != 0U && output.end_time_ns >= deadline) {
                out.result.reason = BoardStopReason::time_budget;
                out.result.message = "simulated-time budget exhausted";
            }
            out.result.time_ns = output.end_time_ns;
        }
        if (out.result.reason == BoardStopReason::instruction_budget) any_budget = true;
        output.instructions = saturatingAdd(output.instructions, out.result.instructions);
        output.cycles = saturatingAdd(output.cycles, out.result.cycles);
    }

    if (board_failed) {
        output.reason = WorldStopReason::board_failure;
        output.message = "one or more boards stopped with an emulation failure";
    } else if (deadline != 0U && output.end_time_ns >= deadline && (any_still_runnable || debug_index != boards_.size())) {
        output.reason = WorldStopReason::time_budget;
        output.message = "simulated-time budget exhausted";
    } else if (any_budget) {
        output.reason = WorldStopReason::instruction_budget;
        output.message = "board instruction budget exhausted";
    } else {
        output.reason = WorldStopReason::all_boards_stopped;
        output.message = "all boards reached terminal execution boundaries";
    }

    static_cast<void>(trace_.record(output.end_time_ns, config_.name, "world_stop",
        {{"reason", std::string(worldStopReasonName(output.reason))},
         {"instructions", std::to_string(output.instructions)},
         {"cycles", std::to_string(output.cycles)}}));
    return output;
}

void World::setDiagnosticsEnabled(const bool enabled, const bool retain_adc_history) {
    trace_.setEnabled(enabled);
    for (auto& entry : boards_) {
        entry->board->peripherals().setAdcDiagnosticsEnabled(enabled && retain_adc_history);
    }
}

void World::enableStreamingDiagnostics() {
    trace_.setEnabled(true);
    trace_.setRetainRecords(false);
    for (auto& entry : boards_) entry->board->peripherals().disableDiagnosticHistory();
}

Board* World::board(const std::string_view name) noexcept {
    for (auto& entry : boards_) if (entry->name == name) return entry->board.get();
    return nullptr;
}

const Board* World::board(const std::string_view name) const noexcept {
    for (const auto& entry : boards_) if (entry->name == name) return entry->board.get();
    return nullptr;
}

std::vector<std::string_view> World::boardNames() const {
    std::vector<std::string_view> names;
    names.reserve(boards_.size());
    for (const auto& entry : boards_) names.emplace_back(entry->name);
    return names;
}

devices::VirtualCanBus* World::canBus(const std::string_view name) noexcept {
    for (auto& entry : buses_) if (entry->name == name) return entry->bus.get();
    return nullptr;
}

const devices::VirtualCanBus* World::canBus(const std::string_view name) const noexcept {
    for (const auto& entry : buses_) if (entry->name == name) return entry->bus.get();
    return nullptr;
}

std::string_view worldStopReasonName(const WorldStopReason reason) noexcept {
    switch (reason) {
    case WorldStopReason::all_boards_stopped: return "all-boards-stopped";
    case WorldStopReason::instruction_budget: return "instruction-budget";
    case WorldStopReason::time_budget: return "time-budget";
    case WorldStopReason::board_failure: return "board-failure";
    }
    return "unknown";
}

} // namespace fil::sim
