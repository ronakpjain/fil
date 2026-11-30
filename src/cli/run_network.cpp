#include "commands.hpp"

#include "arguments.hpp"
#include "network_setup.hpp"
#include "run_report.hpp"

#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/mem/mmio_router.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/event_loop.hpp"
#include "fil/sim/stimulus.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/world.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <optional>
#include <ostream>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fil::cli::detail {

namespace {

/** @brief One-line human-readable name for an expectation check's target. */
std::string describeExpectation(const sim::Expectation& expectation) {
    return std::visit([](const auto& specific) -> std::string {
        using Specific = std::decay_t<decltype(specific)>;
        std::ostringstream text;
        if constexpr (std::is_same_v<Specific, sim::CanExpectation>) {
            text << "CAN " << specific.bus << " id=0x" << std::hex << specific.id;
            if (!specific.data.empty()) {
                text << " data=";
                for (const std::uint8_t byte : specific.data) {
                    text << std::hex << std::setfill('0') << std::setw(2)
                        << static_cast<unsigned>(byte);
                }
            }
        } else {
            text << "GPIO " << specific.board << '.' << specific.port << " pin "
                 << static_cast<unsigned>(specific.pin) << " level "
                 << (specific.level ? "1" : "0");
        }
        return text.str();
    }, expectation);
}

/** @brief One end-of-run expectation line, ready for aligned printing. */
struct ExpectationRow {
    std::string marker;      ///< Status marker such as `[FAIL]`.
    std::string status;      ///< Raw evaluator status used for ordering/headers.
    std::string script;      ///< Stimulus script name.
    std::string description; ///< Expected CAN frame or GPIO transition.
    std::string window;      ///< Inclusive window as `[start, end] ms`.
};

/** @brief Ranks statuses so failures print first in the expectation report. */
int expectationRank(const std::string_view status) noexcept {
    if (status == "fail") return 0;
    if (status == "incomplete") return 1;
    if (status == "pass") return 2;
    return 3;
}

/** @brief Builds the expectation report rows, most severe status first. */
std::vector<ExpectationRow> buildExpectationRows(
    const std::vector<sim::ExpectationCheck>& expectations,
    const sim::ExpectationEvaluator& evaluator
) {
    std::vector<ExpectationRow> rows;
    rows.reserve(expectations.size());
    for (std::size_t index = 0; index < expectations.size(); ++index) {
        const sim::ExpectationCheck& check = expectations[index];
        std::string status(evaluator.status(index));
        std::ostringstream window;
        const std::uint64_t at_ms = sim::expectationStartMs(check.expectation);
        window << '[' << at_ms << ", "
               << (at_ms + sim::expectationWindowMs(check.expectation)) << "] ms";
        std::string marker;
        if (status == "fail") marker = "[FAIL]";
        else if (status == "incomplete") marker = "[INCOMPLETE]";
        else if (status == "pass") marker = "[pass]";
        else marker = "[" + status + "]";
        rows.push_back(ExpectationRow{
            std::move(marker), std::move(status), check.script,
            describeExpectation(check.expectation), window.str()
        });
    }
    std::stable_sort(rows.begin(), rows.end(),
        [](const ExpectationRow& left, const ExpectationRow& right) {
            return expectationRank(left.status) < expectationRank(right.status);
        });
    return rows;
}

/** @brief Counts expectation outcomes, capitalizing any failures. */
std::string summarizeExpectationRows(const std::vector<ExpectationRow>& rows) {
    std::size_t failed = 0U, incomplete = 0U, passed = 0U, other = 0U;
    for (const ExpectationRow& row : rows) {
        if (row.status == "fail") ++failed;
        else if (row.status == "incomplete") ++incomplete;
        else if (row.status == "pass") ++passed;
        else ++other;
    }
    std::vector<std::string> parts;
    if (failed != 0U) parts.push_back(std::to_string(failed) + " FAILED");
    if (incomplete != 0U) parts.push_back(std::to_string(incomplete) + " incomplete");
    if (passed != 0U) parts.push_back(std::to_string(passed) + " passed");
    if (other != 0U) parts.push_back(std::to_string(other) + " pending");
    std::string summary;
    for (const std::string& part : parts) {
        if (!summary.empty()) summary += ", ";
        summary += part;
    }
    return summary;
}

/** @brief Picks the header color for the expectation summary value. */
std::string_view expectationSummaryColor(
    const std::vector<ExpectationRow>& rows,
    const ReportStyle& style
) {
    bool failed = false;
    bool incomplete = false;
    for (const ExpectationRow& row : rows) {
        failed = failed || row.status == "fail";
        incomplete = incomplete || row.status == "incomplete";
    }
    if (failed) return style.red();
    if (incomplete) return style.yellow();
    return style.green();
}

/** @brief Prints expectation rows in aligned columns, failures first. */
void printExpectationRows(
    std::ostream& out,
    const std::vector<ExpectationRow>& rows,
    const ReportStyle& style
) {
    std::size_t marker_width = 0U, script_width = 0U, description_width = 0U;
    for (const ExpectationRow& row : rows) {
        marker_width = std::max(marker_width, row.marker.size());
        script_width = std::max(script_width, row.script.size());
        description_width = std::max(description_width, row.description.size());
    }
    const auto padded = [](const std::string& text, const std::size_t width) {
        return text + std::string(width - text.size(), ' ');
    };
    for (const ExpectationRow& row : rows) {
        std::string_view color = style.dim();
        if (row.status == "fail") color = style.red();
        else if (row.status == "incomplete") color = style.yellow();
        else if (row.status == "pass") color = style.green();
        out << "    " << color << row.marker << style.reset()
            << std::string(marker_width - row.marker.size(), ' ') << "  "
            << padded(row.script, script_width) << "  "
            << padded(row.description, description_width) << "  "
            << row.window << '\n';
    }
}

} // namespace

ExitCode runNetworkCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
    if (args.size() < 2) {
        err << "fil: run requires a config path\n";
        return ExitCode::usage_error;
    }

    std::optional<std::uint64_t> duration_ns;
    std::uint64_t max_instructions = std::numeric_limits<std::uint64_t>::max();
    std::uint64_t quantum = 1'024U;
    sim::SimTimeNs cross_board_window_ns = sim::WorldRunOptions{}.cross_board_window_ns;
    bool enable_parallel_lanes = sim::WorldRunOptions{}.enable_parallel_lanes;
    std::optional<std::filesystem::path> trace_path;
    bool strict_mmio = false;
    bool trace_instructions = false;
    bool detect_spin = false;
    bool enable_jit = true;
    bool show_jit_stats = false;
    bool enable_ram_capsules = true;
    bool allow_breakpoint = false;
    std::uint32_t adc_decimation = 1U;
    std::vector<PendingCanInjection> injections;

    for (std::size_t index = 2; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option == "--duration") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            auto parsed = parseDurationNs(option, *value);
            if (!parsed) {
                err << "fil: " << parsed.error().message << '\n';
                return ExitCode::usage_error;
            }
            duration_ns = parsed.value();
        } else if (option == "--instruction-budget" || option == "--quantum"
                   || option == "--adc-decimation" || option == "--cross-board-window-ns") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            auto parsed = config::parseUnsigned(*value);
            if (!parsed) {
                err << "fil: invalid value for " << option << ": " << parsed.error().message << '\n';
                return ExitCode::usage_error;
            }
            if (option == "--instruction-budget") max_instructions = parsed.value();
            else if (option == "--adc-decimation") {
                if (parsed.value() == 0U || parsed.value() > 1024U) {
                    err << "fil: --adc-decimation requires a factor in [1, 1024]\n";
                    return ExitCode::usage_error;
                }
                adc_decimation = static_cast<std::uint32_t>(parsed.value());
            }
            else if (option == "--cross-board-window-ns") cross_board_window_ns = parsed.value();
            else quantum = parsed.value();
        } else if (option == "--no-parallel-lanes") {
            enable_parallel_lanes = false;
        } else if (option == "--parallel-lanes") {
            enable_parallel_lanes = true;
        } else if (option == "--trace" || option == "--inject-can") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            if (option == "--trace") {
                trace_path = std::filesystem::path(*value);
            } else {
                auto injection = parseCanInjection(*value);
                if (!injection) {
                    err << "fil: invalid --inject-can value: " << injection.error().message << '\n';
                    return ExitCode::usage_error;
                }
                injections.push_back(std::move(injection).value());
            }
        } else if (option == "--strict-mmio") strict_mmio = true;
        else if (option == "--lenient-mmio") strict_mmio = false;
        else if (option == "--trace-instr") trace_instructions = true;
        else if (option == "--detect-spin") detect_spin = true;
        else if (option == "--no-detect-spin") detect_spin = false;
        else if (option == "--jit-stats") show_jit_stats = true;
        else if (option == "--allow-breakpoint") allow_breakpoint = true;
        else {
            err << "fil: unknown run option: " << option << '\n';
            return ExitCode::usage_error;
        }
    }

    auto network_config = loadNetworkView(args[1]);
    if (!network_config) {
        err << "fil: " << formatError(network_config.error()) << '\n';
        return ExitCode::config_error;
    }
    auto world = sim::World::load(network_config.value(), strict_mmio);
    if (!world) {
        err << "fil: " << formatError(world.error()) << '\n';
        return world.error().category == ErrorCategory::config
            ? ExitCode::config_error : ExitCode::runtime_error;
    }
    std::vector<sim::ExpectationCheck> expectations;
    auto scheduled_stimuli = scheduleConfiguredStimuli(network_config.value(), *world.value(), expectations);
    if (!scheduled_stimuli) {
        err << "fil: " << formatError(scheduled_stimuli.error()) << '\n';
        return ExitCode::config_error;
    }
    // Expectations need trace recording even without a requested trace artifact.
    // An expectation-only run selects just the records the evaluator consumes;
    // lane-local records (for example gpio_output) are buffered per lane and
    // merged on the coordinator, so the parallel scheduler stays eligible.
    const bool expectation_only_trace = !expectations.empty() && !trace_path.has_value();
    world.value()->setDiagnosticsEnabled(trace_path.has_value());
    world.value()->trace().setEnabled(trace_path.has_value() || !expectations.empty());
    if (expectation_only_trace) {
        world.value()->trace().setTypeAllowlist(expectationRecordTypes(expectations));
        world.value()->trace().setRetainRecords(false);
    }
    sim::ExpectationEvaluator expectation_evaluator(world.value()->trace(), expectations);
    ScopedTraceObserverReset observer_reset(world.value()->trace());
    if (!expectations.empty()) {
        world.value()->trace().setObserver([&expectation_evaluator](const sim::TraceRecord& record) {
            expectation_evaluator.observe(record);
        });
    }

    for (const PendingCanInjection& injection : injections) {
        devices::VirtualCanBus* bus = world.value()->canBus(injection.bus);
        if (bus == nullptr) {
            err << "fil: CAN injection names undeclared bus: " << injection.bus << '\n';
            return ExitCode::usage_error;
        }
        if (injection.at_ms > std::numeric_limits<std::uint64_t>::max() / 1'000'000ULL) {
            err << "fil: CAN injection time is too large\n";
            return ExitCode::usage_error;
        }
        sim::EventLoop* loop = &world.value()->eventLoop();
        static_cast<void>(loop->scheduleAfter(
            injection.at_ms * 1'000'000ULL,
            [bus, loop, frame = injection.frame]() {
                static_cast<void>(bus->inject(frame, loop->now()));
            }
        ));
    }

    if (!expectations.empty()) expectation_evaluator.begin(
        world.value()->eventLoop().now(), world.value()->eventLoop()
    );

    sim::WorldRunOptions options;
    options.duration_ns = duration_ns.value_or(0U);
    if (max_instructions == 0U) max_instructions = std::numeric_limits<std::uint64_t>::max();
    options.max_instructions_per_board = max_instructions;
    options.instruction_quantum = quantum;
    options.cross_board_window_ns = cross_board_window_ns;
    options.enable_parallel_lanes = enable_parallel_lanes;
    options.trace_instructions = trace_instructions;
    options.detect_spin = detect_spin;
    options.enable_jit = enable_jit;
    options.enable_ram_capsules = enable_ram_capsules;
    options.adc_decimation = adc_decimation;
    auto result = world.value()->run(options);
    if (!result) {
        if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
        err << "fil: " << formatError(result.error()) << '\n';
        return result.error().category == ErrorCategory::invalid_argument
            ? ExitCode::usage_error : ExitCode::runtime_error;
    }

    if (!expectations.empty()) expectation_evaluator.finish(result.value().end_time_ns);

    const ReportStyle style = detectReportStyle(out);
    bool unexpected_breakpoint = false;
    if (!allow_breakpoint) {
        for (const auto& board : result.value().boards) {
            if (board.result.reason == sim::BoardStopReason::breakpoint) {
                unexpected_breakpoint = true;
                break;
            }
        }
    }
    const bool unmet_expectation = expectation_evaluator.hasFailures();
    const bool run_succeeded =
        result.value().succeeded() && !unexpected_breakpoint && !unmet_expectation;
    std::vector<ExpectationRow> expectation_rows = buildExpectationRows(
        expectations, expectation_evaluator
    );

    std::vector<ReportLine> summary;
    summary.push_back({"stop", std::string(sim::worldStopReasonName(result.value().reason)), {},
        run_succeeded ? style.green() : style.red()});
    if (!result.value().message.empty()) summary.push_back({"message", result.value().message});
    summary.push_back({"boards", std::to_string(result.value().boards.size())});
    summary.push_back({"instructions", std::to_string(result.value().instructions)});
    summary.push_back({"cycles", std::to_string(result.value().cycles)});
    summary.push_back({"time", formatSimTime(result.value().end_time_ns)});
    summary.push_back({"rounds", std::to_string(result.value().rounds)});
    summary.push_back({"parallel_lanes", std::to_string(result.value().parallel_lanes)});
    summary.push_back({"cross_board_window_ns", std::to_string(trace_instructions || detect_spin
        ? 0U : cross_board_window_ns)});
    summary.push_back({"dispatches", std::to_string(result.value().dispatches)});
    summary.push_back({"exact_dispatches", std::to_string(result.value().exact_dispatches)});
    summary.push_back({"event_callbacks", std::to_string(result.value().event_callbacks)});
    summary.push_back({"lockstep_bursts", std::to_string(result.value().lockstep_bursts)});
    if (enable_ram_capsules
        && (result.value().deferred_prefixes != 0U || result.value().memoized_prefixes != 0U
            || result.value().memoized_instructions != 0U
            || result.value().deferred_instructions != 0U
            || result.value().deferred_truncations != 0U)) {
        summary.push_back({"deferred_prefixes", std::to_string(result.value().deferred_prefixes)});
        summary.push_back({"memoized_prefixes", std::to_string(result.value().memoized_prefixes)});
        summary.push_back({"memoized_instructions", std::to_string(result.value().memoized_instructions)});
        summary.push_back({"deferred_instructions", std::to_string(result.value().deferred_instructions)});
        summary.push_back({"deferred_truncations", std::to_string(result.value().deferred_truncations)});
    }
    if (!expectation_rows.empty()) {
        summary.push_back({"expectations", summarizeExpectationRows(expectation_rows), {},
            expectationSummaryColor(expectation_rows, style)});
    }
    out << style.bold() << "network: " << network_config.value().name << style.reset() << '\n';
    printReportLines(out, 2U, summary, style);
    if (!expectation_rows.empty()) {
        out << '\n';
        printExpectationRows(out, expectation_rows, style);
    }
    std::size_t board_name_width = 0U;
    for (const auto& board : result.value().boards) {
        board_name_width = std::max(board_name_width, board.name.size());
    }
    if (!result.value().boards.empty()) out << '\n';
    for (const auto& board : result.value().boards) {
        const bool board_breakpoint =
            board.result.reason == sim::BoardStopReason::breakpoint && !allow_breakpoint;
        const std::string_view stop_color = !board.result.succeeded()
            ? style.red() : (board_breakpoint ? style.yellow() : style.green());
        out << "  " << style.bold() << "board: " << board.name << style.reset()
            << std::string(board_name_width - board.name.size(), ' ')
            << "  stop: " << stop_color
            << sim::boardStopReasonName(board.result.reason) << style.reset();
        if (!board.result.message.empty() && !board.result.succeeded()) {
            out << "  message: " << style.yellow() << board.result.message << style.reset();
        }
        out << "  instructions: " << board.result.instructions
            << "  pc: " << style.cyan() << formatHexWord(board.result.diagnostic.next_pc)
            << style.reset();
        if (enable_ram_capsules
            && (board.memoized_prefixes != 0U || board.memoized_instructions != 0U)) {
            out << "  memoized_ram: prefixes=" << board.memoized_prefixes
                << " admitted_instructions=" << board.memoized_instructions;
        }
        sim::Board* instance = world.value()->board(board.name);
        std::vector<mem::UnknownMmioAccess> unknown;
        if (instance != nullptr) {
            out << "  clock: " << instance->peripherals().rcc().systemClockHz() << " Hz";
            unknown = instance->peripherals().router().unknownAccesses();
        }
        if (!unknown.empty()) {
            out << "  unknown_mmio: " << style.red() << unknown.size() << style.reset();
        }
        out << '\n';
        for (const auto& access : unknown) {
            out << "    " << style.red() << "unknown_mmio: " << formatHexWord(access.address)
                << "  reads=" << access.reads << " writes=" << access.writes
                << style.reset() << '\n';
        }
        if (show_jit_stats && instance != nullptr) {
            const std::vector<ReportLine> jit_groups = jitReportLines(instance->cpu(), style);
            if (jit_groups.empty()) {
                out << "    " << style.dim() << "jit: no recorded counters"
                    << style.reset() << '\n';
            } else {
                out << "    " << style.dim() << "jit:" << style.reset() << '\n';
                printReportLines(out, 6U, jit_groups, style);
            }
        }
    }

    if (trace_path) {
        std::ofstream trace(*trace_path, std::ios::binary | std::ios::trunc);
        if (!trace) {
            err << "fil: unable to open trace output: " << trace_path->string() << '\n';
            return ExitCode::runtime_error;
        }
        world.value()->trace().writeJsonLines(trace);
        if (!trace) {
            err << "fil: failed while writing trace output\n";
            return ExitCode::runtime_error;
        }
    }
    if (!result.value().succeeded() || unexpected_breakpoint || unmet_expectation) {
        err << "fil: network stopped with " << sim::worldStopReasonName(result.value().reason) << '\n';
        if (unexpected_breakpoint) err << "fil: a board reached an unrequested breakpoint\n";
        return ExitCode::runtime_error;
    }
    return ExitCode::success;
}

} // namespace fil::cli::detail
