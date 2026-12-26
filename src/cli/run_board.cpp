#include "commands.hpp"

#include "arguments.hpp"
#include "run_report.hpp"

#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/board.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace fil::cli::detail {
ExitCode runBoardCommand(const std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() < 2) {
        err << "fil: run requires a config path\n";
        return ExitCode::usage_error;
    }
    RunArguments run;
    std::optional<std::uint32_t> stop_address;
    std::optional<std::string> stop_symbol;

    for (std::size_t index = 2; index < args.size(); ++index) {
        const std::string_view option = args[index];
        const auto consumed = run.consume(args, index, RunMode::board);
        if (!consumed) {
            err << "fil: " << consumed.error().message << '\n';
            return ExitCode::usage_error;
        }
        if (consumed.value()) continue;
        if (option == "--stop-address" || option == "--stop-at-symbol") {
            const auto value = requireOptionValue(args, index);
            if (!value) {
                err << "fil: " << value.error().message << '\n';
                return ExitCode::usage_error;
            }
            if (option == "--stop-at-symbol") {
                stop_symbol.emplace(value.value());
                continue;
            }
            const auto parsed = parseUnsignedOption(option, value.value());
            if (!parsed) {
                err << "fil: " << parsed.error().message << '\n';
                return ExitCode::usage_error;
            }
            if (parsed.value() > std::numeric_limits<std::uint32_t>::max()) {
                err << "fil: --stop-address exceeds 32-bit target address space\n";
                return ExitCode::usage_error;
            }
            stop_address = static_cast<std::uint32_t>(parsed.value());
        } else {
            err << "fil: unknown run option: " << option << '\n';
            return ExitCode::usage_error;
        }
    }

    auto board_config = config::loadBoardConfig(args[1]);
    if (!board_config) {
        err << "fil: " << formatError(board_config.error()) << '\n';
        return ExitCode::config_error;
    }
    auto board = sim::Board::load(board_config.value(), run.strict_mmio);
    if (!board) {
        err << "fil: " << formatError(board.error()) << '\n';
        return board.error().category == ErrorCategory::config ? ExitCode::config_error : ExitCode::runtime_error;
    }
    const bool diagnostics_enabled = run.trace_path.has_value();
    board.value()->trace().setEnabled(diagnostics_enabled);
    board.value()->peripherals().setAdcDiagnosticsEnabled(diagnostics_enabled);

    sim::BoardRunOptions options;
    options.max_instructions = run.instruction_budget.value_or(board_config.value().run.max_instructions);
    if (options.max_instructions == 0U) { options.max_instructions = std::numeric_limits<std::uint64_t>::max(); }
    std::uint64_t resolved_duration_ns = 0U;
    if (run.duration_ns) {
        resolved_duration_ns = *run.duration_ns;
    } else if (board_config.value().run.default_duration_ms != 0U) {
        if (board_config.value().run.default_duration_ms > std::numeric_limits<std::uint64_t>::max() / 1'000'000ULL) {
            err << "fil: configured duration is too large\n";
            return ExitCode::usage_error;
        }
        resolved_duration_ns = board_config.value().run.default_duration_ms * 1'000'000ULL;
    }
    options.duration_ns = resolved_duration_ns;
    options.trace_instructions = run.world.trace_instructions;
    options.profile = run.profile;
    options.detect_spin = run.world.detect_spin;
    options.adc_decimation = run.world.adc_decimation;
    options.stop_address = stop_address;
    if (stop_symbol) {
        const auto& symbols = board.value()->image().symbols();
        const auto match = std::find_if(symbols.begin(), symbols.end(),
                                        [&](const elf::ElfSymbol& symbol) { return symbol.name == *stop_symbol; });
        if (match == symbols.end()) {
            err << "fil: symbol not found: " << *stop_symbol << '\n';
            return ExitCode::usage_error;
        }
        options.stop_address = match->address;
    }

    const sim::BoardRunResult result = board.value()->run(options);
    const ReportStyle style = detectReportStyle(out);
    const bool unexpected_breakpoint = result.reason == sim::BoardStopReason::breakpoint && !run.allow_breakpoint;
    const bool run_succeeded = result.succeeded() && !unexpected_breakpoint;
    const auto unknown = board.value()->peripherals().router().unknownAccesses();
    const auto jit_groups = run.show_jit_stats ? jitReportLines(board.value()->cpu().jitStats(), style)
                                               : std::vector<ReportLine>{};
    const std::string_view unknown_color = unknown.empty() ? std::string_view{} : style.red();
    std::vector<ReportLine> summary;
    summary.push_back({"stop",
                       std::string(sim::boardStopReasonName(result.reason)),
                       {},
                       run_succeeded ? style.green() : style.red()});
    if (!result.message.empty()) summary.push_back({"message", result.message});
    summary.push_back({"instructions", std::to_string(result.instructions)});
    summary.push_back({"cycles", std::to_string(result.cycles)});
    summary.push_back({"time", formatSimTime(result.time_ns)});
    summary.push_back({"pc", formatHexWord(result.diagnostic.next_pc), {}, style.cyan()});
    if (!result.succeeded()) {
        const auto& state = board.value()->cpu().state();
        summary.push_back({"msp", formatHexWord(state.msp), {}, style.cyan()});
        summary.push_back({"psp", formatHexWord(state.psp), {}, style.cyan()});
        summary.push_back({"lr", formatHexWord(state.r[14]), {}, style.cyan()});
        summary.push_back({"xpsr", formatHexWord(state.xpsr), {}, style.cyan()});
    }
    summary.push_back({"unknown_mmio", std::to_string(unknown.size()), {}, unknown_color});
    if (run.show_jit_stats) {
        summary.push_back({"jit", jit_groups.empty() ? "no recorded counters" : "", style.dim(), {}});
    }
    out << style.bold() << "board: " << board_config.value().name << style.reset() << '\n';
    printReportLines(out, 2U, summary, style);
    if (!jit_groups.empty()) printReportLines(out, 4U, jit_groups, style);
    if (run.show_cpu_state) out << cpu::formatCpuState(cpu::snapshotCortexM(board.value()->cpu()));
    if (run.profile) {
        const auto lines = profileReportLines(board.value()->profileSummary(run.profile_top),
                                              &board.value()->image(), 8U, style);
        printReportLines(out, 4U, lines, style);
    }
    if (run.show_jit_spans) {
        const auto spans = board.value()->recentJitSpans();
        printReportLines(out, 4U, jitSpanReportLines(spans, run.jit_span_limit, 8U, style), style);
    }
    for (const auto& access : unknown) {
        out << "    " << style.red() << formatHexWord(access.address) << "  reads=" << access.reads
            << " writes=" << access.writes << style.reset() << '\n';
    }
    if (run.trace_path && !writeRunTrace(*run.trace_path, board.value()->trace(), err)) {
        return ExitCode::runtime_error;
    }
    if (!result.succeeded() || unexpected_breakpoint) {
        err << "fil: run stopped with " << sim::boardStopReasonName(result.reason) << '\n';
        return ExitCode::runtime_error;
    }
    return ExitCode::success;
}
} // namespace fil::cli::detail
