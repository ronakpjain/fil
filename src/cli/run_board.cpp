#include "commands.hpp"

#include "arguments.hpp"
#include "run_report.hpp"

#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/board.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace fil::cli::detail {

ExitCode runBoardCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
    if (args.size() < 2) {
        err << "fil: run requires a config path\n";
        return ExitCode::usage_error;
    }
    std::optional<std::uint64_t> duration_ns;
    std::optional<std::uint64_t> max_instructions;
    std::optional<std::uint32_t> stop_address;
    std::optional<std::string> stop_symbol;
    std::optional<std::filesystem::path> trace_path;
    bool strict_mmio = false;
    bool trace_instructions = false;
    bool detect_spin = false;
    bool enable_jit = true;
    bool show_jit_stats = false;
    bool allow_breakpoint = false;
    std::uint32_t adc_decimation = 1U;

    for (std::size_t index = 2; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option == "--duration" || option == "--instruction-budget"
            || option == "--stop-address" || option == "--adc-decimation") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            if (option == "--duration") {
                auto parsed = parseDurationNs(option, *value);
                if (!parsed) {
                    err << "fil: " << parsed.error().message << '\n';
                    return ExitCode::usage_error;
                }
                duration_ns = parsed.value();
                continue;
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
            else {
                if (parsed.value() > std::numeric_limits<std::uint32_t>::max()) {
                    err << "fil: --stop-address exceeds 32-bit target address space\n";
                    return ExitCode::usage_error;
                }
                stop_address = static_cast<std::uint32_t>(parsed.value());
            }
        } else if (option == "--stop-at-symbol" || option == "--trace") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            if (option == "--stop-at-symbol") stop_symbol = std::string(*value);
            else trace_path = std::filesystem::path(*value);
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

    auto board_config = config::loadBoardConfig(args[1]);
    if (!board_config) {
        err << "fil: " << formatError(board_config.error()) << '\n';
        return ExitCode::config_error;
    }
    auto board = sim::Board::load(board_config.value(), strict_mmio);
    if (!board) {
        err << "fil: " << formatError(board.error()) << '\n';
        return board.error().category == ErrorCategory::config ? ExitCode::config_error : ExitCode::runtime_error;
    }
    const bool diagnostics_enabled = trace_path.has_value();
    board.value()->trace().setEnabled(diagnostics_enabled);
    board.value()->peripherals().setAdcDiagnosticsEnabled(diagnostics_enabled);

    sim::BoardRunOptions options;
    options.max_instructions = max_instructions.value_or(board_config.value().run.max_instructions);
    if (options.max_instructions == 0U) {
        options.max_instructions = std::numeric_limits<std::uint64_t>::max();
    }
    std::uint64_t resolved_duration_ns = 0U;
    if (duration_ns) {
        resolved_duration_ns = duration_ns.value();
    } else if (board_config.value().run.default_duration_ms != 0U) {
        if (board_config.value().run.default_duration_ms
            > std::numeric_limits<std::uint64_t>::max() / 1'000'000ULL) {
            err << "fil: configured duration is too large\n";
            return ExitCode::usage_error;
        }
        resolved_duration_ns = board_config.value().run.default_duration_ms * 1'000'000ULL;
    }
    options.duration_ns = resolved_duration_ns;
    options.trace_instructions = trace_instructions;
    options.detect_spin = detect_spin;
    options.enable_jit = enable_jit;
    options.adc_decimation = adc_decimation;
    options.stop_address = stop_address;
    if (stop_symbol) {
        const auto& symbols = board.value()->image().symbols();
        const auto match = std::find_if(
            symbols.begin(), symbols.end(),
            [&](const elf::ElfSymbol& symbol) { return symbol.name == *stop_symbol; }
        );
        if (match == symbols.end()) {
            err << "fil: symbol not found: " << *stop_symbol << '\n';
            return ExitCode::usage_error;
        }
        options.stop_address = match->address;
    }

    const sim::BoardRunResult result = board.value()->run(options);
    const ReportStyle style = detectReportStyle(out);
    const bool unexpected_breakpoint =
        result.reason == sim::BoardStopReason::breakpoint && !allow_breakpoint;
    const bool run_succeeded = result.succeeded() && !unexpected_breakpoint;
    const auto unknown = board.value()->peripherals().router().unknownAccesses();
    const std::vector<ReportLine> jit_groups = show_jit_stats
        ? jitReportLines(board.value()->cpu(), style) : std::vector<ReportLine>{};
    const std::string_view unknown_color = unknown.empty() ? std::string_view{} : style.red();
    std::vector<ReportLine> summary;
    summary.push_back({"stop", std::string(sim::boardStopReasonName(result.reason)), {},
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
    if (show_jit_stats) {
        summary.push_back({"jit", jit_groups.empty() ? "no recorded counters" : "",
            style.dim(), {}});
    }
    out << style.bold() << "board: " << board_config.value().name << style.reset() << '\n';
    printReportLines(out, 2U, summary, style);
    if (!jit_groups.empty()) printReportLines(out, 4U, jit_groups, style);
    for (const auto& access : unknown) {
        out << "    " << style.red() << formatHexWord(access.address)
            << "  reads=" << access.reads << " writes=" << access.writes
            << style.reset() << '\n';
    }
    if (trace_path) {
        std::ofstream trace(*trace_path, std::ios::binary | std::ios::trunc);
        if (!trace) {
            err << "fil: unable to open trace output: " << trace_path->string() << '\n';
            return ExitCode::runtime_error;
        }
        board.value()->trace().writeJsonLines(trace);
        if (!trace) {
            err << "fil: failed while writing trace output\n";
            return ExitCode::runtime_error;
        }
    }
    if (!result.succeeded() || unexpected_breakpoint) {
        err << "fil: run stopped with " << sim::boardStopReasonName(result.reason) << '\n';
        return ExitCode::runtime_error;
    }
    return ExitCode::success;
}

} // namespace fil::cli::detail
