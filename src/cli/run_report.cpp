#include "run_report.hpp"

#include "fil/cpu/cortex_m4.hpp"
#include "fil/sim/trace.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <span>
#include <sstream>
#include <utility>

#include <unistd.h>

namespace fil::cli::detail {

namespace {

/** @brief One named internal JIT counter, reported only when nonzero. */
struct JitCounter {
    std::string_view name;
    std::uint64_t value;
};

} // namespace

ReportStyle detectReportStyle(std::ostream& out) {
    const bool interactive = &out == &std::cout && ::isatty(STDOUT_FILENO) != 0;
    const char* const no_color = std::getenv("NO_COLOR");
    const bool disabled = no_color != nullptr && *no_color != '\0';
    return ReportStyle{interactive && !disabled};
}

bool writeRunTrace(const std::filesystem::path& path, const sim::TraceRecorder& recorder,
                   std::ostream& err) {
    std::ofstream trace(path, std::ios::binary | std::ios::trunc);
    if (!trace) {
        err << "fil: unable to open trace output: " << path.string() << '\n';
        return false;
    }
    recorder.writeJsonLines(trace);
    if (trace) return true;
    err << "fil: failed while writing trace output\n";
    return false;
}

void printReportLines(
    std::ostream& out,
    const std::size_t indent,
    const std::vector<ReportLine>& lines,
    const ReportStyle& style
) {
    std::size_t width = 0U;
    for (const ReportLine& line : lines) width = std::max(width, line.key.size());
    for (const ReportLine& line : lines) {
        out << std::string(indent, ' ') << line.key_color << line.key << ':';
        if (!line.key_color.empty()) out << style.reset();
        if (!line.value.empty()) {
            out << std::string(width - line.key.size() + 1U, ' ')
                << line.value_color << line.value;
            if (!line.value_color.empty()) out << style.reset();
        }
        out << '\n';
    }
}

std::string formatSimTime(const std::uint64_t time_ns) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(3);
    if (time_ns >= 1'000'000'000ULL) text << static_cast<double>(time_ns) / 1e9 << " s";
    else if (time_ns >= 1'000'000ULL) text << static_cast<double>(time_ns) / 1e6 << " ms";
    else if (time_ns >= 1'000ULL) text << static_cast<double>(time_ns) / 1e3 << " us";
    else return std::to_string(time_ns) + " ns";
    return text.str() + " (" + std::to_string(time_ns) + " ns)";
}

std::string formatHexWord(const std::uint32_t value) {
    std::ostringstream text;
    text << "0x" << std::hex << std::setfill('0') << std::setw(8) << value;
    return text.str();
}

std::vector<ReportLine> jitReportLines(const cpu::CortexM4& cpu, const ReportStyle& style) {
    const auto stats = cpu.jitStats();
    std::vector<ReportLine> groups;
    const auto add = [&groups, &style](
        const std::string_view group,
        const std::span<const JitCounter> counters
    ) {
        std::string value;
        for (const JitCounter& counter : counters) {
            if (counter.value == 0U) continue;
            if (!value.empty()) value += ' ';
            value += counter.name;
            value += '=';
            value += std::to_string(counter.value);
        }
        if (!value.empty()) {
            groups.push_back(ReportLine{
                std::string(group), std::move(value), style.dim(), style.dim()
            });
        }
    };
    add("micro", std::array{
        JitCounter{"compilations", stats.micro_compilations},
        JitCounter{"executions", stats.micro_executions},
        JitCounter{"instructions", stats.micro_instructions},
        JitCounter{"failures", stats.micro_compilation_failures},
        JitCounter{"cost_ns", stats.micro_compile_cost_ns},
        JitCounter{"admitted", stats.micro_admitted},
        JitCounter{"rejected", stats.micro_rejected},
        JitCounter{"admission_cost_ns", stats.micro_admission_cost_ns},
    });
    add("native", std::array{
        JitCounter{"compilations", stats.native_compilations},
        JitCounter{"executions", stats.native_executions},
        JitCounter{"instructions", stats.native_instructions},
        JitCounter{"declines", stats.native_declines},
    });
    add("trace", std::array{
        JitCounter{"compilations", stats.trace_compilations},
        JitCounter{"compiled_instructions", stats.trace_compiled_instructions},
        JitCounter{"executions", stats.trace_executions},
        JitCounter{"instructions", stats.trace_instructions},
        JitCounter{"guard_mismatches", stats.trace_guard_mismatches},
        JitCounter{"memory_declines", stats.trace_memory_declines},
    });
    add("horizon", std::array{
        JitCounter{"summaries", stats.trace_horizon_summaries},
        JitCounter{"instructions", stats.trace_horizon_instructions},
        JitCounter{"local_ops", stats.trace_horizon_local_ops},
        JitCounter{"shared", stats.trace_horizon_shared},
        JitCounter{"control_flow", stats.trace_horizon_control_flow},
        JitCounter{"zero_prefix", stats.trace_horizon_zero_prefix},
        JitCounter{"stack_local_ops", stats.trace_horizon_stack_local_ops},
        JitCounter{"stack_shared", stats.trace_horizon_stack_shared},
    });
    add("blocks", std::array{
        JitCounter{"executions", stats.block_executions},
        JitCounter{"instructions", stats.block_instructions},
        JitCounter{"compilations", stats.compilations},
        JitCounter{"fallbacks", stats.fallbacks},
        JitCounter{"decline_guard", stats.block_decline_guard},
        JitCounter{"decline_empty", stats.block_decline_empty},
        JitCounter{"prepare_failed", stats.block_prepare_failed},
        JitCounter{"span_ok", stats.block_native_span_ok},
    });
    add("spans", std::array{
        JitCounter{"skip_boundary", stats.span_skip_boundary},
        JitCounter{"skip_clock", stats.span_skip_clock},
        JitCounter{"skip_credit", stats.span_skip_credit},
        JitCounter{"skip_env", stats.span_skip_env},
        JitCounter{"skip_retire", stats.span_skip_retire},
    });
    add("budget", std::array{
        JitCounter{"fetch", stats.tb_fetch},
        JitCounter{"lower", stats.tb_lower},
        JitCounter{"profile", stats.tb_profile},
        JitCounter{"limit", stats.tb_limit},
        JitCounter{"ok", stats.tb_ok},
        JitCounter{"ops", stats.tb_ops},
    });
    add("single", std::array{
        JitCounter{"fast", stats.single_fast},
        JitCounter{"generic", stats.single_generic},
        JitCounter{"block_generic", stats.block_generic},
        JitCounter{"decline", stats.single_decline},
    });
    return groups;
}

} // namespace fil::cli::detail
