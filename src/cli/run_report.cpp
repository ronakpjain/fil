#include "run_report.hpp"

#include "fil/common/format.hpp"
#include "fil/cpu/jit_stats.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/profile.hpp"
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
    if (!trace) { err << "fil: unable to open trace output: " << path.string() << '\n'; return false; }
    recorder.writeJsonLines(trace);
    if (trace) return true;
    err << "fil: failed while writing trace output\n";
    return false;
}

void printReportLines(
    std::ostream& out, const std::size_t indent, const std::vector<ReportLine>& lines, const ReportStyle& style ) {
    std::size_t width = 0U;
    for (const ReportLine& line : lines) width = std::max(width, line.key.size());
    for (const ReportLine& line : lines) {
        out << std::string(indent, ' ') << line.key_color << line.key << ':';
        if (!line.key_color.empty()) out << style.reset();
        if (!line.value.empty()) {
            out << std::string(width - line.key.size() + 1U, ' ') << line.value_color << line.value;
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

std::string formatHexWord(const std::uint32_t value) { return fil::hexValue(value, 8U); }

std::vector<ReportLine> jitReportLines(const cpu::JitStats& stats, const ReportStyle& style) {
    std::vector<ReportLine> groups;
    const auto add = [&groups, &style](
        const std::string_view group, const std::span<const JitCounter> counters ) {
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
    add("native", std::array{
        JitCounter{"compilations", stats.native_compilations}, JitCounter{"executions", stats.native_executions},
        JitCounter{"instructions", stats.native_instructions}, JitCounter{"folded_idle", stats.folded_idle_instructions},
    });
    if (stats.single_generic != 0U || stats.native_instructions != 0U) {
        groups.push_back(ReportLine{
            "single", "fast=" + std::to_string(stats.native_instructions) + " generic=" + std::to_string(stats.single_generic), style.dim(), style.dim()
        });
    }
    return groups;
}

std::vector<ReportLine> profileReportLines(
    const sim::ProfileSummary& summary, const elf::ElfImage* image, const unsigned address_digits,
    const ReportStyle& style) {
    std::vector<ReportLine> lines;
    lines.push_back(ReportLine{"profile",
        "instructions=" + std::to_string(summary.total_instructions) + " pcs=" +
            std::to_string(summary.unique_pcs) + " hotspots=" + std::to_string(summary.top.size()),
        style.dim(), style.dim()});
    for (const auto& bucket : summary.top) {
        std::string location = hexValue(bucket.pc, address_digits);
        if (image != nullptr) {
            if (const auto* symbol = image->symbolAtOrBefore(static_cast<std::uint32_t>(bucket.pc))) {
                location += " " + symbol->name + "+" + hexValue(bucket.pc - symbol->address);
            }
        }
        const double percent = summary.total_instructions == 0U
            ? 0.0
            : 100.0 * static_cast<double>(bucket.instructions) / static_cast<double>(summary.total_instructions);
        std::ostringstream pct;
        pct << std::fixed << std::setprecision(1) << percent;
        lines.push_back(ReportLine{"hotspot",
            location + "  instructions=" + std::to_string(bucket.instructions) + " (" + pct.str() + "%)",
            {}, {}});
    }
    return lines;
}

std::vector<ReportLine> jitSpanReportLines(
    const std::span<const cpu::JitSpan> spans, const std::size_t max_count, const unsigned address_digits,
    const ReportStyle& style) {
    std::vector<ReportLine> lines;
    lines.push_back(ReportLine{"jit_spans", "recent=" + std::to_string(std::min(spans.size(), max_count)),
        style.dim(), style.dim()});
    if (spans.empty()) return lines;
    const auto start = spans.size() > max_count ? spans.size() - max_count : 0U;
    for (std::size_t i = start; i < spans.size(); ++i) {
        const auto& span = spans[i];
        std::string value = hexValue(span.entry_pc, address_digits) + " -> " + hexValue(span.exit_pc, address_digits) +
            "  instructions=" + std::to_string(span.instructions) + " cycles=" + std::to_string(span.cycles) +
            " reason=" + std::string(cpu::jitSpanReasonName(span.reason));
        if (span.folded_idle) value += " folded_idle";
        lines.push_back(ReportLine{"span", std::move(value), {}, {}});
    }
    return lines;
}
} // namespace fil::cli::detail
