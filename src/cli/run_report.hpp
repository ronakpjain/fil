#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::cpu {
struct JitSpan;
struct JitStats;
}

namespace fil::elf {
class ElfImage;
}

namespace fil::sim {
class TraceRecorder;
struct ProfileSummary;
}

namespace fil::cli::detail {
/** @brief Optional ANSI styling for the interactive run report. */
class ReportStyle {
public:
    explicit ReportStyle(const bool enabled) noexcept : enabled_(enabled) {}

    [[nodiscard]] std::string_view reset() const noexcept { return enabled_ ? "\x1b[0m" : ""; }
    [[nodiscard]] std::string_view bold() const noexcept { return enabled_ ? "\x1b[1m" : ""; }
    [[nodiscard]] std::string_view dim() const noexcept { return enabled_ ? "\x1b[2m" : ""; }
    [[nodiscard]] std::string_view green() const noexcept { return enabled_ ? "\x1b[32m" : ""; }
    [[nodiscard]] std::string_view yellow() const noexcept { return enabled_ ? "\x1b[33m" : ""; }
    [[nodiscard]] std::string_view red() const noexcept { return enabled_ ? "\x1b[31m" : ""; }
    [[nodiscard]] std::string_view cyan() const noexcept { return enabled_ ? "\x1b[36m" : ""; }

private:
    bool enabled_;
};

/**
 * @brief Enables ANSI styling only for interactive stdout without NO_COLOR.
 *
 * Captured or redirected streams stay plain so tests, tools, and pipes keep
 * byte-stable text.
 *
 * @param out Destination stream.
 * @return Styling policy for this report.
 */
ReportStyle detectReportStyle(std::ostream& out);

bool writeRunTrace(const std::filesystem::path& path, const sim::TraceRecorder& recorder,
                   std::ostream& err);

/** @brief One report field; an empty value leaves the key bare as a section head. */
struct ReportLine {
    std::string key;
    std::string value;
    std::string_view key_color{};   ///< ANSI prefix around the key; empty for plain.
    std::string_view value_color{}; ///< ANSI prefix around the value; empty for plain.
};

/**
 * @brief Prints report fields aligned under their longest key.
 *
 * @param out Destination stream.
 * @param indent Leading spaces on every line.
 * @param lines Fields in print order.
 * @param style ANSI policy for keys, values, and resets.
 */
void printReportLines(
    std::ostream& out, const std::size_t indent, const std::vector<ReportLine>& lines, const ReportStyle& style );

/** @brief Formats simulated-time with a readable unit and exact nanoseconds. */
std::string formatSimTime(std::uint64_t time_ns);

/** @brief Formats a target word as a fixed-width hexadecimal address. */
std::string formatHexWord(std::uint32_t value);

/**
 * @brief Groups nonzero JIT counters for the opt-in `--jit-stats` report.
 *
 * @param cpu CPU whose counters are read.
 * @param style ANSI policy for the dim debug lines.
 * @return Named group lines in stable order; groups without nonzero counters
 *         are omitted so short runs report almost nothing.
 */
std::vector<ReportLine> jitReportLines(const cpu::JitStats& stats, const ReportStyle& style);

/**
 * @brief Formats weighted PC profile totals and top hotspots.
 *
 * @param summary Profile totals and sorted buckets.
 * @param image Optional ELF image used to resolve symbols; null prints raw PCs.
 * @param address_digits Hexadecimal address width (8 for Cortex-M, 16 for AArch64).
 * @param style ANSI policy for the report.
 */
std::vector<ReportLine> profileReportLines(const sim::ProfileSummary& summary, const elf::ElfImage* image,
                                           unsigned address_digits, const ReportStyle& style);

/** @brief Formats the most recent native JIT spans (entry/exit, counts, exit reason). */
std::vector<ReportLine> jitSpanReportLines(std::span<const cpu::JitSpan> spans, std::size_t max_count,
                                           unsigned address_digits, const ReportStyle& style);
} // namespace fil::cli::detail
