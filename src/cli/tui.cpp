#include "commands.hpp"

#include "network_setup.hpp"

#include "fil/common/error.hpp"
#include "fil/common/format.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/cpu/jit_stats.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/profile.hpp"
#include "fil/sim/world.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <optional>
#include <ostream>
#include <poll.h>
#include <sstream>
#include <string>
#include <string_view>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <sys/ioctl.h>

namespace fil::cli::detail {
namespace {
std::atomic<bool> interrupted{false};

void onInterrupt(int) { interrupted.store(true); }

class RawTerminal {
public:
    RawTerminal() {
        if (::isatty(STDIN_FILENO) == 0 || ::tcgetattr(STDIN_FILENO, &original_) != 0) return;
        auto raw = original_;
        raw.c_lflag &= static_cast<tcflag_t>(~ICANON);
        raw.c_lflag &= static_cast<tcflag_t>(~ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        active_ = ::tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
    }
    ~RawTerminal() {
        if (active_) ::tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    }
    RawTerminal(const RawTerminal&) = delete;
    RawTerminal& operator=(const RawTerminal&) = delete;

private:
    termios original_{};
    bool active_{false};
};

// Minimal ANSI palette. Colors are only emitted for an interactive stdout and
// remain absent from piped/test output so text renders stay deterministic.
namespace palette {
constexpr std::string_view reset = "\x1b[0m";
constexpr std::string_view bold = "\x1b[1m";
constexpr std::string_view dim = "\x1b[38;5;244m";
constexpr std::string_view border = "\x1b[38;5;239m";
constexpr std::string_view foreground = "\x1b[38;5;252m";
constexpr std::string_view cyan = "\x1b[38;5;81m";
constexpr std::string_view teal = "\x1b[38;5;80m";
constexpr std::string_view green = "\x1b[38;5;114m";
constexpr std::string_view peach = "\x1b[38;5;216m";
constexpr std::string_view lavender = "\x1b[38;5;147m";
constexpr std::string_view red = "\x1b[38;5;203m";
constexpr std::string_view yellow = "\x1b[38;5;220m";
} // namespace palette

std::string paint(const bool color, const std::string_view code, const std::string_view text) {
    if (!color) return std::string(text);
    return std::string(code) + std::string(text) + std::string(palette::reset);
}

std::size_t visibleWidth(const std::string_view text) {
    std::size_t width = 0U;
    for (std::size_t i = 0U; i < text.size(); ++i) {
        if (text[i] == '\x1b' && i + 1U < text.size() && text[i + 1U] == '[') {
            i += 2U;
            while (i < text.size() && text[i] != 'm') ++i;
            continue;
        }
        if ((static_cast<unsigned char>(text[i]) & 0xc0U) != 0x80U) ++width;
    }
    return width;
}

std::string truncateVisible(const std::string_view text, const std::size_t max_width) {
    std::string out;
    std::size_t width = 0U;
    for (std::size_t i = 0U; i < text.size();) {
        if (text[i] == '\x1b' && i + 1U < text.size() && text[i + 1U] == '[') {
            const auto start = i;
            i += 2U;
            while (i < text.size() && text[i] != 'm') ++i;
            if (i < text.size()) ++i;
            out.append(text.substr(start, i - start));
            continue;
        }
        const auto byte = static_cast<unsigned char>(text[i]);
        const std::size_t length = byte < 0x80U ? 1U : byte < 0xe0U ? 2U : byte < 0xf0U ? 3U : 4U;
        if (width + 1U > max_width) break;
        out.append(text.substr(i, length));
        i += std::min(length, text.size() - i);
        ++width;
    }
    return out;
}

std::string repeat(const std::string_view glyph, const std::size_t count) {
    std::string out;
    out.reserve(glyph.size() * count);
    for (std::size_t i = 0U; i < count; ++i) out += glyph;
    return out;
}

std::string padRight(const std::string_view text, const std::size_t width) {
    std::string out = truncateVisible(text, width);
    const auto visible = visibleWidth(out);
    if (visible < width) out.append(width - visible, ' ');
    return out;
}

std::string percentText(const std::uint64_t part, const std::uint64_t total) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(1)
        << (total == 0U ? 0.0 : 100.0 * static_cast<double>(part) / static_cast<double>(total)) << '%';
    return out.str();
}

std::string mipsText(const double mips) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << mips << " MIPS";
    return out.str();
}

std::string timeText(const std::uint64_t ns) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    if (ns >= 1'000'000'000ULL) out << static_cast<double>(ns) / 1e9 << " s";
    else if (ns >= 1'000'000ULL) out << static_cast<double>(ns) / 1e6 << " ms";
    else if (ns >= 1'000ULL) out << static_cast<double>(ns) / 1e3 << " µs";
    else out << ns << " ns";
    return out.str();
}

std::vector<std::string> box(const std::string_view title, const std::vector<std::string>& content,
                             const std::size_t width, const std::string_view accent, const bool color) {
    std::vector<std::string> lines;
    const auto title_width = std::min(width > 6U ? width - 6U : 0U, visibleWidth(title));
    const auto fill = width > 5U + title_width ? width - 5U - title_width : 0U;
    lines.push_back(paint(color, palette::border, "╭─ ") + paint(color, std::string(palette::bold) + std::string(accent), title) +
                    paint(color, palette::border, " " + repeat("─", fill) + "╮"));
    const auto inner = width > 4U ? width - 4U : 0U;
    for (const auto& line : content) {
        lines.push_back(paint(color, palette::border, "│ ") + padRight(line, inner) +
                        paint(color, palette::border, " │"));
    }
    lines.push_back(paint(color, palette::border, "╰" + repeat("─", width > 2U ? width - 2U : 0U) + "╯"));
    return lines;
}

std::vector<std::string> stack(std::vector<std::vector<std::string>> blocks) {
    std::vector<std::string> out;
    for (const auto& block : blocks) out.insert(out.end(), block.begin(), block.end());
    return out;
}

std::vector<std::string> joinColumns(const std::vector<std::string>& left, const std::vector<std::string>& right,
                                     const std::size_t left_width) {
    std::vector<std::string> out;
    const auto rows = std::max(left.size(), right.size());
    for (std::size_t i = 0U; i < rows; ++i) {
        const std::string l = i < left.size() ? left[i] : std::string{};
        const std::string r = i < right.size() ? right[i] : std::string{};
        out.push_back(padRight(l, left_width) + " " + r);
    }
    return out;
}

std::string bar(const double fraction, const std::size_t cells, const std::string_view color, const bool enabled) {
    const auto clamped = std::clamp(fraction, 0.0, 1.0);
    const auto filled = static_cast<std::size_t>(clamped * static_cast<double>(cells) + 0.5);
    const std::string filled_glyphs = repeat("█", filled);
    const std::string empty_glyphs = repeat("░", cells - filled);
    if (!enabled) return filled_glyphs + repeat("·", cells - filled);
    return std::string(color) + filled_glyphs + std::string(palette::reset) +
           std::string(palette::dim) + empty_glyphs + std::string(palette::reset);
}

std::string stackedBar(const double a, const double b, const double c, const std::size_t cells, const bool enabled) {
    const auto total = a + b + c;
    if (total <= 0.0) return repeat("·", cells);
    const std::size_t first = std::min(cells, static_cast<std::size_t>(a / total * static_cast<double>(cells) + 0.5));
    const std::size_t second = std::min(cells - first,
        static_cast<std::size_t>(b / total * static_cast<double>(cells) + 0.5));
    const std::size_t third = cells - first - second;
    const std::string native_glyphs = repeat("█", first);
    const std::string idle_glyphs = repeat("▓", second);
    const std::string interp_glyphs = repeat("░", third);
    if (!enabled) return native_glyphs + idle_glyphs + interp_glyphs;
    return std::string(palette::green) + native_glyphs + std::string(palette::lavender) +
           idle_glyphs + std::string(palette::teal) + interp_glyphs + std::string(palette::reset);
}

constexpr std::array<std::string_view, 8> spark_chars{"▁", "▂", "▃", "▄", "▅", "▆", "▇", "█"};

std::string sparkline(const std::vector<double>& history, const std::size_t cells, const bool enabled) {
    if (history.empty()) return repeat("·", cells);
    const auto max_value = std::max(1.0, *std::max_element(history.begin(), history.end()));
    const auto count = std::min(cells, history.size());
    std::string glyphs;
    for (std::size_t i = history.size() - count; i < history.size(); ++i) {
        const auto level = std::clamp<std::size_t>(
            static_cast<std::size_t>(history[i] / max_value * 7.0 + 0.5), 0U, 7U);
        glyphs += spark_chars[level];
    }
    glyphs.append(cells - count, ' ');
    return enabled ? paint(true, palette::teal, glyphs) : glyphs;
}

std::string cell(const cpu::CpuStateSnapshot& snapshot, const std::optional<cpu::CpuStateSnapshot>& previous,
                 const std::string_view name, const std::string_view accent, const bool color) {
    const auto* reg = snapshot.find(name);
    if (reg == nullptr) return {};
    std::string text = reg->name + "=" + cpu::formatRegisterValue(*reg);
    const bool changed = previous.has_value() && previous->read(reg->name) != reg->value;
    if (changed) return paint(color, std::string(palette::bold) + std::string(palette::peach), text);
    return paint(color, accent, text);
}

std::string joinCells(const std::vector<std::string>& cells, const std::size_t cell_width) {
    std::string out;
    for (std::size_t i = 0U; i < cells.size(); ++i) {
        if (i != 0U) out += ' ';
        out += padRight(cells[i], cell_width);
    }
    return out;
}

std::string_view reasonColor(const cpu::JitSpanReason reason) {
    switch (reason) {
    case cpu::JitSpanReason::budget: return palette::green;
    case cpu::JitSpanReason::fallback: return palette::peach;
    case cpu::JitSpanReason::uncompiled: return palette::lavender;
    case cpu::JitSpanReason::invalid: return palette::red;
    }
    return palette::dim;
}

void renderTui(std::ostream& out, const sim::Board& board, const std::uint64_t now_ns, const std::uint64_t frame,
               const std::uint64_t frames, const bool paused, const double mips,
               const std::vector<double>& mips_history, const std::optional<cpu::CpuStateSnapshot>& previous,
               const bool color, const std::size_t width) {
    constexpr std::string_view dim_sep = " · ";
    const auto& image = board.image();
    const auto snapshot = cpu::snapshotCortexM(board.cpu(), "cpu");
    const auto profile = board.profileSummary(8U);
    const auto jit = board.cpu().jitStats();
    const auto spans = board.recentJitSpans();
    const auto* symbol = image.symbolAtOrBefore(static_cast<std::uint32_t>(snapshot.pc));
    const std::string symbol_name = symbol == nullptr ? "—" : symbol->name + "+" + hexValue(snapshot.pc - symbol->address);

    std::string header;
    header += paint(color, palette::bold, board.config().name);
    header += paint(color, palette::dim, dim_sep);
    header += paint(color, palette::cyan, snapshot.profile + " (" + snapshot.architecture + ")");
    header += paint(color, palette::dim, dim_sep);
    header += paint(color, palette::teal, timeText(now_ns));
    header += paint(color, palette::dim, dim_sep);
    header += paint(color, std::string(palette::bold) + std::string(palette::teal), mipsText(mips));
    header += paint(color, palette::dim, dim_sep);
    header += paint(color, paused ? palette::yellow : palette::green,
                    paused ? "[PAUSED]" : "[RUNNING]");
    header += paint(color, palette::dim, dim_sep);
    header += paint(color, palette::dim, "frame " + std::to_string(frame) +
                                       (frames != 0U ? "/" + std::to_string(frames) : ""));
    auto lines = box("FIL TUI", {header}, width, palette::cyan, color);

    const std::size_t left_width = width >= 108U ? std::max<std::size_t>(56U, (width - 1U) * 55U / 100U) : width;
    const std::size_t right_width = width >= 108U ? width - 1U - left_width : width;
    const auto inner = left_width > 4U ? left_width - 4U : 1U;

    // Left: CPU state card.
    std::vector<std::string> cpu_lines;
    {
        std::string title;
        title += paint(color, palette::bold, "PC ") + paint(color, palette::peach, cpu::formatRegisterValue(*snapshot.find("pc")));
        title += paint(color, palette::dim, dim_sep) + paint(color, palette::cyan, symbol_name);
        cpu_lines.push_back(title);
        const unsigned columns = inner >= 50U ? 3U : 2U;
        const std::size_t cell_width = std::max<std::size_t>(1U, (inner - (columns - 1U)) / columns);
        const std::array<std::string_view, 16> general{
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr", "pc"};
        for (std::size_t i = 0U; i < general.size(); i += columns) {
            std::vector<std::string> cells;
            for (std::size_t j = 0U; j < columns && i + j < general.size(); ++j) {
                cells.push_back(cell(snapshot, previous, general[i + j],
                                     i + j >= 13U ? palette::lavender : palette::foreground, color));
            }
            cpu_lines.push_back(joinCells(cells, cell_width));
        }
        const std::array<std::string_view, 8> special{
            "xpsr", "control", "primask", "basepri", "faultmask", "msp", "psp", "fpscr"};
        constexpr unsigned special_columns = 2U;
        const std::size_t special_width = std::max<std::size_t>(1U, (inner - 1U) / special_columns);
        for (std::size_t i = 0U; i < special.size(); i += special_columns) {
            std::vector<std::string> cells;
            for (std::size_t j = 0U; j < special_columns && i + j < special.size(); ++j) {
                cells.push_back(cell(snapshot, previous, special[i + j], palette::cyan, color));
            }
            cpu_lines.push_back(joinCells(cells, special_width));
        }
        unsigned fp_active = 0U;
        for (unsigned i = 0U; i < 32U; ++i) {
            const auto* fp = snapshot.find("s" + std::to_string(i));
            if (fp != nullptr && fp->value != 0U) ++fp_active;
        }
        cpu_lines.push_back(paint(color, palette::dim, "FP ") + paint(color, palette::lavender,
            std::to_string(fp_active) + "/32 active") + paint(color, palette::dim, dim_sep) +
            paint(color, palette::dim, "bold peach = changed since last frame"));
    }

    // Right: performance card.
    std::vector<std::string> perf_lines;
    {
        perf_lines.push_back(paint(color, palette::dim, "Rate ") +
                             paint(color, std::string(palette::bold) + std::string(palette::teal), mipsText(mips)));
        const double scale = std::max(10.0, mips_history.empty() ? 10.0 : *std::max_element(mips_history.begin(), mips_history.end()));
        perf_lines.push_back(paint(color, palette::teal, "speed ") + bar(mips / scale, 22U, palette::teal, color));
        perf_lines.push_back(paint(color, palette::dim, "Instructions ") +
                             paint(color, palette::foreground, std::to_string(board.retiredInstructions())));
        const auto total = jit.native_instructions + jit.folded_idle_instructions + jit.single_generic;
        const double n = total == 0U ? 0.0 : static_cast<double>(jit.native_instructions) / static_cast<double>(total);
        const double idle = total == 0U ? 0.0 : static_cast<double>(jit.folded_idle_instructions) / static_cast<double>(total);
        const double interp = total == 0U ? 0.0 : static_cast<double>(jit.single_generic) / static_cast<double>(total);
        perf_lines.push_back(paint(color, palette::dim, "Mix ") + stackedBar(n, idle, interp, 26U, color));
        perf_lines.push_back(paint(color, palette::green, "JIT " + percentText(jit.native_instructions, total)) +
                             paint(color, palette::dim, dim_sep) + paint(color, palette::lavender,
                                 "IDLE " + percentText(jit.folded_idle_instructions, total)) + paint(color, palette::dim, dim_sep) +
                             paint(color, palette::teal, "INT " + percentText(jit.single_generic, total)));
        perf_lines.push_back(paint(color, palette::dim, "JIT blocks ") + paint(color, palette::green,
                             std::to_string(jit.native_compilations)) + paint(color, palette::dim, dim_sep) +
                             paint(color, palette::dim, "runs ") + paint(color, palette::green,
                             std::to_string(jit.native_executions)));
        perf_lines.push_back(paint(color, palette::dim, "MIPS ") + sparkline(mips_history, 26U, color));
    }

    // Hotspots card rows.
    std::vector<std::string> hotspot_lines;
    if (profile.top.empty()) {
        hotspot_lines.push_back(paint(color, palette::dim, "(no samples yet)"));
    } else {
        const std::size_t right_inner = right_width > 4U ? right_width - 4U : 1U;
        const std::size_t bar_cells = right_inner >= 58U ? 12U : right_inner >= 46U ? 8U : 5U;
        for (std::size_t i = 0U; i < profile.top.size() && i < 6U; ++i) {
            const auto& bucket = profile.top[i];
            const auto percent = profile.total_instructions == 0U ? 0.0
                : static_cast<double>(bucket.instructions) / static_cast<double>(profile.total_instructions);
            const std::string_view tone = i == 0U ? palette::peach : i == 1U ? palette::yellow : palette::teal;
            std::string location = hexValue(bucket.pc, 8U);
            if (const auto* sym = image.symbolAtOrBefore(static_cast<std::uint32_t>(bucket.pc))) {
                location += " " + sym->name;
            }
            const std::string count = std::to_string(bucket.instructions);
            const std::size_t fixed = 6U + 1U + bar_cells + 1U + 1U + count.size();
            const std::size_t location_width = right_inner > fixed ? right_inner - fixed : 1U;
            std::string row = padRight(paint(color, tone, percentText(bucket.instructions, profile.total_instructions)), 6U) + ' ' +
                              bar(percent, bar_cells, tone, color) + ' ' +
                              paint(color, palette::foreground, truncateVisible(location, location_width)) + ' ' +
                              paint(color, palette::dim, count);
            hotspot_lines.push_back(row);
        }
    }

    // JIT spans card rows.
    std::vector<std::string> span_lines;
    if (spans.empty()) {
        span_lines.push_back(paint(color, palette::dim, "(no native spans yet)"));
    } else {
        const std::size_t first = spans.size() > 5U ? spans.size() - 5U : 0U;
        for (std::size_t i = first; i < spans.size(); ++i) {
            const auto& span = spans[i];
            const auto tone = reasonColor(span.reason);
            std::string row = paint(color, tone, padRight(cpu::jitSpanReasonName(span.reason), 10U)) + ' ' +
                paint(color, palette::foreground, hexValue(span.entry_pc, 8U)) + paint(color, palette::dim, " ─▶ ") +
                paint(color, palette::foreground, hexValue(span.exit_pc, 8U)) + ' ' +
                paint(color, palette::dim, std::to_string(span.instructions) + "i " + std::to_string(span.cycles) + "c");
            if (span.folded_idle) row += paint(color, palette::lavender, " ↻");
            span_lines.push_back(row);
        }
    }

    const auto left_lines = stack({box("CPU STATE", cpu_lines, left_width, palette::cyan, color),
                                   box("JIT SPANS", span_lines, left_width, palette::green, color)});
    const auto right_lines = stack({box("PERFORMANCE", perf_lines, right_width, palette::peach, color),
                                    box("HOTSPOTS", hotspot_lines, right_width, palette::yellow, color)});
    if (width >= 108U) {
        const auto merged = joinColumns(left_lines, right_lines, left_width);
        lines.insert(lines.end(), merged.begin(), merged.end());
    } else {
        lines.insert(lines.end(), left_lines.begin(), left_lines.end());
        lines.insert(lines.end(), right_lines.begin(), right_lines.end());
    }
    lines.push_back(paint(color, palette::dim, "keys: ") + paint(color, palette::cyan, "[q]") +
                    paint(color, palette::dim, " quit  ") + paint(color, palette::cyan, "[space]") +
                    paint(color, palette::dim, " pause"));
    for (const auto& line : lines) out << line << '\n';
    out.flush();
}
} // namespace

ExitCode tuiCommand(const std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() < 2U) {
        err << "fil: tui requires a board or network config path\n";
        return ExitCode::usage_error;
    }
    std::optional<std::string_view> board_name;
    std::uint64_t frames = 0U;
    std::uint64_t refresh_ms = 100U;
    std::optional<std::size_t> requested_width;
    std::optional<bool> color_override;
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const auto option = args[index];
        if (option == "--color") {
            color_override = true;
            continue;
        }
        if (option == "--no-color") {
            color_override = false;
            continue;
        }
        if (option != "--board" && option != "--frames" && option != "--refresh-ms" && option != "--width") {
            err << "fil: unknown tui option: " << option << '\n';
            return ExitCode::usage_error;
        }
        if (++index >= args.size()) {
            err << "fil: " << option << " requires a value\n";
            return ExitCode::usage_error;
        }
        if (option == "--board") {
            board_name = args[index];
        } else {
            const auto parsed = config::parseUnsigned(args[index]);
            if (!parsed || parsed.value() == 0U) {
                err << "fil: " << option << " requires a positive integer\n";
                return ExitCode::usage_error;
            }
            if (option == "--frames") frames = parsed.value();
            else if (option == "--width") {
                if (parsed.value() < 80U || parsed.value() > 180U) {
                    err << "fil: --width requires a value in [80, 180]\n";
                    return ExitCode::usage_error;
                }
                requested_width = static_cast<std::size_t>(parsed.value());
            } else {
                if (parsed.value() > 60'000U) {
                    err << "fil: --refresh-ms is too large\n";
                    return ExitCode::usage_error;
                }
                refresh_ms = parsed.value();
            }
        }
    }
    const auto network = loadNetworkView(args[1]);
    if (!network) {
        err << "fil: " << formatError(network.error()) << '\n';
        return network.error().category == ErrorCategory::config ? ExitCode::config_error : ExitCode::runtime_error;
    }
    auto session_load = loadNetworkSession(network.value(), false, err);
    if (!session_load.session) return session_load.exit_code;
    auto& world = *session_load.session->world;
    const auto names = world.boardNames();
    if (names.empty()) {
        err << "fil: no boards configured\n";
        return ExitCode::config_error;
    }
    std::string_view selected = names.front();
    if (board_name) {
        if (std::find(names.begin(), names.end(), *board_name) == names.end()) {
            err << "fil: unknown board: " << *board_name << '\n';
            return ExitCode::usage_error;
        }
        selected = *board_name;
    }
    sim::Board* board = world.board(selected);
    if (board == nullptr) {
        err << "fil: unknown board: " << selected << '\n';
        return ExitCode::usage_error;
    }
    const bool interactive = &out == &std::cout && ::isatty(STDOUT_FILENO) != 0;
    const char* no_color = std::getenv("NO_COLOR");
    const bool color = color_override.value_or(interactive && (no_color == nullptr || *no_color == '\0'));
    std::size_t width = requested_width.value_or(112U);
    if (!requested_width && interactive) {
        winsize size{};
        if (::ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) == 0 && size.ws_col >= 80U) {
            width = std::min<std::size_t>(size.ws_col, 140U);
        }
    }
    RawTerminal raw;
    std::signal(SIGINT, onInterrupt);
    bool paused = false;
    std::uint64_t frame = 0U;
    std::uint64_t last_instructions = board->retiredInstructions();
    std::uint64_t last_ns = world.eventLoop().now();
    double mips = 0.0;
    std::vector<double> mips_history;
    std::optional<cpu::CpuStateSnapshot> previous;
    while (!interrupted.load() && (frames == 0U || frame < frames)) {
        if (interactive) out << "\x1b[2J\x1b[H";
        renderTui(out, *board, world.eventLoop().now(), frame + 1U, frames, paused, mips, mips_history,
                  previous, color, width);
        previous = cpu::snapshotCortexM(board->cpu(), "cpu");
        ++frame;
        if (frames != 0U && frame >= frames) break;
        if (interactive) {
            pollfd input{STDIN_FILENO, POLLIN, 0};
            const int ready = ::poll(&input, 1, static_cast<int>(refresh_ms));
            if (ready > 0 && (input.revents & POLLIN) != 0) {
                char ch = 0;
                if (::read(STDIN_FILENO, &ch, 1) == 1) {
                    if (ch == 'q' || ch == 'Q') break;
                    if (ch == ' ') paused = !paused;
                }
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(refresh_ms));
        }
        if (paused) continue;
        sim::WorldRunOptions options;
        options.duration_ns = refresh_ms * 1'000'000ULL;
        options.max_instructions_per_board = 50'000'000ULL;
        options.enable_jit = true;
        options.profile = true;
        options.enable_parallel_lanes = true;
        options.cross_board_window_ns = std::min<std::uint64_t>(100'000ULL, options.duration_ns);
        const auto result = world.run(options);
        if (!result) {
            err << "fil: " << formatError(result.error()) << '\n';
            return ExitCode::runtime_error;
        }
        const auto now = world.eventLoop().now();
        const auto retired = board->retiredInstructions();
        if (now > last_ns) {
            const double seconds = static_cast<double>(now - last_ns) / 1'000'000'000.0;
            const auto delta = retired >= last_instructions ? retired - last_instructions : 0U;
            mips = static_cast<double>(delta) / seconds / 1'000'000.0;
        }
        last_ns = now;
        last_instructions = retired;
        if (mips_history.size() == 64U) mips_history.erase(mips_history.begin());
        mips_history.push_back(mips);
    }
    return ExitCode::success;
}
} // namespace fil::cli::detail
