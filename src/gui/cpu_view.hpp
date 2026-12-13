#pragma once

// Live CPU inspector: a flat, draw-only view of one sample of the simulated
// core. The parent owns board selection, hold/resume, polling and unavailable
// states, and draws the panel (and pane header) around this content. The view
// is laid out for a 600x525 content area and reflows from there: the register
// bank switches between 3 and 10 columns, the three program pointers carry
// their own accent, and values that differ from `previous` warm to peach.
//
// `halted` is the only execution bit the snapshot carries. When it is false the
// view deliberately does not claim the CPU is running, because the simulator
// may be paused; the mode chip (thread vs handler) still describes where the
// core is. A HALTED chip only appears while the core is actually halted.
//
// xPSR is decoded straight from the snapshot word (ARMv7-M layout): N/Z/C/V/Q
// flags, T, and the 9-bit IPSR. PC is shown with its Thumb bit cleared, matching
// debugger conventions. No shadows or gradients: flat Mocha plates and wells.

#include "widgets.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <system_error>

namespace fil::gui::ui {

struct CpuSnapshot {
    std::uint64_t time_ns;
    std::uint64_t instructions;
    std::array<std::uint32_t, 16> regs;
    std::uint32_t xpsr;
    bool halted;
    std::string symbol;
};

namespace cpu_detail {

inline constexpr std::uint32_t xpsr_n = 1U << 31U;
inline constexpr std::uint32_t xpsr_z = 1U << 30U;
inline constexpr std::uint32_t xpsr_c = 1U << 29U;
inline constexpr std::uint32_t xpsr_v = 1U << 28U;
inline constexpr std::uint32_t xpsr_q = 1U << 27U;
inline constexpr std::uint32_t xpsr_t = 1U << 24U;
inline constexpr std::uint32_t ipsr_mask = 0x1ffU;
inline constexpr std::uint32_t thumb_mask = ~std::uint32_t{1U};

// Eight lowercase hexadecimal digits behind a 0x prefix, matching the CLI.
inline std::string wordHex(std::uint32_t value) {
    std::array<char, 8> digits{};
    const auto result = std::to_chars(digits.data(), digits.data() + digits.size(), value, 16);
    if (result.ec != std::errc{}) return "0x00000000";
    const auto count = static_cast<std::size_t>(result.ptr - digits.data());
    std::string out = "0x";
    out.append(digits.size() - count, '0');
    out.append(digits.data(), count);
    return out;
}

// 1,234,567: long instruction counts stay readable at a glance.
inline std::string grouped(std::uint64_t value) {
    const std::string digits = std::to_string(value);
    std::string out;
    out.reserve(digits.size() + digits.size() / 3U);
    for (std::size_t index = 0; index < digits.size(); ++index) {
        if (index != 0U && (digits.size() - index) % 3U == 0U) out.push_back(',');
        out.push_back(digits[index]);
    }
    return out;
}

// Three significant digits are enough for a status caption.
inline std::string scaled(double value) {
    std::array<char, 32> buffer{};
    const auto result =
        std::to_chars(buffer.data(), buffer.data() + buffer.size(), value, std::chars_format::general, 3);
    return result.ec == std::errc{} ? std::string(buffer.data(), result.ptr) : std::string("—");
}

inline std::string durationText(std::uint64_t ns) {
    if (ns < 1'000U) return std::to_string(ns) + " ns";
    if (ns < 1'000'000U) return scaled(static_cast<double>(ns) / 1'000.0) + " µs";
    if (ns < 1'000'000'000U) return scaled(static_cast<double>(ns) / 1'000'000.0) + " ms";
    return scaled(static_cast<double>(ns) / 1'000'000'000.0) + " s";
}

inline std::string rateText(std::uint64_t instructions, std::uint64_t elapsed_ns) {
    const double seconds = static_cast<double>(elapsed_ns) / 1'000'000'000.0;
    if (!(seconds > 0.0)) return "—";
    const double mips = static_cast<double>(instructions) / seconds / 1'000'000.0;
    if (mips >= 1'000.0) return scaled(mips / 1'000.0) + " GIPS";
    return scaled(mips) + " MIPS";
}

struct Progress {
    std::string value;
    std::string detail;
    bool known{false};
};

// Delta since the previous sample, plus the simulated interval that produced
// it. A missing, reset or time-regressed sample degrades to a dash rather than
// inventing numbers.
inline Progress instructionProgress(const CpuSnapshot& current, const CpuSnapshot* previous) {
    if (previous == nullptr) return {"—", "no previous sample", false};
    if (current.instructions < previous->instructions) return {"—", "instruction counter reset", false};

    const auto delta = current.instructions - previous->instructions;
    Progress progress;
    progress.known = true;
    progress.value = delta == 0U ? "0 instr" : "+" + grouped(delta) + " instr";
    if (current.time_ns < previous->time_ns) {
        progress.detail = "duration unavailable";
    } else {
        const auto elapsed = current.time_ns - previous->time_ns;
        progress.detail = elapsed == 0U ? "no time elapsed" : durationText(elapsed) + " · " + rateText(delta, elapsed);
    }
    return progress;
}

inline std::string_view exceptionName(std::uint32_t ipsr) {
    switch (ipsr) {
    case 2U: return "NMI";
    case 3U: return "HardFault";
    case 4U: return "MemManage";
    case 5U: return "BusFault";
    case 6U: return "UsageFault";
    case 11U: return "SVCall";
    case 12U: return "DebugMonitor";
    case 14U: return "PendSV";
    case 15U: return "SysTick";
    default: return {};
    }
}

// Thread mode is quiet teal; ordinary handlers are peach; faults are red.
inline Color exceptionColor(std::uint32_t ipsr) {
    if (ipsr == 0U) return teal;
    if (ipsr >= 2U && ipsr <= 6U) return red;
    return peach;
}

// Soft capsule with a single status dot. Width is returned so callers can place
// the next chip without measuring the same label twice.
inline int chip(int x, int y, const std::string& label, Color color) {
    constexpr int label_size = 11;
    const int width = textWidth(label, label_size, true) + 32;
    const Rectangle bounds = rect(x, y, width, 24);
    roundedFill(bounds, 12.0F, Fade(color, 0.10F));
    roundedOutline(bounds, 12.0F, 1.0F, Fade(color, 0.32F));
    DrawCircle(x + 13, y + 12, 3.0F, color);
    text(label, x + 22, y + 7, label_size, color, true);
    return width;
}

// xPSR flag key: lit flags are teal, changed flags are peach, clear flags stay
// quietly grey so the strip reads at a glance.
inline void flagPill(int x, int y, char letter, bool active, bool changed) {
    const Rectangle bounds = rect(x, y, 18, 18);
    const Color ink = changed ? peach : active ? teal : overlay;
    const Color fill = changed ? Fade(peach, 0.12F) : active ? Fade(teal, 0.12F) : Fade(surface, 0.30F);
    const Color border = changed ? Fade(peach, 0.55F) : active ? Fade(teal, 0.40F) : Fade(surface, 0.55F);
    roundedFill(bounds, 4.0F, fill);
    roundedOutline(bounds, 4.0F, 1.0F, border);
    const std::string label(1U, letter);
    text(label, x + (18 - textWidth(label, 10, true)) / 2, y + 4, 10, ink, true);
}

} // namespace cpu_detail

inline void drawCpuView(int x, int y, int width, int height, const CpuSnapshot& current, const CpuSnapshot* previous) {
    if (width <= 0 || height <= 0) return;
    const int margin = width >= 760 ? 16 : 14;
    const int inner = width - 2 * margin;
    if (inner < 240 || height < 320) return;
    const int left = x + margin;
    const int right = left + inner;

    constexpr int status_height = 30;
    constexpr int gap_after_status = 12;
    constexpr int label_height = 14;
    constexpr int symbol_height = 24;
    constexpr int gap_after_symbol = 16;
    constexpr int gap_after_spotlight = 18;
    constexpr int header_height = 12;
    constexpr int gap_after_header = 8;
    constexpr int row_gap = 6;
    constexpr int column_gap = 6;
    constexpr int general_registers = 13;

    const int spotlight_height = std::clamp(height / 10, 46, 60);
    const int fixed = status_height + gap_after_status + label_height + symbol_height + gap_after_symbol +
                      spotlight_height + gap_after_spotlight + header_height + gap_after_header;

    // Keep cells wide enough for a full 0x12345678 value; wide panes gain
    // columns instead of ever-wider boxes. The final row always has room for
    // the xPSR flag block (13 general registers leave 2-7 trailing columns).
    const std::array<int, 6> candidates{3, 4, 5, 6, 8, 10};
    int columns = candidates.front();
    for (const int candidate : candidates) {
        const int cell = (inner - (candidate - 1) * column_gap) / candidate;
        if (cell >= 118) columns = candidate;
    }
    const int rows = (general_registers + columns - 1) / columns;
    const int last_row_registers = general_registers - (rows - 1) * columns;
    const int flag_span = columns - last_row_registers;
    const int cell_width = (inner - (columns - 1) * column_gap) / columns;

    const int grid_space = height - 2 * margin - fixed;
    int row_height = (grid_space - (rows - 1) * row_gap) / rows;
    row_height = std::clamp(row_height, 34, 120);
    const int content_height = fixed + rows * row_height + (rows - 1) * row_gap;
    const int top = y + margin + std::clamp((height - 2 * margin - content_height) / 2, 0, 24);

    // --- status line -------------------------------------------------------
    // What is executing (mode + IPSR) on the left, instruction progress on the
    // right. "Running" is never asserted: only an actual halt is announced.
    const std::uint32_t ipsr = current.xpsr & cpu_detail::ipsr_mask;
    const auto progress = cpu_detail::instructionProgress(current, previous);
    const int progress_width = std::max(textWidth(progress.value, 13, true), textWidth(progress.detail, 10));
    const int progress_x = right - progress_width;
    clippedText(progress.value, progress_x, top + 2, progress_width + 2, 13, progress.known ? foreground : overlay,
                true);
    const int detail_width = textWidth(progress.detail, 10);
    clippedText(progress.detail, right - detail_width, top + 18, detail_width + 2, 10, muted);

    int chip_x = left;
    if (current.halted) chip_x += cpu_detail::chip(chip_x, top + 3, "HALTED", peach) + 8;
    const Color mode_color = cpu_detail::exceptionColor(ipsr);
    const std::string mode = ipsr == 0U ? "THREAD · IPSR 0" : "HANDLER · IPSR " + std::to_string(ipsr);
    const int mode_right = chip_x + cpu_detail::chip(chip_x, top + 3, mode, mode_color);
    const std::string_view exception = cpu_detail::exceptionName(ipsr);
    if (!exception.empty()) {
        const int name_x = mode_right + 9;
        const int name_width = std::max(0, progress_x - 12 - name_x);
        if (name_width > 24) {
            clippedText(std::string(exception), name_x, top + 8, name_width, 11, Fade(mode_color, 0.85F));
        }
    }

    // --- current function --------------------------------------------------
    int cursor = top + status_height + gap_after_status;
    text("CURRENT FUNCTION", left, cursor, 10, overlay, true);
    cursor += label_height;
    if (current.symbol.empty()) {
        clippedText("No symbol available", left, cursor + 2, inner, 15, overlay);
    } else {
        int symbol_size = 20;
        while (symbol_size > 14 && textWidth(current.symbol, symbol_size, true) > inner) --symbol_size;
        clippedText(current.symbol, left, cursor, inner, symbol_size, foreground, true);
    }
    cursor += symbol_height + gap_after_symbol;

    // --- program pointers --------------------------------------------------
    // PC, SP and LR are the three values that explain where the core is, so
    // they get a wider, slightly raised strip above the full register bank.
    const int spotlight_y = cursor;
    constexpr int spot_gap = 8;
    const int spot_width = (inner - 2 * spot_gap) / 3;
    const int spot_value_size = std::clamp((spot_width - 56) / 6, 11, 19);
    constexpr std::array<const char*, 3> spot_labels{"PC", "SP", "LR"};
    constexpr std::array<Color, 3> spot_colors{lavender, mauve, teal};
    constexpr std::array<std::size_t, 3> spot_registers{15U, 13U, 14U};
    const std::array<std::uint32_t, 3> spot_values{current.regs[15] & cpu_detail::thumb_mask, current.regs[13],
                                                   current.regs[14]};
    const auto spotChanged = [previous](std::size_t index, std::uint32_t value) {
        if (previous == nullptr) return false;
        const std::uint32_t prior = index == 15U ? previous->regs[index] & cpu_detail::thumb_mask
                                                 : previous->regs[index];
        return prior != value;
    };
    for (std::size_t index = 0; index < spot_labels.size(); ++index) {
        const bool changed = spotChanged(spot_registers[index], spot_values[index]);
        const Rectangle bounds =
            rect(left + static_cast<int>(index) * (spot_width + spot_gap), spotlight_y, spot_width, spotlight_height);
        roundedFill(bounds, 6.0F, mantle);
        if (changed) roundedFill(bounds, 6.0F, Fade(peach, 0.08F));
        roundedOutline(bounds, 6.0F, 1.0F, changed ? Fade(peach, 0.30F) : Fade(surface, 0.70F));

        const int label_y = spotlight_y + (spotlight_height - 10) / 2 - 1;
        const int value_y = spotlight_y + (spotlight_height - spot_value_size) / 2 - 1;
        text(spot_labels[index], static_cast<int>(bounds.x) + 12, label_y, 10, spot_colors[index], true);
        const std::string value = cpu_detail::wordHex(spot_values[index]);
        const int value_width = textWidth(value, spot_value_size, true);
        const int value_x =
            std::max(static_cast<int>(bounds.x) + 12, static_cast<int>(bounds.x) + spot_width - 12 - value_width);
        clippedText(value, value_x, value_y, static_cast<int>(bounds.x) + spot_width - 10 - value_x, spot_value_size,
                    changed ? peach : foreground, true);
    }
    cursor = spotlight_y + spotlight_height + gap_after_spotlight;

    // --- register bank -----------------------------------------------------
    const int header_y = cursor;
    DrawLine(left, header_y - 9, right - 1, header_y - 9, Fade(surface, 0.45F));
    text("REGISTERS", left, header_y, 10, overlay, true);
    if (previous != nullptr) {
        const std::string legend = "changed";
        const int legend_width = textWidth(legend, 10);
        DrawCircle(right - legend_width - 9, header_y + 5, 2.5F, peach);
        text(legend, right - legend_width, header_y, 10, muted);
    }
    const int grid_top = header_y + header_height + gap_after_header;

    const int register_value_size = std::clamp(std::min((cell_width - 20) / 6, row_height - 28), 12, 19);
    for (int index = 0; index < general_registers; ++index) {
        const int column = index % columns;
        const int row = index / columns;
        const bool changed = previous != nullptr && previous->regs[static_cast<std::size_t>(index)] !=
                                                        current.regs[static_cast<std::size_t>(index)];
        const Rectangle bounds = rect(left + column * (cell_width + column_gap),
                                      grid_top + row * (row_height + row_gap), cell_width, row_height);
        roundedFill(bounds, 5.0F, crust);
        if (changed) roundedFill(bounds, 5.0F, Fade(peach, 0.07F));
        roundedOutline(bounds, 5.0F, 1.0F, changed ? Fade(peach, 0.24F) : Fade(surface, 0.55F));

        constexpr int padding = 10;
        const int stack_height = 10 + 3 + register_value_size;
        const int pad_y = std::max(6, (row_height - stack_height) / 2);
        text("r" + std::to_string(index), static_cast<int>(bounds.x) + padding, static_cast<int>(bounds.y) + pad_y, 10,
             overlay, true);
        clippedText(cpu_detail::wordHex(current.regs[static_cast<std::size_t>(index)]),
                    static_cast<int>(bounds.x) + padding, static_cast<int>(bounds.y) + pad_y + 13,
                    cell_width - 2 * padding, register_value_size, changed ? peach : foreground, true);
    }

    // xPSR sits in the trailing columns of the last row, so the bank closes as
    // a clean rectangle: flags at a glance, raw word beside them.
    const int flags_x = left + last_row_registers * (cell_width + column_gap);
    const int flags_y = grid_top + (rows - 1) * (row_height + row_gap);
    const int flags_width = flag_span * cell_width + (flag_span - 1) * column_gap;
    const Rectangle flags = rect(flags_x, flags_y, flags_width, row_height);
    roundedFill(flags, 5.0F, mantle);
    roundedOutline(flags, 5.0F, 1.0F, Fade(surface, 0.70F));

    constexpr int flag_padding = 10;
    constexpr int pill_width = 18;
    constexpr int pill_gap = 3;
    constexpr int pill_height = 18;
    constexpr int flag_count = 6;
    const int flag_value_size = std::clamp(register_value_size, 13, 15);
    const int pad_y = std::max(4, (row_height - (10 + 3 + pill_height)) / 2);
    const bool xpsr_changed = previous != nullptr && previous->xpsr != current.xpsr;
    text("xPSR", flags_x + flag_padding, flags_y + pad_y, 10, overlay, true);
    const int value_y = flags_y + pad_y + 13;
    clippedText(cpu_detail::wordHex(current.xpsr), flags_x + flag_padding, value_y, flags_width - 2 * flag_padding,
                flag_value_size, xpsr_changed ? peach : foreground, true);

    const int pills_width = flag_count * pill_width + (flag_count - 1) * pill_gap;
    const int pills_x = flags_x + flags_width - flag_padding - pills_width;
    const int pills_y = value_y + (flag_value_size - pill_height) / 2;
    struct FlagBit {
        char letter;
        std::uint32_t bit;
    };
    constexpr std::array<FlagBit, flag_count> flag_bits{{
        {'N', cpu_detail::xpsr_n},
        {'Z', cpu_detail::xpsr_z},
        {'C', cpu_detail::xpsr_c},
        {'V', cpu_detail::xpsr_v},
        {'Q', cpu_detail::xpsr_q},
        {'T', cpu_detail::xpsr_t},
    }};
    for (std::size_t index = 0; index < flag_bits.size(); ++index) {
        const auto [letter, bit] = flag_bits[index];
        const bool active = (current.xpsr & bit) != 0U;
        const bool changed = previous != nullptr && ((previous->xpsr ^ current.xpsr) & bit) != 0U;
        cpu_detail::flagPill(pills_x + static_cast<int>(index) * (pill_width + pill_gap), pills_y, letter, active,
                             changed);
    }

    // Wide panes leave the flag cell airy; IPSR pins the raw handler index to
    // the right so the space carries information instead of padding.
    if (flags_width >= 470) {
        const std::string exception_index = "IPSR " + std::to_string(ipsr);
        text(exception_index, flags_x + flags_width - flag_padding - textWidth(exception_index, 10), flags_y + pad_y,
             10, overlay, true);
    }
}

} // namespace fil::gui::ui
