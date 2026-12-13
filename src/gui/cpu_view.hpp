#pragma once

// Live CPU inspector: a flat, draw-only register ledger for one sample of the
// simulated core. The parent owns board selection, hold/resume, polling and
// unavailable states, and draws the panel (and pane header) around this content.
// The view is laid out for panes 608-1600 px wide and 389 or 424 px tall, and
// reflows from there: the register bank runs in labelled columns of aligned hex
// words (two at narrow panes, up to four when width allows), changed values
// warm to peach with their previous word in grey beside them, and hairline rules
// carry the structure instead of plates or wells.
//
// `halted` is the only execution bit the snapshot carries. When it is false the
// view deliberately does not claim the CPU is running, because the simulator
// may be paused; the mode key (thread vs handler) still describes where the
// core is. A HALTED key only appears while the core is actually halted.
//
// xPSR is decoded straight from the snapshot word (ARMv7-M layout): N/Z/C/V/Q
// flags, T, and the 9-bit IPSR. PC is shown with its Thumb bit cleared, matching
// debugger conventions.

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

// Flat state key: a solid dot and an uppercase label in the state color. Width
// is returned so callers can place the next key without measuring it twice.
inline int chip(int x, int y, const std::string& label, Color color) {
    constexpr int label_size = 14;
    DrawCircle(x + 4, y + 12, 3.0F, color);
    text(label, x + 13, y + 4, label_size, color, true);
    return textWidth(label, label_size, true) + 13;
}

// xPSR flag key: the letter over a 2 px tick. Set flags are teal, changed flags
// peach, clear flags stay quiet grey, so six letters read as one compact strip.
inline void flagPill(int x, int y, char letter, bool active, bool changed) {
    constexpr int cell = 18;
    const Color ink = changed ? peach : active ? teal : overlay;
    const std::string label(1U, letter);
    text(label, x + (cell - textWidth(label, 13, true)) / 2, y, 13, ink, true);
    DrawRectangle(x + 4, y + 18, cell - 8, 2, changed ? peach : active ? Fade(teal, 0.75F) : Fade(surface, 0.6F));
}

} // namespace cpu_detail

inline void drawCpuView(int x, int y, int width, int height, const CpuSnapshot& current, const CpuSnapshot* previous) {
    if (width <= 0 || height <= 0) return;
    constexpr int margin = 14;
    const int inner = width - 2 * margin;
    if (inner < 240 || height < 320) return;
    const int left = x + margin;
    const int right = left + inner;

    const std::uint32_t ipsr = current.xpsr & cpu_detail::ipsr_mask;
    const std::string_view exception = cpu_detail::exceptionName(ipsr);
    const auto progress = cpu_detail::instructionProgress(current, previous);

    // Vertical rhythm. Every band but the register bank has a fixed height, so
    // the bank alone absorbs the pane height and the flag strip can never
    // overlap a row.
    constexpr int status_height = 24;
    constexpr int rule_height = 1;
    constexpr int rule_gap = 6;
    constexpr int function_gap = 8;
    constexpr int function_height = 26;
    constexpr int pointer_gap = 6;
    constexpr int pointer_height = 24;
    constexpr int table_gap = 10;
    constexpr int header_lead = 9;
    constexpr int header_height = 21;
    constexpr int header_trail = 5;
    constexpr int grid_gap = 8;
    constexpr int footer_lead = 6;
    constexpr int footer_height = 20;
    constexpr int row_gap = 5;
    constexpr int column_gap = 12;
    constexpr int label_column = 30;
    constexpr int general_registers = 13;

    constexpr int fixed_height = status_height + rule_gap + rule_height + function_gap + function_height + pointer_gap +
                                 pointer_height + table_gap + rule_height + header_lead + header_height + header_trail +
                                 grid_gap + rule_height + footer_lead + footer_height;
    const int available = height - 2 * margin;
    const int grid_available = std::max(0, available - fixed_height);

    // Cells stay wide enough for a label, a full 0x12345678 word and its
    // previous word; short panes borrow columns instead of clipping rows.
    int columns = std::clamp((inner + 120) / 280, 2, 4);
    int rows = 0;
    int cell_width = 0;
    int row_height = 0;
    while (true) {
        rows = (general_registers + columns - 1) / columns;
        cell_width = (inner - (columns - 1) * column_gap) / columns;
        row_height = (grid_available - (rows - 1) * row_gap) / rows;
        if (row_height >= 20 || columns >= 6) break;
        ++columns;
    }
    row_height = std::clamp(row_height, 18, 38);
    const int grid_height = rows * row_height + (rows - 1) * row_gap;
    const int top = y + margin + std::clamp((available - fixed_height - grid_height) / 2, 0, 40);

    // --- status -----------------------------------------------------------
    // Where the core is, then how far it moved since the previous sample.
    int status_x = left;
    if (current.halted) status_x += cpu_detail::chip(status_x, top, "HALTED", peach) + 16;
    const Color mode_color = cpu_detail::exceptionColor(ipsr);
    const std::string mode = ipsr == 0U ? "THREAD" : "HANDLER";
    status_x += cpu_detail::chip(status_x, top, mode, mode_color);

    const int delta_width = textWidth(progress.value, 13, true);
    const int delta_x = right - delta_width;
    clippedText(progress.value, delta_x, top + 5, delta_width + 2, 13, progress.known ? peach : overlay, true);
    const int detail_width = textWidth(progress.detail, 12);
    const int detail_x = delta_x - 16 - detail_width;
    const bool show_detail = detail_x > left + inner / 2;
    if (show_detail) clippedText(progress.detail, detail_x, top + 7, detail_width + 2, 12, muted);

    if (!exception.empty()) {
        const std::string name = " · " + std::string(exception);
        const int name_x = status_x + 14;
        const int name_width = (show_detail ? detail_x : delta_x) - 12 - name_x;
        if (name_width > 40) clippedText(name, name_x, top + 5, name_width, 13, Fade(mode_color, 0.85F));
    }

    const int rule1_y = top + status_height + rule_gap;
    DrawLine(left, rule1_y, right - 1, rule1_y, Fade(surface, 0.55F));

    // --- current function -------------------------------------------------
    // The symbol is the location the whole pane reads for, so it sits on its
    // own line-height beside a quiet caption instead of in a plate.
    constexpr int function_label_size = 14;
    const char* function_label = "Current function";
    const int function_label_width =
        static_cast<int>(MeasureTextEx(label_font, function_label, static_cast<float>(function_label_size), 0).x);
    const int function_y = rule1_y + rule_height + function_gap;
    caption(function_label, left, function_y + 6, function_label_size, muted);
    const int symbol_x = left + function_label_width + 16;
    const int symbol_width = right - symbol_x;
    if (current.symbol.empty()) {
        clippedText("No symbol available", symbol_x, function_y + 4, symbol_width, 15, overlay);
    } else {
        int symbol_size = 19;
        while (symbol_size > 13 && textWidth(current.symbol, symbol_size, true) > symbol_width) --symbol_size;
        clippedText(current.symbol, symbol_x, function_y + 1, symbol_width, symbol_size, foreground, true);
    }

    // --- program pointers -------------------------------------------------
    // PC, SP and LR state where the core is; each keeps its own accent so the
    // row scans without the labels competing with the values.
    const int pointer_y = function_y + function_height + pointer_gap;
    constexpr int pointer_strip_gap = 10;
    const int pointer_width = (inner - 2 * pointer_strip_gap) / 3;
    constexpr std::array<const char*, 3> pointer_labels{"PC", "SP", "LR"};
    constexpr std::array<Color, 3> pointer_colors{lavender, mauve, teal};
    constexpr std::array<std::size_t, 3> pointer_registers{15U, 13U, 14U};
    const std::array<std::uint32_t, 3> pointer_values{current.regs[15] & cpu_detail::thumb_mask, current.regs[13],
                                                      current.regs[14]};
    for (std::size_t index = 0; index < pointer_labels.size(); ++index) {
        const int cell_x = left + static_cast<int>(index) * (pointer_width + pointer_strip_gap);
        const auto slot = pointer_registers[index];
        const std::uint32_t value = pointer_values[index];
        std::uint32_t prior = 0U;
        if (previous != nullptr) {
            prior = slot == 15U ? previous->regs[slot] & cpu_detail::thumb_mask : previous->regs[slot];
        }
        const bool changed = previous != nullptr && prior != value;
        const std::string hex = cpu_detail::wordHex(value);
        const int value_width = textWidth(hex, 14, true);
        text(pointer_labels[index], cell_x, pointer_y + 4, 13, changed ? peach : pointer_colors[index], true);
        clippedText(hex, cell_x + label_column, pointer_y + 3, pointer_width - label_column - 2, 14,
                    changed ? peach : foreground, true);
        if (changed) {
            const std::string was = "was " + cpu_detail::wordHex(prior);
            const int was_width = textWidth(was, 12);
            const int was_x = cell_x + pointer_width - 2 - was_width;
            if (was_x > cell_x + label_column + value_width + 12) text(was, was_x, pointer_y + 5, 12, overlay);
        }
    }

    const int rule2_y = pointer_y + pointer_height + table_gap;
    DrawLine(left, rule2_y, right - 1, rule2_y, Fade(surface, 0.55F));

    // --- register bank ----------------------------------------------------
    const int header_y = rule2_y + rule_height + header_lead;
    caption("Registers", left, header_y, 15, muted);
    if (previous != nullptr) {
        constexpr int legend_size = 14;
        const char* legend = "changed";
        const int legend_width =
            static_cast<int>(MeasureTextEx(label_font, legend, static_cast<float>(legend_size), 0).x);
        DrawCircle(right - legend_width - 11, header_y + 11, 2.5F, peach);
        caption(legend, right - legend_width, header_y + 1, legend_size, muted);
    }
    const int underline_y = header_y + header_height;
    DrawLine(left, underline_y, right - 1, underline_y, Fade(surface, 0.55F));
    const int grid_top = underline_y + header_trail;

    for (int row = 1; row < rows; ++row) {
        const int line_y = grid_top + row * (row_height + row_gap) - row_gap / 2 - 1;
        DrawLine(left, line_y, right - 1, line_y, Fade(surface, 0.35F));
    }
    for (int index = 0; index < general_registers; ++index) {
        const int column = index % columns;
        const int row = index / columns;
        const int cell_x = left + column * (cell_width + column_gap);
        const int row_y = grid_top + row * (row_height + row_gap);
        const auto slot = static_cast<std::size_t>(index);
        const std::uint32_t value = current.regs[slot];
        const bool changed = previous != nullptr && previous->regs[slot] != value;
        const std::string hex = cpu_detail::wordHex(value);
        const int value_y = row_y + (row_height - 17) / 2;
        text("r" + std::to_string(index), cell_x, value_y + 2, 13, changed ? peach : muted);
        clippedText(hex, cell_x + label_column, value_y, cell_width - label_column - 2, 14,
                    changed ? peach : foreground, changed);
        if (changed) {
            const std::string was = "was " + cpu_detail::wordHex(previous->regs[slot]);
            const int was_width = textWidth(was, 12);
            const int was_x = cell_x + cell_width - 2 - was_width;
            if (was_x > cell_x + label_column + textWidth(hex, 14, changed) + 12) {
                text(was, was_x, value_y + 1, 12, overlay);
            }
        }
    }

    // --- xPSR and flags ---------------------------------------------------
    // One compact footer row: the raw word, the six condition letters, and the
    // handler index that already sits inside those bits.
    const int footer_rule_y = grid_top + grid_height + grid_gap;
    DrawLine(left, footer_rule_y, right - 1, footer_rule_y, Fade(surface, 0.55F));
    const int footer_y = footer_rule_y + rule_height + footer_lead;

    const std::string xpsr = cpu_detail::wordHex(current.xpsr);
    const bool xpsr_changed = previous != nullptr && previous->xpsr != current.xpsr;
    const int xpsr_x = left + 42;
    text("xPSR", left, footer_y + 3, 13, muted, true);
    clippedText(xpsr, xpsr_x, footer_y, textWidth(xpsr, 14, xpsr_changed) + 2, 14, xpsr_changed ? peach : foreground,
                xpsr_changed);

    const std::string ipsr_text = "IPSR " + std::to_string(ipsr);
    const int ipsr_width = textWidth(ipsr_text, 13);
    constexpr int flag_count = 6;
    constexpr int flag_stride = 20;
    constexpr int flag_width = 18;
    const int flags_x = xpsr_x + textWidth(xpsr, 14, xpsr_changed) + 24;
    if (flags_x + flag_width + (flag_count - 1) * flag_stride <= right - ipsr_width - 16) {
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
            cpu_detail::flagPill(flags_x + static_cast<int>(index) * flag_stride, footer_y, letter, active, changed);
        }
    }
    text(ipsr_text, right - ipsr_width, footer_y + 3, 13, muted);
}

} // namespace fil::gui::ui
