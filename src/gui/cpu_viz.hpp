#pragma once

/** @file cpu_viz.hpp
 *  @brief Multi-CPU fleet rail and deep Cortex-M4 internal execution visualizer.
 */

#include "cpu_view.hpp"
#include "sample_strip.hpp"
#include "sim_engine.hpp"
#include "widgets.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::gui::ui {

enum class CpuSubView : std::size_t {
    overview = 0,
    pipeline = 1,
    exceptions_fpu = 2,
    profiling = 3,
};

struct CpuRailActions {
    std::optional<SimSpeed> set_speed;
    std::uint64_t step_instructions{0};
    std::uint64_t step_time_ns{0};
    bool reset{false};
    bool selected_changed{false};
};

struct CpuVizState {
    CpuSubView subview{CpuSubView::overview};
    std::optional<std::size_t> held_sample;
    bool scrubbing{false};
    float fleet_scroll{0.0F};
    float nvic_scroll{0.0F};
};

namespace cpu_viz_detail {

inline std::string clockMhzText(std::uint64_t hz) {
    if (hz == 0U) return "0 Hz";
    if (hz >= 1'000'000U) {
        const double mhz = static_cast<double>(hz) / 1'000'000.0;
        char buf[24];
        if (hz % 1'000'000U == 0U) std::snprintf(buf, sizeof(buf), "%.0f MHz", mhz);
        else std::snprintf(buf, sizeof(buf), "%.1f MHz", mhz);
        return buf;
    }
    if (hz >= 1'000U) return std::to_string(hz / 1'000U) + " kHz";
    return std::to_string(hz) + " Hz";
}

inline std::string mipsShort(double mips) {
    if (!(mips > 0.0)) return "0.0 MIPS";
    char buf[24];
    if (mips >= 100.0) std::snprintf(buf, sizeof(buf), "%.0f MIPS", mips);
    else if (mips >= 10.0) std::snprintf(buf, sizeof(buf), "%.1f MIPS", mips);
    else std::snprintf(buf, sizeof(buf), "%.2f MIPS", mips);
    return buf;
}

inline std::string ratioShort(double rt) {
    char buf[24];
    if (rt >= 10.0) std::snprintf(buf, sizeof(buf), "%.1f× RT", rt);
    else std::snprintf(buf, sizeof(buf), "%.2f× RT", rt);
    return buf;
}

inline std::string cpiShort(double cpi) {
    if (!(cpi > 0.0)) return "— CPI";
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%.2f CPI", cpi);
    return buf;
}

inline std::string floatShort(float v) {
    char buf[24];
    if (!std::isfinite(v)) return std::isnan(v) ? "NaN" : (v < 0.0F ? "-Inf" : "+Inf");
    if (v == 0.0F) return "0.0";
    const float mag = std::fabs(v);
    if (mag >= 1e5F || mag < 1e-3F) std::snprintf(buf, sizeof(buf), "%.2e", static_cast<double>(v));
    else std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(v));
    return buf;
}

inline Color disasmColor(DisasmCategory cat) {
    switch (cat) {
    case DisasmCategory::alu: return foreground;
    case DisasmCategory::branch: return peach;
    case DisasmCategory::memory: return lavender;
    case DisasmCategory::fp: return mauve;
    case DisasmCategory::system: return teal;
    case DisasmCategory::unknown: return overlay;
    }
    return foreground;
}

inline std::pair<std::string, Color> cpuModeTag(const FullCpuSnapshot& snap) {
    if (snap.halted) return {"HALTED", red};
    const auto ipsr = static_cast<std::uint16_t>(snap.xpsr & cpu_detail::ipsr_mask);
    if (ipsr == 0U) {
        if (snap.idle_ratio >= 0.70) return {"IDLE", lavender};
        return {"THREAD", teal};
    }
    if (ipsr >= 2U && ipsr <= 6U) return {formatExceptionName(ipsr), red};
    return {formatExceptionName(ipsr), peach};
}

inline std::pair<std::string, Color> execEngineTag(const FullCpuSnapshot& snap) {
    if (snap.idle_ratio >= 0.65) return {"IDLE-FOLD", lavender};
    if (snap.native_ratio >= 0.50) return {"NATIVE JIT", green};
    if (snap.interp_ratio > 0.0) return {"INTERP", teal};
    if (snap.jit.native_compilations > 0U) return {"NATIVE JIT", green};
    return {"RESET", overlay};
}

inline void drawMixBar(int x, int y, int width, int height, double native_r, double idle_r, double interp_r) {
    roundedFill(rect(x, y, width, height), 2.0F, surface);
    const double sum = native_r + idle_r + interp_r;
    if (sum <= 0.0 || width <= 2) return;
    const int n_w = static_cast<int>(std::lround(static_cast<double>(width) * (native_r / sum)));
    const int i_w = static_cast<int>(std::lround(static_cast<double>(width) * (idle_r / sum)));
    const int e_w = std::max(0, width - n_w - i_w);
    int cur = x;
    if (n_w > 0) { DrawRectangle(cur, y, std::min(n_w, x + width - cur), height, green); cur += n_w; }
    if (i_w > 0 && cur < x + width) {
        DrawRectangle(cur, y, std::min(i_w, x + width - cur), height, lavender);
        cur += i_w;
    }
    if (e_w > 0 && cur < x + width) DrawRectangle(cur, y, x + width - cur, height, teal);
}

inline void drawSparkline(int x, int y, int width, int height, const std::deque<FullCpuSnapshot>& history,
                          std::size_t max_points, Color line_color, bool draw_grid = false) {
    roundedFill(rect(x, y, width, height), 3.0F, crust);
    roundedOutline(rect(x, y, width, height), 3.0F, 1.0F, Fade(surface, 0.55F));
    if (history.size() < 2U || width < 16 || height < 10) return;

    const std::size_t count = std::min(history.size(), max_points);
    const std::size_t start = history.size() - count;
    double peak = 0.5;
    for (std::size_t i = start; i < history.size(); ++i) peak = std::max(peak, history[i].mips);
    peak *= 1.15;

    const int pad_x = 4;
    const int pad_y = 3;
    const int plot_w = width - pad_x * 2;
    const int plot_h = height - pad_y * 2;
    if (draw_grid) {
        DrawLine(x + pad_x, y + pad_y + plot_h / 2, x + width - pad_x, y + pad_y + plot_h / 2, Fade(surface, 0.45F));
    }
    for (std::size_t i = 0U; i + 1U < count; ++i) {
        const float x0 = static_cast<float>(x + pad_x) +
                         static_cast<float>(i) * static_cast<float>(plot_w) / static_cast<float>(count - 1U);
        const float x1 = static_cast<float>(x + pad_x) +
                         static_cast<float>(i + 1U) * static_cast<float>(plot_w) / static_cast<float>(count - 1U);
        const float r0 = static_cast<float>(std::clamp(history[start + i].mips / peak, 0.0, 1.0));
        const float r1 = static_cast<float>(std::clamp(history[start + i + 1U].mips / peak, 0.0, 1.0));
        const float y0 = static_cast<float>(y + pad_y + plot_h) - r0 * static_cast<float>(plot_h);
        const float y1 = static_cast<float>(y + pad_y + plot_h) - r1 * static_cast<float>(plot_h);
        const float base_y = static_cast<float>(y + pad_y + plot_h);
        DrawTriangle({x0, base_y}, {x1, base_y}, {x0, y0}, Fade(line_color, 0.14F));
        DrawTriangle({x1, base_y}, {x1, y1}, {x0, y0}, Fade(line_color, 0.14F));
        DrawLineEx({x0, y0}, {x1, y1}, 1.5F, line_color);
    }
}

inline void drawFlowArrowH(int x0, int x1, int y, Color color, bool right = true) {
    DrawLineEx({static_cast<float>(x0), static_cast<float>(y)}, {static_cast<float>(x1), static_cast<float>(y)}, 1.6F,
               color);
    const float tip = static_cast<float>(right ? x1 : x0);
    const float back = static_cast<float>(right ? x1 - 5 : x0 + 5);
    const float fy = static_cast<float>(y);
    DrawTriangle({tip, fy}, {back, fy - 3.5F}, {back, fy + 3.5F}, color);
}

inline void drawDisasmTable(int x, int y, int width, int height, const FullCpuSnapshot& snap, bool compact) {
    const Rectangle card = rect(x, y, width, height);
    roundedFill(card, 5.0F, mantle);
    roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));

    const int inner_x = x + 10;
    const int inner_w = width - 20;
    caption(compact ? "Live instruction stream" : "Thumb / Thumb-2 disassembly", inner_x, y + 7, 16, peach);
    const std::string it_text = formatItState(snap.it_state);
    if (!it_text.empty()) {
        const std::string badge = "IT " + it_text;
        const int bw = textWidth(badge, 11, true) + 12;
        roundedFill(rect(x + width - 10 - bw, y + 6, bw, 18), 3.0F, Fade(mauve, 0.16F));
        text(badge, x + width - 4 - bw, y + 9, 11, mauve, true);
    } else if (!snap.symbol.empty()) {
        const int sw = std::min(inner_w / 2, textWidth(snap.symbol, 12) + 4);
        clippedText(snap.symbol, x + width - 10 - sw, y + 9, sw, 12, muted);
    }
    DrawLine(inner_x, y + 29, x + width - 10, y + 29, Fade(surface, 0.65F));

    const int header_y = y + 34;
    const int addr_x = inner_x + 14;
    const bool show_bytes = !compact && inner_w >= 430;
    const int bytes_x = addr_x + 92;
    const int mnem_x = show_bytes ? bytes_x + 84 : addr_x + 92;
    const int ops_x = mnem_x + (compact ? 64 : 74);
    const bool show_cyc = inner_w >= 340;
    const int cyc_x = x + width - 42;
    const int ops_limit = (show_cyc ? cyc_x - 8 : x + width - 12) - ops_x;

    caption("Addr", addr_x, header_y, 13, overlay);
    if (show_bytes) caption("Opcode", bytes_x, header_y, 13, overlay);
    caption("Instr", mnem_x, header_y, 13, overlay);
    if (show_cyc) caption("Cyc", cyc_x, header_y, 13, overlay);
    DrawLine(inner_x, header_y + 17, x + width - 10, header_y + 17, Fade(surface, 0.50F));

    const int list_top = header_y + 21;
    const int row_h = compact ? 19 : 21;
    const int max_rows = std::max(0, (y + height - 8 - list_top) / row_h);
    if (snap.disasm.empty() || max_rows <= 0) {
        clippedText("No executable memory at PC", inner_x, list_top + 6, inner_w, 13, overlay);
        return;
    }

    // Center the visible window on the PC instruction when fewer rows fit.
    std::size_t pc_idx = 0U;
    for (std::size_t i = 0U; i < snap.disasm.size(); ++i) {
        if (snap.disasm[i].is_pc) { pc_idx = i; break; }
    }
    const std::size_t visible = std::min<std::size_t>(static_cast<std::size_t>(max_rows), snap.disasm.size());
    std::size_t start = 0U;
    if (snap.disasm.size() > visible) {
        const std::size_t lead = visible / 3U;
        start = pc_idx > lead ? std::min(pc_idx - lead, snap.disasm.size() - visible) : 0U;
    }

    const int font_sz = compact ? 12 : 13;
    for (std::size_t r = 0U; r < visible; ++r) {
        const auto& ins = snap.disasm[start + r];
        const int ry = list_top + static_cast<int>(r) * row_h;
        const Rectangle row_rect = rect(inner_x, ry, inner_w, row_h - 1);
        if (ins.is_pc) {
            roundedFill(row_rect, 3.0F, Fade(peach, 0.14F));
            DrawRectangle(inner_x, ry + 1, 2, row_h - 3, peach);
            const float cy = static_cast<float>(ry) + static_cast<float>(row_h) * 0.5F;
            const float px = static_cast<float>(inner_x + 5);
            DrawTriangle({px + 5.5F, cy}, {px, cy - 3.5F}, {px, cy + 3.5F}, peach);
        } else if (r % 2U == 0U) {
            DrawRectangleRec(row_rect, Fade(base, 0.65F));
        }

        const Color addr_col = ins.is_pc ? peach : muted;
        const Color cat_col = disasmColor(ins.category);
        cpu_detail::drawHexWord(ins.address, addr_x, ry + (row_h - font_sz) / 2, font_sz, addr_col, ins.is_pc);
        if (show_bytes) {
            clippedText(ins.bytes_hex, bytes_x, ry + (row_h - font_sz) / 2, 78, font_sz - 1, overlay);
        }
        clippedText(ins.mnemonic, mnem_x, ry + (row_h - font_sz) / 2, ops_x - mnem_x - 4, font_sz,
                    ins.is_pc ? peach : cat_col, ins.is_pc || ins.category == DisasmCategory::branch);
        if (ops_limit > 24) {
            std::string detail = ins.operands;
            if (!ins.annotation.empty()) {
                if (!detail.empty()) detail += "  ";
                detail += ins.annotation;
            }
            const int op_w = textWidth(ins.operands, font_sz);
            if (!ins.annotation.empty() && op_w + 20 < ops_limit) {
                clippedText(ins.operands, ops_x, ry + (row_h - font_sz) / 2, op_w + 4, font_sz,
                            ins.is_pc ? foreground : muted);
                clippedText(ins.annotation, ops_x + op_w + 10, ry + (row_h - font_sz) / 2,
                            ops_limit - op_w - 10, font_sz - 1,
                            ins.branch_target ? teal : lavender);
            } else {
                clippedText(detail, ops_x, ry + (row_h - font_sz) / 2, ops_limit, font_sz,
                            ins.is_pc ? foreground : muted);
            }
        }
        if (show_cyc) {
            const std::string cyc = std::to_string(ins.base_cycles) + "c";
            text(cyc, x + width - 14 - textWidth(cyc, font_sz - 1), ry + (row_h - font_sz) / 2, font_sz - 1,
                 ins.base_cycles > 2U ? peach : overlay);
        }
    }
}

inline void drawArchitectureDiagram(int x, int y, int width, int height, const FullCpuSnapshot& snap,
                                    const FullCpuSnapshot* prev) {
    const Rectangle outer = rect(x, y, width, height);
    roundedFill(outer, 5.0F, base);
    roundedOutline(outer, 5.0F, 1.0F, surface);

    constexpr int pad = 10;
    constexpr int gap = 14;
    const int card_w = (width - pad * 2 - gap * 3) / 4;
    const int card_h = height - pad * 2;
    const int top = y + pad;
    const int mid_y = top + card_h / 2;

    const DisasmLine* cur_ins = nullptr;
    for (const auto& line : snap.disasm) {
        if (line.is_pc) { cur_ins = &line; break; }
    }
    const auto [mode_str, mode_col] = cpuModeTag(snap);
    const auto [eng_str, eng_col] = execEngineTag(snap);
    const std::uint32_t ipsr = snap.xpsr & cpu_detail::ipsr_mask;

    // 1. Fetch & Decode
    const int c0 = x + pad;
    {
        const Rectangle b = rect(c0, top, card_w, card_h);
        roundedFill(b, 5.0F, mantle);
        roundedOutline(b, 5.0F, 1.0F, Fade(peach, 0.40F));
        DrawRectangle(c0, top + 4, 2, card_h - 8, peach);
        caption("FETCH / DECODE", c0 + 10, top + 7, 13, peach);
        const std::string width_tag = cur_ins ? (cur_ins->width == 4U ? "32b" : "16b") : "—";
        text(width_tag, c0 + card_w - 8 - textWidth(width_tag, 11), top + 8, 11, overlay);

        cpu_detail::drawHexWord(snap.regs[15] & cpu_detail::thumb_mask, c0 + 10, top + 27, 14, foreground, true);
        clippedText(snap.symbol.empty() ? "no symbol" : snap.symbol, c0 + 10, top + 46, card_w - 18, 12, muted);
        DrawLine(c0 + 10, top + 64, c0 + card_w - 10, top + 64, Fade(surface, 0.6F));

        if (cur_ins) {
            const std::string full_ins = cur_ins->mnemonic + (cur_ins->operands.empty() ? "" : " " + cur_ins->operands);
            clippedText(full_ins, c0 + 10, top + 71, card_w - 18, 13, disasmColor(cur_ins->category), true);
            const std::string meta = "raw " + cur_ins->bytes_hex + " · " + std::to_string(cur_ins->base_cycles) + " cyc";
            clippedText(meta, c0 + 10, top + 90, card_w - 18, 11, overlay);
        } else {
            clippedText("—", c0 + 10, top + 71, card_w - 18, 13, overlay);
        }
        const std::string it = formatItState(snap.it_state);
        clippedText(it.empty() ? ("Engine: " + eng_str) : ("IT: " + it), c0 + 10, top + card_h - 20, card_w - 18, 11,
                    it.empty() ? eng_col : mauve);
    }

    // 2. Core ALU & Register File
    const int c1 = c0 + card_w + gap;
    {
        const Rectangle b = rect(c1, top, card_w, card_h);
        roundedFill(b, 5.0F, mantle);
        roundedOutline(b, 5.0F, 1.0F, Fade(teal, 0.40F));
        DrawRectangle(c1, top + 4, 2, card_h - 8, teal);
        caption("CORE ALU & REGS", c1 + 10, top + 7, 13, teal);
        text(mode_str, c1 + card_w - 8 - textWidth(mode_str, 11, true), top + 8, 11, mode_col, true);

        const bool two_col = card_w >= 176;
        const int half = (card_w - 20) / 2;
        if (two_col) {
            for (int r = 0; r < 4; ++r) {
                const int rx = c1 + 10 + (r % 2) * half;
                const int ry = top + 27 + (r / 2) * 18;
                const bool chg =
                    prev != nullptr && prev->regs[static_cast<std::size_t>(r)] != snap.regs[static_cast<std::size_t>(r)];
                text("r" + std::to_string(r), rx, ry, 11, chg ? peach : overlay);
                clippedText(cpu_detail::wordHex(snap.regs[static_cast<std::size_t>(r)]).substr(2), rx + 18, ry,
                            std::max(10, half - 22), 12, chg ? peach : foreground, chg);
            }
        } else {
            for (int r = 0; r < 2; ++r) {
                const int ry = top + 27 + r * 18;
                const bool chg =
                    prev != nullptr && prev->regs[static_cast<std::size_t>(r)] != snap.regs[static_cast<std::size_t>(r)];
                text("r" + std::to_string(r), c1 + 10, ry, 11, chg ? peach : overlay);
                cpu_detail::drawHexWord(snap.regs[static_cast<std::size_t>(r)], c1 + 30, ry, 12,
                                        chg ? peach : foreground, chg);
            }
        }
        DrawLine(c1 + 10, top + 64, c1 + card_w - 10, top + 64, Fade(surface, 0.6F));

        // xPSR flags compact
        constexpr std::array<std::pair<char, std::uint32_t>, 6> flags{{
            {'N', cpu_detail::xpsr_n}, {'Z', cpu_detail::xpsr_z}, {'C', cpu_detail::xpsr_c},
            {'V', cpu_detail::xpsr_v}, {'Q', cpu_detail::xpsr_q}, {'T', cpu_detail::xpsr_t},
        }};
        for (std::size_t i = 0U; i < flags.size(); ++i) {
            const bool set = (snap.xpsr & flags[i].second) != 0U;
            const bool chg = prev != nullptr && ((prev->xpsr ^ snap.xpsr) & flags[i].second) != 0U;
            cpu_detail::flagPill(c1 + 8 + static_cast<int>(i) * 18, top + 69, flags[i].first, set, chg);
        }
        const bool use_psp = ipsr == 0U && (snap.control & 2U) != 0U;
        const bool unpriv = (snap.control & 1U) != 0U;
        const std::string ctrl = std::string(use_psp ? "PSP" : "MSP") + " · " + (unpriv ? "UNPRIV" : "PRIV") +
                                 (snap.primask ? " · PM=1" : "") + (snap.exclusive_valid ? " · LDREX" : "");
        clippedText(ctrl, c1 + 10, top + card_h - 20, card_w - 18, 11, snap.primask ? peach : muted);
    }

    // 3. NVIC, SysTick & Faults
    const int c2 = c1 + card_w + gap;
    {
        const bool has_fault = snap.sys.cfsr != 0U || snap.sys.hfsr != 0U;
        const Color accent = has_fault ? red : ipsr != 0U ? peach : lavender;
        const Rectangle b = rect(c2, top, card_w, card_h);
        roundedFill(b, 5.0F, mantle);
        roundedOutline(b, 5.0F, 1.0F, Fade(accent, 0.40F));
        DrawRectangle(c2, top + 4, 2, card_h - 8, accent);
        caption("NVIC & SYSTICK", c2 + 10, top + 7, 13, accent);
        const std::string clk = clockMhzText(snap.clock_hz);
        text(clk, c2 + card_w - 8 - textWidth(clk, 11), top + 8, 11, muted);

        // SysTick progress bar
        const bool st_on = (snap.sys.systick_ctrl & 1U) != 0U && snap.sys.systick_load > 0U;
        const std::string st_label = st_on ? ("SysTick " + std::string((snap.sys.systick_ctrl & 2U) ? "IRQ" : "POLL"))
                                           : "SysTick OFF";
        clippedText(st_label, c2 + 10, top + 27, card_w - 20, 12, st_on ? teal : overlay, st_on);
        const int bar_w = card_w - 20;
        roundedFill(rect(c2 + 10, top + 44, bar_w, 6), 2.0F, crust);
        if (st_on) {
            const float progress = 1.0F - std::clamp(static_cast<float>(snap.sys.systick_value) /
                                                         static_cast<float>(snap.sys.systick_load),
                                                     0.0F, 1.0F);
            const int fill = std::max(2, static_cast<int>(progress * static_cast<float>(bar_w)));
            roundedFill(rect(c2 + 10, top + 44, fill, 6), 2.0F, snap.sys.systick_pending ? peach : teal);
        }
        DrawLine(c2 + 10, top + 64, c2 + card_w - 10, top + 64, Fade(surface, 0.6F));

        unsigned nvic_en = 0U, nvic_pend = 0U, nvic_act = 0U;
        for (std::size_t w = 0U; w < 8U; ++w) {
            nvic_en += static_cast<unsigned>(std::popcount(snap.sys.nvic_enable[w]));
            nvic_pend += static_cast<unsigned>(std::popcount(snap.sys.nvic_pending[w]));
            nvic_act += static_cast<unsigned>(std::popcount(snap.sys.nvic_active[w]));
        }
        const std::string exc_line = ipsr == 0U ? "Stack: Thread" : "Active: " + formatExceptionName(static_cast<std::uint16_t>(ipsr));
        clippedText(exc_line, c2 + 10, top + 71, card_w - 18, 12, ipsr != 0U ? peach : foreground);
        const std::string irq_line = card_w >= 170
            ? ("IRQs: " + std::to_string(nvic_en) + " en · " + std::to_string(nvic_pend) + " pend · " +
               std::to_string(nvic_act) + " act")
            : ("IRQ " + std::to_string(nvic_en) + "e · " + std::to_string(nvic_pend) + "p · " +
               std::to_string(nvic_act) + "a");
        clippedText(irq_line, c2 + 10, top + 89, card_w - 18, 11, nvic_pend > 0U ? peach : overlay);
        const std::string fault_line = has_fault
            ? ("FAULT " + formatCfsrFlags(snap.sys.cfsr))
            : (card_w >= 185 ? "Faults: none · VTOR " + cpu_detail::wordHex(snap.sys.vtor) : "Faults: none");
        clippedText(fault_line, c2 + 10, top + card_h - 20, card_w - 18, 11, has_fault ? red : green);
    }

    // 4. Execution Engine, Stack & FPU
    const int c3 = c2 + card_w + gap;
    {
        const Rectangle b = rect(c3, top, card_w, card_h);
        roundedFill(b, 5.0F, mantle);
        roundedOutline(b, 5.0F, 1.0F, Fade(mauve, 0.40F));
        DrawRectangle(c3, top + 4, 2, card_h - 8, mauve);
        caption("JIT · STACK · FPU", c3 + 10, top + 7, 13, mauve);
        const std::string blks = std::to_string(snap.jit.native_compilations) + " blk";
        text(blks, c3 + card_w - 8 - textWidth(blks, 11), top + 8, 11, overlay);

        const int bar_w = card_w - 20;
        drawMixBar(c3 + 10, top + 28, bar_w, 7, snap.native_ratio, snap.idle_ratio, snap.interp_ratio);
        const int n_pct = static_cast<int>(std::lround(snap.native_ratio * 100.0));
        const int i_pct = static_cast<int>(std::lround(snap.idle_ratio * 100.0));
        const int e_pct = std::max(0, 100 - n_pct - i_pct);
        const std::string mix_text = card_w >= 180
            ? ("JIT " + std::to_string(n_pct) + "% · Idle " + std::to_string(i_pct) + "% · Int " +
               std::to_string(e_pct) + "%")
            : ("JIT " + std::to_string(n_pct) + "% · Idle " + std::to_string(i_pct) + "%");
        clippedText(mix_text, c3 + 10, top + 41, card_w - 18, 11, muted);
        DrawLine(c3 + 10, top + 64, c3 + card_w - 10, top + 64, Fade(surface, 0.6F));

        const std::uint32_t sp = snap.regs[13];
        const std::uint32_t used = snap.initial_msp >= sp && snap.initial_msp - sp < 0x100000U
                                       ? snap.initial_msp - sp : 0U;
        clippedText("SP " + cpu_detail::wordHex(sp) + " (" + std::to_string(used) + " B)", c3 + 10, top + 71,
                    card_w - 18, 12, foreground);
        unsigned fp_nonzero = 0U;
        for (float v : snap.s) {
            if (v != 0.0F) ++fp_nonzero;
        }
        const std::string fpu_str = std::string(snap.fpu_enabled ? "FPU ON" : "FPU idle") + " · " +
                                    std::to_string(fp_nonzero) + "/32 active" + (snap.fp_lazy_active ? " · LAZY" : "");
        clippedText(fpu_str, c3 + 10, top + 89, card_w - 18, 11, snap.fp_lazy_active ? peach : muted);
        clippedText("Instr " + cpu_detail::grouped(snap.instructions), c3 + 10, top + card_h - 20, card_w - 18, 11,
                    teal);
    }

    // Signal flow connectors between blocks
    const Color fetch_wire = cur_ins ? Fade(disasmColor(cur_ins->category), 0.75F) : Fade(overlay, 0.5F);
    drawFlowArrowH(c0 + card_w + 1, c1 - 2, mid_y, fetch_wire, true);
    const Color irq_wire = ipsr != 0U ? peach : Fade(overlay, 0.45F);
    drawFlowArrowH(c1 + card_w + 2, c2 - 1, mid_y, irq_wire, false);
    const Color mem_wire = cur_ins && cur_ins->category == DisasmCategory::memory ? lavender : Fade(overlay, 0.45F);
    drawFlowArrowH(c2 + card_w + 1, c3 - 2, mid_y, mem_wire, true);
}

inline void drawOverviewSubView(int x, int y, int width, int height, const std::deque<FullCpuSnapshot>& history,
                                const FullCpuSnapshot& snap, const FullCpuSnapshot* prev) {
    const int arch_h = std::clamp(height * 34 / 100, 126, 152);
    drawArchitectureDiagram(x, y, width, arch_h, snap, prev);

    const int lower_y = y + arch_h + 8;
    const int lower_h = height - arch_h - 8;
    if (lower_h < 90) return;

    const int gap = 8;
    const int left_w = std::clamp(width * 54 / 100, 290, width - 250);
    const int right_x = x + left_w + gap;
    const int right_w = width - left_w - gap;

    drawDisasmTable(x, lower_y, left_w, lower_h, snap, true);

    // Right column: top = throughput sparkline, bottom = changed registers + stack preview
    const int chart_h = std::clamp(lower_h * 40 / 100, 84, 132);
    {
        const Rectangle card = rect(right_x, lower_y, right_w, chart_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("Throughput (MIPS)", right_x + 10, lower_y + 7, 15, teal);
        const std::string now_rate = mipsShort(snap.mips) + " · " + cpiShort(snap.cpi);
        text(now_rate, right_x + right_w - 10 - textWidth(now_rate, 12, true), lower_y + 9, 12, peach, true);
        drawSparkline(right_x + 10, lower_y + 28, right_w - 20, chart_h - 38, history, 128U, teal, true);
    }

    const int reg_y = lower_y + chart_h + 8;
    const int reg_h = lower_h - chart_h - 8;
    if (reg_h < 60) return;
    {
        const Rectangle card = rect(right_x, reg_y, right_w, reg_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("Core registers & top of stack", right_x + 10, reg_y + 7, 15, lavender);
        DrawLine(right_x + 10, reg_y + 27, right_x + right_w - 10, reg_y + 27, Fade(surface, 0.60F));

        const int cols = right_w >= 340 ? 3 : 2;
        const int col_w = (right_w - 20) / cols;
        const int reg_rows = (16 + cols - 1) / cols;
        const int row_h = 17;
        const int grid_top = reg_y + 32;
        const int max_grid_y = reg_y + reg_h - 6;
        constexpr std::array<const char*, 16> names{
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "SP", "LR", "PC"};
        for (int i = 0; i < 16; ++i) {
            const int r = i / cols;
            const int c = i % cols;
            const int ry = grid_top + r * row_h;
            if (ry + row_h > max_grid_y) break;
            const int rx = right_x + 10 + c * col_w;
            const auto slot = static_cast<std::size_t>(i);
            const std::uint32_t val = i == 15 ? (snap.regs[15] & cpu_detail::thumb_mask) : snap.regs[slot];
            const std::uint32_t prior = prev == nullptr ? val
                                      : (i == 15 ? (prev->regs[15] & cpu_detail::thumb_mask) : prev->regs[slot]);
            const bool chg = prev != nullptr && prior != val;
            text(names[slot], rx, ry + 1, 11, chg ? peach : i >= 13 ? lavender : overlay, i >= 13 || chg);
            const std::string hex = cpu_detail::wordHex(val).substr(2);
            clippedText(hex, rx + 26, ry, std::max(10, col_w - 30), 12, chg ? peach : foreground, chg);
        }

        const int stack_top = grid_top + reg_rows * row_h + 6;
        if (stack_top + 28 < max_grid_y && !snap.stack.empty()) {
            DrawLine(right_x + 10, stack_top - 4, right_x + right_w - 10, stack_top - 4, Fade(surface, 0.55F));
            const int srows = std::min<int>(static_cast<int>(snap.stack.size()), (max_grid_y - stack_top) / 17);
            for (int i = 0; i < srows; ++i) {
                const auto& sw = snap.stack[static_cast<std::size_t>(i)];
                const int sy = stack_top + i * 17;
                text("SP+" + std::to_string(i * 4), right_x + 10, sy + 1, 11, overlay);
                cpu_detail::drawHexWord(sw.value, right_x + 56, sy, 12, sw.is_exc_return ? peach : foreground,
                                        sw.is_exc_return);
                if (!sw.symbol.empty() && right_w > 175) {
                    clippedText(sw.symbol, right_x + 146, sy + 1, right_w - 156, 11,
                                sw.is_exc_return ? peach : teal);
                }
            }
        }
    }
}

inline void drawPipelineSubView(int x, int y, int width, int height, const FullCpuSnapshot& snap,
                                const FullCpuSnapshot* prev) {
    const int gap = 8;
    const int left_w = std::clamp(width * 54 / 100, 300, width - 270);
    const int right_x = x + left_w + gap;
    const int right_w = width - left_w - gap;

    drawDisasmTable(x, y, left_w, height, snap, false);

    // Top right: Complete core + special registers
    const int reg_h = std::clamp(height * 58 / 100, 210, 320);
    {
        const Rectangle card = rect(right_x, y, right_w, reg_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("Core & special registers", right_x + 10, y + 7, 16, lavender);
        DrawLine(right_x + 10, y + 29, right_x + right_w - 10, y + 29, Fade(surface, 0.60F));

        const int cols = right_w >= 350 ? 3 : 2;
        const int col_w = (right_w - 20) / cols;
        const int row_h = 19;
        const int grid_y = y + 35;
        constexpr std::array<const char*, 16> names{
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "SP", "LR", "PC"};
        for (int i = 0; i < 16; ++i) {
            const int r = i / cols;
            const int c = i % cols;
            const int rx = right_x + 10 + c * col_w;
            const int ry = grid_y + r * row_h;
            const auto slot = static_cast<std::size_t>(i);
            const std::uint32_t val = i == 15 ? (snap.regs[15] & cpu_detail::thumb_mask) : snap.regs[slot];
            const std::uint32_t prior = prev == nullptr ? val
                                      : (i == 15 ? (prev->regs[15] & cpu_detail::thumb_mask) : prev->regs[slot]);
            const bool chg = prev != nullptr && prior != val;
            text(names[slot], rx, ry + 1, 12, chg ? peach : i >= 13 ? lavender : muted, i >= 13 || chg);
            cpu_detail::drawHexWord(val, rx + 28, ry, 12, chg ? peach : foreground, chg);
        }

        const int spec_top = grid_y + ((16 + cols - 1) / cols) * row_h + 8;
        if (spec_top + 60 < y + reg_h) {
            DrawLine(right_x + 10, spec_top - 4, right_x + right_w - 10, spec_top - 4, Fade(surface, 0.55F));
            struct SpecReg { const char* name; std::uint32_t value; std::uint32_t prior; };
            const std::array<SpecReg, 6> specs{{
                {"MSP", snap.msp, prev ? prev->msp : snap.msp},
                {"PSP", snap.psp, prev ? prev->psp : snap.psp},
                {"CTRL", snap.control, prev ? prev->control : snap.control},
                {"PMASK", snap.primask, prev ? prev->primask : snap.primask},
                {"BPRI", snap.basepri, prev ? prev->basepri : snap.basepri},
                {"FMASK", snap.faultmask, prev ? prev->faultmask : snap.faultmask},
            }};
            const int scols = right_w >= 340 ? 3 : 2;
            const int scol_w = (right_w - 20) / scols;
            for (std::size_t i = 0U; i < specs.size(); ++i) {
                const int r = static_cast<int>(i) / scols;
                const int c = static_cast<int>(i) % scols;
                const int rx = right_x + 10 + c * scol_w;
                const int ry = spec_top + r * 19;
                if (ry + 18 > y + reg_h - 28) break;
                const bool chg = prev != nullptr && specs[i].prior != specs[i].value;
                text(specs[i].name, rx, ry + 1, 11, chg ? peach : overlay);
                clippedText(cpu_detail::wordHex(specs[i].value).substr(2), rx + 42, ry, std::max(10, scol_w - 46), 12,
                            chg ? peach : foreground, chg);
            }
            // xPSR strip at card bottom
            const int fy = y + reg_h - 26;
            DrawLine(right_x + 10, fy - 4, right_x + right_w - 10, fy - 4, Fade(surface, 0.50F));
            text("xPSR", right_x + 10, fy + 2, 12, muted, true);
            cpu_detail::drawHexWord(snap.xpsr, right_x + 48, fy + 1, 12,
                                    prev && prev->xpsr != snap.xpsr ? peach : foreground);
            constexpr std::array<std::pair<char, std::uint32_t>, 6> flags{{
                {'N', cpu_detail::xpsr_n}, {'Z', cpu_detail::xpsr_z}, {'C', cpu_detail::xpsr_c},
                {'V', cpu_detail::xpsr_v}, {'Q', cpu_detail::xpsr_q}, {'T', cpu_detail::xpsr_t},
            }};
            const int fx = right_x + right_w - 10 - 6 * 18;
            if (fx > right_x + 140) {
                for (std::size_t i = 0U; i < flags.size(); ++i) {
                    const bool set = (snap.xpsr & flags[i].second) != 0U;
                    const bool chg = prev != nullptr && ((prev->xpsr ^ snap.xpsr) & flags[i].second) != 0U;
                    cpu_detail::flagPill(fx + static_cast<int>(i) * 18, fy - 1, flags[i].first, set, chg);
                }
            }
        }
    }

    // Bottom right: Live Stack Frame & Symbolized Return Addresses
    const int st_y = y + reg_h + 8;
    const int st_h = height - reg_h - 8;
    if (st_h < 64) return;
    {
        const Rectangle card = rect(right_x, st_y, right_w, st_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        const std::uint32_t sp = snap.regs[13];
        const std::uint32_t used = snap.initial_msp >= sp && snap.initial_msp - sp < 0x100000U
                                       ? snap.initial_msp - sp : 0U;
        caption("Live stack frame", right_x + 10, st_y + 7, 16, teal);
        const std::string depth = std::to_string(used) + " B used";
        text(depth, right_x + right_w - 10 - textWidth(depth, 12), st_y + 9, 12, muted);
        DrawLine(right_x + 10, st_y + 29, right_x + right_w - 10, st_y + 29, Fade(surface, 0.60F));

        const int list_top = st_y + 34;
        constexpr int row_h = 19;
        const int rows = std::min<int>(static_cast<int>(snap.stack.size()), (st_y + st_h - 8 - list_top) / row_h);
        if (rows <= 0) {
            clippedText("Stack memory unreadable at SP", right_x + 10, list_top + 4, right_w - 20, 12, overlay);
            return;
        }
        for (int i = 0; i < rows; ++i) {
            const auto& sw = snap.stack[static_cast<std::size_t>(i)];
            const int ry = list_top + i * row_h;
            if (i == 0) DrawRectangle(right_x + 10, ry, right_w - 20, row_h - 1, Fade(teal, 0.10F));
            else if (i % 2 == 0) DrawRectangle(right_x + 10, ry, right_w - 20, row_h - 1, Fade(base, 0.60F));
            cpu_detail::drawHexWord(sw.address, right_x + 14, ry + 2, 12, i == 0 ? teal : overlay);
            cpu_detail::drawHexWord(sw.value, right_x + 106, ry + 2, 12,
                                    sw.is_exc_return ? peach : !sw.symbol.empty() ? lavender : foreground,
                                    sw.is_exc_return);
            if (!sw.symbol.empty() && right_w > 215) {
                clippedText(sw.symbol, right_x + 198, ry + 2, right_w - 210, 12,
                            sw.is_exc_return ? peach : teal);
            }
        }
    }
}

inline void drawExceptionsFpuSubView(int x, int y, int width, int height, const FullCpuSnapshot& snap,
                                     const FullCpuSnapshot* prev, float& nvic_scroll) {
    const int gap = 8;
    const int top_h = std::clamp(height * 50 / 100, 175, 290);
    const int left_w = (width - gap) / 2;
    const int right_x = x + left_w + gap;
    const int right_w = width - left_w - gap;

    // Top Left: Exception Stack, SysTick & SCB Faults
    {
        const Rectangle card = rect(x, y, left_w, top_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("Exceptions, SysTick & SCB", x + 10, y + 7, 16, peach);
        DrawLine(x + 10, y + 29, x + left_w - 10, y + 29, Fade(surface, 0.60F));

        // Active exception chain
        int cx = x + 10;
        const int cy = y + 36;
        cx += cpu_detail::chip(cx, cy, "Thread", teal) + 6;
        for (const auto exc_num : snap.active_exceptions) {
            if (cx + 70 > x + left_w - 10) break;
            text("→", cx, cy + 5, 13, overlay);
            cx += 14;
            const Color col = (exc_num >= 2U && exc_num <= 6U) ? red : peach;
            cx += cpu_detail::chip(cx, cy, formatExceptionName(exc_num), col) + 6;
        }

        // SysTick section
        const int sy = y + 68;
        DrawLine(x + 10, sy - 4, x + left_w - 10, sy - 4, Fade(surface, 0.50F));
        const bool st_en = (snap.sys.systick_ctrl & 1U) != 0U;
        const bool st_irq = (snap.sys.systick_ctrl & 2U) != 0U;
        const bool st_hclk = (snap.sys.systick_ctrl & 4U) != 0U;
        const std::string st_hdr = std::string("SysTick  ") + (st_en ? "ON" : "OFF") +
                                   (st_irq ? " · TICKINT" : "") + (st_hclk ? " · HCLK" : " · HCLK/8") +
                                   (snap.sys.systick_pending ? " · PEND" : "");
        clippedText(st_hdr, x + 10, sy, left_w - 20, 12, st_en ? teal : overlay, st_en);

        const int bar_w = left_w - 20;
        roundedFill(rect(x + 10, sy + 18, bar_w, 8), 3.0F, crust);
        if (st_en && snap.sys.systick_load > 0U) {
            const float progress = 1.0F - std::clamp(static_cast<float>(snap.sys.systick_value) /
                                                         static_cast<float>(snap.sys.systick_load),
                                                     0.0F, 1.0F);
            const int fill = std::max(2, static_cast<int>(progress * static_cast<float>(bar_w)));
            roundedFill(rect(x + 10, sy + 18, fill, 8), 3.0F, snap.sys.systick_pending ? peach : teal);
        }
        std::string st_vals = "VAL " + cpu_detail::grouped(snap.sys.systick_value) + " / LOAD " +
                              cpu_detail::grouped(snap.sys.systick_load);
        if (st_en && snap.clock_hz > 0U && snap.sys.systick_cycles_to_wrap > 0U) {
            const std::uint64_t ticks = st_hclk ? snap.sys.systick_cycles_to_wrap : snap.sys.systick_cycles_to_wrap * 8ULL;
            const std::uint64_t us = ticks * 1'000'000ULL / snap.clock_hz;
            st_vals += "  (next " + cpu_detail::grouped(us) + " µs)";
        }
        clippedText(st_vals, x + 10, sy + 30, left_w - 20, 11, muted);

        // SCB / DWT / Fault Status
        const int scb_y = sy + 52;
        if (scb_y + 44 <= y + top_h) {
            DrawLine(x + 10, scb_y - 4, x + left_w - 10, scb_y - 4, Fade(surface, 0.50F));
            const int half = (left_w - 20) / 2;
            const auto kv = [&](int col, int row, const char* key, std::uint32_t val, Color vcol, bool strong = false) {
                const int kx = x + 10 + col * half;
                const int ky = scb_y + row * 18;
                if (ky + 16 > y + top_h - 6) return;
                text(key, kx, ky + 1, 11, overlay);
                cpu_detail::drawHexWord(val, kx + 52, ky, 12, vcol, strong);
            };
            kv(0, 0, "VTOR", snap.sys.vtor, foreground);
            kv(1, 0, "CYCCNT", snap.sys.dwt_cyccnt, teal);
            kv(0, 1, "CFSR", snap.sys.cfsr, snap.sys.cfsr ? red : muted, snap.sys.cfsr != 0U);
            kv(1, 1, "HFSR", snap.sys.hfsr, snap.sys.hfsr ? red : muted, snap.sys.hfsr != 0U);
            kv(0, 2, "SHCSR", snap.sys.shcsr, muted);
            kv(1, 2, "BFAR", snap.sys.bfar, snap.sys.bfar ? red : muted, snap.sys.bfar != 0U);

            const std::string flags = formatCfsrFlags(snap.sys.cfsr);
            const std::string hflags = formatHfsrFlags(snap.sys.hfsr);
            if (!flags.empty() || !hflags.empty()) {
                clippedText("Faults: " + flags + (flags.empty() || hflags.empty() ? "" : " ") + hflags,
                            x + 10, y + top_h - 20, left_w - 20, 11, red, true);
            }
        }
    }

    // Top Right: NVIC External Interrupt Matrix
    {
        const Rectangle card = rect(right_x, y, right_w, top_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("NVIC external interrupts", right_x + 10, y + 7, 16, lavender);

        struct IrqRow {
            std::uint16_t irq;
            bool enabled;
            bool pending;
            bool active;
            bool line;
            std::uint8_t priority;
        };
        std::vector<IrqRow> active_irqs;
        for (std::uint16_t irq = 0U; irq < 240U; ++irq) {
            const std::size_t w = irq / 32U;
            const std::uint32_t mask = 1U << (irq % 32U);
            const bool en = (snap.sys.nvic_enable[w] & mask) != 0U;
            const bool pend = (snap.sys.nvic_pending[w] & mask) != 0U;
            const bool act = (snap.sys.nvic_active[w] & mask) != 0U;
            const bool line = (snap.sys.nvic_lines[w] & mask) != 0U;
            if (en || pend || act || line) {
                active_irqs.push_back({irq, en, pend, act, line, snap.irq_priorities[irq]});
            }
        }
        const std::string count_str = std::to_string(active_irqs.size()) + " active / 240";
        text(count_str, right_x + right_w - 10 - textWidth(count_str, 11), y + 10, 11, overlay);
        DrawLine(right_x + 10, y + 29, right_x + right_w - 10, y + 29, Fade(surface, 0.60F));

        // 240-bit compact bitmap strip (3 rows x 80 IRQs)
        const int map_x = right_x + 10;
        const int map_y = y + 35;
        const int map_w = right_w - 20;
        const int cell_w = std::max(2, map_w / 80);
        for (std::uint16_t irq = 0U; irq < 240U; ++irq) {
            const std::size_t w = irq / 32U;
            const std::uint32_t mask = 1U << (irq % 32U);
            const bool en = (snap.sys.nvic_enable[w] & mask) != 0U;
            const bool pend = (snap.sys.nvic_pending[w] & mask) != 0U;
            const bool act = (snap.sys.nvic_active[w] & mask) != 0U;
            const bool line = (snap.sys.nvic_lines[w] & mask) != 0U;
            Color col = Fade(surface, 0.65F);
            if (act) col = red;
            else if (pend) col = peach;
            else if (line) col = lavender;
            else if (en) col = teal;
            DrawRectangle(map_x + static_cast<int>(irq % 80U) * cell_w, map_y + static_cast<int>(irq / 80U) * 7,
                          std::max(1, cell_w - 1), 5, col);
        }

        const int list_top = map_y + 26;
        DrawLine(right_x + 10, list_top - 4, right_x + right_w - 10, list_top - 4, Fade(surface, 0.50F));
        constexpr int row_h = 20;
        const int visible = std::max(0, (y + top_h - 8 - list_top) / row_h);
        const float max_scroll = static_cast<float>(std::max(0, static_cast<int>(active_irqs.size()) - visible));
        const Rectangle list_box = rect(right_x + 10, list_top, right_w - 20, visible * row_h);
        if (CheckCollisionPointRec(GetMousePosition(), list_box)) {
            nvic_scroll -= GetMouseWheelMove() * 2.0F;
        }
        nvic_scroll = std::clamp(nvic_scroll, 0.0F, max_scroll);
        if (active_irqs.empty()) {
            clippedText("No external NVIC IRQs enabled or pending", right_x + 10, list_top + 6, right_w - 20, 12,
                        overlay);
        } else {
            const int first = static_cast<int>(nvic_scroll);
            for (int r = 0; r < visible && first + r < static_cast<int>(active_irqs.size()); ++r) {
                const auto& row = active_irqs[static_cast<std::size_t>(first + r)];
                const int ry = list_top + r * row_h;
                if (r % 2 == 0) DrawRectangle(right_x + 10, ry, right_w - 24, row_h - 1, Fade(base, 0.60F));
                const std::string id = "#" + std::to_string(row.irq);
                text(id, right_x + 14, ry + 3, 12, muted, true);
                const auto name = stm32g4IrqName(row.irq);
                clippedText(name.empty() ? ("IRQ_" + std::to_string(row.irq)) : std::string(name),
                            right_x + 52, ry + 3, std::max(40, right_w - 206), 12, foreground);
                const std::string pri = "P" + std::to_string(row.priority >> 4U);
                text(pri, right_x + right_w - 148, ry + 3, 11, overlay);
                const auto badge = [&](int bx, const char* lbl, bool on, Color col) {
                    if (!on) return;
                    roundedFill(rect(bx, ry + 2, 28, 15), 2.5F, Fade(col, 0.18F));
                    text(lbl, bx + 4, ry + 4, 10, col, true);
                };
                badge(right_x + right_w - 122, "EN", row.enabled, teal);
                badge(right_x + right_w - 92, "LN", row.line, lavender);
                badge(right_x + right_w - 62, "PD", row.pending, peach);
                badge(right_x + right_w - 34, "AC", row.active, red);
            }
            scrollbar(right_x + right_w - 6, list_top, visible * row_h, nvic_scroll, max_scroll, visible,
                      static_cast<int>(active_irqs.size()));
        }
    }

    // Bottom: FPv4-SP-D16 Floating-Point Unit
    const int fp_y = y + top_h + 8;
    const int fp_h = height - top_h - 8;
    if (fp_h < 80) return;
    {
        const Rectangle card = rect(x, fp_y, width, fp_h);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("FPv4-SP-D16 floating-point unit", x + 10, fp_y + 7, 16, mauve);

        constexpr std::array<const char*, 4> rmodes{"RN", "RP", "RM", "RZ"};
        const unsigned rm = (snap.fpscr >> 22U) & 3U;
        const std::string fp_meta = std::string(snap.fpu_enabled ? "CPACR ON" : "CPACR default") +
                                    "  ·  FPSCR " + cpu_detail::wordHex(snap.fpscr) + " (" + rmodes[rm] + ")" +
                                    (snap.fp_lazy_active ? "  ·  LSPACT " + cpu_detail::wordHex(snap.fp_lazy_base) : "");
        const int mw = std::min(width - 250, textWidth(fp_meta, 12) + 4);
        clippedText(fp_meta, x + width - 10 - mw, fp_y + 9, mw, 12, snap.fp_lazy_active ? peach : muted);
        DrawLine(x + 10, fp_y + 29, x + width - 10, fp_y + 29, Fade(surface, 0.60F));

        const int grid_top = fp_y + 34;
        const int avail_h = fp_y + fp_h - 8 - grid_top;
        const int cols = width >= 820 ? 4 : width >= 540 ? 3 : 2;
        const int rows = (32 + cols - 1) / cols;
        const int col_w = (width - 20) / cols;
        const int row_h = std::clamp(avail_h / std::max(1, rows), 16, 22);
        const int fit_rows = std::max(0, avail_h / row_h);
        for (int c = 1; c < cols; ++c) {
            const int div_x = x + 10 + c * col_w - 6;
            DrawLine(div_x, grid_top, div_x, grid_top + std::min(rows, fit_rows) * row_h, Fade(surface, 0.45F));
        }
        for (int i = 0; i < 32; ++i) {
            const int r = i % rows;
            const int c = i / rows;
            if (r >= fit_rows || c >= cols) continue;
            const int rx = x + 10 + c * col_w + (c > 0 ? 4 : 0);
            const int ry = grid_top + r * row_h;
            const auto slot = static_cast<std::size_t>(i);
            const std::uint32_t bits = std::bit_cast<std::uint32_t>(snap.s[slot]);
            const std::uint32_t prior_bits = prev ? std::bit_cast<std::uint32_t>(prev->s[slot]) : bits;
            const bool chg = prev != nullptr && bits != prior_bits;
            const bool nz = bits != 0U;
            text("s" + std::to_string(i), rx, ry + 2, 11, chg ? peach : nz ? mauve : overlay, chg);
            const std::string val_str = floatShort(snap.s[slot]);
            clippedText(val_str, rx + 28, ry + 1, std::max(40, col_w - 122), 12,
                        chg ? peach : nz ? foreground : overlay, chg);
            if (col_w >= 175) {
                const std::string hex = cpu_detail::wordHex(bits).substr(2);
                text(hex, x + 10 + (c + 1) * col_w - 16 - textWidth(hex, 11), ry + 2, 11, chg ? peach : overlay);
            }
        }
    }
}

} // namespace cpu_viz_detail

/** @brief Draws the integrated Simulation Control + Running CPUs Fleet left rail. */
inline CpuRailActions drawCpuFleetRail(int x, int y, int width, int height, const SimEngine& engine,
                                       std::size_t& selected_board, float& fleet_scroll) {
    using namespace cpu_viz_detail;
    CpuRailActions actions;
    const int inner_x = x + 10;
    const int inner_w = width - 20;

    caption("Simulation control", inner_x, y + 7, 19, foreground);

    // Speed selector
    constexpr std::array<const char*, 4> speed_labels{"0.1×", "0.5×", "1×", "Max"};
    std::size_t speed_idx = static_cast<std::size_t>(engine.speed());
    if (segmented(inner_x, y + 34, inner_w, speed_labels, speed_idx, teal, 28)) {
        actions.set_speed = static_cast<SimSpeed>(speed_idx);
    }

    // Step & Reset buttons
    const bool alive = engine.loaded() && !engine.ended();
    const int bw = (inner_w - 12) / 4;
    if (button(inner_x, y + 68, bw, "Step 1", alive, peach, ButtonStyle::normal, 26)) {
        actions.step_instructions = 1U;
    }
    if (button(inner_x + bw + 4, y + 68, bw, "Step 100", alive, lavender, ButtonStyle::normal, 26)) {
        actions.step_instructions = 100U;
    }
    if (button(inner_x + (bw + 4) * 2, y + 68, bw, "+1 ms", alive, teal, ButtonStyle::normal, 26)) {
        actions.step_time_ns = 1'000'000ULL;
    }
    if (button(inner_x + (bw + 4) * 3, y + 68, inner_w - (bw + 4) * 3, "Reset", engine.loaded(), muted,
               ButtonStyle::normal, 26)) {
        actions.reset = true;
    }

    // Aggregate metrics card
    const int stat_y = y + 102;
    const Rectangle stat_card = rect(inner_x, stat_y, inner_w, 54);
    roundedFill(stat_card, 5.0F, mantle);
    roundedOutline(stat_card, 5.0F, 1.0F, Fade(surface, 0.70F));
    const int half = (inner_w - 16) / 2;
    const auto metric = [&](int col, int row, const char* lbl, const std::string& val, Color vcol) {
        const int mx = inner_x + 8 + col * half;
        const int my = stat_y + 6 + row * 22;
        caption(lbl, mx, my + 1, 13, overlay);
        clippedText(val, mx + 52, my + 1, std::max(10, half - 56), 12, vcol, true);
    };
    const std::string rt_str = engine.paused() ? "PAUSED"
        : engine.realtimeRatio() > 0.0 ? ratioShort(engine.realtimeRatio())
        : engine.speed() == SimSpeed::max_unpaced ? "MAX"
        : engine.speed() == SimSpeed::realtime_1x ? "1.00× RT"
        : engine.speed() == SimSpeed::half_0_5x ? "0.50× RT" : "0.10× RT";
    metric(0, 0, "Rate", rt_str, engine.paused() ? peach : green);
    metric(1, 0, "Total", mipsShort(engine.aggregateMips()), teal);
    metric(0, 1, "CPUs", std::to_string(engine.boards().size()), foreground);
    metric(1, 1, "Lanes",
           engine.parallelLanes() > 0U ? std::to_string(engine.parallelLanes()) + " parallel" : "serial", lavender);

    // Running CPUs fleet list
    const int fleet_hdr_y = stat_y + 64;
    DrawLine(inner_x, fleet_hdr_y - 4, inner_x + inner_w, fleet_hdr_y - 4, Fade(surface, 0.65F));
    caption("Running CPUs", inner_x, fleet_hdr_y + 2, 17, foreground);
    const std::string cnt = std::to_string(engine.boards().size());
    text(cnt, inner_x + inner_w - textWidth(cnt, 12, true), fleet_hdr_y + 5, 12, peach, true);

    const int list_top = fleet_hdr_y + 28;
    const int list_h = std::max(0, y + height - 8 - list_top);
    const std::size_t n_boards = engine.boards().size();
    if (n_boards == 0U || list_h < 60) return actions;

    constexpr int card_h = 108;
    constexpr int card_gap = 8;
    const int content_h = static_cast<int>(n_boards) * card_h + static_cast<int>(n_boards - 1U) * card_gap;
    const float max_scroll = static_cast<float>(std::max(0, content_h - list_h));
    const Vector2 mouse = GetMousePosition();
    const Rectangle list_rect = rect(inner_x, list_top, inner_w, list_h);
    const bool in_list = CheckCollisionPointRec(mouse, list_rect);
    if (in_list) fleet_scroll -= GetMouseWheelMove() * 36.0F;
    fleet_scroll = std::clamp(fleet_scroll, 0.0F, max_scroll);

    const int draw_w = max_scroll > 0.0F ? inner_w - 8 : inner_w;
    BeginScissorMode(inner_x, list_top, inner_w, list_h);
    for (std::size_t i = 0U; i < n_boards; ++i) {
        const int cy = list_top + static_cast<int>(i) * (card_h + card_gap) - static_cast<int>(fleet_scroll);
        if (cy + card_h < list_top || cy > list_top + list_h) continue;
        const Rectangle card = rect(inner_x, cy, draw_w, card_h);
        const bool selected = i == selected_board;
        const bool hover = in_list && CheckCollisionPointRec(mouse, card);
        roundedFill(card, 5.0F, selected ? Fade(peach, 0.08F) : hover ? Fade(hover_surface, 0.30F) : mantle);
        roundedOutline(card, 5.0F, 1.0F, selected ? Fade(peach, 0.65F) : Fade(surface, 0.70F));
        if (selected) DrawRectangle(inner_x, cy + 4, 2, card_h - 8, peach);
        if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !selected) {
            selected_board = i;
            actions.selected_changed = true;
        }

        const auto* snap = engine.latestCpu(i);
        const auto [mode_str, mode_col] = snap ? cpuModeTag(*snap) : std::pair<std::string, Color>{"INIT", overlay};
        DrawCircle(inner_x + 12, cy + 15, 3.5F, mode_col);
        const int mode_w = textWidth(mode_str, 11, true) + 12;
        clippedText(engine.boards()[i], inner_x + 22, cy + 8, draw_w - 30 - mode_w, 14,
                    selected ? peach : foreground, true);
        roundedFill(rect(inner_x + draw_w - 8 - mode_w, cy + 7, mode_w, 17), 3.0F, Fade(mode_col, 0.14F));
        text(mode_str, inner_x + draw_w - 2 - mode_w, cy + 10, 11, mode_col, true);

        if (!snap) continue;
        const std::string func = snap->symbol.empty() ? "—" : snap->symbol;
        const std::string pc_hex = cpu_detail::wordHex(snap->regs[15] & cpu_detail::thumb_mask);
        clippedText(func, inner_x + 10, cy + 29, draw_w - 108, 12, muted);
        text(pc_hex, inner_x + draw_w - 8 - textWidth(pc_hex, 11), cy + 30, 11, lavender);

        const std::string clk_mips = clockMhzText(snap->clock_hz) + "  ·  " + mipsShort(snap->mips);
        clippedText(clk_mips, inner_x + 10, cy + 46, draw_w - 20, 11, teal);

        // Execution engine mix bar
        drawMixBar(inner_x + 10, cy + 62, draw_w - 20, 4, snap->native_ratio, snap->idle_ratio, snap->interp_ratio);

        // Live per-CPU sparkline
        drawSparkline(inner_x + 10, cy + 70, draw_w - 20, 31, engine.cpuHistory(i), 48U, selected ? peach : teal);
    }
    EndScissorMode();
    scrollbar(inner_x + inner_w - 4, list_top, list_h, fleet_scroll, max_scroll, list_h, content_h);
    return actions;
}

inline void drawProfilingSubView(int x, int y, int width, int height, const FullCpuSnapshot& snap) {
    using namespace cpu_viz_detail;
    if (width < 420 || height < 120) return;
    const Color amber{249, 226, 175, 255};
    const int gap = 8;
    const int left_w = std::clamp(width / 2, 210, width - 220);
    const int right_x = x + left_w + gap;
    const int right_w = width - left_w - gap;

    // Left: cumulative execution telemetry and state identity.
    {
        const Rectangle card = rect(x, y, left_w, height);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("CPU profile", x + 10, y + 7, 16, teal);
        const std::string state_id = snap.state.profile.empty() ? snap.mcu_name : snap.state.profile;
        text(state_id, x + left_w - 10 - textWidth(state_id, 12), y + 9, 12, muted);

        // Execution mix donut gauge in the top-right of the profile card.
        const Vector2 ring_center{static_cast<float>(x + left_w - 48), static_cast<float>(y + 62)};
        const int ring_x = static_cast<int>(ring_center.x);
        const int ring_inner = 19;
        const int ring_outer = 29;
        DrawRing(ring_center, static_cast<float>(ring_inner), static_cast<float>(ring_outer), 0.0F, 360.0F, 48,
                 surface);
        const double mix_sum = snap.native_ratio + snap.idle_ratio + snap.interp_ratio;
        if (mix_sum > 0.0) {
            float angle = -90.0F;
            const auto arc = [&](const double ratio, const Color color) {
                if (ratio <= 0.0) return;
                const auto sweep = static_cast<float>(ratio / mix_sum * 360.0);
                DrawRing(ring_center, static_cast<float>(ring_inner), static_cast<float>(ring_outer), angle,
                         angle + sweep, 32, color);
                angle += sweep;
            };
            arc(snap.native_ratio, green);
            arc(snap.idle_ratio, lavender);
            arc(snap.interp_ratio, teal);
        }
        const std::string ring_pct = std::to_string(static_cast<int>(std::lround(snap.native_ratio * 100.0))) + "%";
        text("JIT", ring_x - textWidth("JIT", 9) / 2, static_cast<int>(ring_center.y) - 12, 9, muted, true);
        text(ring_pct, ring_x - textWidth(ring_pct, 13, true) / 2, static_cast<int>(ring_center.y) + 1, 13, green,
             true);

        int row = y + 34;
        const int metric_value_x = x + 88;
        const auto metric = [&](const char* label, const std::string& value, Color color) {
            text(label, x + 10, row, 12, overlay);
            clippedText(value, metric_value_x, row - 1, std::max(36, left_w - 156), 13, color, true);
            row += 22;
        };
        metric("Throughput", mipsShort(snap.mips) + "  ·  " + cpiShort(snap.cpi), teal);
        metric("Instructions", cpu_detail::grouped(snap.instructions) + "  (" +
                                   cpu_detail::grouped(snap.cycles) + " cyc)", foreground);
        metric("State", std::string(snap.state.profile.empty() ? "—" : snap.state.architecture) +
                            (snap.halted ? " · HALTED" : " · running"),
               snap.halted ? red : green);

        const int bar_x = x + 10;
        const int bar_w = left_w - 20;
        DrawLine(bar_x, row, bar_x + bar_w, row, Fade(surface, 0.55F));
        row += 8;
        caption("Execution engine mix", bar_x, row, 13, lavender);
        row += 20;
        drawMixBar(bar_x, row, bar_w, 8, snap.native_ratio, snap.idle_ratio, snap.interp_ratio);
        row += 16;
        const int n_pct = static_cast<int>(std::lround(snap.native_ratio * 100.0));
        const int i_pct = static_cast<int>(std::lround(snap.idle_ratio * 100.0));
        const int e_pct = std::max(0, 100 - n_pct - i_pct);
        clippedText("JIT " + std::to_string(n_pct) + "% · Idle " + std::to_string(i_pct) + "% · Interp " +
                        std::to_string(e_pct) + "%",
                    bar_x, row, bar_w, 12, muted);
        row += 20;
        const std::string jit_line = "blocks " + std::to_string(snap.jit.native_compilations) + "  runs " +
                                     std::to_string(snap.jit.native_executions) + "  native " +
                                     cpu_detail::grouped(snap.jit.native_instructions) + "  idle " +
                                     cpu_detail::grouped(snap.jit.folded_idle_instructions) + "  interp " +
                                     cpu_detail::grouped(snap.jit.single_generic);
        clippedText(jit_line, bar_x, row, bar_w, 12, muted);
        row += 22;
        if (row + 38 < y + height) {
            DrawLine(bar_x, row, bar_x + bar_w, row, Fade(surface, 0.55F));
            row += 8;
            caption("Recent JIT spans", bar_x, row, 13, green);
            row += 20;
            if (snap.jit_spans.empty()) {
                clippedText("No native spans yet — run or step the target.", bar_x, row, bar_w, 12, overlay);
            } else {
                const int row_h = 19;
                const int fit = std::max(0, (y + height - 10 - row) / row_h);
                const auto start = snap.jit_spans.size() > static_cast<std::size_t>(fit)
                    ? snap.jit_spans.size() - static_cast<std::size_t>(fit) : 0U;
                for (std::size_t i = start; i < snap.jit_spans.size(); ++i) {
                    const auto& span = snap.jit_spans[i];
                    const Color reason_color = span.reason == cpu::JitSpanReason::budget ? green
                        : span.reason == cpu::JitSpanReason::fallback ? peach
                        : span.reason == cpu::JitSpanReason::uncompiled ? lavender : red;
                    const std::string entry = cpu_detail::wordHex(static_cast<std::uint32_t>(span.entry_pc));
                    const std::string exit = cpu_detail::wordHex(static_cast<std::uint32_t>(span.exit_pc));
                    const std::string instr = cpu_detail::grouped(span.instructions) + "i";
                    const std::string reason(cpu::jitSpanReasonName(span.reason));
                    const int ry = row;
                    roundedFill(rect(bar_x, ry, bar_w, row_h - 2), 3.0F,
                                (i % 2U == 0U) ? Fade(base, 0.55F) : Fade(surface, 0.18F));
                    DrawRectangle(bar_x, ry + 2, 3, row_h - 6, reason_color);
                    const int pill_w = std::min(74, std::max(48, textWidth(reason, 10, true) + 14));
                    roundedFill(rect(bar_x + 8, ry + 2, pill_w, row_h - 6), 4.0F, Fade(reason_color, 0.18F));
                    text(reason, bar_x + 8 + (pill_w - textWidth(reason, 10, true)) / 2, ry + 4, 10, reason_color,
                         true);
                    // Drawn arrow shape between entry and exit PCs.
                    const int entry_x = bar_x + 8 + pill_w + 6;
                    const int arrow_w = textWidth("0x00000000", 10);
                    clippedText(entry, entry_x, ry + 4, arrow_w, 10, foreground);
                    const int line_x = entry_x + arrow_w + 4;
                    DrawLine(line_x, ry + 10, line_x + 8, ry + 10, Fade(overlay, 0.85F));
                    DrawTriangle({static_cast<float>(line_x + 10), static_cast<float>(ry + 10)},
                                 {static_cast<float>(line_x + 5), static_cast<float>(ry + 6)},
                                 {static_cast<float>(line_x + 5), static_cast<float>(ry + 14)}, Fade(overlay, 0.95F));
                    clippedText(exit, line_x + 14, ry + 4, arrow_w, 10, span.folded_idle ? lavender : foreground);
                    std::string suffix = instr;
                    if (span.folded_idle) suffix += "  idle";
                    text(suffix, bar_x + bar_w - 4 - textWidth(suffix, 10, span.folded_idle), ry + 4, 10,
                         span.folded_idle ? lavender : muted, span.folded_idle);
                    row += row_h;
                }
            }
        }
    }

    // Right: weighted PC hotspots.
    {
        const Rectangle card = rect(right_x, y, right_w, height);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        caption("PC hotspots (weighted)", right_x + 10, y + 7, 16, peach);
        const std::string total = cpu_detail::grouped(snap.profile.total_instructions) + " instr · " +
                                  std::to_string(snap.profile.unique_pcs) + " PCs";
        text(total, right_x + right_w - 10 - textWidth(total, 11), y + 9, 11, overlay);
        DrawLine(right_x + 10, y + 29, right_x + right_w - 10, y + 29, Fade(surface, 0.60F));
        if (snap.hotspots.empty()) {
            clippedText("No profile samples yet — run or step the target to collect hotspots.",
                        right_x + 10, y + 40, right_w - 20, 12, overlay);
            return;
        }
        const int list_top = y + 36;
        const int row_h = 34;
        const int max_rows = std::max(1, static_cast<int>(height - 44) / row_h);
        const std::uint64_t top_weight = snap.hotspots.front().instructions;
        const int rows = std::min<int>(static_cast<int>(snap.hotspots.size()), max_rows);
        for (int i = 0; i < rows; ++i) {
            const auto& hotspot = snap.hotspots[static_cast<std::size_t>(i)];
            const Color tier = i == 0 ? peach : i == 1 ? amber : i == 2 ? lavender : teal;
            const int ry = list_top + i * row_h;
            roundedFill(rect(right_x + 8, ry, right_w - 16, row_h - 3), 4.0F,
                        (i % 2 == 0) ? Fade(base, 0.60F) : Fade(surface, 0.18F));
            const int badge_x = right_x + 22;
            const int badge_y = ry + row_h / 2 - 1;
            DrawCircle(badge_x, badge_y, 9.0F, Fade(tier, 0.24F));
            const std::string rank = std::to_string(i + 1);
            text(rank, badge_x - textWidth(rank, 11, true) / 2, badge_y - 6, 11, tier, true);
            const std::string pc_hex = cpu_detail::wordHex(static_cast<std::uint32_t>(hotspot.pc));
            const std::string symbol = hotspot.symbol.empty() ? "—" : hotspot.symbol;
            clippedText(symbol, right_x + 38, ry + 1, std::max(40, right_w - 164), 13, tier, true);
            text(pc_hex, right_x + 38, ry + 15, 11, lavender);
            const double pct = snap.profile.total_instructions == 0U
                ? 0.0
                : 100.0 * static_cast<double>(hotspot.instructions) /
                    static_cast<double>(snap.profile.total_instructions);
            char pct_text[24];
            std::snprintf(pct_text, sizeof(pct_text), "%.1f%%", pct);
            const std::string pct_str = pct_text;
            const std::string count_text = cpu_detail::grouped(hotspot.instructions);
            const int pct_w = std::max(44, textWidth(pct_str, 11, true) + 12);
            roundedFill(rect(right_x + right_w - 12 - pct_w, ry + 5, pct_w, 17), 3.5F, Fade(tier, 0.16F));
            text(pct_str, right_x + right_w - 12 - pct_w / 2 - textWidth(pct_str, 11, true) / 2, ry + 8, 11, tier,
                 true);
            text(count_text, right_x + right_w - 16 - pct_w - textWidth(count_text, 10),
                 ry + 15, 10, muted);
            const int bar_x = right_x + 38;
            const int bar_w = std::max(10, right_w - 56);
            roundedFill(rect(bar_x, ry + 27, bar_w, 5), 2.5F, surface);
            const auto fill = top_weight == 0U ? 0
                : std::max(2, static_cast<int>(static_cast<double>(hotspot.instructions) /
                                               static_cast<double>(top_weight) * static_cast<double>(bar_w)));
            roundedFill(rect(bar_x, ry + 27, fill, 5), 2.5F, tier);
            DrawCircle(bar_x + fill - 2, ry + 29, 3.0F, Fade(tier, 0.95F));
        }
    }
}

/** @brief Draws the full CPU internals workspace with Overview, Pipeline & Code, Exceptions & FPU, and Profiling sub-views. */
inline bool drawCpuVizWorkspace(int x, int width, int height, const SimEngine& engine, std::size_t board_index,
                                CpuVizState& state, bool nav_keys) {
    using namespace cpu_viz_detail;
    const auto& history = engine.cpuHistory(board_index);
    const int right = x + width;
    const std::string board_name = board_index < engine.boards().size() ? engine.boards()[board_index] : "No CPU";
    const auto* latest = history.empty() ? nullptr : &history.back();

    // Top bar: CPU identity + sub-view segmented switcher + Hold/Step timeline controls
    const int title_w = textWidth(board_name, 15, true);
    text(board_name, x + 4, 101, 15, peach, true);

    const bool ready = !history.empty();
    auto index = ready ? std::min(state.held_sample.value_or(history.size() - 1U), history.size() - 1U) : 0U;

    const bool toggle_hold =
        button(right - 74, 96, 74, state.held_sample ? "Latest" : "Hold", ready, peach,
               state.held_sample ? ButtonStyle::selected : ButtonStyle::quiet, 26) ||
        (ready && nav_keys && IsKeyPressed(KEY_H));
    if (toggle_hold) {
        if (state.held_sample) state.held_sample.reset();
        else state.held_sample = history.size() - 1U;
    }

    if (button(right - 134, 96, 56, "Copy", ready, muted, ButtonStyle::quiet, 26) && ready) {
        const auto& s = history[index];
        std::string out = board_name + "  " + s.mcu_name + "  " + clockMhzText(s.clock_hz) + "\n"
            + cpu::formatCpuState(s.state);
        if (!s.symbol.empty()) out += "symbol: " + s.symbol + "\n";
        SetClipboardText(out.c_str());
        return true;
    }

    if (ready && (nav_keys && index > 0U && keyPressed(KEY_LEFT))) state.held_sample = --index;
    if (ready && (nav_keys && index + 1U < history.size() && keyPressed(KEY_RIGHT))) state.held_sample = ++index;

    // Sub-view switcher
    constexpr std::array<const char*, 4> subviews{"Overview", "Pipeline & Code", "Exceptions & FPU", "Profiling"};
    const int seg_w = std::min(430, std::max(260, width - title_w - 210));
    const int seg_x = right - 142 - seg_w;
    std::size_t sv = static_cast<std::size_t>(state.subview);
    if (seg_x > x + title_w + 16 && segmented(seg_x, 95, seg_w, subviews, sv, peach, 28)) {
        state.subview = static_cast<CpuSubView>(sv);
    }

    // MCU / clock subtitle if room permits
    if (latest != nullptr && seg_x > x + title_w + 110) {
        const std::string meta = latest->mcu_name + " · " + clockMhzText(latest->clock_hz);
        clippedText(meta, x + title_w + 14, 103, seg_x - (x + title_w + 22), 12, muted);
    }

    if (!ready) {
        clippedText("Waiting for first CPU sample", x + 8, 152, width - 16, 14, muted);
        return false;
    }

    // Bottom 128-sample timeline scrubber
    std::array<std::uint64_t, 128> times{};
    std::array<unsigned, 128> changes{};
    const std::size_t count = std::min<std::size_t>(history.size(), 128U);
    for (std::size_t i = 0U; i < count; ++i) {
        times[i] = history[i].time_ns;
        changes[i] = history[i].changes;
    }
    if (const auto scrub = drawSampleStrip(x, height - 84, width, std::span(times).first(count),
                                           std::span(changes).first(count), index, state.scrubbing)) {
        index = *scrub;
        state.held_sample = index;
    }

    const auto& snap = history[index];
    const auto* prev = index > 0U ? &history[index - 1U] : nullptr;

    const int body_y = 130;
    const int body_h = height - 84 - body_y - 6;
    if (body_h < 120) return false;

    switch (state.subview) {
    case CpuSubView::overview:
        drawOverviewSubView(x, body_y, width, body_h, history, snap, prev);
        break;
    case CpuSubView::pipeline:
        drawPipelineSubView(x, body_y, width, body_h, snap, prev);
        break;
    case CpuSubView::exceptions_fpu:
        drawExceptionsFpuSubView(x, body_y, width, body_h, snap, prev, state.nvic_scroll);
        break;
    case CpuSubView::profiling:
        drawProfilingSubView(x, body_y, width, body_h, snap);
        break;
    }
    return false;
}

} // namespace fil::gui::ui
