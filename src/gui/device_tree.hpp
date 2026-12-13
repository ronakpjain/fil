#pragma once

// Searchable Cortex-M core and peripheral device tree for the Inspect workspace.

#include "widgets.hpp"

#include "cli/peripheral_catalog.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fil::gui::ui {

namespace device_tree_detail {

inline char lowerAscii(char value) {
    return value >= 'A' && value <= 'Z' ? static_cast<char>(value - 'A' + 'a') : value;
}

// ASCII case-folded substring match; an empty query matches everything. The
// trace search folds the same way; kept local so the tree stays independent of
// that view.
inline bool contains(std::string_view text, std::string_view query) {
    return !std::ranges::search(text, query, [](char lhs, char rhs) {
                return lowerAscii(lhs) == lowerAscii(rhs);
            }).empty();
}

// Drops the spaces and tabs users leave around a query.
inline std::string_view trimmed(std::string_view value) {
    const auto first = value.find_first_not_of(" \t");
    if (first == std::string_view::npos) return {};
    return value.substr(first, value.find_last_not_of(" \t") - first + 1U);
}

// Instance-to-family rule for the tree headings. Catalog entries are instances
// (GPIOA..GPIOG, I2C1..I2C4), and stripping digits alone would split GPIOA from
// GPIOB and reduce I2C1 to "I". These prefixes name the modeled families;
// anything else falls back to its trailing digits stripped, so a future TIM1 /
// TIM8 pair still shares one heading.
inline constexpr std::array<std::string_view, 12> familyPrefixes{"GPIO", "USART", "SPI", "I2C",    "ADC",  "FDCAN",
                                                                 "RCC",  "FLASH", "CRC", "SYSCFG", "EXTI", "HRTIM"};

inline std::string_view familyOf(std::string_view instance) {
    for (const auto prefix : familyPrefixes) {
        if (instance.starts_with(prefix)) return prefix;
    }
    const auto base = instance.substr(0U, instance.find_last_not_of("0123456789") + 1U);
    return base.empty() ? instance : base;
}

// ARMv7-M core registers in register-file order. Names only: the core view owns
// the values; the tree navigates and matches them.
inline constexpr std::array<std::string_view, 17> coreRegisterNames{
    "R0",  "R1", "R2", "R3", "R4",   "R5",  "R6",  "R7",      "R8",      "R9",      "R10",      "R11",
    "R12", "SP", "LR", "PC", "xPSR"};

// Nine-pixel chevron from two strokes: the corner glyphs are not in the loaded
// font ranges, and two lines stay crisp at this size.
inline void chevron(int x, int y, bool open, Color color) {
    const auto stroke = [color](float x1, float y1, float x2, float y2) {
        DrawLineEx({x1, y1}, {x2, y2}, 1.4F, color);
    };
    stroke(static_cast<float>(x), static_cast<float>(y), static_cast<float>(x + 4), static_cast<float>(y + 4));
    if (open) {
        stroke(static_cast<float>(x + 8), static_cast<float>(y), static_cast<float>(x + 4), static_cast<float>(y + 4));
    } else {
        stroke(static_cast<float>(x), static_cast<float>(y + 8), static_cast<float>(x + 4), static_cast<float>(y + 4));
    }
}

} // namespace device_tree_detail

struct DeviceTree {
    // Owned by the tree so a caller can preset a filter; edits land here live.
    std::string query;
    std::optional<std::size_t> picked_register;

    // Draws inside x..x+width: search well, count strip, scrolling tree. Returns
    // true when a core row or a peripheral row was picked, with cpu/device set.
    bool draw(int x, int y, int width, int height, TextFocus& focus, bool& cpu, std::size_t& device,
              const auto& readValue, std::optional<std::size_t> active_register = std::nullopt) {
        picked_register.reset();
        if (width < 120 || height < 96) return false;
        prepare();
        const auto& catalog = fil::cli::detail::peripheralCatalog;

        textEntry(x, y + 6, width, TextField::device_search, focus, query, 64U,
                  "Search devices or registers", false, true);
        if (query != last_query_) {
            last_query_ = query;
            scroll_ = 0;
        }
        const std::string_view filter = device_tree_detail::trimmed(query);
        const bool searching = !filter.empty();

        // Geometry before the reveal below, which needs the visible list height.
        constexpr int list_gap = 60;
        constexpr int list_foot = 6;
        const int list_top = y + list_gap;
        const int list_bottom = y + height - list_foot;
        const int view = list_bottom - list_top;

        const bool retarget = !shown_ || cpu != last_cpu_ || device != last_device_;
        if (retarget) {
            cpu_open_ = cpu;
            if (!cpu) {
                family_open_[family_of_[device]] = 1;
                device_open_[device] = 1;
            }
        }
        collect(filter);
        if (retarget) {
            shown_ = true;
            last_cpu_ = cpu;
            last_device_ = device;
        }

        const Vector2 mouse = GetMousePosition();
        const Rectangle list_bounds = rect(x, list_top, width, view);
        const bool inside = CheckCollisionPointRec(mouse, list_bounds);
        if (inside) {
            const float wheel = GetMouseWheelMove();
            if (wheel != 0.0F) scroll_ -= static_cast<int>(wheel * 63.0F);
        }
        if (retarget) scrollToCurrent(cpu, device, view);
        scroll_ = std::clamp(scroll_, 0, std::max(0, content_height_ - view));

        caption("Devices", x + 2, y + 38, 16, muted);
        const std::string total = std::to_string(catalog.size());
        const std::string summary = searching ? std::to_string(visible_devices_) + " / " + total : total;
        const int summary_width = textWidth(summary, 11, true);
        clippedText(summary, x + width - 4 - summary_width, y + 41, summary_width + 2, 11, searching ? peach : overlay,
                    true);
        DrawLine(x, y + 56, x + width, y + 56, Fade(surface, 0.55F));

        bool picked = false;
        if (rows_.empty()) {
            clippedText(searching ? "No matching devices" : "No devices in this catalog", x + 4, list_top + 8,
                        width - 8, 12, overlay);
        } else {
            BeginScissorMode(x, list_top, width, view);
            int row_y = list_top - scroll_;
            for (const auto& row : rows_) {
                const int row_height = rowHeight(row.kind);
                if (row_y + row_height > list_top && row_y < list_bottom) {
                    const bool selected = isCurrent(row, cpu, device);
                    const bool owner = ownsCurrent(row, cpu, device);
                    const bool active_leaf =
                        selected && row.kind == RowKind::device_register && active_register && *active_register == row.count;
                    const bool hover = inside && CheckCollisionPointRec(mouse, rect(x, row_y, width, row_height));
                    drawRow(x, width, row_y, row, selected, owner, active_leaf, hover);
                    if (selected && !picked &&
                        (row.kind == RowKind::core_register || row.kind == RowKind::device_register)) {
                        const auto value = readValue(row.count);
                        if (value.size() > 2U && value[0] == '0' && value[1] == 'x') {
                            const int total_w = textWidth(value, 13);
                            const int vx = x + width - 10 - total_w;
                            const int vy = row_y + (row_height - 13) / 2;
                            text("0x", vx, vy, 13, overlay);
                            text(value.substr(2), vx + textWidth("0x", 13), vy, 13,
                                 active_leaf ? peach : foreground, active_leaf);
                        } else if (!value.empty()) {
                            text(value, x + width - 10 - textWidth(value, 13), row_y + (row_height - 13) / 2, 13,
                                 active_leaf ? peach : foreground, active_leaf);
                        }
                    }
                    if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        const float click_x = mouse.x;
                        switch (row.kind) {
                        case RowKind::family:
                            if (row.expandable) family_open_[row.index] ^= 1U;
                            break;
                        case RowKind::core:
                            if (row.expandable && click_x >= static_cast<float>(x + 4) &&
                                click_x < static_cast<float>(x + 28)) {
                                cpu_open_ ^= 1U;
                            } else {
                                cpu = true;
                                picked = true;
                            }
                            break;
                        case RowKind::core_register:
                            cpu = true;
                            picked = true;
                            break;
                        case RowKind::device:
                            if (row.expandable && click_x >= static_cast<float>(x + 16) &&
                                click_x < static_cast<float>(x + 40)) {
                                device_open_[row.index] ^= 1U;
                            } else {
                                cpu = false;
                                device = row.index;
                                picked = true;
                            }
                            break;
                        case RowKind::device_register:
                            cpu = false;
                            device = row.index;
                            picked_register = row.count;
                            picked = true;
                            break;
                        }
                    }
                }
                row_y += row_height;
            }
            EndScissorMode();
            scrollbar(x + width - 3, list_top, view, static_cast<float>(scroll_),
                      static_cast<float>(std::max(0, content_height_ - view)), view, content_height_);
        }

        // A pick already sits in view; keep the caller's target in sync so the
        // next frame does not scroll away from it.
        if (picked) {
            if (!cpu) {
                family_open_[family_of_[device]] = 1;
                device_open_[device] = 1;
            }
            cpu_open_ = cpu;
        }
        return picked;
    }

private:
    enum class RowKind : std::uint8_t {
        core,
        core_register,
        family,
        device,
        device_register
    };

    struct Row {
        RowKind kind{RowKind::device};
        std::string_view label;
        std::size_t index{0U};
        std::size_t count{0U};
        bool open{false};
        bool expandable{false};
    };

    struct Match {
        bool visible{true};
        std::size_t matched{0U};
    };

    // Families fold the catalog instances: GPIOA..GPIOG into GPIO, ADC1..ADC5
    // into ADC, and single instances like RCC into a heading of their own.
    void prepare() {
        const auto& catalog = fil::cli::detail::peripheralCatalog;
        device_open_.resize(catalog.size(), 0U);
        if (family_of_.size() == catalog.size()) return;
        family_of_.assign(catalog.size(), 0U);
        family_names_.clear();
        family_open_.clear();
        for (std::size_t index = 0U; index < catalog.size(); ++index) {
            const auto family = device_tree_detail::familyOf(catalog[index].name);
            auto found = std::find(family_names_.begin(), family_names_.end(), family);
            if (found == family_names_.end()) {
                family_names_.push_back(family);
                found = family_names_.end() - 1;
            }
            family_of_[index] = static_cast<std::size_t>(found - family_names_.begin());
        }
        family_open_.assign(family_names_.size(), 0U);
        scroll_ = 0;
    }

    void collect(std::string_view filter) {
        const auto& catalog = fil::cli::detail::peripheralCatalog;
        const bool searching = !filter.empty();
        rows_.clear();
        content_height_ = 0;
        visible_devices_ = 0U;

        // Core section: searchable by core name or register, folded open while
        // it has something to show.
        bool core_visible = !searching || device_tree_detail::contains("Cortex-M4", filter);
        std::size_t core_matched = 0U;
        if (searching) {
            for (const auto name : device_tree_detail::coreRegisterNames) {
                core_matched += device_tree_detail::contains(name, filter) ? 1U : 0U;
            }
            core_visible = core_visible || core_matched != 0U;
        }
        if (core_visible) {
            const std::size_t count = searching ? core_matched : device_tree_detail::coreRegisterNames.size();
            const bool open = searching ? core_matched != 0U : cpu_open_ != 0U;
            rows_.push_back({RowKind::core, "Cortex-M4", 0U, count, open, !searching});
            if (open) {
                const auto& names = device_tree_detail::coreRegisterNames;
                for (std::size_t i = 0; i < names.size(); ++i) {
                    const auto name = names[i];
                    if (searching && !device_tree_detail::contains(name, filter)) continue;
                    rows_.push_back({RowKind::core_register, name, 0U, i, false, false});
                }
            }
        }

        // One matching pass per frame; the family counts and the row build reuse
        // it instead of rescanning register names per family.
        matches_.resize(catalog.size());
        for (std::size_t index = 0U; index < catalog.size(); ++index) {
            const auto& entry = catalog[index];
            Match& match = matches_[index];
            match = {};
            if (searching) {
                match.visible = device_tree_detail::contains(entry.name, filter);
                for (const auto& reg : entry.registers) {
                    match.matched += device_tree_detail::contains(reg.name, filter) ? 1U : 0U;
                }
                match.visible = match.visible || match.matched != 0U;
            }
        }

        for (std::size_t family = 0U; family < family_names_.size(); ++family) {
            std::size_t visible = 0U;
            for (std::size_t index = 0U; index < catalog.size(); ++index) {
                if (family_of_[index] == family && matches_[index].visible) ++visible;
            }
            if (visible == 0U) continue;
            // Matching ignores collapse: hits stay visible and ungrouped rows
            // keep their remembered state for when the query clears.
            const bool open = searching || family_open_[family] != 0U;
            rows_.push_back({RowKind::family, family_names_[family], family, visible, open, !searching});
            visible_devices_ += visible;
            if (!open) continue;
            for (std::size_t index = 0U; index < catalog.size(); ++index) {
                if (family_of_[index] != family || !matches_[index].visible) continue;
                const auto& entry = catalog[index];
                const std::size_t count = searching ? matches_[index].matched : entry.registers.size();
                const bool list_registers = searching ? matches_[index].matched != 0U : device_open_[index] != 0U;
                rows_.push_back({RowKind::device, entry.name, index, count, list_registers,
                                 !searching && !entry.registers.empty()});
                if (!list_registers) continue;
                for (std::size_t i = 0; i < entry.registers.size(); ++i) {
                    const auto& reg = entry.registers[i];
                    if (searching && !device_tree_detail::contains(reg.name, filter)) continue;
                    rows_.push_back({RowKind::device_register, reg.name, index, i, false, false});
                }
            }
        }

        for (const auto& row : rows_) content_height_ += rowHeight(row.kind);
    }

    static int rowHeight(RowKind kind) {
        switch (kind) {
        case RowKind::family: return 23;
        case RowKind::core: return 24;
        case RowKind::device: return 21;
        case RowKind::core_register:
        case RowKind::device_register: return 20;
        }
        return 21;
    }

    static bool isCurrent(const Row& row, bool cpu, std::size_t device) {
        switch (row.kind) {
        case RowKind::core:
        case RowKind::core_register: return cpu;
        case RowKind::family: return false;
        case RowKind::device:
        case RowKind::device_register: return !cpu && row.index == device;
        }
        return false;
    }

    // A collapsed family holding the live device keeps a faint peach count so the
    // highlight stays visible while the family is folded.
    bool ownsCurrent(const Row& row, bool cpu, std::size_t device) const {
        return row.kind == RowKind::family && !cpu && device < family_of_.size() && family_of_[device] == row.index;
    }

    void scrollToCurrent(bool cpu, std::size_t device, int view) {
        int top = 0;
        for (const auto& row : rows_) {
            const int row_height = rowHeight(row.kind);
            if (isCurrent(row, cpu, device)) {
                if (top < scroll_)
                    scroll_ = top;
                else if (top + row_height > scroll_ + view)
                    scroll_ = top + row_height - view;
                return;
            }
            top += row_height;
        }
    }

    void drawRow(int x, int width, int row_y, const Row& row, bool selected, bool owner, bool active_leaf,
                 bool hover) const {
        const int row_height = rowHeight(row.kind);
        const bool leaf = row.kind == RowKind::core_register || row.kind == RowKind::device_register;
        const bool marked = selected && !leaf;
        const int row_w = width - 6;
        if (hover) {
            roundedFill(rect(x, row_y + 1, row_w, row_height - 2), 4.0F, Fade(hover_surface, 0.30F));
        }
        if (marked) {
            roundedFill(rect(x, row_y + 1, row_w, row_height - 2), 4.0F, Fade(peach, 0.10F));
            roundedFill(rect(x, row_y + (row_height - 12) / 2, 2, 12), 1.0F, peach);
        } else if (active_leaf) {
            roundedFill(rect(x + 20, row_y + 1, row_w - 20, row_height - 2), 4.0F, Fade(surface, 0.75F));
        }

        const Color chevron_ink = hover ? foreground : overlay;
        switch (row.kind) {
        case RowKind::family:
            if (row.expandable) {
                device_tree_detail::chevron(x + 8, row_y + (row_height - 9) / 2, row.open, chevron_ink);
            }
            clippedText(std::string(row.label), x + 26, row_y + (row_height - 14) / 2, width - 70, 14,
                        hover || owner ? foreground : muted, true);
            if (row.count != 0U) {
                const std::string count = std::to_string(row.count);
                const int count_width = textWidth(count, 10, true);
                clippedText(count, x + width - 10 - count_width, row_y + (row_height - 10) / 2, count_width + 2, 10,
                            owner ? peach : overlay, true);
            }
            break;
        case RowKind::core:
            if (row.expandable) {
                device_tree_detail::chevron(x + 8, row_y + (row_height - 9) / 2, row.open, chevron_ink);
            }
            clippedText(std::string(row.label), x + 26, row_y + (row_height - 14) / 2, width - 70, 14,
                        selected ? peach : foreground, true);
            if (row.count != 0U) {
                const std::string count = std::to_string(row.count);
                const int count_width = textWidth(count, 10, true);
                clippedText(count, x + width - 10 - count_width, row_y + (row_height - 10) / 2, count_width + 2, 10,
                            selected ? peach : overlay, true);
            }
            break;
        case RowKind::device:
            if (row.expandable) {
                device_tree_detail::chevron(x + 20, row_y + (row_height - 9) / 2, row.open, chevron_ink);
            }
            clippedText(std::string(row.label), x + 38, row_y + (row_height - 14) / 2, width - 82, 14,
                        selected ? peach : foreground);
            if (row.count != 0U) {
                const std::string count = std::to_string(row.count);
                const int count_width = textWidth(count, 10);
                clippedText(count, x + width - 10 - count_width, row_y + (row_height - 10) / 2, count_width + 2, 10,
                            selected ? peach : overlay);
            }
            break;
        case RowKind::core_register:
        case RowKind::device_register:
            clippedText(std::string(row.label), x + 48, row_y + (row_height - 13) / 2, width - 150, 13,
                        active_leaf ? peach : selected ? foreground : muted, active_leaf);
            break;
        }
    }

    std::vector<std::string_view> family_names_;
    std::vector<std::size_t> family_of_;
    std::vector<std::uint8_t> family_open_;
    std::vector<std::uint8_t> device_open_;
    std::vector<Match> matches_;
    std::vector<Row> rows_;
    std::string last_query_;
    bool cpu_open_{true};
    bool last_cpu_{true};
    std::size_t last_device_{0U};
    bool shown_{false};
    int scroll_{0};
    int content_height_{0};
    std::size_t visible_devices_{0U};
};

} // namespace fil::gui::ui
