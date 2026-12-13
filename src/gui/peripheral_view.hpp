#pragma once

// Peripheral register table with 32-bit map and bit-level inspector.

#include "widgets.hpp"

#include "cli/peripheral_catalog.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace fil::gui::ui {
namespace peripheral_detail {

inline constexpr char hex_digits[] = "0123456789ABCDEF";

// Fixed-width uppercase hexadecimal with a 0x prefix. Registers read as
// 0x00000083 and offsets as 0x001C, matching the reference-manual style.
inline std::string hexWord(std::uint32_t value, int digits) {
    std::string formatted(static_cast<std::size_t>(digits) + 2U, '0');
    formatted[0U] = '0';
    formatted[1U] = 'x';
    for (int index = digits - 1; index >= 0; --index) {
        formatted[static_cast<std::size_t>(index) + 2U] = hex_digits[value & 0xFU];
        value >>= 4U;
    }
    return formatted;
}

// Four digits cover the STM32 peripheral window; wider aliases still print
// every significant digit.
inline int offsetDigits(std::uint32_t offset) {
    int digits = 4;
    while (digits < 8 && (offset >> (digits * 4)) != 0U) ++digits;
    return digits;
}

// "3, 7-9": ascending bit numbers with consecutive runs collapsed.
inline std::string changedBitList(std::uint32_t changed) {
    std::string list;
    for (int bit = 0; bit < 32; ++bit) {
        if ((changed & (1U << bit)) == 0U) continue;
        int last = bit;
        while (last + 1 < 32 && (changed & (1U << (last + 1))) != 0U) ++last;
        if (!list.empty()) list += ", ";
        list += std::to_string(bit);
        if (last > bit) {
            list += '-';
            list += std::to_string(last);
        }
        bit = last;
    }
    return list;
}

} // namespace peripheral_detail

// values and previous are indexed in register order. previous may be empty, and
// either snapshot may lag the catalog; unknown rows read as dashes and have no
// change highlights. scroll and selected persist across frames for the caller.
inline bool drawPeripheralView(int x, int y, int width, int height, const fil::cli::detail::PeripheralInfo& device,
                               std::span<const std::uint32_t> values, std::span<const std::uint32_t> previous,
                               float& scroll, std::size_t& selected, bool keyboard_nav = false) {
    if (width <= 0 || height <= 0) return false;
    panel(x, y, width, height);
    paneHeader(x, y, width, "Peripheral registers", lavender);

    const auto count = static_cast<int>(device.registers.size());
    const int middle = y + 41 + (height - 41) / 2;
    if (count == 0) {
        selected = 0U;
        const std::string message = "No registers described for this peripheral";
        text(message, x + (width - textWidth(message, 13)) / 2, middle - 7, 13, overlay);
        return false;
    }
    if (width < 480 || height < 360) {
        text("Widen this pane to inspect registers", x + 16, y + 48, 13, overlay);
        return false;
    }
    if (selected >= device.registers.size()) selected = 0U;

    const int left = x + 14;
    const int right = x + width - 14;
    const int header_y = y + 46;
    const int first_row = y + 70;
    constexpr int row_height = 27;
    const int inspector_height = std::clamp(height / 4, 120, 150);
    const int inspector_top = y + height - inspector_height;
    const int table_bottom = inspector_top - 8;
    const int rows = std::max(0, (table_bottom - first_row) / row_height);
    const int maximum_scroll = rows > 0 ? std::max(0, count - rows) : 0;
    if (keyboard_nav && count > 0) {
        bool moved = false;
        if (keyPressed(KEY_UP) && selected > 0U) { --selected; moved = true; }
        if (keyPressed(KEY_DOWN) && selected + 1U < device.registers.size()) { ++selected; moved = true; }
        if (moved && rows > 0) {
            const float target = static_cast<float>(selected);
            if (target < scroll) scroll = target;
            else if (target >= scroll + static_cast<float>(rows)) scroll = target - static_cast<float>(rows - 1);
        }
    }
    scroll = std::clamp(scroll, 0.0F, static_cast<float>(maximum_scroll));

    // Columns from the right: a 32-bit map, the value, the offset, and all the
    // remaining width for register names. Three 2 px gutters separate bit bytes.
    constexpr int lane_gap = 5;
    const int lane_width = std::clamp((right - left) / 2, 160, 530);
    const int lane_cell = std::max(1, (lane_width - 3 * lane_gap) / 32);
    const int lane_used = lane_cell * 32 + 3 * lane_gap;
    const int lane_x = right - lane_used;
    constexpr int value_width = 88;
    const int value_x = lane_x - 20 - value_width;
    const int offset_x = value_x - 80;
    const int name_x = left + 10;
    const int digit_width = textWidth("0", 15);

    caption("Register", name_x, header_y, 16, muted);
    caption("Offset", offset_x, header_y, 16, muted);
    caption("Value", value_x, header_y, 16, muted);
    for (int byte = 0; byte < 4; ++byte) {
        const auto bits = std::to_string(31 - byte * 8) + "–" + std::to_string(24 - byte * 8);
        caption(bits.c_str(), lane_x + byte * (lane_cell * 8 + lane_gap), header_y, 15, muted);
    }
    DrawLine(left, header_y + 19, right, header_y + 19, surface);

    const auto mouse = GetMousePosition();
    const auto table = rect(left, first_row, right - left, std::max(0, table_bottom - first_row));
    if (CheckCollisionPointRec(mouse, table)) {
        scroll = std::clamp(scroll - GetMouseWheelMove() * 3.0F, 0.0F, static_cast<float>(maximum_scroll));
    }
    const int scroll_rows = static_cast<int>(scroll);

    for (int line = 0; line < rows; ++line) {
        const int index = line + scroll_rows;
        if (index >= count) break;
        const auto slot = static_cast<std::size_t>(index);
        const auto& reg = device.registers[slot];
        const int row_y = first_row + line * row_height;
        const auto bounds = rect(left, row_y, right - left, row_height - 1);
        const bool hovered = CheckCollisionPointRec(mouse, bounds);
        const bool is_selected = slot == selected;

        if (hovered || is_selected) {
            DrawRectangleRec(bounds, surface);
        } else if ((index & 1) != 0) {
            DrawRectangleRec(bounds, mantle);
        }
        if (is_selected) DrawRectangle(left, row_y, 2, row_height - 1, peach);

        const bool known = slot < values.size();
        const std::uint32_t value = known ? values[slot] : 0U;
        const std::uint32_t changed = known && slot < previous.size() ? value ^ previous[slot] : 0U;

        clippedText(std::string(reg.name), name_x, row_y + 6, offset_x - name_x - 8, 15,
                    is_selected ? peach : foreground, is_selected);

        text(peripheral_detail::hexWord(reg.offset, peripheral_detail::offsetDigits(reg.offset)), offset_x, row_y + 6,
             14, muted);

        int digit_x = value_x;
        text("0x", digit_x, row_y + 6, 15, overlay);
        digit_x += textWidth("0x", 15);
        for (int nibble = 7; nibble >= 0; --nibble) {
            const auto shift = static_cast<unsigned>(nibble) * 4U;
            const bool hot = changed != 0U && ((changed >> shift) & 0xFU) != 0U;
            const char digit = known ? peripheral_detail::hex_digits[(value >> shift) & 0xFU] : '-';
            text(std::string(1U, digit), digit_x, row_y + 6, 15, !known ? overlay : hot ? peach : foreground, hot);
            digit_x += digit_width;
        }

        // Bit 31 sits at the left edge; one cell per bit with a wider gutter
        // between bytes. Set bits are lavender, changed bits peach.
        for (int bit = 31; bit >= 0; --bit) {
            const int cell = 31 - bit;
            const int cell_x = lane_x + cell * lane_cell + (cell / 8) * lane_gap;
            const bool set = known && ((value >> bit) & 1U) != 0U;
            const bool hot = changed != 0U && ((changed >> bit) & 1U) != 0U;
            Color bar = is_selected || hovered ? mantle : Fade(surface, 0.65F);
            if (!known)
                bar = Fade(surface, 0.35F);
            else if (hot)
                bar = peach;
            else if (set)
                bar = Fade(lavender, 0.55F);
            DrawRectangle(cell_x, row_y + 8, std::max(1, lane_cell - 2), 10, bar);
        }

        if (hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) selected = slot;
    }

    if (count > rows && rows > 0) {
        const int track_x = x + width - 8;
        const int track_height = rows * row_height - 2;
        DrawRectangle(track_x, first_row, 3, track_height, Fade(surface, 0.55F));
        const int thumb_height = std::max(18, track_height * rows / count);
        const int travel = track_height - thumb_height;
        const float fraction = scroll / static_cast<float>(maximum_scroll);
        const int thumb_y = first_row + static_cast<int>(fraction * static_cast<float>(travel));
        roundedFill(rect(track_x, thumb_y, 3, thumb_height), 1.5F, Fade(lavender, 0.6F));
    }

    DrawLine(left, inspector_top, right, inspector_top, surface);

    const auto& reg = device.registers[selected];
    const bool known = selected < values.size();
    const std::uint32_t value = known ? values[selected] : 0U;
    const std::uint32_t changed = known && selected < previous.size() ? value ^ previous[selected] : 0U;
    const std::string name(reg.name);
    const int title_y = inspector_top + 12;
    constexpr int copy_width = 74;
    const int name_span = std::max(0, std::min(textWidth(name, 15, true), right - left - 240));
    clippedText(name, left, title_y, name_span, 15, peach, true);
    text(peripheral_detail::hexWord(reg.offset, peripheral_detail::offsetDigits(reg.offset)), left + name_span + 12,
         title_y + 1, 12, overlay);

    const int grid_top = inspector_top + 56;
    constexpr int cell_height = 22;
    const int cell_width = (right - left) / 16;
    const int grid_width = cell_width * 16;
    const int grid_x = left + (right - left - grid_width) / 2;
    int hovered_bit = -1;
    for (int row = 0; row < 2; ++row) {
        for (int column = 0; column < 16; ++column) {
            const int cell_x = grid_x + column * cell_width;
            const int cell_y = grid_top + row * (cell_height + 4);
            if (CheckCollisionPointRec(mouse, rect(cell_x, cell_y, cell_width - 2, cell_height))) {
                hovered_bit = row == 0 ? 31 - column : 15 - column;
            }
        }
    }

    std::string meta;
    Color meta_color = muted;
    if (hovered_bit >= 0) {
        const std::uint32_t mask = std::uint32_t{1U} << static_cast<unsigned>(hovered_bit);
        const bool bit_set = known && (value & mask) != 0U;
        const bool bit_hot = changed != 0U && (changed & mask) != 0U;
        meta = "bit " + std::to_string(hovered_bit) + "    mask " + peripheral_detail::hexWord(mask, 8) + "    value " +
               (!known ? "—" : bit_set ? "1" : "0");
        if (bit_hot) meta += std::string("  (was ") + (bit_set ? "0)" : "1)");
        meta_color = bit_hot ? peach : bit_set ? lavender : foreground;
    } else {
        meta = "value " + (known ? peripheral_detail::hexWord(value, 8) : std::string("—"));
        if (selected < previous.size()) meta += "    previous " + peripheral_detail::hexWord(previous[selected], 8);
        if (changed != 0U) {
            meta += "    changed " + peripheral_detail::changedBitList(changed);
        } else if (known && selected < previous.size()) {
            meta += "    unchanged";
        }
    }
    clippedText(meta, left, title_y + 22, right - left - copy_width - 18, 12, meta_color);

    bool copied = false;
    if (button(right - copy_width, inspector_top + 8, copy_width, "Copy", true, muted, ButtonStyle::quiet)) {
        std::string summary(device.name);
        if (!summary.empty()) summary += '.';
        summary += name;
        summary += "  offset " + peripheral_detail::hexWord(reg.offset, peripheral_detail::offsetDigits(reg.offset));
        summary += "  value " + (known ? peripheral_detail::hexWord(value, 8) : std::string("unknown"));
        if (selected < previous.size()) {
            summary += "\nprevious " + peripheral_detail::hexWord(previous[selected], 8);
        }
        summary += "\nchanged bits: " + (changed != 0U ? peripheral_detail::changedBitList(changed) : "none");
        SetClipboardText(summary.c_str());
        copied = true;
    }

    // Two rows of sixteen bit cells, MSB first.
    for (int row = 0; row < 2; ++row) {
        for (int column = 0; column < 16; ++column) {
            const int bit = row == 0 ? 31 - column : 15 - column;
            const int cell_x = grid_x + column * cell_width;
            const int cell_y = grid_top + row * (cell_height + 4);
            const auto cell = rect(cell_x, cell_y, cell_width - 2, cell_height);
            const bool set = known && ((value >> bit) & 1U) != 0U;
            const bool hot = changed != 0U && ((changed >> bit) & 1U) != 0U;
            roundedFill(cell, 2.5F, hot ? Fade(peach, 0.92F) : set ? Fade(lavender, 0.30F) : Fade(mantle, 0.9F));
            if (bit == hovered_bit) roundedOutline(cell, 2.5F, 1.0F, Fade(foreground, 0.45F));

            const Color ink = hot ? crust : set ? lavender : overlay;
            text(std::to_string(bit), cell_x + 4, cell_y + 5, 12, ink, hot || set);
            if (cell_width >= 30) {
                const std::string state = !known ? "—" : set ? "1" : "0";
                Color state_ink = Fade(overlay, 0.7F);
                if (hot)
                    state_ink = crust;
                else if (set)
                    state_ink = Fade(lavender, 0.8F);
                text(state, cell_x + cell_width - 6 - textWidth(state, 12, hot), cell_y + 5, 12, state_ink, hot);
            }
        }
    }
    return copied;
}

} // namespace fil::gui::ui
