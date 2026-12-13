#pragma once

// Shared console styling: palette, text primitives, and the input widgets the
// dashboard is built from. Extracted from main.cpp so the look of the GUI has a
// single source of truth.

#include <raylib.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <string>
#include <string_view>

namespace fil::gui::ui {

// Navy Mocha: Catppuccin Mocha hues pulled toward a navy instrument panel.
// Layers, deepest first: crust (wells, canvas) < mantle (raised bars) < base
// (panels) < surface (hairlines) < hover_surface (hover fills, chips).
// Text runs: overlay (tertiary/disabled) < muted (secondary) < foreground.
// Accents: peach leads, lavender/teal/mauve/green/red carry category meaning.
inline constexpr Color crust{8, 11, 18, 255};
inline constexpr Color mantle{13, 18, 30, 255};
inline constexpr Color base{20, 26, 41, 255};
inline constexpr Color surface{38, 49, 73, 255};
inline constexpr Color hover_surface{55, 69, 98, 255};
inline constexpr Color overlay{104, 120, 150, 255};
inline constexpr Color muted{150, 164, 191, 255};
inline constexpr Color foreground{228, 235, 248, 255};
inline constexpr Color lavender{160, 181, 255, 255};
inline constexpr Color mauve{196, 160, 248, 255};
inline constexpr Color teal{118, 224, 213, 255};
inline constexpr Color green{152, 229, 172, 255};
inline constexpr Color red{249, 138, 158, 255};
inline constexpr Color peach{255, 184, 140, 255};

// Loaded once by main() before the first frame; empty until then.
inline Font regular_font;
inline Font bold_font;

inline void text(const std::string& value, int x, int y, int size, Color color, bool strong = false) {
    DrawTextEx(strong ? bold_font : regular_font, value.c_str(),
               {static_cast<float>(x), static_cast<float>(y)}, static_cast<float>(size), 0.0F, color);
}

inline int textWidth(const std::string& value, int size, bool strong = false) {
    return static_cast<int>(MeasureTextEx(strong ? bold_font : regular_font,
                                         value.c_str(), static_cast<float>(size), 0.0F).x);
}

inline Rectangle rect(int x, int y, int width, int height) {
    return {static_cast<float>(x), static_cast<float>(y),
            static_cast<float>(width), static_cast<float>(height)};
}

// One pixel of light along the top edge and shade along the bottom reads as a
// crisp raised layer without a gradient.
inline void raisedEdge(int x, int y, int width, int height) {
    DrawLine(x + 1, y + 1, x + width - 2, y + 1, Fade(WHITE, 0.05F));
    DrawLine(x + 1, y + height - 2, x + width - 2, y + height - 2, Fade(BLACK, 0.22F));
}

inline void panel(int x, int y, int width, int height, Color fill = base) {
    const auto bounds = rect(x, y, width, height);
    DrawRectangleRec(bounds, fill);
    raisedEdge(x, y, width, height);
    DrawRectangleLinesEx(bounds, 1.0F, surface);
}

// 34 px band: darker tray, faint category wash, category chip, hairline
// divider. Content is expected to start at y + 41.
inline void paneHeader(int x, int y, int width, const char* title, Color category) {
    DrawRectangle(x + 1, y + 1, width - 2, 33, mantle);
    DrawRectangle(x + 1, y + 1, width - 2, 33, Fade(category, 0.05F));
    DrawRectangle(x + 1, y + 1, width - 2, 1, Fade(WHITE, 0.05F));
    DrawLine(x + 1, y + 34, x + width - 1, y + 34, surface);
    DrawRectangle(x + 6, y + 8, 6, 18, Fade(category, 0.13F));
    DrawRectangle(x + 8, y + 10, 2, 14, category);
    DrawTextEx(bold_font, title, {static_cast<float>(x + 16), static_cast<float>(y + 10)}, 14.0F, 0.3F,
               foreground);
}

inline void clippedText(const std::string& value, int x, int y, int width, int size, Color color,
                        bool strong = false) {
    BeginScissorMode(x, y, width, size + 4);
    text(value, x, y, size, color, strong);
    EndScissorMode();
}

enum class ButtonStyle { normal, quiet, selected, primary };

// Hover lifts the fill and warms the border; press sinks the label one pixel and
// darkens the plate; selected keeps the peach accent; disabled fades to overlay.
inline bool button(int x, int y, int width, const std::string& label, bool enabled = true,
                   Color ink = foreground, ButtonStyle style = ButtonStyle::normal, int height = 28) {
    const Rectangle bounds = rect(x, y, width, height);
    const bool hover = enabled && CheckCollisionPointRec(GetMousePosition(), bounds);
    const bool pressed = hover && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    Color fill = hover ? hover_surface : mantle;
    if (style == ButtonStyle::primary && enabled) fill = Fade(ink, pressed ? 0.30F : hover ? 0.22F : 0.12F);
    if (style == ButtonStyle::selected) fill = Fade(peach, pressed ? 0.22F : hover ? 0.17F : 0.12F);
    if (style == ButtonStyle::quiet) fill = !hover ? BLANK : pressed ? hover_surface : surface;
    DrawRectangleRec(bounds, fill);
    if (style != ButtonStyle::quiet) {
        if (pressed) DrawRectangleRec(bounds, Fade(BLACK, 0.16F));
        raisedEdge(x, y, width, height);
        Color border = surface;
        if (style == ButtonStyle::selected) border = peach;
        else if (style == ButtonStyle::primary && enabled) border = Fade(ink, 0.55F);
        else if (!enabled) border = Fade(surface, 0.55F);
        else if (hover) border = Fade(ink, 0.45F);
        DrawRectangleLinesEx(bounds, 1.0F, border);
    }
    const Color label_color = !enabled ? overlay : style == ButtonStyle::selected ? peach : ink;
    const int padding = std::max(4, (width - textWidth(label, 13, true)) / 2);
    clippedText(label, x + padding, y + (height - 14) / 2 + (pressed ? 1 : 0), width - padding - 3, 13,
                label_color, true);
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

// Segmented value picker: label cell with hairline-separated chevron cells.
// Whole-field hover outlines the control, chevrons keep their own hover.
inline void choices(int x, int y, int width, const std::string& label, std::size_t& index,
                    std::size_t count) {
    panel(x, y, width, 28, mantle);
    if (CheckCollisionPointRec(GetMousePosition(), rect(x, y, width, 28))) {
        DrawRectangleLinesEx(rect(x, y, width, 28), 1.0F, Fade(foreground, 0.30F));
    }
    DrawLine(x + 25, y + 6, x + 25, y + 22, Fade(surface, 0.9F));
    DrawLine(x + width - 26, y + 6, x + width - 26, y + 22, Fade(surface, 0.9F));
    if (button(x, y, 24, "‹", count > 1U, lavender, ButtonStyle::quiet)) { index = (index + count - 1U) % count; }
    const int label_x = std::max(27, (width - textWidth(label, 13)) / 2);
    clippedText(label, x + label_x, y + 7, width - label_x - 25, 13,
                count == 0U ? overlay : foreground);
    if (button(x + width - 24, y, 24, "›", count > 1U, lavender, ButtonStyle::quiet)) { index = (index + 1U) % count; }
}

enum class TextField { none, can_id, can_data, adc_label, gpio_label, dbc_path, can_filter, adc_count, trace_search };

struct TextFocus {
    TextField field{TextField::none};
    std::size_t caret{0};
    std::size_t anchor{0};
    int offset{0};
};

inline std::size_t glyphBoundary(std::string_view value, std::size_t current, int direction) {
    do {
        if (direction < 0) {
            if (current == 0) break;
            --current;
        } else { if (current == value.size()) break; ++current; }
    } while (current < value.size() && (static_cast<unsigned char>(value[current]) & 0xc0U) == 0x80U);
    return current;
}

inline bool keyPressed(KeyboardKey key) { return IsKeyPressed(key) || IsKeyPressedRepeat(key); }

inline bool enterPressed() { return IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER); }

inline void editText(TextFocus& focus, std::string& value, std::size_t limit, bool digits_only) {
    focus.caret = std::min(focus.caret, value.size());
    focus.anchor = std::min(focus.anchor, value.size());
    const bool extend = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const auto move = [&](std::size_t target) {
        focus.caret = target;
        if (!extend) focus.anchor = target;
    };
    if (keyPressed(KEY_LEFT)) {
        move(!extend && focus.caret != focus.anchor ? std::min(focus.caret, focus.anchor) : glyphBoundary(value, focus.caret, -1));
    }
    if (keyPressed(KEY_RIGHT)) {
        move(!extend && focus.caret != focus.anchor ? std::max(focus.caret, focus.anchor) : glyphBoundary(value, focus.caret, 1));
    }
    if (keyPressed(KEY_HOME)) move(0U);
    if (keyPressed(KEY_END)) move(value.size());

    const auto replace = [&](std::string_view inserted) {
        const auto [from, to] = std::minmax(focus.caret, focus.anchor);
        if (value.size() - (to - from) + inserted.size() > limit && !inserted.empty()) return;
        value.replace(from, to - from, inserted);
        focus.caret = focus.anchor = from + inserted.size();
    };
    const auto accepts = [digits_only](std::string_view inserted) {
        return std::ranges::all_of(inserted, [digits_only](unsigned char character) {
            return digits_only ? character >= '0' && character <= '9' : character >= 32 && character != 127;
        });
    };
    if (keyPressed(KEY_BACKSPACE)) { if (focus.anchor == focus.caret) focus.anchor = glyphBoundary(value, focus.caret, -1); replace({}); }
    if (keyPressed(KEY_DELETE)) { if (focus.anchor == focus.caret) focus.anchor = glyphBoundary(value, focus.caret, 1); replace({}); }

    const bool shortcut = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL) || IsKeyDown(KEY_LEFT_SUPER) || IsKeyDown(KEY_RIGHT_SUPER);
    if (shortcut) {
        if (IsKeyPressed(KEY_A)) { focus.anchor = 0U; focus.caret = value.size(); }
        const bool cut = IsKeyPressed(KEY_X);
        if ((cut || IsKeyPressed(KEY_C)) && focus.anchor != focus.caret) {
            const auto [from, to] = std::minmax(focus.caret, focus.anchor);
            SetClipboardText(value.substr(from, to - from).c_str());
            if (cut) replace({});
        }
        if (IsKeyPressed(KEY_V)) {
            if (const char* clipboard = GetClipboardText(); clipboard != nullptr && accepts(clipboard)) { replace(clipboard); }
        }
    }
    for (int character = GetCharPressed(); character > 0; character = GetCharPressed()) {
        if (shortcut || character < 32 || character == 127) continue;
        int size = 0;
        const char* utf8 = CodepointToUTF8(character, &size);
        const std::string_view inserted(utf8, static_cast<std::size_t>(size));
        if (accepts(inserted)) replace(inserted);
    }
}

// Recessed well: crust fill, hairline border, peach focus ring and caret,
// soft peach selection. Text and caret metrics match the original.
inline void textEntry(int x, int y, int width, TextField field, TextFocus& focus, std::string& value,
                      std::size_t limit, const char* placeholder, bool digits_only = false) {
    const Rectangle bounds = rect(x, y, width, 28);
    constexpr int size = 13;
    const int visible = width - 16;
    const auto max_offset = [&]() { return std::max(0, textWidth(value, size) - visible + 2); };
    const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        const auto mouse = GetMousePosition();
        if (CheckCollisionPointRec(mouse, bounds)) {
            const int offset = focus.field == field ? focus.offset : max_offset();
            const float clicked = mouse.x - static_cast<float>(x + 8 - offset);
            float previous_x = 0.0F;
            std::size_t boundary = 0U;
            while (boundary < value.size()) {
                const auto next = glyphBoundary(value, boundary, 1);
                const auto glyph = value.substr(boundary, next - boundary);
                const auto advance = MeasureTextEx(regular_font, glyph.c_str(), size, 0.0F).x;
                if (clicked < previous_x + advance / 2.0F) break;
                previous_x += advance;
                boundary = next;
            }
            focus = {field, boundary, boundary, offset};
        } else if (focus.field == field) { focus = {}; }
    }
    if (focus.field == field && IsKeyPressed(KEY_ESCAPE)) focus = {};
    const bool focused = focus.field == field;
    int caret_x = 0;
    if (focused) {
        editText(focus, value, limit, digits_only);
        caret_x = textWidth(value.substr(0, focus.caret), size);
        focus.offset = std::clamp(focus.offset, std::max(0, caret_x - visible + 2), caret_x);
        focus.offset = std::min(focus.offset, max_offset());
    }

    DrawRectangleRec(bounds, crust);
    DrawLine(x + 1, y + 1, x + width - 2, y + 1, Fade(BLACK, 0.35F));
    DrawRectangleLinesEx(bounds, 1.0F, focused ? peach : hover ? Fade(foreground, 0.30F) : surface);
    if (focused) DrawRectangleLinesEx(rect(x + 1, y + 1, width - 2, 26), 1.0F, Fade(peach, 0.28F));
    const int origin = x + 8 - (focused ? focus.offset : max_offset());
    BeginScissorMode(x + 8, y, visible, 28);
    if (focused && focus.anchor != focus.caret) {
        const int anchor_x = textWidth(value.substr(0, focus.anchor), size);
        DrawRectangle(origin + std::min(caret_x, anchor_x), y + 5,
                      std::abs(caret_x - anchor_x), 17, Fade(peach, 0.24F));
    }
    const bool show_placeholder = value.empty() && !focused;
    text(show_placeholder ? placeholder : value, origin, y + 7, size, show_placeholder ? overlay : foreground);
    if (focused && static_cast<int>(GetTime() * 2.0) % 2 == 0) {
        const int caret = origin + caret_x;
        DrawLine(caret, y + 5, caret, y + 22, peach);
    }
    EndScissorMode();
}

} // namespace fil::gui::ui
