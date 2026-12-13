#pragma once

// Shared console palette, text helpers, and basic input widgets.

#include <raylib.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <span>
#include <string>
#include <string_view>

namespace fil::gui::ui {

// Catppuccin Mocha, with #1e1e2e as the console base.
// Layers, deepest first: crust (wells, canvas) < mantle (raised bars) < base
// (panels) < surface (hairlines) < hover_surface (hover fills, chips).
// Text runs: overlay (tertiary/disabled) < muted (secondary) < foreground.
// Accents: peach leads, lavender/teal/mauve/green/red carry category meaning.
inline constexpr Color crust{17, 17, 27, 255};
inline constexpr Color mantle{24, 24, 37, 255};
inline constexpr Color base{30, 30, 46, 255};
inline constexpr Color surface{49, 50, 68, 255};
inline constexpr Color hover_surface{69, 71, 90, 255};
inline constexpr Color overlay{127, 132, 156, 255};
inline constexpr Color muted{166, 173, 200, 255};
inline constexpr Color foreground{205, 214, 244, 255};
inline constexpr Color lavender{180, 190, 254, 255};
inline constexpr Color mauve{203, 166, 247, 255};
inline constexpr Color teal{148, 226, 213, 255};
inline constexpr Color green{166, 227, 161, 255};
inline constexpr Color red{243, 139, 168, 255};
inline constexpr Color peach{250, 179, 135, 255};

// Loaded once by main() before the first frame; empty until then.
inline Font regular_font;
inline Font bold_font;
inline Font label_font;

inline void caption(const char* value, int x, int y, int size, Color color) {
    DrawTextEx(label_font, value, {static_cast<float>(x), static_cast<float>(y)}, static_cast<float>(size), 0, color);
}

inline int captionWidth(const char* value, int size) {
    return static_cast<int>(MeasureTextEx(label_font, value, static_cast<float>(size), 0.0F).x);
}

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

inline float roundness(Rectangle bounds, float radius) {
    const float shortest = std::min(bounds.width, bounds.height);
    return shortest > 0.0F ? std::clamp(radius * 2.0F / shortest, 0.0F, 1.0F) : 0.0F;
}

inline void roundedFill(Rectangle bounds, float radius, Color color) {
    DrawRectangleRounded(bounds, roundness(bounds, radius), 10, color);
}

inline void roundedOutline(Rectangle bounds, float radius, float thickness, Color color) {
    DrawRectangleRoundedLinesEx(bounds, roundness(bounds, radius), 10, thickness, color);
}

inline void panel(int x, int y, int width, int height, Color fill = base) {
    const Rectangle bounds = rect(x, y, width, height);
    roundedFill(bounds, 5.0F, fill);
    roundedOutline(bounds, 5.0F, 1.0F, surface);
}

inline void paneHeader(int x, int y, int width, const char* title, Color category) {
    DrawLine(x + 1, y + 35, x + width - 1, y + 35, surface);
    caption(title, x + 13, y + 8, 18, category);
}

inline void clippedText(const std::string& value, int x, int y, int width, int size, Color color,
                        bool strong = false) {
    BeginScissorMode(x, y, width, size + 4);
    text(value, x, y, size, color, strong);
    EndScissorMode();
}

enum class ButtonStyle { normal, quiet, selected, primary };

inline bool button(int x, int y, int width, const std::string& label, bool enabled = true,
                   Color ink = foreground, ButtonStyle style = ButtonStyle::normal, int height = 28) {
    const Rectangle bounds = rect(x, y, width, height);
    const bool hover = enabled && CheckCollisionPointRec(GetMousePosition(), bounds);
    const bool pressed = hover && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    Color fill;
    if (!enabled) {
        fill = style == ButtonStyle::quiet ? BLANK : Fade(surface, 0.22F);
    } else if (style == ButtonStyle::primary) {
        fill = Fade(ink, pressed ? 0.32F : hover ? 0.24F : 0.16F);
    } else if (style == ButtonStyle::selected) {
        fill = Fade(peach, pressed ? 0.22F : hover ? 0.18F : 0.13F);
    } else if (style == ButtonStyle::quiet) {
        fill = !hover ? BLANK : pressed ? Fade(hover_surface, 0.75F) : Fade(hover_surface, 0.48F);
    } else {
        fill = pressed ? Fade(surface, 0.85F) : hover ? hover_surface : Fade(surface, 0.40F);
    }

    if (fill.a != 0) roundedFill(bounds, 4.0F, fill);
    const Color label_color = !enabled ? overlay : style == ButtonStyle::selected ? peach : ink;
    int size = std::min(17, height - 5);
    const auto measure = [&] { return static_cast<int>(MeasureTextEx(label_font, label.c_str(), float(size), 0).x); };
    while (size > 13 && measure() > width - 6) --size;
    const int padding = std::max(3, (width - measure()) / 2);
    BeginScissorMode(x, y, width, height);
    caption(label.c_str(), x + padding, y + (height - size) / 2 + int(pressed), size, label_color);
    EndScissorMode();
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

inline void choices(int x, int y, int width, const std::string& label, std::size_t& index,
                    std::size_t count) {
    const Rectangle bounds = rect(x, y, width, 28);
    constexpr float radius = 5.0F;
    const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
    roundedFill(bounds, radius, mantle);
    DrawLine(x + 25, y + 7, x + 25, y + 21, Fade(surface, 0.7F));
    DrawLine(x + width - 26, y + 7, x + width - 26, y + 21, Fade(surface, 0.7F));
    if (button(x, y, 24, "‹", count > 1U, lavender, ButtonStyle::quiet)) {
        index = (index + count - 1U) % count;
    }
    const int label_x = std::max(27, (width - textWidth(label, 13)) / 2);
    clippedText(label, x + label_x, y + 7, width - label_x - 25, 13,
                count == 0U ? overlay : foreground);
    if (button(x + width - 24, y, 24, "›", count > 1U, lavender, ButtonStyle::quiet)) {
        index = (index + 1U) % count;
    }
    if (count > 1U && hover) {
        const float wheel = GetMouseWheelMove();
        if (wheel > 0.0F) index = (index + count - 1U) % count;
        else if (wheel < 0.0F) index = (index + 1U) % count;
    }
    roundedOutline(bounds, radius, 1.0F, hover ? Fade(foreground, 0.22F) : Fade(surface, 0.45F));
}

inline bool segmented(int x, int y, int width, std::span<const char* const> labels, std::size_t& active,
                      Color accent = peach, int height = 30) {
    if (labels.empty()) return false;
    const Rectangle track = rect(x, y, width, height);
    roundedFill(track, 5.0F, crust);
    roundedOutline(track, 5.0F, 1.0F, Fade(surface, 0.70F));
    constexpr int pad = 3;
    const int count = static_cast<int>(labels.size());
    const int inner_w = width - pad * 2;
    const int seg_h = height - pad * 2;
    const auto mouse = GetMousePosition();
    bool changed = false;
    for (int i = 0; i < count; ++i) {
        const int seg_x = x + pad + inner_w * i / count;
        const int next_x = x + pad + inner_w * (i + 1) / count;
        const Rectangle seg = rect(seg_x, y + pad, next_x - seg_x, seg_h);
        const bool selected = active == static_cast<std::size_t>(i);
        const bool hover = CheckCollisionPointRec(mouse, seg);
        if (selected) {
            roundedFill(seg, 4.0F, Fade(accent, 0.16F));
            roundedOutline(seg, 4.0F, 1.0F, Fade(accent, 0.35F));
        } else if (hover) {
            roundedFill(seg, 4.0F, Fade(hover_surface, 0.42F));
        }
        const int size = std::min(16, seg_h - 6);
        const int label_w = captionWidth(labels[static_cast<std::size_t>(i)], size);
        const int label_x = seg_x + std::max(3, (next_x - seg_x - label_w) / 2);
        BeginScissorMode(seg_x, y + pad, next_x - seg_x, seg_h);
        caption(labels[static_cast<std::size_t>(i)], label_x, y + pad + (seg_h - size) / 2, size,
                selected ? accent : hover ? foreground : muted);
        EndScissorMode();
        if (hover && !selected && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            active = static_cast<std::size_t>(i);
            changed = true;
        }
    }
    return changed;
}

inline void scrollbar(int track_x, int top, int track_height, float scroll, float max_scroll, int visible, int total) {
    if (total <= visible || visible <= 0 || track_height <= 8 || max_scroll <= 0.0F) return;
    DrawRectangle(track_x, top, 3, track_height, Fade(surface, 0.55F));
    const int thumb = std::max(18, track_height * visible / total);
    const int travel = track_height - thumb;
    const float fraction = std::clamp(scroll / max_scroll, 0.0F, 1.0F);
    const int thumb_y = top + static_cast<int>(fraction * static_cast<float>(travel));
    roundedFill(rect(track_x, thumb_y, 3, thumb), 1.5F, Fade(lavender, 0.65F));
}

enum class TextField {
    none, can_id, can_data, adc_label, gpio_label, dbc_path, can_filter, adc_count, trace_search, device_search
};

struct TextFocus {
    TextField field{TextField::none};
    std::size_t caret{0};
    std::size_t anchor{0};
    int offset{0};
    bool dragging{false};
    double last_click{0.0};
    TextField last_click_field{TextField::none};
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

inline std::size_t caretIndexAt(std::string_view value, float clicked, int size) {
    float previous_x = 0.0F;
    std::size_t boundary = 0U;
    while (boundary < value.size()) {
        const auto next = glyphBoundary(value, boundary, 1);
        const auto glyph = std::string(value.substr(boundary, next - boundary));
        const auto advance = MeasureTextEx(regular_font, glyph.c_str(), static_cast<float>(size), 0.0F).x;
        if (clicked < previous_x + advance / 2.0F) break;
        previous_x += advance;
        boundary = next;
    }
    return boundary;
}

inline void editText(TextFocus& focus, std::string& value, std::size_t limit, bool digits_only) {
    focus.caret = std::min(focus.caret, value.size());
    focus.anchor = std::min(focus.anchor, value.size());
    const bool extend = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const bool shortcut = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL) || IsKeyDown(KEY_LEFT_SUPER) ||
                          IsKeyDown(KEY_RIGHT_SUPER);
    const auto move = [&](std::size_t target) {
        focus.caret = target;
        if (!extend) focus.anchor = target;
    };
    if (keyPressed(KEY_LEFT)) {
        if (shortcut) move(0U);
        else move(!extend && focus.caret != focus.anchor ? std::min(focus.caret, focus.anchor)
                                                         : glyphBoundary(value, focus.caret, -1));
    }
    if (keyPressed(KEY_RIGHT)) {
        if (shortcut) move(value.size());
        else move(!extend && focus.caret != focus.anchor ? std::max(focus.caret, focus.anchor)
                                                         : glyphBoundary(value, focus.caret, 1));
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

    if (shortcut) {
        if (IsKeyPressed(KEY_A)) { focus.anchor = 0U; focus.caret = value.size(); }
        const bool cut = IsKeyPressed(KEY_X);
        if ((cut || IsKeyPressed(KEY_C)) && focus.anchor != focus.caret) {
            const auto [from, to] = std::minmax(focus.caret, focus.anchor);
            SetClipboardText(value.substr(from, to - from).c_str());
            if (cut) replace({});
        }
        if (IsKeyPressed(KEY_V)) {
            if (const char* clipboard = GetClipboardText(); clipboard != nullptr) {
                std::string sanitized(clipboard);
                std::erase(sanitized, '\r');
                std::erase(sanitized, '\n');
                if (!sanitized.empty() && accepts(sanitized)) replace(sanitized);
            }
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

// Single-line text input with drag selection, double-click select-all, and optional clear button.
inline void textEntry(int x, int y, int width, TextField field, TextFocus& focus, std::string& value,
                      std::size_t limit, const char* placeholder, bool digits_only = false, bool clearable = false) {
    const Rectangle bounds = rect(x, y, width, 28);
    constexpr int size = 13;
    const bool show_clear = clearable && !value.empty() && width >= 64;
    const Rectangle clear_bounds = rect(x + width - 24, y + 3, 21, 22);
    const int visible = std::max(8, width - 16 - (show_clear ? 20 : 0));
    const auto max_offset = [&]() { return std::max(0, textWidth(value, size) - visible + 2); };
    const auto mouse = GetMousePosition();
    const bool hover = CheckCollisionPointRec(mouse, bounds);
    const bool over_clear = show_clear && CheckCollisionPointRec(mouse, clear_bounds);
    if (IsMouseButtonUp(MOUSE_BUTTON_LEFT) && focus.field == field) focus.dragging = false;
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (over_clear) {
            value.clear();
            focus = {field, 0U, 0U, 0, false, 0.0, TextField::none};
        } else if (hover) {
            const int offset = focus.field == field ? focus.offset : max_offset();
            const double now = GetTime();
            const bool double_click = focus.last_click_field == field && (now - focus.last_click) <= 0.35;
            if (double_click) {
                focus = {field, value.size(), 0U, offset, false, 0.0, TextField::none};
            } else {
                const auto boundary = caretIndexAt(value, mouse.x - static_cast<float>(x + 8 - offset), size);
                focus = {field, boundary, boundary, offset, true, now, field};
            }
        } else if (focus.field == field) { focus = {}; }
    }
    if (focus.field == field && focus.dragging && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        focus.caret = caretIndexAt(value, mouse.x - static_cast<float>(x + 8 - focus.offset), size);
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

    constexpr float radius = 5.0F;
    roundedFill(bounds, radius, crust);
    roundedOutline(bounds, radius, 1.0F,
                   focused ? Fade(peach, 0.85F) : hover ? Fade(foreground, 0.22F) : Fade(surface, 0.45F));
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
    if (show_clear) {
        if (over_clear) roundedFill(clear_bounds, 3.0F, Fade(hover_surface, 0.55F));
        const int glyph_x = static_cast<int>(clear_bounds.x) + (static_cast<int>(clear_bounds.width) - textWidth("×", 14)) / 2;
        text("×", glyph_x, static_cast<int>(clear_bounds.y) + 4, 14, over_clear ? foreground : overlay);
    }
}

} // namespace fil::gui::ui
