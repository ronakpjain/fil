#pragma once

// Console masthead: waveform mark, FIL wordmark, network identity, connection
// state pill, and the I/O + Stop controls. Draw-only; clicks are reported back
// to the caller, which owns all state transitions (including the [I] shortcut).

#include "widgets.hpp"

#include <raylib.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

namespace fil::gui::ui {

struct MastheadActions {
    bool toggle = false;
    bool pause = false;
    bool stop = false;
};

namespace masthead_detail {

// Letter-spaced type is measured and drawn glyph by glyph, since the shared
// text helpers intentionally use zero tracking for body copy.
inline float trackedWidth(std::string_view value, int size, float spacing) {
    float width = 0.0F;
    for (std::size_t index = 0U; index < value.size(); ++index) {
        const std::string glyph(1U, value[index]);
        width += MeasureTextEx(bold_font, glyph.c_str(), static_cast<float>(size), 0.0F).x;
        if (index + 1U < value.size()) width += spacing;
    }
    return width;
}

inline float drawTracked(std::string_view value, float x, float y, int size, float spacing, Color color) {
    for (std::size_t index = 0U; index < value.size(); ++index) {
        const std::string glyph(1U, value[index]);
        DrawTextEx(bold_font, glyph.c_str(), {x, y}, static_cast<float>(size), 0.0F, color);
        x += MeasureTextEx(bold_font, glyph.c_str(), static_cast<float>(size), 0.0F).x;
        if (index + 1U < value.size()) x += spacing;
    }
    return x;
}

inline std::vector<std::string> networkSegments(const std::string& value) {
    constexpr std::string_view separator{"  \xC2\xB7  "};
    std::vector<std::string> segments;
    std::size_t start = 0U;
    while (true) {
        const auto at = value.find(separator, start);
        if (at == std::string::npos) {
            segments.push_back(value.substr(start));
            break;
        }
        segments.push_back(value.substr(start, at - start));
        start = at + separator.size();
    }
    return segments;
}

// Geometric pulse: a compact badge with a crisp polyline waveform and a live
// terminal node. The node breathes only while the session is active.
inline void waveformMark(int x, int y, bool active) {
    const Rectangle badge = rect(x, y, 29, 22);
    DrawRectangleRounded(badge, 0.32F, 6, Fade(peach, active ? 0.13F : 0.07F));
    DrawRectangleRoundedLinesEx(badge, 0.32F, 6, 1.0F, Fade(peach, active ? 0.60F : 0.34F));

    const Vector2 points[] = {
        {static_cast<float>(x + 6), static_cast<float>(y + 12)},
        {static_cast<float>(x + 9), static_cast<float>(y + 12)},
        {static_cast<float>(x + 12), static_cast<float>(y + 5)},
        {static_cast<float>(x + 16), static_cast<float>(y + 17)},
        {static_cast<float>(x + 19), static_cast<float>(y + 9)},
        {static_cast<float>(x + 23), static_cast<float>(y + 12)},
    };
    for (std::size_t index = 0U; index + 1U < std::size(points); ++index) {
        DrawLineEx(points[index], points[index + 1U], 1.6F, peach);
    }
    DrawCircleV(points[std::size(points) - 1U], 1.8F, peach);
    if (active) {
        const float pulse = 0.5F + 0.5F * std::sin(static_cast<float>(GetTime()) * 2.6F);
        DrawCircleV(points[std::size(points) - 1U], 3.4F, Fade(peach, 0.10F + 0.12F * pulse));
    }
}

// Sidebar glyph plus label and a keycap hint. Quiet until hovered, so the band
// stays calm while the pointer rests elsewhere.
inline bool controlsToggle(int x, int y, int width, int height, const std::string& label) {
    const Rectangle bounds = rect(x, y, width, height);
    const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
    const bool pressed = hover && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    DrawRectangleRounded(bounds, 0.30F, 8, hover ? Fade(lavender, pressed ? 0.18F : 0.11F) : Fade(BLANK, 0.0F));
    DrawRectangleRoundedLinesEx(bounds, 0.30F, 8, 1.0F, hover ? Fade(lavender, 0.50F) : surface);

    const Color ink = hover ? foreground : muted;
    const int center = y + height / 2;
    for (int row = 0; row < 3; ++row) {
        const int rail_y = center - 5 + row * 5;
        DrawLine(x + 11, rail_y, x + 22, rail_y, Fade(ink, 0.75F));
        DrawCircle(x + 11 + row * 5, rail_y, 1.5F, ink);
    }
    text(label, x + 32, y + (height - 13) / 2, 12, ink, true);

    const int cap_x = x + width - 26;
    const Rectangle cap = rect(cap_x, y + (height - 16) / 2, 17, 16);
    DrawRectangleRounded(cap, 0.28F, 6, surface);
    DrawRectangleRoundedLinesEx(cap, 0.28F, 6, 1.0F, hover ? hover_surface : Fade(surface, 0.9F));
    text("I", cap_x + 6, y + (height - 11) / 2, 9, hover ? lavender : overlay, true);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

// Stop reads as destructive without shouting: red ink, a solid stop block, and
// only a whisper of red fill under the pointer.
inline bool stopControl(int x, int y, int width, int height) {
    const Rectangle bounds = rect(x, y, width, height);
    const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
    const bool pressed = hover && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    DrawRectangleRounded(bounds, 0.30F, 8, hover ? Fade(red, pressed ? 0.22F : 0.14F) : Fade(BLANK, 0.0F));
    DrawRectangleRoundedLinesEx(bounds, 0.30F, 8, 1.0F, hover ? Fade(red, 0.60F) : Fade(surface, 0.9F));

    const int block_y = y + height / 2 - 4;
    DrawRectangleRounded(rect(x + 11, block_y, 8, 8), 0.25F, 4, Fade(red, hover ? 1.0F : 0.85F));
    text("Stop", x + 25, y + (height - 13) / 2, 12, hover ? Fade(red, 1.0F) : red, true);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

// Connection state: tonal halo, solid dot, uppercase label inside a rounded
// capsule tinted by the caller's state color.
inline void statePill(int x, int y, int height, const std::string& state, Color state_color, bool active) {
    const int label_width = textWidth(state, 11, true);
    const int width = 23 + label_width + 12;
    const Rectangle bounds = rect(x, y, width, height);
    DrawRectangleRounded(bounds, 0.5F, 10, Fade(state_color, 0.09F));
    DrawRectangleRoundedLinesEx(bounds, 0.5F, 10, 1.0F, Fade(state_color, 0.38F));

    const int dot_x = x + 13;
    const int dot_y = y + height / 2;
    const float breath = active ? 0.5F + 0.5F * std::sin(static_cast<float>(GetTime()) * 2.2F) : 0.0F;
    DrawCircle(dot_x, dot_y, 6, Fade(state_color, 0.12F + 0.06F * breath));
    DrawCircle(dot_x, dot_y, 3, state_color);
    text(state, x + 23, y + (height - 13) / 2, 11, state_color, true);
}

} // namespace masthead_detail

// Draws the 38 px masthead band at y = 5. Fits every width >= 980; the network
// block is scissored so long names never collide with the controls.
inline MastheadActions drawMasthead(int width, const std::string& network, const std::string& state,
                                    Color state_color, bool controls, bool active, bool paused, bool pending) {
    using namespace masthead_detail;

    panel(8, 5, width - 16, 38);
    // A one-pixel peach-to-teal filament along the top edge gives the band a
    // precise, instrument-panel highlight.
    DrawRectangleGradientH(9, 6, width - 18, 1, Fade(peach, 0.55F), Fade(teal, 0.02F));

    waveformMark(18, 13, active && !paused);
    const float word_end = drawTracked("FIL", 55.0F, 11.0F, 18, 1.6F, foreground);
    DrawRectangle(static_cast<int>(word_end + 4.0F), 27, 3, 3, peach);

    const int divider_x = static_cast<int>(word_end + 17.0F);
    DrawLine(divider_x, 13, divider_x, 35, surface);

    const int right_edge = width - 14;
    const std::string toggle_label = controls ? "Hide sidebar" : "Show sidebar";
    const int toggle_width = 70 + textWidth(toggle_label, 12, true);
    const int stop_width = 25 + textWidth("Stop", 12, true) + 12;
    const int pill_width = 23 + textWidth(state, 11, true) + 12;

    const int stop_x = right_edge - stop_width;
    const int pause_x = stop_x - 94;
    const int pill_x = pause_x - 10 - pill_width;
    const int toggle_x = pill_x - 10 - toggle_width;

    // Network identity: an eyebrow plus the name in bold, with the board/bus
    // metadata stepped down to secondary ink. Clipped short of the controls.
    const int network_x = divider_x + 13;
    const int network_limit = toggle_x - 16;
    text("NETWORK", network_x, 10, 9, overlay, true);
    if (network.empty()) {
        text("waiting for link", network_x, 22, 11, overlay);
    } else {
        const auto segments = networkSegments(network);
        const int value_y = 20;
        BeginScissorMode(network_x, value_y - 2, std::max(0, network_limit - network_x), 20);
        float cursor = static_cast<float>(network_x);
        for (std::size_t index = 0U; index < segments.size(); ++index) {
            if (index > 0U) {
                DrawCircle(static_cast<int>(cursor + 4.0F), value_y + 6, 1.3F, Fade(muted, 0.75F));
                cursor += 11.0F;
            }
            const bool lead = index == 0U;
            text(segments[index], static_cast<int>(cursor), lead ? value_y : value_y + 1, lead ? 13 : 11,
                 lead ? foreground : muted, lead);
            cursor += static_cast<float>(textWidth(segments[index], lead ? 13 : 11, lead));
        }
        EndScissorMode();
    }

    statePill(pill_x, 10, 27, state, state_color, active && !paused);
    const bool toggle = controlsToggle(toggle_x, 10, toggle_width, 27, toggle_label);
    const bool pause = button(pause_x, 10, 86, paused ? "Resume" : "Pause", active && !pending,
                              paused ? green : peach, ButtonStyle::primary, 27);
    const bool stop = stopControl(stop_x, 10, stop_width, 27) && active;

    return MastheadActions{toggle, pause, stop};
}

} // namespace fil::gui::ui
