#pragma once

// Console masthead: one flat 38 px bar holding the wave logomark, FIL wordmark,
// network identity, connection state and the sidebar + I/O controls. Draw-only;
// clicks are reported back to the caller, which owns all state transitions
// (including the [I] shortcut).

#include "widgets.hpp"

#include <raylib.h>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>

namespace fil::gui::ui {

struct MastheadActions {
    bool toggle = false;
    bool pause = false;
    bool stop = false;
};

namespace masthead_detail {

constexpr int bar_y = 5;
constexpr int bar_height = 38;
constexpr int control_y = 10;
constexpr int control_height = 27;
constexpr int baseline = bar_y + bar_height / 2; // shared vertical center

// Compact terminal wave: a single peach polyline, bright while the session is
// live and stepped down to overlay once it is paused or finished.
inline void waveMark(int x, int y, bool active) {
    const Color ink = active ? peach : overlay;
    const Vector2 points[] = {
        {static_cast<float>(x), static_cast<float>(y + 9)},
        {static_cast<float>(x + 4), static_cast<float>(y + 9)},
        {static_cast<float>(x + 7), static_cast<float>(y + 2)},
        {static_cast<float>(x + 11), static_cast<float>(y + 15)},
        {static_cast<float>(x + 14), static_cast<float>(y + 5)},
        {static_cast<float>(x + 17), static_cast<float>(y + 9)},
    };
    for (std::size_t index = 0U; index + 1U < std::size(points); ++index) {
        DrawLineEx(points[index], points[index + 1U], 1.6F, ink);
    }
    DrawCircleV(points[std::size(points) - 1U], 1.6F, ink);
}

// Network identity on one line: the name leads in bright bold, then the board
// and bus counts step down to muted. Scissored so long names never reach the
// controls.
inline void networkLine(int x, int limit, const std::string& value) {
    constexpr std::string_view separator{"  \xC2\xB7  "};
    constexpr int size = 12;
    constexpr int ink_y = 17;
    if (value.empty()) {
        text("no link", x, ink_y, size, overlay);
        return;
    }
    BeginScissorMode(x, 14, std::max(0, limit - x), 22);
    float cursor = static_cast<float>(x);
    std::size_t start = 0U;
    bool lead = true;
    while (true) {
        const auto at = value.find(separator, start);
        const auto end = at == std::string::npos ? value.size() : at;
        const std::string segment = value.substr(start, end - start);
        if (!lead) {
            DrawCircleV({cursor + 4.0F, static_cast<float>(baseline)}, 1.4F, Fade(muted, 0.85F));
            cursor += 12.0F;
        }
        text(segment, static_cast<int>(cursor), ink_y, size, lead ? foreground : muted, lead);
        cursor += static_cast<float>(textWidth(segment, size, lead));
        if (at == std::string::npos) break;
        start = at + separator.size();
        lead = false;
    }
    EndScissorMode();
}

// Connection state without a capsule: a solid dot plus its uppercase label in
// the caller's state color.
inline void stateLabel(int x, const std::string& state, Color state_color) {
    DrawCircleV({static_cast<float>(x + 4), static_cast<float>(baseline)}, 3.0F, state_color);
    text(state, x + 13, 17, 12, state_color, true);
}

} // namespace masthead_detail

// Draws the masthead band at y = 5. Fits every width >= 980; the network block
// is scissored so it never collides with the controls.
inline MastheadActions drawMasthead(int width, const std::string& network, const std::string& state, Color state_color,
                                    bool controls, bool active, bool paused, bool pending) {
    using namespace masthead_detail;

    panel(8, bar_y, width - 16, bar_height);

    waveMark(18, 15, active && !paused);
    constexpr float word_size = 16.0F;
    constexpr float word_spacing = 1.2F;
    const auto word_width = MeasureTextEx(bold_font, "FIL", word_size, word_spacing).x;
    DrawTextEx(bold_font, "FIL", {44.0F, 16.0F}, word_size, word_spacing, foreground);
    const int network_x = 44 + static_cast<int>(word_width) + 18;

    const std::string toggle_label = controls ? "Hide sidebar" : "Show sidebar";
    const int toggle_width = 24 + textWidth(toggle_label, 13, true);
    const int stop_width = 26 + textWidth("Stop", 13, true);

    const int right_edge = width - 14;
    const int stop_x = right_edge - stop_width;
    const int pause_x = stop_x - 94;
    constexpr int pause_width = 86;
    const int state_x = pause_x - 16 - (14 + textWidth(state, 12, true));
    const int toggle_x = state_x - 14 - toggle_width;

    networkLine(network_x, toggle_x - 18, network);
    stateLabel(state_x, state, state_color);

    const bool toggle =
        button(toggle_x, control_y, toggle_width, toggle_label, true, muted, ButtonStyle::quiet, control_height);
    const bool pause = button(pause_x, control_y, pause_width, paused ? "Resume" : "Pause", active && !pending,
                              paused ? green : peach, ButtonStyle::primary, control_height);
    const bool stop = button(stop_x, control_y, stop_width, "Stop", active, red, ButtonStyle::primary, control_height);

    return MastheadActions{toggle, pause, stop};
}

} // namespace fil::gui::ui
