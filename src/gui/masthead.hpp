#pragma once

// Top masthead bar: FIL wordmark, network summary, connection state, and session buttons.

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
    bool step = false;
    bool pause = false;
    bool reset = false;
};

namespace masthead_detail {

constexpr int bar_y = 5;
constexpr int bar_height = 38;
constexpr int control_y = 10;
constexpr int control_height = 27;
constexpr int baseline = bar_y + bar_height / 2; // shared vertical center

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

inline void networkLine(int x, int limit, const std::string& value) {
    constexpr std::string_view separator{"  \xC2\xB7  "};
    constexpr int size = 14;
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
            DrawCircleV({cursor + 8.0F, static_cast<float>(baseline)}, 1.4F, Fade(muted, 0.85F));
            cursor += 16.0F;
        }
        text(segment, static_cast<int>(cursor), ink_y, size, lead ? foreground : muted, lead);
        cursor += static_cast<float>(textWidth(segment, size, lead));
        if (at == std::string::npos) break;
        start = at + separator.size();
        lead = false;
    }
    EndScissorMode();
}

inline int stateWidth(const std::string& state) { return 28 + textWidth(state, 13, true); }

inline void stateLabel(int x, const std::string& state, Color state_color) {
    const int pill_w = stateWidth(state);
    const Rectangle pill = rect(x, baseline - 12, pill_w, 24);
    roundedFill(pill, 4.0F, Fade(state_color, 0.12F));
    roundedOutline(pill, 4.0F, 1.0F, Fade(state_color, 0.28F));
    DrawCircleV({static_cast<float>(x + 11), static_cast<float>(baseline)}, 3.0F, state_color);
    text(state, x + 20, baseline - 6, 13, state_color, true);
}

} // namespace masthead_detail

inline MastheadActions drawMasthead(int width, const std::string& network, const std::string& state, Color state_color,
                                    bool controls, bool active, bool paused, bool can_reset) {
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
    const int reset_width = 24 + textWidth("Reset", 13, true);
    constexpr int pause_width = 86;
    constexpr int step_width = 62;

    const int right_edge = width - 14;
    const int reset_x = right_edge - reset_width;
    const int pause_x = reset_x - 8 - pause_width;
    const int step_x = pause_x - 8 - step_width;
    const int state_x = step_x - 12 - stateWidth(state);
    const int divider_x = state_x - 12;
    const int toggle_x = divider_x - 12 - toggle_width;

    networkLine(network_x, toggle_x - 18, network);
    DrawLine(divider_x, bar_y + 9, divider_x, bar_y + bar_height - 9, surface);
    stateLabel(state_x, state, state_color);

    const bool toggle =
        button(toggle_x, control_y, toggle_width, toggle_label, true, muted, ButtonStyle::quiet, control_height);
    const bool step =
        button(step_x, control_y, step_width, "Step", active, lavender, ButtonStyle::normal, control_height);
    const bool pause = button(pause_x, control_y, pause_width, paused ? "Resume" : "Pause", active,
                              paused ? green : peach, ButtonStyle::primary, control_height);
    const bool reset =
        button(reset_x, control_y, reset_width, "Reset", can_reset, red, ButtonStyle::primary, control_height);

    return MastheadActions{toggle, step, pause, reset};
}

} // namespace fil::gui::ui
