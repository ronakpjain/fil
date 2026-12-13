#pragma once

#include "widgets.hpp"

#include <algorithm>
#include <string>

namespace fil::gui::ui {

// Returns true when the Open CAN action was clicked.
inline bool drawSignalEmpty(int x, int y, int width, int height) {
    if (width < 96 || height < 120) return false;

    constexpr int content_top = 38;
    constexpr int heading_size = 17;
    constexpr int body_size = 13;
    constexpr int action_width = 128;
    constexpr int action_height = 28;
    const int content_height = height - content_top;
    const int block = heading_size + 8 + body_size + 18 + action_height;
    int cursor = y + content_top + std::max(0, (content_height - block) / 2);

    const std::string heading = "No signals plotted";
    text(heading, x + std::max(16, (width - textWidth(heading, heading_size, true)) / 2), cursor, heading_size,
         foreground, true);
    cursor += heading_size + 8;

    const std::string body = width >= 460 ? "Select a CAN frame and click Plot beside a decoded signal."
                                          : "Click Plot beside a decoded CAN signal.";
    const int body_width = textWidth(body, body_size);
    clippedText(body, x + std::max(16, (width - body_width) / 2), cursor, std::min(width - 32, body_width + 2),
                body_size, muted);
    cursor += body_size + 18;

    return button(x + (width - action_width) / 2, cursor, action_width, "Open CAN", true, peach, ButtonStyle::primary,
                  action_height);
}

} // namespace fil::gui::ui
