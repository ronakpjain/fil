#pragma once

#include "widgets.hpp"

#include <array>
#include <cmath>

namespace fil::gui::ui {
// Artwork: a recessed scope well with a faint graticule and four overlaid traces
// in the panel accents. Lavender leads at full weight; teal, peach and mauve sit
// behind it at low alpha, and every trace fades to nothing at both ends so the
// drawing reads as a hint rather than as captured data. Heading, guidance and
// the primary "Open CAN" action are centered beneath the well. The layout drops
// the well, then the guidance line, then the hint as the pane gets shorter, so
// it never spills past the panel.

// Returns true when the Open CAN action was clicked.
inline bool drawSignalEmpty(int x, int y, int width, int height) {
    if (width < 96 || height < 120) return false;

    constexpr int content_top = 38; // clear of the paneHeader divider
    constexpr int heading_size = 17;
    constexpr int body_size = 13;
    constexpr int hint_size = 12;
    constexpr int action_width = 128;
    constexpr int action_height = 28;
    constexpr int gap_heading = 5;
    constexpr int gap_action = 18;
    constexpr int gap_hint = 10;

    const int content_height = height - content_top;
    const bool show_well = content_height >= 190;
    const bool show_hint = content_height >= 250;
    const int well_width = std::min(width - 32, std::clamp(width - 96, 120, 372));
    const int well_height = show_well ? std::clamp(content_height / 3, 32, 78) : 0;
    const int gap_well = show_well ? 22 : 0;

    int block = well_height + gap_well + heading_size + gap_heading + body_size + gap_action + action_height +
                (show_hint ? gap_hint + hint_size : 0);
    const bool show_body = content_height >= block;
    if (!show_body) block -= body_size + gap_heading;
    int cursor = y + content_top + std::max(0, (content_height - block) / 2);

    if (show_well) {
        // Recessed crust well with a hairline frame and an inner top shadow.
        const int well_x = x + (width - well_width) / 2;
        DrawRectangle(well_x, cursor, well_width, well_height, crust);
        DrawLine(well_x + 1, cursor + 1, well_x + well_width - 2, cursor + 1, Fade(BLACK, 0.30F));
        DrawRectangleLinesEx(rect(well_x, cursor, well_width, well_height), 1.0F, surface);

        // Graticule sits behind the traces: six divisions and a zero line.
        for (int division = 1; division < 6; ++division) {
            const int line_x = well_x + well_width * division / 6;
            DrawLine(line_x, cursor + 4, line_x, cursor + well_height - 5, Fade(surface, 0.55F));
        }
        const int baseline = cursor + well_height / 2;
        DrawLine(well_x + 5, baseline, well_x + well_width - 6, baseline, Fade(surface, 0.8F));

        constexpr std::array<Color, 4> inks{lavender, teal, peach, mauve};
        constexpr std::array<float, 4> alphas{0.88F, 0.40F, 0.36F, 0.32F};
        const float span = static_cast<float>(well_height) * 0.5F - 7.0F;
        // Two detuned sines per lane: enough structure to read as a sweep, and
        // offset enough per lane that the bundle never lines up.
        const auto sample = [span, baseline](std::size_t lane, float t) {
            const auto phase = static_cast<float>(lane) * 1.9F;
            const auto rate = 6.4F + static_cast<float>(lane) * 1.35F;
            const auto wave = std::sin(t * rate + phase) * 0.72F + std::sin(t * rate * 2.6F + phase * 1.7F) * 0.20F;
            const auto gain = 0.94F - static_cast<float>(lane) * 0.16F;
            return static_cast<float>(baseline) + wave * gain * span;
        };
        // Vignette every trace into the well so none of them touch the frame.
        const auto edge = [](float t) { return std::clamp(std::min(t, 1.0F - t) * 6.0F, 0.0F, 1.0F); };
        const int stride = std::max(2, well_width / 150);
        for (std::size_t lane = 0; lane < inks.size(); ++lane) {
            float previous_y = sample(lane, 0.0F);
            for (int px = stride; px <= well_width; px += stride) {
                const auto t = static_cast<float>(px) / static_cast<float>(well_width);
                const auto current_y = sample(lane, t);
                DrawLineEx({static_cast<float>(well_x + px - stride), previous_y},
                           {static_cast<float>(well_x + px), current_y}, lane == 0U ? 1.7F : 1.0F,
                           Fade(inks[lane], alphas[lane] * edge(t)));
                previous_y = current_y;
            }
        }
        // Sweep marker on the leading trace: a soft halo around a small core.
        constexpr float marker = 0.7F;
        const auto marker_y = sample(0U, marker);
        const auto marker_x = static_cast<float>(well_x) + marker * static_cast<float>(well_width);
        DrawCircleV({marker_x, marker_y}, 6.0F, Fade(lavender, 0.13F));
        DrawCircleV({marker_x, marker_y}, 2.4F, Fade(lavender, 0.9F));
        cursor += well_height + gap_well;
    }

    const std::string heading = "No signals plotted";
    text(heading, x + std::max(16, (width - textWidth(heading, heading_size, true)) / 2), cursor, heading_size,
         foreground, true);
    cursor += heading_size + gap_heading;

    if (show_body) {
        // Longest guidance line that still fits the pane, widest first.
        constexpr std::array<std::string_view, 3> guidance{
            "Select a CAN frame, then click Plot beside a decoded signal.",
            "Click Plot beside a decoded CAN signal to chart it here.",
            "Plot a decoded signal."};
        std::string body{guidance.back()};
        for (const auto candidate : guidance) {
            if (textWidth(std::string(candidate), body_size) <= width - 32) { body.assign(candidate); break; }
        }
        const auto body_width = textWidth(body, body_size);
        clippedText(body, x + std::max(16, (width - body_width) / 2), cursor, std::min(width - 32, body_width + 2),
                    body_size, muted);
        cursor += body_size + gap_action;
    }

    const bool open = button(x + (width - action_width) / 2, cursor, action_width, "Open CAN", true, peach,
                             ButtonStyle::primary, action_height);
    cursor += action_height;

    if (show_hint) {
        const std::string hint = "Plots appear here as decoded frames arrive.";
        cursor += gap_hint;
        text(hint, x + std::max(16, (width - textWidth(hint, hint_size)) / 2), cursor, hint_size, overlay);
    }
    return open;
}
} // namespace fil::gui::ui
