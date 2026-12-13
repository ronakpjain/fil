#pragma once

// GPIO pin key. One tile per pin: a recessed hardware key with a glass sheen,
// accent rim, socketed status LED and a hairline legend. Tall tiles get an
// upper name row plus a lower state row split by a faint rule; short tiles
// collapse to a single strip, still legible down to 60x22.

#include "widgets.hpp"

namespace fil::gui::ui {

inline void drawPinTile(int x, int y, int width, int height, const std::string& name, bool known,
                        bool high, bool external, bool selected, bool hovered) {
    if (width <= 0 || height <= 0) return;
    const auto grow = [](const Rectangle& bounds, float amount) {
        return Rectangle{bounds.x - amount, bounds.y - amount, bounds.width + amount * 2.0F,
                         bounds.height + amount * 2.0F};
    };
    constexpr float roundness = 0.24F;
    constexpr int segments = 8;
    const Rectangle bounds = rect(x, y, width, height);
    const bool tall = height >= 56;
    const bool roomy = height >= 30;

    // Recessed plate: shadow below the cap, tinted body, glass sheen on top.
    DrawRectangleRounded(rect(x, y + 1, width, height), roundness, segments, Fade(BLACK, 0.20F));
    Color fill = known ? crust : mantle;
    if (known && high) fill = Fade(teal, 0.13F);
    if (hovered) fill = !known ? Fade(hover_surface, 0.65F) : high ? Fade(teal, 0.20F) : hover_surface;
    if (selected) fill = high ? Fade(teal, hovered ? 0.22F : 0.16F) : Fade(peach, hovered ? 0.14F : 0.10F);
    DrawRectangleRounded(bounds, roundness, segments, fill);
    if (roomy) {
        DrawRectangleRounded(rect(x + 1, y + 1, width - 2, std::max(1, (height - 1) / 2)), 0.40F, segments,
                             Fade(WHITE, 0.03F));
        DrawRectangleRoundedLines(rect(x + 1, y + 1, width - 2, height - 2), 0.28F, segments,
                                  Fade(WHITE, 0.045F));
    }

    // Rim, accent glow, and the peach halo that marks a selected pin.
    Color rim = known ? surface : Fade(surface, 0.55F);
    if (known && high) rim = Fade(teal, hovered ? 0.85F : 0.55F);
    if (hovered && !high) rim = Fade(foreground, 0.42F);
    if (selected) rim = peach;
    if (high) DrawRectangleRoundedLines(grow(bounds, 1.0F), roundness, segments, Fade(teal, 0.16F));
    if (selected) {
        DrawRectangleRoundedLines(grow(bounds, 1.0F), roundness, segments, Fade(peach, 0.30F));
        if (roomy) {
            DrawRectangleRoundedLines(grow(bounds, 2.0F), roundness, segments, Fade(peach, 0.12F));
        }
    }
    DrawRectangleRoundedLines(bounds, roundness, segments, rim);

    // Socketed LED: recessed seat, layered glow when lit, unlit lens otherwise.
    const int led_x = x + (tall ? 15 : height < 30 ? 10 : 13);
    const int led_y = tall ? y + std::min(28, (height - 24) / 2) : y + height / 2;
    const float led_r = tall ? 4.0F : height < 30 ? 2.5F : 3.5F;
    const auto lens_glint = [led_r](int cx, int cy, float alpha) {
        DrawCircle(static_cast<int>(static_cast<float>(cx) - led_r * 0.35F),
                   static_cast<int>(static_cast<float>(cy) - led_r * 0.35F),
                   std::max(1.0F, led_r * 0.32F), Fade(WHITE, alpha));
    };
    DrawCircle(led_x, led_y + 1, led_r + 1.5F, Fade(BLACK, 0.30F));
    if (!known) {
        DrawCircleLines(led_x, led_y, led_r, Fade(overlay, 0.55F));
    } else if (high) {
        DrawCircle(led_x, led_y, led_r + 7.0F, Fade(teal, 0.05F));
        DrawCircle(led_x, led_y, led_r + 4.0F, Fade(teal, 0.10F));
        DrawCircle(led_x, led_y, led_r + 1.5F, Fade(teal, 0.18F));
        DrawCircle(led_x, led_y, led_r, teal);
        lens_glint(led_x, led_y, 0.75F);
    } else {
        DrawCircle(led_x, led_y, led_r, Fade(overlay, 0.16F));
        DrawCircleLines(led_x, led_y, led_r, Fade(overlay, 0.55F));
        lens_glint(led_x, led_y, 0.20F);
    }

    // Driven pins: peach ring around the LED plus a corner marker that survives
    // the compact layout.
    if (external) {
        if (known) DrawCircleLines(led_x, led_y, led_r + 3.0F, Fade(peach, 0.45F));
        const int marker_x = x + width - (tall ? 12 : 8);
        const int marker_y = y + (tall ? 12 : 7);
        DrawCircle(marker_x, marker_y, 4.0F, Fade(peach, 0.18F));
        DrawCircle(marker_x, marker_y, 2.0F, peach);
    }

    const Color state_color = !known ? Fade(overlay, 0.75F) : high ? teal : overlay;
    const Color name_color = selected ? peach : known ? foreground : overlay;
    if (tall) {
        const int name_size = width < 78 ? 12 : 13;
        const int text_x = led_x + (width < 78 ? 9 : 12);
        clippedText(name, text_x, led_y - name_size / 2 - 1, std::max(1, x + width - 12 - text_x),
                    name_size, name_color, true);
        if (height >= 80) {
            DrawLine(x + 14, led_y + 16, x + width - 14, led_y + 16, Fade(surface, 0.55F));
        }
        const int state_y = y + height - 21;
        const std::string legend = known ? (high ? "HI" : "LO") : "—";
        text(legend, text_x, state_y, 10, state_color, true);
        if (width >= 84) {
            const int rule_x = text_x + textWidth(legend, 10, true) + 8;
            DrawLine(rule_x, state_y + 5, x + width - 14, state_y + 5, Fade(surface, 0.5F));
        }
    } else {
        const int name_size = height < 30 ? 10 : 11;
        int right = x + width - 8;
        if (known && width >= 76) {
            const std::string legend = high ? "HI" : "LO";
            const int legend_width = textWidth(legend, 9, true);
            text(legend, right - legend_width, y + (height - 9) / 2 - 1, 9, state_color, true);
            right -= legend_width + 6;
        }
        const int text_x = led_x + 8;
        clippedText(name, text_x, y + (height - name_size) / 2 - 1, std::max(1, right - text_x), name_size,
                    name_color, true);
    }
}

} // namespace fil::gui::ui
