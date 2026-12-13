#pragma once

// Telemetry scrubber for the register inspector: a fixed 32 px band with one
// column per captured sample. Bar height follows the number of registers that
// changed since the previous sample, so activity bursts read at a glance. A
// peach cursor marks the sample on screen, hovering previews a sample's time in
// the footer, and click-drag scrubs. Flat fills only: no gradients or shadows.

#include "widgets.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

namespace fil::gui::ui {

// Timestamps read in microseconds everywhere else in the console.
inline std::string stripTimeText(std::uint64_t ns) { return std::to_string(ns / 1000U) + " µs"; }

// Returns the sample under the pointer while a scrub is active, otherwise
// nullopt. `selected` stays untouched here; the caller owns the held index.
inline std::optional<std::size_t> drawSampleStrip(int x, int y, int width, std::span<const std::uint64_t> times,
                                                  std::span<const unsigned> changes, std::size_t selected,
                                                  bool& dragging) {
    constexpr int height = 32;
    constexpr int inset = 5;
    constexpr int bar_top = 4;
    constexpr int baseline = 19;
    constexpr int footer = 20;
    constexpr int text_size = 12;

    if (width <= 0) {
        dragging = false;
        return std::nullopt;
    }

    const Rectangle bounds = rect(x, y, width, height);
    const Vector2 mouse = GetMousePosition();
    const bool hover = CheckCollisionPointRec(mouse, bounds);

    roundedFill(bounds, 5.0F, crust);

    if (width < inset * 2 + 8) {
        dragging = false;
        roundedOutline(bounds, 5.0F, 1.0F, Fade(surface, 0.45F));
        return std::nullopt;
    }

    // The inspector keeps at most 128 samples; truncate defensively anyway.
    const std::size_t count = std::min<std::size_t>(times.size(), 128U);
    if (count == 0U) {
        dragging = false;
        if (width >= 96) {
            const std::string empty = "No samples yet";
            clippedText(empty, x + (width - textWidth(empty, 11)) / 2, y + 10, width - inset * 2, 11, overlay);
        }
        roundedOutline(bounds, 5.0F, 1.0F, Fade(surface, hover ? 0.70F : 0.45F));
        return std::nullopt;
    }

    // Even columns double as the index ruler. The inset keeps end bars inside
    // the rounded corners instead of poking through them.
    const int inner = std::max(1, width - inset * 2);
    const float cell = static_cast<float>(inner) / static_cast<float>(count);
    const auto center_of = [&](std::size_t index) {
        return static_cast<float>(x + inset) + (static_cast<float>(index) + 0.5F) * cell;
    };
    const auto index_at = [&](float px) {
        const float raw = (px - static_cast<float>(x + inset)) / cell;
        const auto index = static_cast<std::size_t>(std::floor(std::max(0.0F, raw)));
        return std::min(index, count - 1U);
    };
    const auto changed_at = [&](std::size_t index) { return index < changes.size() ? changes[index] : 0U; };

    // A press inside starts a scrub; the drag keeps tracking when the pointer
    // leaves the band so the value under it does not snap to an edge.
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) dragging = false;
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) dragging = hover;
    std::optional<std::size_t> picked;
    std::optional<std::size_t> hovered;
    if (hover) hovered = index_at(mouse.x);
    if (dragging) {
        const float clamped =
            std::clamp(mouse.x, static_cast<float>(x + inset), static_cast<float>(x + inset + inner - 1));
        picked = index_at(clamped);
    }

    const std::size_t active = std::min(selected, count - 1U);
    const std::size_t cursor = picked.value_or(active);

    unsigned peak = 1U;
    for (std::size_t index = 0; index < count; ++index) peak = std::max(peak, changed_at(index));

    // Hover wash sits under the bars so the preview never hides their heights.
    if (hovered && !dragging) {
        const int left = std::clamp(static_cast<int>(std::floor(center_of(*hovered) - cell * 0.5F)), x + inset,
                                    x + inset + inner - 1);
        const int right =
            std::clamp(static_cast<int>(std::ceil(center_of(*hovered) + cell * 0.5F)), left + 1, x + inset + inner);
        DrawRectangle(left, y + bar_top - 1, right - left, baseline - bar_top + 1, Fade(hover_surface, 0.22F));
    }

    // Ruler: a fine tick rhythm that coarsens as columns narrow, plus a faint
    // rule every 32 samples so counts of samples stay eyeballable.
    const int tick_step = std::max(1, static_cast<int>(std::ceil(6.0F / cell)));
    for (std::size_t index = 0; index < count; index += static_cast<std::size_t>(tick_step)) {
        const int tick_x = static_cast<int>(std::lround(center_of(index)));
        DrawLine(tick_x, y + 2, tick_x, y + bar_top, Fade(surface, 0.45F));
        if (index != 0U && index % 32U == 0U) {
            DrawLine(tick_x, y + bar_top, tick_x, y + baseline, Fade(surface, 0.22F));
        }
    }

    // Activity bars: one flat plate per sample, scaling with changed-register
    // count. Idle samples keep a flat nub so every index stays visible without
    // reading as data.
    const float bar_width = std::clamp(cell * 0.6F, 1.0F, 6.0F);
    const int full_bar = baseline - bar_top - 1;
    for (std::size_t index = 0; index < count; ++index) {
        const unsigned changed = changed_at(index);
        const float ratio = static_cast<float>(changed) / static_cast<float>(peak);
        const int high = changed == 0U ? 1 : 1 + static_cast<int>(std::lround(ratio * static_cast<float>(full_bar)));
        const int slot = std::clamp(static_cast<int>(std::lround(bar_width)), 1, inner);
        const int wide = changed == 0U ? std::min(slot, 2) : slot;
        const int left =
            std::clamp(static_cast<int>(std::lround(center_of(index))) - slot / 2, x + inset, x + inset + inner - slot);
        Color ink = changed == 0U ? Fade(overlay, 0.32F) : Fade(lavender, 0.36F + 0.50F * ratio);
        if (index == active) ink = lavender;
        if (hovered && index == *hovered) ink = Fade(foreground, 0.80F);
        if (index == cursor) ink = peach;
        DrawRectangle(left, y + baseline - high, wide, high, ink);
    }
    DrawRectangle(x + inset, y + baseline, inner, 1, Fade(surface, 0.75F));

    // Peach cursor: one hairline, one small head. It tracks the drag directly,
    // so scrubbing feels attached to the pointer even before the caller reholds.
    const int cursor_x = static_cast<int>(std::lround(center_of(cursor)));
    DrawRectangle(cursor_x, y + 2, 1, baseline - 3, peach);
    DrawRectangle(cursor_x - 2, y + 2, 5, 2, peach);

    // Footer readout doubles as the hover tooltip: sample time on the left,
    // position and change count on the right. Both stay inside the band.
    const std::size_t shown = dragging ? cursor : hovered.value_or(active);
    std::string stamp = stripTimeText(times[shown]);
    std::string meta = std::to_string(shown + 1U) + "/" + std::to_string(count);
    if (const unsigned changed = changed_at(shown); changed != 0U) { meta += "  ·  " + std::to_string(changed) + " Δ"; }
    const Color stamp_ink = dragging || hovered ? peach : muted;
    const int footer_x = x + inset + 1;
    int room = width - inset * 2 - 2;
    if (width >= 190) {
        const int meta_width = std::min(room / 2, textWidth(meta, text_size));
        const int meta_x = x + width - inset - 1 - meta_width;
        clippedText(meta, meta_x, y + footer, meta_width, text_size, overlay);
        room = meta_x - footer_x - 6;
    }
    if (room > 6) clippedText(stamp, footer_x, y + footer, room, text_size, stamp_ink);

    roundedOutline(bounds, 5.0F, 1.0F, hover ? Fade(foreground, 0.20F) : Fade(surface, 0.45F));
    return picked;
}

} // namespace fil::gui::ui
