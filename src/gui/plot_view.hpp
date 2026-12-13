#pragma once

#include "signal_plot.hpp"
#include "widgets.hpp"

#include <raylib.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <vector>

namespace fil::gui::ui {
inline std::string plotNumber(double value, int precision = 6) {
    std::array<char, 32> buffer{};
    const auto formatted = std::to_chars(buffer.data(), buffer.data() + buffer.size(),
                                        value, std::chars_format::general, precision);
    return formatted.ec == std::errc{} ? std::string(buffer.data(), formatted.ptr) : "—";
}

struct PlotScale {
    double minimum;
    double maximum;
};

// Tight data range with a little breathing room so series do not sit on the
// frame. Non-finite samples are ignored; a flat signal gets a readable band.
inline PlotScale autoScale(std::span<const fil::gui::PlotPoint> points) {
    bool found = false;
    double low = 0.0;
    double high = 0.0;
    for (const auto& point : points) {
        if (!std::isfinite(point.value)) continue;
        if (!found) {
            low = point.value;
            high = point.value;
            found = true;
            continue;
        }
        low = std::min(low, point.value);
        high = std::max(high, point.value);
    }
    if (!found) return {0.0, 1.0};

    constexpr auto maximum = std::numeric_limits<double>::max();
    if (low == high) {
        const double margin = std::max(1.0, std::abs(low) * 0.05);
        return {std::max(-maximum, low - margin), std::min(maximum, high + margin)};
    }
    const double padding = (high - low) * 0.06;
    return {std::max(-maximum, low - padding), std::min(maximum, high + padding)};
}

inline std::string plotTimeText(std::uint64_t ns) {
    const std::string digits = std::to_string(ns / 1000U);
    std::string out;
    out.reserve(digits.size() + digits.size() / 3U + 4U);
    for (std::size_t i = 0; i < digits.size(); ++i) {
        if (i != 0U && (digits.size() - i) % 3U == 0U) out.push_back(',');
        out.push_back(digits[i]);
    }
    return out + " µs";
}

// 1/2/5 x 10^n steps keep axis labels on human-readable values.
inline double plotNiceStep(double range, int target) {
    if (!(range > 0.0) || !std::isfinite(range) || target <= 0) return 0.0;
    const double rough = range / static_cast<double>(target);
    if (!(rough > 0.0) || !std::isfinite(rough)) return 0.0;
    const double magnitude = std::pow(10.0, std::floor(std::log10(rough)));
    if (!(magnitude > 0.0) || !std::isfinite(magnitude)) return rough;
    const double normalized = rough / magnitude;
    const double step = normalized <= 1.0 ? 1.0 : normalized <= 2.0 ? 2.0 : normalized <= 5.0 ? 5.0 : 10.0;
    return step * magnitude;
}

inline std::string plotSignedNumber(double value) {
    if (value > 0.0) return "+" + plotNumber(value, 4);
    if (value < 0.0) return "-" + plotNumber(-value, 4);
    return "0";
}

struct PlotStatistics {
    bool valid{false};
    double minimum{0.0};
    double maximum{0.0};
    double mean{0.0};
    std::size_t count{0};
};

struct PlotSample {
    Vector2 position;
    const fil::gui::PlotPoint* point;
};

inline void drawPlot(int left, int top, int width, int height, std::span<const fil::gui::PlotPoint> points,
                     PlotScale scale, std::uint64_t end, unsigned seconds, Color color, const std::string& unit,
                     std::optional<float> cursor = {}) {
    if (width <= 0 || height <= 0) return;

    const auto bounds = rect(left, top, width, height);
    const float plot_left = bounds.x;
    const float plot_right = bounds.x + bounds.width;
    const bool time_axis = height >= 84 && width >= 190;
    const float plot_top = bounds.y + 3.0F;
    const float plot_bottom = std::max(plot_top + 1.0F,
                                       bounds.y + bounds.height - (time_axis ? 17.0F : 3.0F));

    roundedFill(bounds, 4.0F, crust);

    const double range = scale.maximum - scale.minimum;
    const bool scaled = std::isfinite(scale.minimum) && std::isfinite(scale.maximum)
        && std::isfinite(range) && range > 0.0;
    const auto map_value = [&](double value) -> float {
        double normalized = 0.5;
        if (scaled) {
            normalized = (value - scale.minimum) / range;
        } else if (std::isfinite(scale.minimum) && std::isfinite(scale.maximum)
                   && scale.maximum != scale.minimum) {
            // Legacy proportional fallback for ranges too wide for a double subtraction.
            normalized = (value / 2.0 - scale.minimum / 2.0)
                / (scale.maximum / 2.0 - scale.minimum / 2.0);
        }
        if (!std::isfinite(normalized)) normalized = 0.5;
        // Keep grossly out-of-scale samples finite; the scissor clips them anyway.
        normalized = std::clamp(normalized, -4.0, 5.0);
        return plot_bottom - static_cast<float>(normalized * static_cast<double>(plot_bottom - plot_top));
    };

    // Horizontal grid: faint minors, labeled majors, emphasized zero crossing.
    const int y_targets = std::clamp((height - 10) / 28, 1, 7);
    const double y_step = scaled ? plotNiceStep(range, y_targets) : 0.0;
    int previous_label_y = std::numeric_limits<int>::min();
    if (y_step > 0.0) {
        const double minor_step = y_step / 2.0;
        const double first_minor = std::ceil(scale.minimum / minor_step) * minor_step;
        for (int index = 0; index < 64; ++index) {
            const double value = first_minor + static_cast<double>(index) * minor_step;
            if (value > scale.maximum + minor_step * 1e-6) break;
            const float y = map_value(value);
            DrawLineV({plot_left, y}, {plot_right, y}, Fade(surface, 0.22F));
        }
        const double first_major = std::ceil(scale.minimum / y_step) * y_step;
        for (int index = 0; index < 32; ++index) {
            const double value = first_major + static_cast<double>(index) * y_step;
            if (value > scale.maximum + y_step * 1e-6) break;
            const float y = map_value(value);
            DrawLineV({plot_left, y}, {plot_right, y}, Fade(surface, 0.65F));
            const auto label = plotNumber(value, 4);
            const int exact_width = textWidth(label, 12);
            const int label_width = std::min(46, exact_width + 2);
            const int label_max_y = std::max(top, static_cast<int>(plot_bottom) - 13);
            const int label_y = std::clamp(static_cast<int>(std::lround(y)) - 6, top, label_max_y);
            if (previous_label_y == std::numeric_limits<int>::min()
                || std::abs(label_y - previous_label_y) >= 14) {
                clippedText(label, left - 6 - std::min(46, exact_width), label_y, label_width, 12, muted);
                previous_label_y = label_y;
            }
        }
    }
    if (scaled && scale.minimum < 0.0 && scale.maximum > 0.0) {
        const float zero_y = map_value(0.0);
        DrawLineV({plot_left, zero_y}, {plot_right, zero_y}, Fade(overlay, 0.55F));
    }

    // Vertical grid follows the time window; labels ride in the reserved footer band.
    const double span = static_cast<double>(seconds) * 1'000'000'000.0;
    const double window = static_cast<double>(seconds);
    const int x_targets = width < 240 ? 3 : width < 420 ? 4 : 5;
    const double time_step = plotNiceStep(window, x_targets);
    if (window > 0.0 && time_step > 0.0) {
        const double minor_step = time_step / 2.0;
        for (int index = 0; index < 64; ++index) {
            const double remaining = static_cast<double>(index) * minor_step;
            if (remaining > window + minor_step * 1e-6) break;
            const float x = bounds.x + bounds.width * static_cast<float>(1.0 - remaining / window);
            DrawLineV({x, plot_top}, {x, plot_bottom}, Fade(surface, 0.22F));
        }
        for (int index = 0; index < 32; ++index) {
            const double remaining = static_cast<double>(index) * time_step;
            if (remaining > window + time_step * 1e-6) break;
            const float x = bounds.x + bounds.width * static_cast<float>(1.0 - remaining / window);
            DrawLineV({x, plot_top}, {x, plot_bottom}, Fade(surface, 0.65F));
            if (!time_axis) continue;
            const bool now = index == 0;
            const auto label = now ? std::string("now") : "-" + plotNumber(remaining, 3) + "s";
            const int label_width = std::min(width - 4, textWidth(label, 12) + 2);
            const int label_x = std::clamp(static_cast<int>(std::lround(x)) - label_width / 2,
                                           left + 2, std::max(left + 2, left + width - label_width - 2));
            clippedText(label, label_x, static_cast<int>(plot_bottom) + 3, label_width, 12, muted);
        }
    }

    // Project visible samples once; statistics, hover probing, and drawing reuse them.
    std::vector<PlotSample> samples;
    samples.reserve(points.size());
    if (span > 0.0) {
        for (const auto& point : points) {
            if (point.time_ns > end || !std::isfinite(point.value)) continue;
            const double age = static_cast<double>(end - point.time_ns);
            if (age > span) continue;
            const float fraction = static_cast<float>(1.0 - age / span);
            samples.push_back({{bounds.x + bounds.width * fraction, map_value(point.value)}, &point});
        }
    }

    PlotStatistics stats;
    for (const auto& sample : samples) {
        const double value = sample.point->value;
        if (!stats.valid) {
            stats = {true, value, value, value, 1};
            continue;
        }
        stats.minimum = std::min(stats.minimum, value);
        stats.maximum = std::max(stats.maximum, value);
        stats.mean += value;
        ++stats.count;
    }
    if (stats.valid) stats.mean /= static_cast<double>(stats.count);

    const auto mouse = GetMousePosition();
    if (!cursor && CheckCollisionPointRec(mouse, bounds) && bounds.width > 0.0F) {
        cursor = std::clamp((mouse.x - bounds.x) / bounds.width, 0.0F, 1.0F);
    }
    const float cursor_x = bounds.x + bounds.width * cursor.value_or(1.0F);

    std::ptrdiff_t nearest = -1;
    float nearest_distance = std::numeric_limits<float>::max();
    if (cursor) {
        for (std::size_t index = 0; index < samples.size(); ++index) {
            const float distance = std::abs(cursor_x - samples[index].position.x);
            if (distance < nearest_distance) {
                nearest_distance = distance;
                nearest = static_cast<std::ptrdiff_t>(index);
            }
        }
    }
    std::optional<double> delta;
    if (nearest > 0) {
        auto index = static_cast<std::size_t>(nearest);
        // The envelope carries first/min/max/last for a bucket; step back over
        // any samples sharing this timestamp so the delta reads time-to-time.
        while (index > 0U && samples[index - 1U].point->time_ns == samples[index].point->time_ns) --index;
        if (index > 0U) delta = samples[index].point->value - samples[index - 1U].point->value;
    }

    // Series and markers live inside the data band only, so spikes cannot
    // escape into the axis labels or surrounding chrome.
    const int data_top = static_cast<int>(std::floor(plot_top));
    const int data_height = std::max(1, static_cast<int>(std::ceil(plot_bottom)) - data_top);
    BeginScissorMode(left, data_top, width, data_height);
    if (samples.size() > 1U) {
        std::vector<Vector2> area;
        area.reserve(samples.size() * 2U);
        for (const auto& sample : samples) {
            area.push_back(sample.position);
            area.push_back({sample.position.x, plot_bottom});
        }
        DrawTriangleStrip(area.data(), static_cast<int>(area.size()), Fade(color, 0.10F));
        for (std::size_t index = 1; index < samples.size(); ++index) {
            DrawLineEx(samples[index - 1U].position, samples[index].position, 1.6F, color);
        }
    }
    if (!samples.empty()) {
        const auto last = samples.back().position;
        DrawCircleV(last, 4.5F, Fade(color, 0.20F));
        DrawCircleV(last, 2.6F, color);
    }
    if (cursor) {
        DrawLineV({cursor_x, plot_top}, {cursor_x, plot_bottom}, Fade(peach, 0.90F));
        if (nearest >= 0) {
            const auto& sample = samples[static_cast<std::size_t>(nearest)];
            DrawLineV({plot_left, sample.position.y}, {plot_right, sample.position.y},
                      Fade(peach, 0.22F));
            DrawCircleV(sample.position, 5.0F, Fade(peach, 0.22F));
            DrawCircleV(sample.position, 3.0F, peach);
        }
    }
    EndScissorMode();
    roundedOutline(bounds, 4.0F, 1.0F, Fade(surface, 0.90F));

    if (samples.empty() && width > 24) {
        const auto empty = std::string("No samples in this window");
        const int empty_width = std::min(width - 8, textWidth(empty, 12));
        const int empty_x = left + std::max(4, (width - empty_width) / 2);
        const int empty_y = top + std::max(4, height / 2 - 7);
        clippedText(empty, empty_x, empty_y, empty_width, 12, muted);
    }

    // Hover card sits above the series, clamped inside the frame.
    if (nearest >= 0 && cursor && width >= 150 && height >= 64) {
        const auto& sample = samples[static_cast<std::size_t>(nearest)];
        auto title = plotTimeText(sample.point->time_ns);
        if (delta) title += "  ·  Δ " + plotSignedNumber(*delta);
        auto reading = plotNumber(sample.point->value, 6);
        if (!unit.empty()) reading += " " + unit;

        constexpr int pad = 9;
        constexpr int box_height = 36;
        const int box_width = std::min(width - 8,
            std::max(textWidth(title, 11), textWidth(reading, 13, true)) + pad * 2);
        if (box_width > 40) {
            const float preferred = cursor_x + 12.0F;
            const float box_x = std::clamp(preferred + static_cast<float>(box_width) < bounds.x + bounds.width
                                               ? preferred
                                               : cursor_x - static_cast<float>(box_width) - 12.0F,
                                           bounds.x + 4.0F,
                                           bounds.x + bounds.width - static_cast<float>(box_width) - 4.0F);
            const float box_y = bounds.y + 4.0F;
            const Rectangle box{box_x, box_y, static_cast<float>(box_width), static_cast<float>(box_height)};
            roundedFill(box, 4.0F, Fade(mantle, 0.96F));
            roundedOutline(box, 4.0F, 1.0F, hover_surface);
            DrawRectangle(static_cast<int>(box_x) + 1, static_cast<int>(box_y) + 4, 2, box_height - 8, color);
            clippedText(title, static_cast<int>(box_x) + pad, static_cast<int>(box_y) + 5,
                            box_width - pad - 4, 11, muted);
            clippedText(reading, static_cast<int>(box_x) + pad, static_cast<int>(box_y) + 18,
                            box_width - pad - 4, 13, color, true);
        }
    }

    // Footer readout doubles as the visible-window statistics strip.
    std::string readout;
    auto readout_color = muted;
    if (nearest >= 0) {
        const auto& sample = samples[static_cast<std::size_t>(nearest)];
        readout = plotTimeText(sample.point->time_ns) + "  ·  " + plotNumber(sample.point->value, 6);
        if (!unit.empty()) readout += " " + unit;
        if (delta) readout += "  ·  Δ " + plotSignedNumber(*delta);
        if (stats.valid && stats.count > 1U) readout += "  ·  n " + std::to_string(stats.count);
        readout_color = peach;
    } else {
        readout = "Last " + std::to_string(seconds) + " s";
        if (!unit.empty()) readout += "  ·  " + unit;
        if (stats.valid) {
            if (width < 440) {
                readout = std::to_string(seconds) + " s   " + plotNumber(stats.minimum, 4) + "–"
                    + plotNumber(stats.maximum, 4) + "   avg " + plotNumber(stats.mean, 4);
            } else {
                readout += "  ·  min " + plotNumber(stats.minimum, 4)
                    + "  ·  max " + plotNumber(stats.maximum, 4)
                    + "  ·  avg " + plotNumber(stats.mean, 4)
                    + "  ·  n " + std::to_string(stats.count);
            }
        } else {
            readout += "  ·  no samples";
        }
    }
    clippedText(readout, left, top + height + 7, width, 13, readout_color);
}
} // namespace fil::gui::ui
