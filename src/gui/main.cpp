#include "annotations.hpp"
#include "can_decoders.hpp"
#include "can_log.hpp"
#include "connection.hpp"
#include "csv.hpp"
#include "monitor.hpp"
#include "signal_plot.hpp"

#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"

#include <raylib.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
using fil::cli::network_protocol::Frame;
using fil::cli::network_protocol::MessageKind;
using fil::gui::Connection;
using fil::gui::AnnotationKey;
using fil::gui::PaneKind;
using fil::gui::PaneLayout;

// Catppuccin Mocha.
constexpr Color base{30, 30, 46, 255};
constexpr Color mantle{24, 24, 37, 255};
constexpr Color crust{17, 17, 27, 255};
constexpr Color surface{49, 50, 68, 255};
constexpr Color hover_surface{69, 71, 90, 255};
constexpr Color overlay{127, 132, 156, 255};
constexpr Color foreground{205, 214, 244, 255};
constexpr Color muted{166, 173, 200, 255};
constexpr Color lavender{180, 190, 254, 255};
constexpr Color mauve{203, 166, 247, 255};
constexpr Color teal{148, 226, 213, 255};
constexpr Color green{166, 227, 161, 255};
constexpr Color red{243, 139, 168, 255};
constexpr Color peach{250, 179, 135, 255};
constexpr int rail_width = 332;

Font regular_font;
Font bold_font;

Font loadUiFont(const char* filename) {
    std::vector<int> codepoints{0xf011, 0xf120, 0xf12d, 0xf1de};
    // Latin, Greek, Cyrillic, and UI punctuation (including arrows and units).
    for (const auto& [first, last] : std::array{
             std::pair{32, 591}, std::pair{0x0370, 0x052f}, std::pair{0x2000, 0x2070}, std::pair{0x2190, 0x2199}}) {
        for (int point = first; point <= last; ++point) codepoints.push_back(point);
    }
    const auto path = std::string(GetApplicationDirectory()) + "fil-gui-fonts/" + filename;
    const Font font = LoadFontEx(path.c_str(), 48, codepoints.data(), static_cast<int>(codepoints.size()));
    SetTextureFilter(font.texture, TEXTURE_FILTER_BILINEAR);
    return font;
}

class Payload {
public:
    explicit Payload(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

    std::uint64_t number(std::size_t size) {
        const auto bytes = take(size);
        std::uint64_t value = 0U;
        for (std::size_t index = 0U; index < size; ++index) { value |= static_cast<std::uint64_t>(bytes[index]) << (index * 8U); }
        return value;
    }

    std::string text() {
        const auto length = number(2);
        const auto bytes = take(static_cast<std::size_t>(length));
        return {bytes.begin(), bytes.end()};
    }

    std::vector<std::string> names() {
        const auto count = number(4);
        if (count > bytes_.size() / 2U) throw std::runtime_error("Invalid target count");
        std::vector<std::string> result;
        for (std::uint64_t index = 0; index < count; ++index) result.push_back(text());
        return result;
    }

    void finish() const { if (!bytes_.empty()) throw std::runtime_error("Unexpected bytes in server payload"); }

private:
    std::span<const std::uint8_t> take(std::size_t count) {
        if (count > bytes_.size()) throw std::runtime_error("Truncated server payload");
        const auto result = bytes_.first(count);
        bytes_ = bytes_.subspan(count);
        return result;
    }

    std::span<const std::uint8_t> bytes_;
};

void appendNumber(std::vector<std::uint8_t>& payload, std::uint32_t value, std::size_t size) {
    for (std::size_t index = 0; index < size; ++index) { payload.push_back(static_cast<std::uint8_t>(value & 0xffU)); value >>= 8U; }
}

void appendText(std::vector<std::uint8_t>& payload, const std::string& value) {
    appendNumber(payload, static_cast<std::uint32_t>(value.size()), 2);
    payload.insert(payload.end(), value.begin(), value.end());
}

std::string timeLabel(std::uint64_t ns) { return std::to_string(ns / 1000U) + " µs"; }

void text(const std::string& value, int x, int y, int size, Color color, bool strong = false) {
    DrawTextEx(strong ? bold_font : regular_font, value.c_str(),
               {static_cast<float>(x), static_cast<float>(y)}, static_cast<float>(size), 0.0F, color);
}

int textWidth(const std::string& value, int size, bool strong = false) {
    return static_cast<int>(MeasureTextEx(strong ? bold_font : regular_font,
                                         value.c_str(), static_cast<float>(size), 0.0F).x);
}

Rectangle rect(int x, int y, int width, int height) {
    return {static_cast<float>(x), static_cast<float>(y),
            static_cast<float>(width), static_cast<float>(height)};
}

void panel(int x, int y, int width, int height, Color fill = base) {
    const auto bounds = rect(x, y, width, height);
    DrawRectangleRec(bounds, fill);
    DrawRectangleLinesEx(bounds, 1.0F, surface);
}

void paneHeader(int x, int y, int width, const char* title, Color category) {
    DrawRectangle(x + 1, y + 1, width - 2, 33, mantle);
    DrawLine(x + 1, y + 34, x + width - 1, y + 34, surface);
    DrawRectangle(x + 8, y + 10, 2, 14, category);
    text(title, x + 16, y + 10, 14, foreground, true);
}

void clippedText(const std::string& value, int x, int y, int width, int size, Color color,
                 bool strong = false) {
    BeginScissorMode(x, y, width, size + 4);
    text(value, x, y, size, color, strong);
    EndScissorMode();
}

enum class ButtonStyle { normal, quiet, selected, primary };

bool button(int x, int y, int width, const std::string& label, bool enabled = true,
            Color ink = foreground, ButtonStyle style = ButtonStyle::normal, int height = 28) {
    const Rectangle bounds = rect(x, y, width, height);
    const bool hover = enabled && CheckCollisionPointRec(GetMousePosition(), bounds);
    Color fill = hover ? surface : mantle;
    if (style == ButtonStyle::quiet && !hover) fill = BLANK;
    if (style == ButtonStyle::primary && enabled) fill = Fade(ink, hover ? 0.22F : 0.10F);
    if (style == ButtonStyle::selected) fill = Fade(peach, 0.10F);
    DrawRectangleRec(bounds, fill);
    if (style != ButtonStyle::quiet) {
        const Color border = style == ButtonStyle::selected ? peach : style == ButtonStyle::primary && enabled ? Fade(ink, 0.65F) : surface;
        DrawRectangleLinesEx(bounds, 1.0F, border);
    }
    const Color label_color = !enabled ? overlay : style == ButtonStyle::selected ? peach : ink;
    const int padding = std::max(4, (width - textWidth(label, 13, true)) / 2);
    clippedText(label, x + padding, y + (height - 14) / 2, width - padding - 3, 13, label_color, true);
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

void choices(int x, int y, int width, const std::string& label, std::size_t& index,
             std::size_t count) {
    panel(x, y, width, 28, mantle);
    if (button(x, y, 24, "‹", count > 1U, lavender, ButtonStyle::quiet)) { index = (index + count - 1U) % count; }
    const int label_x = std::max(27, (width - textWidth(label, 13)) / 2);
    clippedText(label, x + label_x, y + 7, width - label_x - 25, 13,
                count == 0U ? overlay : foreground);
    if (button(x + width - 24, y, 24, "›", count > 1U, lavender, ButtonStyle::quiet)) { index = (index + 1U) % count; }
}

enum class TextField { none, can_id, can_data, adc_label, gpio_label, dbc_path, can_filter, adc_count };

struct TextFocus {
    TextField field{TextField::none};
    std::size_t caret{0};
    std::size_t anchor{0};
    int offset{0};
};

std::size_t glyphBoundary(std::string_view value, std::size_t current, int direction) {
    do {
        if (direction < 0) {
            if (current == 0) break;
            --current;
        } else { if (current == value.size()) break; ++current; }
    } while (current < value.size() && (static_cast<unsigned char>(value[current]) & 0xc0U) == 0x80U);
    return current;
}

bool keyPressed(KeyboardKey key) { return IsKeyPressed(key) || IsKeyPressedRepeat(key); }

bool enterPressed() { return IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER); }

void editText(TextFocus& focus, std::string& value, std::size_t limit, bool digits_only) {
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

void textEntry(int x, int y, int width, TextField field, TextFocus& focus, std::string& value,
               std::size_t limit, const char* placeholder, bool digits_only = false) {
    const Rectangle bounds = rect(x, y, width, 28);
    constexpr int size = 13;
    const int visible = width - 16;
    const auto max_offset = [&]() { return std::max(0, textWidth(value, size) - visible + 2); };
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

    DrawRectangleRec(bounds, mantle);
    DrawRectangleLinesEx(bounds, 1.0F, focused ? peach : surface);
    const int origin = x + 8 - (focused ? focus.offset : max_offset());
    BeginScissorMode(x + 8, y, visible, 28);
    if (focused && focus.anchor != focus.caret) {
        const int anchor_x = textWidth(value.substr(0, focus.anchor), size);
        DrawRectangle(origin + std::min(caret_x, anchor_x), y + 5,
                      std::abs(caret_x - anchor_x), 17, hover_surface);
    }
    const bool show_placeholder = value.empty() && !focused;
    text(show_placeholder ? placeholder : value, origin, y + 7, size, show_placeholder ? overlay : foreground);
    if (focused && static_cast<int>(GetTime() * 2.0) % 2 == 0) {
        const int caret = origin + caret_x;
        DrawLine(caret, y + 5, caret, y + 22, lavender);
    }
    EndScissorMode();
}

std::string plotNumber(double value, int precision = 6) {
    std::array<char, 32> buffer{};
    const auto formatted = std::to_chars(buffer.data(), buffer.data() + buffer.size(),
                                        value, std::chars_format::general, precision);
    return formatted.ec == std::errc{} ? std::string(buffer.data(), formatted.ptr) : "—";
}

struct PlotScale {
    double minimum;
    double maximum;
};

PlotScale autoScale(std::span<const fil::gui::PlotPoint> points) {
    if (points.empty()) return {0.0, 1.0};
    const auto [low, high] = std::ranges::minmax_element(points, {}, &fil::gui::PlotPoint::value);
    if (low->value != high->value) return {low->value, high->value};
    const double margin = std::max(1.0, std::abs(low->value) * 0.05);
    constexpr auto maximum = std::numeric_limits<double>::max();
    return {std::max(-maximum, low->value - margin), std::min(maximum, high->value + margin)};
}

void drawPlot(int left, int top, int width, int height, std::span<const fil::gui::PlotPoint> points,
              PlotScale scale, std::uint64_t end, unsigned seconds, Color color, const std::string& unit, std::optional<float> cursor = {}) {
    const int right = left + width;
    const int bottom = top + height;
    const auto bounds = rect(left, top, width, height);
    DrawRectangleRec(bounds, mantle);
    const int divisions = height < 110 ? 4 : 8;
    for (int line = 0; line <= divisions; ++line) {
        const int level_y = top + height * line / divisions;
        const bool major = line % 2 == 0;
        if (major) {
            const double value = std::lerp(scale.maximum, scale.minimum,
                                           static_cast<double>(line) / divisions);
            const auto label = plotNumber(value, 4);
            const int label_width = std::min(48, textWidth(label, 11));
            clippedText(label, left - 5 - label_width, level_y - 5, label_width, 11, muted);
        }
        DrawLine(left, level_y, right, level_y, major ? surface : Fade(surface, 0.54F));
    }
    for (int tick = 0; tick <= 12; ++tick) {
        const int tick_x = left + width * tick / 12;
        DrawLine(tick_x, top, tick_x, bottom, tick % 4 == 0 ? surface : Fade(surface, 0.54F));
    }

    const auto mouse = GetMousePosition();
    if (!cursor && CheckCollisionPointRec(mouse, bounds)) { cursor = std::clamp((mouse.x - bounds.x) / bounds.width, 0.0F, 1.0F); }
    const auto span = static_cast<std::uint64_t>(seconds) * 1'000'000'000U;
    const float cursor_x = bounds.x + bounds.width * cursor.value_or(1.0F);
    std::optional<Vector2> previous;
    std::optional<Vector2> nearest_position;
    const fil::gui::PlotPoint* nearest = nullptr;
    float distance = bounds.width + 1.0F;
    const double range = scale.maximum - scale.minimum;
    for (const auto& point : points) {
        if (point.time_ns > end || end - point.time_ns > span) continue;
        const auto fraction = 1.0F - static_cast<float>(end - point.time_ns) / static_cast<float>(span);
        const auto normalized = std::isfinite(range) ? (point.value - scale.minimum) / range
            : (point.value / 2.0 - scale.minimum / 2.0) / (scale.maximum / 2.0 - scale.minimum / 2.0);
        const Vector2 current{
            bounds.x + bounds.width * fraction,
            static_cast<float>(bottom) - bounds.height * static_cast<float>(normalized)
        };
        if (const auto delta = std::abs(cursor_x - current.x); cursor && delta < distance) {
            distance = delta;
            nearest = &point;
            nearest_position = current;
        }
        if (previous) DrawLineEx(*previous, current, 1.6F, color);
        previous = current;
    }

    if (cursor) DrawLineV({cursor_x, static_cast<float>(top)}, {cursor_x, static_cast<float>(bottom)}, peach);
    if (nearest_position) DrawCircleV(*nearest_position, 3.0F, peach);
    else if (previous) DrawCircleV(*previous, 2.7F, color);
    if (!previous) text("No samples in this window", left + 7, top + 9, 12, muted);

    const auto readout = nearest != nullptr ? timeLabel(nearest->time_ns) + "  ·  " + plotNumber(nearest->value) + (unit.empty() ? "" : " " + unit)
        : "Last " + std::to_string(seconds) + " s" + (unit.empty() ? "" : "  ·  " + unit);
    clippedText(readout, left, bottom + 8, width, 11, muted);
}

struct Event {
    std::uint64_t time_ns;
    std::uint64_t sequence;
    std::string source;
    std::string type;
    std::string fields;
    std::optional<AnnotationKey> annotation;
};

struct LabelEditor {
    AnnotationKey key;
    std::string draft;
};

struct GpioTarget {
    std::size_t board;
    std::size_t port;
    bool operator==(const GpioTarget&) const = default;
};

struct GpioSnapshot {
    GpioTarget target;
    std::uint32_t modes;
    std::uint16_t levels;
    std::uint16_t outputs;
    std::uint16_t external;
};

enum class Workspace { monitor, trace, can, signals, layout, dbc };
constexpr std::array pane_titles{"GPIO", "ADC", "CAN"};
constexpr std::array pane_colors{teal, lavender, peach};

class Dashboard {
public:
    Dashboard(Connection& connection, fil::gui::CanDecoderPaths default_decoders) : connection_(connection), default_decoders_(std::move(default_decoders)) {}

    void update() {
        if (closed_) return;
        try {
            pollGpio();
            const bool connected = connection_.update([this](const Frame& frame) { receive(frame); });
            if (!connected && !closed_) { closed_ = true; status_ = "Connection closed before END"; failed_ = true; }
        } catch (const std::exception& error) { closed_ = true; status_ = error.what(); failed_ = true; }
        if (closed_) connection_.close();
    }

    void draw() {
        const int width = GetScreenWidth();
        const int height = GetScreenHeight();
        ClearBackground(crust);
        panel(8, 5, width - 16, 38);
        DrawRectangle(8, 12, 3, 24, peach);
        text("  FIL", 22, 14, 16, peach, true);
        DrawLine(94, 13, 94, 35, surface);
        clippedText(network_, 110, 16, width - 530, 13, foreground, true);
        if (button(width - 403, 10, 126, controls_ ? "Hide I/O  [I]" : "Show I/O  [I]", true, lavender,
                   ButtonStyle::quiet) || (input_focus_.field == TextField::none && IsKeyPressed(KEY_I))) {
            controls_ = !controls_;
            input_focus_ = {};
            dragging_ = false;
        }
        const std::string state = closed_ ? (failed_ ? "ERROR" : "ENDED")
                                         : stopping_ ? "STOPPING" : hello_ ? "LIVE" : "CONNECTING";
        const Color state_color = closed_ ? (failed_ ? red : overlay) : stopping_ || !hello_ ? peach : green;
        const int state_x = width - 164 - textWidth(state, 13, true);
        DrawCircle(state_x - 10, 23, 7, Fade(state_color, 0.15F));
        DrawCircle(state_x - 10, 23, 3, state_color);
        text(state, state_x, 16, 13, state_color, true);
        if (button(width - 126, 9, 108, "  Stop", active(), red, ButtonStyle::quiet)) { stopping_ = request(MessageKind::stop, "Stop"); }
        if (controls_) drawRail(height);
        const int left = controls_ ? rail_width + 16 : 8;
        panel(left, 48, width - left - 8, height - 88);
        drawWorkspace(left + 8, width, height);
        panel(8, height - 34, width - 16, 30, base);
        DrawCircle(20, height - 19, 3, failed_ ? red : teal);
        const auto clock = hello_ ? "SIM  " + timeLabel(latest_time_ns_) : std::string{};
        const int clock_x = width - 20 - textWidth(clock, 13, true);
        clippedText(status_, 32, height - 26, clock_x - 48, 13, failed_ ? red : foreground);
        text(clock, clock_x, height - 26, 13, teal, true);
    }

private:
    void drawRail(int height) {
        panel(8, 48, rail_width, height - 88);
        text("  I/O CONTROLS", 18, 59, 13, muted, true);
        if (button(18, 81, 152, "ADC / GPIO", true, foreground,
                   can_tab_ ? ButtonStyle::quiet : ButtonStyle::selected)) {
            can_tab_ = false;
            input_focus_ = {};
        }
        if (button(177, 81, 152, "CAN inject", true, foreground,
                   can_tab_ ? ButtonStyle::selected : ButtonStyle::quiet)) {
            can_tab_ = true;
            input_focus_ = {};
        }
        if (can_tab_) drawCan();
        else drawInputs();
        drawControlSummary();
    }

    bool active() const { return hello_ && !closed_ && !stopping_; }

    std::uint32_t nextRequestId() {
        do { ++request_id_; }
        while (request_id_ == 0U || request_id_ == gpio_request_ || outstanding_.contains(request_id_));
        return request_id_;
    }

    std::string portName() const { return std::string("GPIO") + "ABCDEFG"[port_]; }
    std::string adcName() const { return "ADC" + std::to_string(adc_ + 1U); }

    void pollGpio() {
        const auto target = GpioTarget{board_, port_};
        const auto now = GetTime();
        if (!active() || boards_.empty() || gpio_unavailable_ || gpio_request_ != 0U || workspace_ != Workspace::monitor || !layout_.shows(PaneKind::gpio)
            || (gpio_snapshot_ && gpio_snapshot_->target == target && now < next_gpio_poll_)) return;

        std::vector<std::uint8_t> payload;
        appendText(payload, boards_[board_]);
        appendText(payload, portName());
        const auto id = nextRequestId();
        connection_.send(Frame{MessageKind::gpio_read, id, std::move(payload)});
        gpio_request_ = id;
        gpio_target_ = target;
        next_gpio_poll_ = now + 0.25;
    }

    bool request(MessageKind kind, std::string label, std::vector<std::uint8_t> payload = {}) {
        try {
            if (outstanding_.size() >= 64U) throw std::runtime_error("Waiting for server replies");
            const auto id = nextRequestId();
            connection_.send(Frame{kind, id, std::move(payload)});
            status_ = label + " sent; waiting for server";
            failed_ = false;
            outstanding_.emplace(id, std::move(label));
            return true;
        } catch (const std::exception& error) { status_ = error.what(); failed_ = true; return false; }
    }

    void receive(const Frame& frame) {
        Payload payload(frame.payload);
        switch (frame.kind) {
        case MessageKind::hello: {
            if (hello_ || frame.request_id != 0U) throw std::runtime_error("Unexpected HELLO");
            network_name_ = payload.text();
            const auto boards = payload.number(4);
            const auto buses = payload.number(4);
            network_ = network_name_ + "  ·  " + std::to_string(boards)
                + (boards == 1U ? " board  ·  " : " boards  ·  ") + std::to_string(buses)
                + (buses == 1U ? " CAN bus" : " CAN buses");
            hello_ = true;
            if (request(MessageKind::describe, "Discover targets")) describe_id_ = request_id_;
            break;
        }
        case MessageKind::targets:
            if (describe_id_ == 0U || frame.request_id != describe_id_) { throw std::runtime_error("Unexpected TARGETS"); }
            boards_ = payload.names();
            buses_ = payload.names();
            outstanding_.erase(describe_id_);
            describe_id_ = 0U;
            status_ = "Connected";
            try {
                decoders_.restore(network_name_, std::move(default_decoders_));
            } catch (const std::exception& error) { status_ = error.what(); failed_ = true; }
            break;
        case MessageKind::reply: {
            const auto result = payload.number(2);
            const auto when = payload.number(8);
            latest_time_ns_ = std::max(latest_time_ns_, when);
            const auto message = payload.text();
            if (frame.request_id == gpio_request_ && gpio_request_ != 0U) { gpio_request_ = 0U; gpio_unavailable_ = true; break; }
            const auto request = outstanding_.find(frame.request_id);
            if (request == outstanding_.end()) throw std::runtime_error("Unexpected REPLY");
            failed_ = result != 0U;
            status_ = request->second + (failed_ ? ": " + (message.empty() ? std::to_string(result) : message) : " accepted at " + timeLabel(when));
            if (frame.request_id == describe_id_) describe_id_ = 0U;
            if (request->second == "Stop" && failed_) stopping_ = false;
            outstanding_.erase(request);
            break;
        }
        case MessageKind::gpio_state:
            if (gpio_request_ == 0U || frame.request_id != gpio_request_) { throw std::runtime_error("Unexpected GPIO_STATE"); }
            latest_time_ns_ = std::max(latest_time_ns_, payload.number(8));
            gpio_snapshot_ = GpioSnapshot{
                gpio_target_, static_cast<std::uint32_t>(payload.number(4)),
                static_cast<std::uint16_t>(payload.number(2)),
                static_cast<std::uint16_t>(payload.number(2)),
                static_cast<std::uint16_t>(payload.number(2))
            };
            gpio_request_ = 0U;
            break;
        case MessageKind::trace: {
            Event event{payload.number(8), payload.number(8), payload.text(), payload.text(), {}, {}};
            latest_time_ns_ = std::max(latest_time_ns_, event.time_ns);
            fil::gui::TraceFields monitor_fields;
            const bool monitor_event = event.type == "adc_sample" || event.type == "can_tx" || event.type == "can_rx";
            const auto count = payload.number(2);
            for (std::uint64_t index = 0; index < count; ++index) {
                const auto key = payload.text();
                const auto value = payload.text();
                if ((event.type == "adc_sample" && key == "channel") || ((event.type == "gpio_input" || event.type == "gpio_output") && key == "pin")) {
                    event.annotation = AnnotationKey{network_name_, event.source, value};
                }
                if (!event.fields.empty()) event.fields += "  ";
                event.fields += key + "=" + value;
                if (monitor_event) monitor_fields.emplace_back(key, value);
            }
            if (monitor_event) {
                if (const auto* logged = history_.observe(
                        event.time_ns, event.sequence, event.source, event.type, monitor_fields);
                    logged != nullptr && !signal_plots_.empty()) {
                    if (const auto* decoder = decoders_.database(logged->bus)) {
                        for (auto& plot : signal_plots_) plot.observe(*logged, *decoder);
                    }
                }
                if (event.type == "adc_sample" && !adc_chosen_ && !boards_.empty() && event.source == boards_[board_] + "." + adcName() && event.annotation) {
                    const auto channel = fil::config::parseUnsigned((*event.annotation)[2]);
                    if (channel && channel.value() < 20U) { channel_ = static_cast<std::size_t>(channel.value()); adc_chosen_ = true; }
                }
            }
            if (events_.size() == 512U) events_.pop_front();
            if (!held_trace_ && scroll_ >= 1.0F && matchesFilter(event)) scroll_ += 1.0F;
            events_.push_back(std::move(event));
            break;
        }
        case MessageKind::end: {
            constexpr std::array reasons{"Stopped by client", "Input closed", "Duration reached",
                                         "All boards stopped", "Runtime failure"};
            const auto when = payload.number(8);
            latest_time_ns_ = std::max(latest_time_ns_, when);
            const auto reason = payload.number(1);
            const auto code = payload.number(1);
            const auto message = payload.text();
            closed_ = true;
            failed_ = code != 0U;
            status_ = reason < reasons.size() ? reasons[reason] : "Session ended";
            status_ += " at " + timeLabel(when);
            if (!message.empty()) status_ += "  " + message;
            break;
        }
        default:
            throw std::runtime_error("Unexpected message from server");
        }
        payload.finish();
    }

    void drawInputs() {
        constexpr int x = 18;
        constexpr int width = 311;
        const bool have_board = !boards_.empty();
        const std::string board = have_board ? boards_[board_] : "No board discovered";
        text("Board", x, 132, 13, muted);
        choices(x + 62, 125, width - 62, board, board_, boards_.size());

        DrawRectangle(x, 166, width, 1, surface);
        text("ADC INPUT", x, 177, 13, lavender, true);
        const std::string adc = adcName();
        const auto previous_adc = adc_;
        const auto previous_channel = channel_;
        choices(x, 200, 151, adc, adc_, 5);
        choices(x + 159, 200, 152, "Ch " + std::to_string(channel_), channel_, 20);
        if (adc_ != previous_adc || channel_ != previous_channel) adc_chosen_ = true;
        text("Raw count", x, 241, 13, muted);
        textEntry(x + 198, 232, 61, TextField::adc_count, input_focus_, adc_count_, 4U, "0", true);
        const Rectangle slider = rect(x, 260, width, 21);
        const auto mouse = GetMousePosition();
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, slider)) { dragging_ = true; }
        if (IsMouseButtonUp(MOUSE_BUTTON_LEFT)) dragging_ = false;
        if (dragging_) {
            const float fraction = std::clamp((mouse.x - slider.x - 8.0F) / (slider.width - 16.0F),
                                              0.0F, 1.0F);
            adc_count_ = std::to_string(static_cast<unsigned>(fraction * 4095.0F + 0.5F));
        }
        unsigned value = 0U;
        const char* end = adc_count_.data() + adc_count_.size();
        const auto parsed = std::from_chars(adc_count_.data(), end, value);
        const bool valid_count = parsed.ec == std::errc{} && parsed.ptr == end && value <= 4095U;
        text("/ 4095", x + 265, 241, 13, valid_count ? muted : red);
        DrawRectangle(x, 265, width, 3, surface);
        if (valid_count) {
            const int fill = static_cast<int>(value * static_cast<unsigned>(width - 16) / 4095U);
            DrawRectangle(x + 8, 265, fill, 3, lavender);
            DrawCircle(x + 8 + fill, 266, dragging_ ? 7.0F : 5.0F, lavender);
        }
        if (button(x, 285, 40, "-1", valid_count && value > 0U)) adc_count_ = std::to_string(--value);
        if (button(x + 46, 285, 40, "+1", valid_count && value < 4095U)) adc_count_ = std::to_string(++value);
        const bool can_apply = active() && have_board && valid_count;
        if (button(x + 94, 285, 217, "Apply ADC input", can_apply, lavender, ButtonStyle::primary)
            || (can_apply && input_focus_.field == TextField::adc_count && enterPressed())) {
            std::vector<std::uint8_t> payload;
            appendText(payload, boards_[board_]);
            appendText(payload, adc);
            appendNumber(payload, static_cast<std::uint32_t>(channel_), 1);
            appendNumber(payload, value, 2);
            request(MessageKind::adc_set, adc + " channel " + std::to_string(channel_)
                + " = " + std::to_string(value), std::move(payload));
        }

        if (have_board) { drawAnnotation(x, 321, TextField::adc_label, adc_label_, boards_[board_] + "." + adc, channel_); }

        DrawRectangle(x, 365, width, 1, surface);
        text("GPIO DRIVE", x, 377, 13, teal, true);
        const std::string port = portName();
        choices(x, 400, 151, port, port_, 7);
        choices(x + 159, 400, 152, "Pin " + std::to_string(pin_), pin_, 16);
        constexpr std::array actions{"Low", "High", "Release"};
        constexpr std::array colors{lavender, green, muted};
        for (std::uint32_t action = 0; action < actions.size(); ++action) {
            if (!button(x + static_cast<int>(action) * 106, 436, 99, actions[action],
                        active() && have_board, colors[action])) continue;
            std::vector<std::uint8_t> payload;
            appendText(payload, boards_[board_]);
            appendText(payload, port);
            appendNumber(payload, static_cast<std::uint32_t>(pin_), 1);
            appendNumber(payload, action, 1);
            request(MessageKind::gpio_set, port + " pin " + std::to_string(pin_)
                + " " + actions[action], std::move(payload));
            next_gpio_poll_ = 0.0;
        }
        if (have_board) { drawAnnotation(x, 472, TextField::gpio_label, gpio_label_, boards_[board_] + "." + port, pin_); }
    }

    void drawAnnotation(int x, int y, TextField field, LabelEditor& editor, const std::string& source,
                        std::size_t index) {
        AnnotationKey key{network_name_, source, std::to_string(index)};
        if (editor.key != key) {
            editor.draft = annotations_.get(key);
            editor.key = std::move(key);
            if (input_focus_.field == field) input_focus_ = {};
        }
        textEntry(x, y, 246, field, input_focus_, editor.draft, 120U, "Label");
        if (button(x + 254, y, 57, "Save", true, mauve, ButtonStyle::quiet) || (input_focus_.field == field && enterPressed())) {
            try {
                annotations_.set(editor.key, editor.draft);
                status_ = editor.draft.empty() ? "Label cleared" : "Label saved: " + editor.draft;
                failed_ = false;
                input_focus_ = {};
            } catch (const std::exception& error) { status_ = error.what(); failed_ = true; }
        }
    }

    void drawCan() {
        constexpr int x = 18;
        constexpr int width = 311;
        text("Virtual CAN bus", x, 128, 13, muted);
        choices(x, 149, width, buses_.empty() ? "No bus configured" : buses_[bus_], bus_, buses_.size());
        DrawRectangle(x, 189, width, 1, surface);
        constexpr std::array formats{"Classic / 11-bit", "Classic / 29-bit",
                                     "CAN FD / 11-bit", "CAN FD / 29-bit"};
        text("Frame format", x, 202, 13, muted);
        choices(x, 223, width, formats[format_], format_, formats.size());
        if (button(x, 259, width, brs_ && format_ >= 2U ? "Bit-rate switching: on" : "Bit-rate switching: off", format_ >= 2U)) {
            brs_ = !brs_;
        }
        text("Identifier · hex", x, 307, 13, muted);
        textEntry(x, 328, width, TextField::can_id, input_focus_, can_id_, 32U, "123");
        text("Data bytes · hex", x, 371, 13, muted);
        textEntry(x, 392, width, TextField::can_data, input_focus_, can_data_, 512U, "DE AD BE EF");
        if (button(x, 436, width, "Inject CAN frame", active() && !buses_.empty(), peach,
                   ButtonStyle::primary)) {
            injectCan();
        }
    }

    void drawControlSummary() const {
        constexpr int x = 18;
        constexpr int width = 311;
        DrawRectangle(x, 516, width, 1, surface);
        text("CURRENT SIGNALS", x, 530, 12, muted, true);
        if (boards_.empty()) return;
        const auto& board = boards_[board_];
        const auto adc = adcName() + "." + std::to_string(channel_);
        const auto& samples = history_.adc(board + "." + adcName(), channel_);
        const auto metric = [](int left, const std::string& name, const std::string& value, Color color) {
            DrawRectangleRounded(rect(left, 552, 152, 70), 0.16F, 6, mantle);
            DrawRectangle(left, 565, 2, 44, color);
            text(name, left + 13, 564, 12, muted, true);
            clippedText(value, left + 13, 585, 134, 19, color, true);
        };
        metric(x, adc, samples.empty() ? "—" : std::to_string(samples.back().value) + " count", lavender);
        const auto gpio = portName() + "." + std::to_string(pin_);
        const bool current = gpio_snapshot_ && gpio_snapshot_->target == GpioTarget{board_, port_};
        const std::string level = !current ? "—" : (gpio_snapshot_->levels & (1U << pin_)) ? "High" : "Low";
        metric(x + 159, gpio, level, teal);
        if (!buses_.empty() && decoders_.loaded(buses_[bus_])) {
            text("DBC", x, 640, 12, peach, true);
            clippedText(decoders_.path(buses_[bus_]).filename().string(), x + 36, 639, width - 36, 13, muted);
        }
    }

    void injectCan() {
        try {
            using namespace fil::devices;
            CanFrame frame;
            auto id = std::string_view(can_id_);
            if (id.starts_with("0x") || id.starts_with("0X")) id.remove_prefix(2);
            const auto parsed = std::from_chars(id.data(), id.data() + id.size(), frame.id, 16);
            if (parsed.ec != std::errc{} || parsed.ptr != id.data() + id.size()) {
                throw std::runtime_error("Enter a hexadecimal CAN identifier");
            }
            auto bytes = can_data_;
            std::erase(bytes, ' ');
            const std::size_t length = bytes.size() / 2U;
            const auto dlc = lengthToDlc(length);
            if (bytes.size() % 2U != 0U || !dlc || dlcToLength(*dlc) != length) {
                throw std::runtime_error("Enter 0-8, 12, 16, 20, 24, 32, 48, or 64 two-digit bytes");
            }
            for (std::size_t index = 0; index < length; ++index) {
                const char* start = bytes.data() + index * 2U;
                const auto byte = std::from_chars(start, start + 2, frame.data[index], 16);
                if (byte.ec != std::errc{} || byte.ptr != start + 2) {
                    throw std::runtime_error("CAN data must contain hexadecimal bytes");
                }
            }
            frame.dlc = *dlc;
            frame.extended = format_ % 2U != 0U;
            frame.fd = format_ >= 2U;
            frame.brs = frame.fd && brs_;
            const auto valid = validate(frame);
            if (!valid) throw std::runtime_error(valid.error().message);

            std::vector<std::uint8_t> payload;
            appendText(payload, buses_[bus_]);
            appendNumber(payload, frame.id, 4);
            appendNumber(payload, (frame.extended ? 1U : 0U) | (frame.fd ? 2U : 0U)
                | (frame.brs ? 4U : 0U), 1);
            appendNumber(payload, static_cast<std::uint32_t>(length), 1);
            payload.insert(payload.end(), frame.data.begin(),
                           frame.data.begin() + static_cast<std::ptrdiff_t>(length));
            request(MessageKind::can_inject, "CAN 0x" + std::string(id), std::move(payload));
        } catch (const std::exception& error) { status_ = error.what(); failed_ = true; }
    }

    void drawWorkspace(int x, int width, int height) {
        const int available = width - x - 16;
        const int stride = std::min(144, available / 5);
        constexpr std::array tabs{"Dashboard", "Trace", "CAN", "Signals", "Layout"};
        for (std::size_t index = 0; index < tabs.size(); ++index) {
            const auto workspace = static_cast<Workspace>(index);
            const auto label = std::to_string(index + 1) + "  " + tabs[index];
            if (button(x + static_cast<int>(index) * stride, 55, stride - 5, label, true, foreground,
                       (workspace_ == workspace || (workspace_ == Workspace::dbc && workspace == Workspace::can))
                           ? ButtonStyle::selected : ButtonStyle::quiet) ||
                (input_focus_.field == TextField::none && IsKeyPressed(KEY_ONE + static_cast<int>(index)))) {
                workspace_ = workspace;
                input_focus_ = {};
            }
        }
        DrawLine(x, 89, x + available, 89, surface);
        if (workspace_ == Workspace::trace) drawEvents(x, width, height);
        else if (workspace_ == Workspace::layout) drawLayout(x, available);
        else if (workspace_ == Workspace::dbc) drawDecoderSettings(x, available);
        else if (workspace_ == Workspace::can) drawCanPane(x, 96, available, height - 147, true);
        else if (workspace_ == Workspace::signals) drawSignals(x, 96, available, height - 147);
        else drawMonitor(x, 96, available, height - 146);
    }

    void configureDecoder(const std::string& bus, const std::string& file) {
        try {
            decoders_.configure(bus, file);
            std::erase_if(signal_plots_, [&](const fil::gui::CanSignalPlot& plot) { return plot.key.bus == bus; });
            dbc_path_ = decoders_.path(bus).string();
            status_ = file.empty() ? "Showing raw CAN frames on " + bus : "Loaded DBC for " + bus;
            failed_ = false;
            input_focus_ = {};
        } catch (const std::exception& error) { status_ = error.what(); failed_ = true; }
    }

    void drawDecoderSettings(int x, int width) {
        text("CAN decoding", x, 156, 18, foreground, true);
        if (button(x + width - 113, 148, 113, "Back to CAN")) { workspace_ = Workspace::can; input_focus_ = {}; }
        if (buses_.empty()) { text("No CAN buses in this session", x, 193, 14, muted); return; }
        choices(x, 194, 200, buses_[bus_], bus_, buses_.size());
        const auto& bus = buses_[bus_];
        if (dbc_bus_ != bus_) { dbc_bus_ = bus_; dbc_path_ = decoders_.path(bus).string(); input_focus_ = {}; }
        text("DBC file", x, 245, 13, muted);
        textEntry(x, 266, width - 97, TextField::dbc_path, input_focus_, dbc_path_, 4096U, "Path to a .dbc file");
        if ((button(x + width - 89, 266, 89, "Load", !dbc_path_.empty(), peach)
            || (input_focus_.field == TextField::dbc_path && enterPressed())) && !dbc_path_.empty()) {
            configureDecoder(bus, dbc_path_);
        }
        if (IsFileDropped()) {
            const auto files = LoadDroppedFiles();
            if (files.count != 0U) { dbc_path_ = files.paths[0]; configureDecoder(bus, dbc_path_); }
            UnloadDroppedFiles(files);
        }
        const auto& active_path = decoders_.path(bus);
        clippedText(active_path.empty() ? "Decoder: none" :
                    std::string(decoders_.loaded(bus) ? "Loaded: " : "Unavailable: ") + active_path.string(),
                    x, 322, width - 100, 13, active_path.empty() ? muted : peach);
        if (button(x + width - 89, 311, 89, "Remove", !active_path.empty(), muted)) { configureDecoder(bus, {}); }
        text("Paste a path or drop a DBC file here.", x, 363, 13, muted);
        text("Mappings are saved locally for each network and bus.", x, 385, 13, muted);
    }

    void saveLayout() {
        try {
            layout_.save();
            status_ = "Pane layout saved";
            failed_ = false;
        } catch (const std::exception& error) { status_ = error.what(); failed_ = true; }
    }

    void drawLayout(int x, int width) {
        text("Workspace layout", x, 116, 20, foreground, true);
        text("Choose which panes to show and set their order.", x, 148, 14, muted);
        text("ARRANGEMENT", x, 199, 12, muted, true);
        if (button(x, 225, 111, "Grid", true, teal,
                   layout_.stacked ? ButtonStyle::quiet : ButtonStyle::selected)) {
            layout_.stacked = false;
            saveLayout();
        }
        if (button(x + 119, 225, 111, "Stacked", true, teal,
                   layout_.stacked ? ButtonStyle::selected : ButtonStyle::quiet)) {
            layout_.stacked = true;
            saveLayout();
        }
        if (button(x + width - 87, 225, 87, "Reset", true, muted, ButtonStyle::quiet)) { layout_ = {}; saveLayout(); }

        for (std::size_t index = 0; index < layout_.order.size(); ++index) {
            auto& entry = layout_.order[index];
            const int y = 278 + static_cast<int>(index) * 52;
            const auto kind = static_cast<std::size_t>(entry.kind);
            DrawRectangleRounded(rect(x, y, width, 46), 0.22F, 6, mantle);
            text(pane_titles[kind], x + 14, y + 13, 17, entry.visible ? pane_colors[kind] : overlay, true);
            if (button(x + width - 191, y + 6, 87, entry.visible ? "Shown" : "Hidden", true,
                       entry.visible ? green : muted)) {
                entry.visible = !entry.visible;
                saveLayout();
            }
            const bool move_up = button(x + width - 93, y + 6, 37, "↑", index > 0U);
            const bool move_down = button(x + width - 48, y + 6, 37, "↓", index + 1U < layout_.order.size());
            if (move_up || move_down) { std::swap(entry, layout_.order[move_up ? index - 1U : index + 1U]); saveLayout(); break; }
        }
        text("PREVIEW", x, 456, 12, muted, true);
        if (button(x + width - 157, 447, 157, "Open dashboard", true, peach, ButtonStyle::quiet)) {
            workspace_ = Workspace::monitor;
        }
        drawMonitor(x, 484, width, std::min(320, GetScreenHeight() - 546), true);
    }

    void drawMonitor(int x, int top, int width, int usable, bool preview = false) {
        std::array<PaneKind, 3> visible{};
        int count = 0;
        for (const auto& pane : layout_.order) { if (pane.visible) visible[static_cast<std::size_t>(count++)] = pane.kind; }
        if (count == 0) {
            text("No panes shown", x + 14, top + 78, 18, foreground, true);
            if (!preview && button(x + 14, top + 111, 135, "Open layout", true, peach)) workspace_ = Workspace::layout;
            return;
        }

        constexpr int gap = 6;
        const bool stacked = layout_.stacked || count == 1;
        for (int index = 0; index < count; ++index) {
            int left = x;
            int y = top;
            int pane_width = width;
            int pane_height = usable;
            if (stacked) {
                pane_height = (usable - (count - 1) * gap) / count;
                y += index * (pane_height + gap);
            } else {
                const bool full = count == 3 && index == 2;
                const int column = full ? 0 : index;
                const int first_width = (width - gap) / 2;
                pane_width = full ? width : column == 0 ? first_width : width - gap - first_width;
                pane_height = count == 3 ? (usable - gap) / 2 : usable;
                left += column * (first_width + gap);
                if (full) y += pane_height + gap;
            }
            const auto pane = visible[static_cast<std::size_t>(index)];
            if (preview) {
                const auto kind = static_cast<std::size_t>(pane);
                const auto color = pane_colors[kind];
                const auto bounds = rect(left, y, pane_width, pane_height);
                DrawRectangleRec(bounds, Fade(color, 0.09F));
                DrawRectangleLinesEx(bounds, 1, Fade(color, 0.45F));
                const int label_x = left + (pane_width - textWidth(pane_titles[kind], 15, true)) / 2;
                text(pane_titles[kind], label_x, y + pane_height / 2 - 8, 15, color, true);
                continue;
            }
            panel(left, y, pane_width, pane_height);
            switch (pane) {
            case PaneKind::gpio: drawGpioPane(left, y, pane_width, pane_height); break;
            case PaneKind::adc: drawAdcPane(left, y, pane_width, pane_height); break;
            case PaneKind::can: drawCanPane(left, y, pane_width, pane_height); break;
            }
        }
    }

    void drawGpioPane(int x, int y, int width, int height) {
        const auto port = portName();
        paneHeader(x, y, width, "GPIO", teal);
        choices(x + width - 137, y + 4, 124, port, port_, 7);
        const auto snapshot = gpio_snapshot_ && gpio_snapshot_->target == GpioTarget{board_, port_}
            ? &*gpio_snapshot_ : nullptr;
        const int columns = width >= 535 && height < 340 ? 8 : 4;
        const int rows = 16 / columns;
        const int tile_width = (width - 28 - (columns - 1) * 5) / columns;
        const int tile_height = std::min(90, (height - 85 - (rows - 1) * 4) / rows);
        for (std::size_t pin = 0; pin < 16; ++pin) {
            const auto bit = 1U << pin;
            const bool high = snapshot && (snapshot->levels & bit) != 0U;
            const bool external = snapshot && (snapshot->external & bit) != 0U;
            const int tile_x = x + 14 + (static_cast<int>(pin) % columns) * (tile_width + 5);
            const int tile_y = y + 43 + (static_cast<int>(pin) / columns) * (tile_height + 4);
            const auto bounds = rect(tile_x, tile_y, tile_width, tile_height);
            const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
            if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { pin_ = pin; can_tab_ = false; input_focus_ = {}; }
            const bool selected = pin_ == pin;
            const Color fill = hover ? hover_surface : high ? Fade(teal, 0.15F) : selected ? Fade(peach, 0.1F) : crust;
            DrawRectangleRounded(bounds, 0.22F, 5, fill);
            DrawRectangleRoundedLines(bounds, 0.22F, 5, selected ? peach : high ? Fade(teal, 0.5F) : surface);
            const int middle = tile_y + tile_height / 2;
            if (high) DrawCircle(tile_x + 11, middle, 7, Fade(teal, 0.18F));
            if (snapshot) DrawCircle(tile_x + 11, middle, 3.0F, high ? teal : overlay);
            else DrawCircleLines(tile_x + 11, middle, 3.0F, overlay);
            const std::string name = std::string{'P', port.back()} + std::to_string(pin);
            text(name, tile_x + 21, middle - 6, 12, selected ? peach : snapshot ? foreground : overlay, selected);
            if (snapshot && tile_width >= 88) {
                text(high ? "HI" : "LO", tile_x + tile_width - 25, middle - 6, 11, high ? teal : overlay, true);
            }
            if (external) DrawRectangle(tile_x + tile_width - 8, tile_y + 5, 3, 3, peach);
        }
        std::string details = gpio_unavailable_ ? "GPIO snapshots unavailable on this server" : "Waiting for port state";
        if (snapshot) {
            constexpr std::array modes{"Input", "Output", "Alternate", "Analog"};
            const auto bit = 1U << pin_;
            const auto mode = (snapshot->modes >> (pin_ * 2U)) & 3U;
            details = std::string(modes[mode]) + ((snapshot->levels & bit) ? " · High" : " · Low");
            if ((snapshot->external & bit) != 0U) details += " · Driven";
            if (mode == 1U || mode == 2U) details += (snapshot->outputs & bit) ? " · Latch 1" : " · Latch 0";
        }
        clippedText(details, x + 14, y + height - 33, width - 28, 12, muted);
        if (!boards_.empty()) {
            const auto label = annotations_.get({network_name_, boards_[board_] + "." + port, std::to_string(pin_)});
            if (!label.empty()) clippedText(label, x + 14, y + height - 17, width - 28, 11, mauve);
        }
    }

    void drawAdcPane(int x, int y, int width, int height) {
        paneHeader(x, y, width, "ADC", lavender);
        const auto previous_adc = adc_;
        const auto previous_channel = channel_;
        const int instance_width = width < 300 ? 112 : 124;
        const int channel_width = width < 300 ? 90 : 106;
        const int channel_x = x + width - 13 - channel_width;
        choices(channel_x - instance_width - 7, y + 4, instance_width, adcName(), adc_, 5);
        choices(channel_x, y + 4, channel_width, std::to_string(channel_), channel_, 20);
        if (adc_ != previous_adc || channel_ != previous_channel) adc_chosen_ = true;
        const auto source = boards_.empty() ? std::string{} : boards_[board_] + "." + adcName();
        const auto& samples = history_.adc(source, channel_);
        const auto label = annotations_.get({network_name_, source, std::to_string(channel_)});
        const auto channel_label = label.empty() ? source + " · Ch " + std::to_string(channel_) : label;
        clippedText(channel_label, x + 14, y + 46, width - 119, 13, muted);
        const auto reading = samples.empty() ? std::string("—") : std::to_string(samples.back().value);
        text(reading, x + width - 14 - textWidth(reading, 21, true), y + 40, 21, lavender, true);
        const int left = x + 52;
        const int right = x + width - 16;
        const int top = y + 79;
        const int meter_width = width - 28;
        DrawRectangle(x + 14, y + 65, meter_width, 4, surface);
        if (!samples.empty()) {
            const float ratio = std::clamp(static_cast<float>(samples.back().value) / 4095.0F, 0.0F, 1.0F);
            const int fill = static_cast<int>(ratio * static_cast<float>(meter_width));
            DrawRectangleGradientH(x + 14, y + 65, fill, 4, mauve, lavender);
        }
        const int bottom = y + height - 29;
        std::vector<fil::gui::PlotPoint> points;
        points.reserve(samples.size());
        for (const auto& sample : samples) { points.push_back({sample.time_ns, static_cast<double>(sample.value), 0U}); }
        const auto end = samples.empty() ? latest_time_ns_ : samples.back().time_ns;
        drawPlot(left, top, right - left, bottom - top, points, {0.0, 4095.0}, end, 3, lavender, "count");
    }

    void drawCanPane(int x, int y, int width, int height, bool inspector = false) {
        if (inspector) panel(x, y, width, height);
        paneHeader(x, y, width, inspector ? "CAN bus monitor" : "CAN", peach);
        choices(x + width - 159, y + 4, 145,
                buses_.empty() ? "No bus" : buses_[bus_], bus_, buses_.size());
        const std::string bus = buses_.empty() ? "" : buses_[bus_];
        const auto& live = history_.can(bus);
        const auto* decoder = decoders_.database(bus);
        const int inspector_height = inspector ? 207 : 0;
        const int head = y + (inspector ? 79 : 43);
        const int row_height = 21;
        const int footer = y + height - 34 - inspector_height;
        const int first_row = head + 19;
        const int rows = std::max(0, (footer - first_row - 3) / row_height);
        const bool show_length = width >= 430;
        const int id_x = x + (inspector ? 144 : 54);
        const int length_x = id_x + 91;
        const int data_x = show_length ? length_x + 47 : id_x + 81;
        const int data_width = x + width - data_x - 15;
        const bool split_data = decoder && data_width >= 410;
        const int payload_width = std::min(260, data_width * 2 / 5);
        const int payload_x = x + width - 15 - payload_width;
        const auto mouse = GetMousePosition();
        std::vector<const fil::gui::CanTraffic*> filtered;
        int scroll_rows = 0;
        if (inspector) {
            filtered = drawCanLogToolbar(bus, decoder, live, x, y + 41, width,
                rect(x + 12, first_row, width - 24, rows * row_height), rows);
            scroll_rows = static_cast<int>(can_scroll_);
        }
        const auto count = inspector ? filtered.size() : live.size();

        text("DIR", x + 17, head, 11, overlay, true);
        if (inspector) text("TIME (ms)", x + 55, head, 11, overlay, true);
        text("ID", id_x, head, 11, overlay, true);
        if (show_length) text("BYTES", length_x, head, 11, overlay, true);
        text(decoder ? "MESSAGE / DATA" : "DATA", data_x, head, 11, overlay, true);
        if (split_data) text("RAW BYTES", payload_x, head, 11, overlay, true);
        DrawLine(x + 12, first_row - 4, x + width - 12, first_row - 4, surface);
        if (count == 0U) {
            const bool empty = inspector && held_can_log_ ? held_can_log_->empty() : live.empty();
            text(empty ? "No frames received" : "No matching frames", x + 14, head + 32, 13, muted);
        }
        for (int row = 0; row < rows && static_cast<std::size_t>(row + scroll_rows) < count; ++row) {
            const auto index = count - 1U - static_cast<std::size_t>(row + scroll_rows);
            const auto& frame = inspector ? *filtered[index] : live[index];
            const int line = first_row + row * row_height;
            const auto bounds = rect(x + 12, line, width - 24, row_height - 1);
            const bool hover = CheckCollisionPointRec(mouse, bounds);
            const bool selected = inspected_can_ && inspected_can_->first == bus && inspected_can_->second.sequence == frame.sequence;
            DrawRectangleRec(bounds, hover || selected ? surface : row % 2 == 0 ? crust : base);
            if (selected) DrawRectangle(x + 12, line, 2, row_height - 1, peach);
            const auto direction_color = frame.transmit ? peach : teal;
            DrawRectangle(x + 15, line + 3, 25, 15, Fade(direction_color, 0.15F));
            text(frame.transmit ? "TX" : "RX", x + 20, line + 4, 12, direction_color, true);
            if (inspector) {
                const auto micros = frame.time_ns / 1000U;
                const auto fractional = std::to_string(1000U + micros % 1000U).substr(1);
                clippedText(std::to_string(micros / 1000U) + "." + fractional,
                            x + 55, line + 5, id_x - x - 63, 12, muted);
            }
            clippedText(frame.id, id_x, line + 5, (show_length ? length_x : data_x) - id_x - 6,
                        12, foreground, true);
            if (show_length) text(frame.length, length_x, line + 5, 12, frame.fd ? lavender : muted);
            const auto decoded = decoders_.decode(bus, frame);
            std::string data = frame.data.empty() ? "—" : frame.data;
            if (decoded) {
                data = decoded->name;
                if (!decoded->signals.empty()) {
                    const auto& signal = decoded->signals.front();
                    data += "  ·  " + signal.name + "=" + signal.value;
                }
            }
            if (split_data && decoded) {
                clippedText(frame.data, payload_x, line + 5, payload_width, 12, muted);
            }
            clippedText(data, data_x, line + 5, split_data && decoded ? payload_x - data_x - 8 : data_width,
                        12, decoded ? lavender : foreground, decoded.has_value());
            if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                inspected_can_ = std::pair{bus, frame};
                signal_scroll_ = 0;
                workspace_ = Workspace::can;
            }
        }
        if (inspector) {
            const auto total = held_can_log_ ? held_can_log_->size() : live.size();
            const auto summary = std::to_string(count) + " / " + std::to_string(total)
                + (held_can_log_ ? " frames  ·  Held" : " frames  ·  Live");
            text(summary, x + 14, footer + 10, 11, held_can_log_ ? peach : muted);
        } else { text("Select a frame to inspect", x + 14, footer + 10, 11, overlay); }
        if (button(x + width - 109, footer, 95, "DBC…", !buses_.empty(),
                   decoder ? peach : muted, ButtonStyle::quiet)) {
            workspace_ = Workspace::dbc;
            dbc_bus_.reset();
            input_focus_ = {};
        }
        if (inspector) drawCanInspector(bus, x + 14, footer + 44, width - 28);
    }

    std::vector<const fil::gui::CanTraffic*> drawCanLogToolbar(
        const std::string& bus, const fil::devices::Dbc* decoder,
        const std::deque<fil::gui::CanTraffic>& live, int x, int y, int width, Rectangle table, int visible_rows) {
        if (can_log_bus_ != bus) { can_log_bus_ = bus; held_can_log_.reset(); can_scroll_ = 0.0F; }
        constexpr std::array names{"All", "TX", "RX"};
        for (std::size_t index = 0; index < names.size(); ++index) {
            const auto direction = static_cast<fil::gui::CanDirection>(index);
            if (button(x + 12 + static_cast<int>(index) * 44, y, 40, names[index], true, muted,
                       can_direction_ == direction ? ButtonStyle::selected : ButtonStyle::quiet)) {
                can_direction_ = direction;
                can_scroll_ = 0.0F;
            }
        }
        const auto previous_query = can_query_;
        textEntry(x + 151, y, width - 345, TextField::can_filter, input_focus_, can_query_,
                  128U, "Filter ID, message or source");
        if (can_query_ != previous_query) can_scroll_ = 0.0F;

        const float wheel = CheckCollisionPointRec(GetMousePosition(), table) ? GetMouseWheelMove() : 0.0F;
        const bool toggle_hold = button(x + width - 182, y, 74, held_can_log_ ? "Resume" : "Hold",
                                        held_can_log_ || !live.empty(), peach);
        if (toggle_hold && held_can_log_) { held_can_log_.reset(); can_scroll_ = 0.0F; }
        auto matching = fil::gui::filterCanLog(held_can_log_ ? *held_can_log_ : live,
                                              can_direction_, can_query_, decoder);
        if (!held_can_log_ && ((toggle_hold && !live.empty()) || (wheel < 0.0F && matching.size() > static_cast<std::size_t>(visible_rows)))) {
            held_can_log_ = live;
            matching = fil::gui::filterCanLog(*held_can_log_, can_direction_, can_query_, decoder);
        }
        can_scroll_ = std::clamp(can_scroll_ - wheel * 3.0F, 0.0F,
            static_cast<float>(std::max(0, static_cast<int>(matching.size()) - visible_rows)));
        if (button(x + width - 102, y, 90, "Copy CSV", !matching.empty(), muted)) {
            const auto csv = fil::gui::canLogCsv(bus, matching, decoder);
            SetClipboardText(csv.c_str());
            status_ = "Copied " + std::to_string(matching.size()) + " CAN frames as CSV";
            failed_ = false;
        }
        return matching;
    }

    void drawCanInspector(const std::string& bus, int x, int y, int width) {
        DrawRectangle(x, y, width, 1, surface);
        if (!inspected_can_ || inspected_can_->first != bus) {
            text("Select a frame to see the payload and signals", x, y + 18, 13, muted);
            return;
        }
        const auto& frame = inspected_can_->second;
        const auto decoded = decoders_.decode(bus, frame);
        const auto title = frame.id + "  " + (decoded ? decoded->name : frame.source);
        const auto details = timeLabel(frame.time_ns) + (frame.transmit ? "  TX  " : "  RX  ")
            + (frame.fd ? "FD  " : "") + frame.data;
        clippedText(title, x, y + 11, width - 86, 15, peach, true);
        clippedText(details, x, y + 34, width, 12, muted);
        if (button(x + width - 72, y + 3, 72, "Copy", true, muted, ButtonStyle::quiet)) {
            auto summary = title + '\n' + details;
            if (decoded) {
                for (const auto& signal : decoded->signals) { summary += '\n' + signal.name + " = " + signal.value; }
            }
            SetClipboardText(summary.c_str());
            status_ = "Copied CAN frame " + frame.id;
            failed_ = false;
        }
        if (!decoded || decoded->signals.empty()) return;
        constexpr int rows = 6;
        const int count = static_cast<int>(decoded->signals.size());
        if (CheckCollisionPointRec(GetMousePosition(), rect(x, y + 54, width, rows * 19))) {
            signal_scroll_ -= static_cast<int>(GetMouseWheelMove());
        }
        signal_scroll_ = std::clamp(signal_scroll_, 0, std::max(0, count - rows));
        for (int row = 0; row < rows && row + signal_scroll_ < count; ++row) {
            const auto& signal = decoded->signals[static_cast<std::size_t>(row + signal_scroll_)];
            const int detail_y = y + 54 + row * 19;
            if (row % 2 == 0) DrawRectangle(x, detail_y - 2, width, 19, base);
            clippedText(signal.name, x + 4, detail_y, width / 2 - 8, 13, foreground);
            clippedText(signal.value, x + width / 2, detail_y, width / 2 - 68, 13, lavender);
            if (button(x + width - 56, detail_y - 2, 56, "Plot", std::isfinite(signal.physical_value),
                       lavender, ButtonStyle::quiet, 18)) {
                pinSignal(frame, *decoded, signal);
            }
        }
    }

    void pinSignal(const fil::gui::CanTraffic& frame, const fil::devices::DecodedCanMessage& message,
                   const fil::devices::DecodedSignal& signal) {
        const auto* database = decoders_.database(frame.bus);
        if (database == nullptr || !frame.payload) return;
        fil::gui::CanSignalKey key{
            frame.bus, frame.source, frame.payload->id, frame.payload->extended, frame.transmit, signal.name
        };
        if (std::ranges::find(signal_plots_, key, &fil::gui::CanSignalPlot::key) != signal_plots_.end()) {
            workspace_ = Workspace::signals;
            return;
        }
        if (signal_plots_.size() == 4U) { status_ = "Remove a plot in Signals before pinning another"; failed_ = true; return; }
        auto& plot = signal_plots_.emplace_back(
            fil::gui::CanSignalPlot{std::move(key), message.name, signal.unit, {}});
        for (const auto& previous : history_.can(frame.bus)) plot.observe(previous, *database);
        if (plot.history.latest() == nullptr) plot.observe(frame, *database);
        input_focus_ = {};
        workspace_ = Workspace::signals;
        status_ = "Plotted " + message.name + "." + signal.name;
        failed_ = false;
    }

    void drawSignals(int x, int y, int width, int height) {
        panel(x, y, width, height);
        paneHeader(x, y, width, "CAN signals", lavender);
        constexpr std::array<unsigned, 3> ranges{1, 3, 10};
        for (std::size_t index = 0; index < ranges.size(); ++index) {
            const auto seconds = ranges[index];
            if (button(x + width - 171 + static_cast<int>(index) * 54, y + 4, 50,
                       std::to_string(seconds) + " s", true, lavender, signal_span_ == seconds ? ButtonStyle::selected : ButtonStyle::quiet)) {
                signal_span_ = seconds;
            }
        }
        if (signal_plots_.empty()) {
            text("No signals plotted", x + 15, y + 54, 15, foreground, true);
            text("Select a CAN frame, then click Plot beside a decoded signal.", x + 15, y + 80, 13, muted);
            if (button(x + 15, y + 106, 124, "Open CAN", true, peach)) workspace_ = Workspace::can;
            return;
        }

        const auto span = static_cast<std::uint64_t>(signal_span_) * 1'000'000'000U;
        const auto start = latest_time_ns_ > span ? latest_time_ns_ - span : 0U;
        const auto count = static_cast<int>(signal_plots_.size());
        const int slot_height = (height - 48) / count;
        const int left = x + 63;
        const int chart_width = width - 79;
        const auto mouse = GetMousePosition();
        std::optional<float> cursor;
        std::optional<std::size_t> remove;
        for (int index = 0; index < count; ++index) {
            const int top = y + 38 + slot_height * index;
            const auto plot_area = rect(left, top + 34, chart_width, slot_height - 62);
            if (CheckCollisionPointRec(mouse, plot_area)) { cursor = (mouse.x - plot_area.x) / plot_area.width; break; }
        }
        constexpr std::array colors{lavender, teal, peach, mauve};
        for (int index = 0; index < count; ++index) {
            const auto slot = static_cast<std::size_t>(index);
            const auto& plot = signal_plots_[slot];
            const auto color = colors[slot];
            const int top = y + 38 + slot_height * index;
            if (slot != 0U) DrawLine(x + 10, top - 1, x + width - 10, top - 1, surface);
            DrawRectangle(x + 15, top + 14, 10, 2, color);
            const auto title = plot.message + "." + plot.key.signal + "  ·  " + plot.key.source
                + (plot.key.transmit ? " TX" : " RX");
            clippedText(title, x + 32, top + 8, width - 204, 13, foreground, true);
            const auto* current = plot.history.latest();
            const auto value = current == nullptr ? std::string("—") : plotNumber(current->value)
                + (plot.unit.empty() ? "" : " " + plot.unit);
            clippedText(value, std::max(x + width - 161, x + width - 45 - textWidth(value, 13)),
                        top + 8, std::min(116, textWidth(value, 13) + 2), 13, color);
            if (button(x + width - 37, top + 1, 26, "×", true, muted, ButtonStyle::quiet)) remove = slot;
            const auto points = plot.history.slice(start, latest_time_ns_);
            drawPlot(left, top + 34, chart_width, slot_height - 62, points, autoScale(points),
                     latest_time_ns_, signal_span_, color, plot.unit, cursor);
        }
        if (remove) signal_plots_.erase(signal_plots_.begin() + static_cast<std::ptrdiff_t>(*remove));
    }

    void drawEvents(int x, int width, int height) {
        const int right = width - 16;
        if (button(right - 91, 96, 91, " Clear", !events_.empty(), muted, ButtonStyle::quiet)) {
            events_.clear();
            held_trace_.reset();
            selected_.reset();
            scroll_ = 0;
        }

        constexpr std::array filters{"All", "ADC", "GPIO", "CAN"};
        for (std::size_t index = 0; index < filters.size(); ++index) {
            if (button(x + static_cast<int>(index) * 67, 96, 63, filters[index], true, lavender,
                       index == filter_ ? ButtonStyle::selected : ButtonStyle::quiet)) {
                filter_ = index;
                scroll_ = 0;
            }
        }

        if (button(right - 280, 96, 82, held_trace_ ? "Resume" : "Hold", !events_.empty(), peach,
                   held_trace_ ? ButtonStyle::selected : ButtonStyle::quiet)) {
            if (held_trace_) {
                held_trace_.reset();
                scroll_ = 0;
            } else {
                held_trace_ = events_;
            }
        }
        const auto& trace = held_trace_ ? *held_trace_ : events_;
        constexpr int header_y = 130;
        constexpr int first_y = 160;
        constexpr int row_height = 23;
        const int details_y = height - 124;
        const int rows = (details_y - first_y - 10) / row_height;
        const int source_x = x + 110;
        const int type_x = source_x + std::clamp((right - x) * 26 / 100, 135, 237);
        const int fields_x = type_x + 147;
        DrawRectangle(x, header_y, right - x, 29, surface);
        text("TIME (µs)", x + 10, header_y + 8, 12, muted, true);
        text("SOURCE", source_x, header_y + 8, 12, muted, true);
        text("EVENT", type_x, header_y + 8, 12, muted, true);
        text("DETAILS", fields_x, header_y + 8, 12, muted, true);

        const auto count = static_cast<int>(std::ranges::count_if(
            trace, [this](const Event& event) { return matchesFilter(event); }));
        if (button(right - 193, 96, 97, "Copy CSV", count > 0, teal, ButtonStyle::quiet)) {
            std::string csv = "time_ns,source,event,label,details\r\n";
            for (const auto& event : trace) {
                if (!matchesFilter(event)) continue;
                const auto time = std::to_string(event.time_ns);
                const auto label = eventLabel(event);
                fil::gui::appendCsvRow(csv, std::array<std::string_view, 5>{
                    time, event.source, event.type, label, event.fields});
            }
            SetClipboardText(csv.c_str());
        }
        const auto mouse = GetMousePosition();
        if (CheckCollisionPointRec(mouse, rect(x, first_y, right - x, details_y - first_y))) { scroll_ += GetMouseWheelMove() * 2.0F; }
        scroll_ = std::clamp(scroll_, 0.0F, static_cast<float>(std::max(0, count - rows)));
        const int scroll_rows = static_cast<int>(scroll_);
        int position = std::min(count, rows + scroll_rows);
        for (auto next = trace.rbegin(); next != trace.rend(); ++next) {
            if (!matchesFilter(*next)) continue;
            --position;
            if (position < 0) break;
            if (position < rows) {
                const int y = first_y + position * row_height;
                const auto bounds = rect(x, y, right - x, row_height - 1);
                const bool hovered = CheckCollisionPointRec(mouse, bounds);
                if (hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) selected_ = *next;
                const bool selected = selected_ && selected_->sequence == next->sequence;
                DrawRectangleRec(bounds, hovered || selected ? surface : position % 2 == 0 ? base : mantle);
                if (selected) DrawRectangle(x, y, 2, row_height - 1, mauve);

                const auto label = eventLabel(*next);
                const Color category = next->type.starts_with("gpio_") ? teal
                    : next->type.starts_with("adc_") ? lavender : next->type.starts_with("can_") ? peach : muted;
                clippedText(std::to_string(next->time_ns / 1000U), x + 10, y + 7,
                            source_x - x - 16, 13, muted);
                clippedText(next->source, source_x, y + 7, type_x - source_x - 12, 13, foreground);
                clippedText(next->type, type_x, y + 7, fields_x - type_x - 10, 13, category, true);
                clippedText(label.empty() ? next->fields : label + " · " + next->fields,
                            fields_x, y + 7, right - fields_x - 8, 13, label.empty() ? muted : mauve);
            }
        }
        if (count == 0) {
            const std::string headline = events_.empty() ? "No trace events yet" : "No matching events";
            const std::string hint = events_.empty() ? "Events appear here as the simulator emits them." : "Choose another filter to see recent events.";
            const int center = (x + right) / 2;
            const int middle = (first_y + details_y) / 2;
            text(headline, center - textWidth(headline, 17, true) / 2, middle - 16, 17, foreground, true);
            text(hint, center - textWidth(hint, 13) / 2, middle + 13, 13, overlay);
        }

        DrawRectangle(x, details_y, right - x, 1, surface);
        if (selected_) {
            const auto label = eventLabel(*selected_);
            const auto title = selected_->source + " · " + selected_->type + " · "
                + timeLabel(selected_->time_ns) + (label.empty() ? "" : " · " + label);
            clippedText(title, x + 10, details_y + 13, right - x - 98, 14, mauve, true);
            clippedText(selected_->fields, x + 10, details_y + 40, right - x - 20, 13, foreground);
            if (button(right - 74, details_y + 5, 74, "Copy", true, muted, ButtonStyle::quiet)) {
                SetClipboardText((title + "\n" + selected_->fields).c_str());
            }
        } else { text("Select an event to inspect its payload", x + 10, details_y + 17, 13, overlay); }
        text(std::to_string(count) + " / " + std::to_string(trace.size()) + " events",
             x + 10, height - 80, 12, muted);
        const bool following = !held_trace_ && scroll_rows == 0;
        const std::string follow = held_trace_ ? "Held snapshot" : following ? "Following latest" : "Scroll down to follow";
        text(follow, right - textWidth(follow, 12) - 8, height - 80, 12, following ? teal : peach);
    }

    bool matchesFilter(const Event& event) const {
        constexpr std::array prefixes{"", "adc_", "gpio_", "can_"};
        return event.type.starts_with(prefixes[filter_]);
    }

    std::string eventLabel(const Event& event) const { return event.annotation ? annotations_.get(*event.annotation) : ""; }

    Connection& connection_;
    fil::gui::CanDecoderPaths default_decoders_;
    bool hello_{false};
    bool stopping_{false};
    bool closed_{false};
    bool failed_{false};
    bool dragging_{false};
    bool adc_chosen_{false};
    bool controls_{true};
    bool can_tab_{false};
    bool brs_{false};
    std::string network_{"Waiting for simulator"};
    std::string network_name_;
    std::string status_{"Connected to TCP endpoint; waiting for HELLO"};
    std::uint32_t request_id_{0};
    std::uint32_t describe_id_{0};
    std::map<std::uint32_t, std::string> outstanding_;
    std::vector<std::string> boards_;
    std::vector<std::string> buses_;
    std::deque<Event> events_;
    std::optional<std::deque<Event>> held_trace_;
    std::optional<Event> selected_;
    Workspace workspace_{Workspace::monitor};
    PaneLayout layout_{PaneLayout::load()};
    fil::gui::MonitorHistory history_;
    fil::gui::CanDecoders decoders_;
    std::optional<std::size_t> dbc_bus_;
    std::string dbc_path_;
    std::optional<std::pair<std::string, fil::gui::CanTraffic>> inspected_can_;
    std::optional<std::deque<fil::gui::CanTraffic>> held_can_log_;
    std::string can_log_bus_;
    std::string can_query_;
    fil::gui::CanDirection can_direction_{fil::gui::CanDirection::all};
    float can_scroll_{0.0F};
    int signal_scroll_{0};
    std::vector<fil::gui::CanSignalPlot> signal_plots_;
    unsigned signal_span_{3U};
    std::uint64_t latest_time_ns_{0U};
    std::uint32_t gpio_request_{0U};
    GpioTarget gpio_target_{};
    std::optional<GpioSnapshot> gpio_snapshot_;
    double next_gpio_poll_{0.0};
    bool gpio_unavailable_{false};
    std::size_t board_{0};
    std::size_t adc_{0};
    std::size_t channel_{0};
    std::string adc_count_{"0"};
    std::size_t port_{0};
    std::size_t pin_{0};
    std::size_t bus_{0};
    std::size_t format_{0};
    std::string can_id_{"123"};
    std::string can_data_;
    TextFocus input_focus_;
    fil::gui::Annotations annotations_;
    LabelEditor adc_label_;
    LabelEditor gpio_label_;
    std::size_t filter_{0};
    float scroll_{0.0F};
};
} // namespace

int main(int argc, char** argv) {
    std::vector<const char*> endpoint;
    fil::gui::CanDecoderPaths default_decoders;
    for (int index = 1; index < argc; ++index) {
        const auto argument = std::string_view(argv[index]);
        if (argument == "--help" || argument == "-h") {
            std::cout << "Usage: fil-gui [HOST [PORT]] [--dbc BUS=FILE]...\n" << "Default endpoint: 127.0.0.1:5555. Saved decoders override --dbc.\n";
            return 0;
        }
        if (argument == "--dbc") {
            const auto value = index + 1 < argc ? std::string_view(argv[++index]) : std::string_view{};
            const auto separator = value.find('=');
            if (separator == std::string_view::npos || separator == 0U || separator + 1U == value.size()) {
                std::cerr << "fil-gui: --dbc requires BUS=FILE\n";
                return 2;
            }
            const auto bus = value.substr(0, separator);
            if (!default_decoders.try_emplace(std::string(bus), value.substr(separator + 1U)).second) {
                std::cerr << "fil-gui: duplicate --dbc for bus " << bus << '\n';
                return 2;
            }
        } else if (argument.starts_with('-') || endpoint.size() == 2U) {
            std::cerr << "fil-gui: unexpected argument: " << argument << '\n';
            return 2;
        } else { endpoint.push_back(argv[index]); }
    }
    const auto port = fil::config::parseUnsigned(endpoint.size() == 2U ? endpoint[1] : "5555");
    if (!port || port.value() == 0U || port.value() > 65535U) { std::cerr << "fil-gui: PORT must be in [1, 65535]\n"; return 2; }
    try {
        const auto service = std::to_string(port.value());
        Connection connection(endpoint.empty() ? "127.0.0.1" : endpoint[0], service.c_str());
        Dashboard dashboard(connection, std::move(default_decoders));
        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT | FLAG_WINDOW_HIGHDPI);
        InitWindow(1240, 818, "fil - Peripheral Console");
        if (!IsWindowReady()) return 4;
        SetExitKey(KEY_NULL);
        regular_font = loadUiFont("HackNerdFont-Regular.ttf");
        bold_font = loadUiFont("HackNerdFont-Bold.ttf");
        SetWindowMinSize(980, 746);
        SetTargetFPS(60);
        while (!WindowShouldClose()) { dashboard.update(); BeginDrawing(); dashboard.draw(); EndDrawing(); }
        UnloadFont(bold_font);
        UnloadFont(regular_font);
        CloseWindow();
    } catch (const std::exception& error) { std::cerr << "fil-gui: " << error.what() << '\n'; return 4; }
}
