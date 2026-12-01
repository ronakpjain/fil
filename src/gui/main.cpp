#include "annotations.hpp"
#include "connection.hpp"

#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"

#include <raylib.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdint>
#include <deque>
#include <iostream>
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
constexpr int rail_width = 350;
constexpr int trace_left = 384;

Font regular_font;
Font bold_font;

Font loadUiFont(const char* filename) {
    std::vector<int> codepoints{0xf011, 0xf120, 0xf12d, 0xf1de};
    // Latin, Greek, Cyrillic, and UI punctuation (including arrows and units).
    for (const auto& [first, last] : std::array{
             std::pair{32, 591}, std::pair{0x0370, 0x052f}, std::pair{0x2000, 0x2070},
             std::pair{0x2190, 0x2199}}) {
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
        for (std::size_t index = 0U; index < size; ++index) {
            value |= static_cast<std::uint64_t>(bytes[index]) << (index * 8U);
        }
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

    void finish() const {
        if (!bytes_.empty()) throw std::runtime_error("Unexpected bytes in server payload");
    }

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
    for (std::size_t index = 0; index < size; ++index) {
        payload.push_back(static_cast<std::uint8_t>(value & 0xffU));
        value >>= 8U;
    }
}

void appendText(std::vector<std::uint8_t>& payload, const std::string& value) {
    appendNumber(payload, static_cast<std::uint32_t>(value.size()), 2);
    payload.insert(payload.end(), value.begin(), value.end());
}

std::string timeLabel(std::uint64_t ns) {
    return std::to_string(ns / 1000U) + " µs";
}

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

void clippedText(const std::string& value, int x, int y, int width, int size, Color color,
                 bool strong = false) {
    BeginScissorMode(x, y, width, size + 4);
    text(value, x, y, size, color, strong);
    EndScissorMode();
}

enum class ButtonStyle { normal, quiet, selected, primary };

bool button(int x, int y, int width, const std::string& label, bool enabled = true,
            Color ink = foreground, ButtonStyle style = ButtonStyle::normal) {
    const Rectangle bounds = rect(x, y, width, 34);
    const bool hover = enabled && CheckCollisionPointRec(GetMousePosition(), bounds);
    Color fill = hover ? hover_surface : surface;
    if (style == ButtonStyle::quiet && !hover) fill = BLANK;
    if (style == ButtonStyle::primary && enabled) fill = hover ? foreground : ink;
    if (style == ButtonStyle::selected) fill = hover_surface;
    DrawRectangleRounded(bounds, 0.28F, 6, fill);
    const Color label_color = !enabled ? overlay : style == ButtonStyle::primary ? crust : ink;
    const int padding = std::max(5, (width - textWidth(label, 15, true)) / 2);
    clippedText(label, x + padding, y + 9, width - padding - 4, 15, label_color, true);
    if (style == ButtonStyle::selected) DrawRectangle(x + 9, y + 32, width - 18, 2, ink);
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

void choices(int x, int y, int width, const std::string& label, std::size_t& index,
             std::size_t count) {
    DrawRectangleRounded(rect(x, y, width, 34), 0.28F, 6, crust);
    if (button(x, y, 32, "‹", count > 1U, lavender, ButtonStyle::quiet)) {
        index = (index + count - 1U) % count;
    }
    const int label_x = std::max(36, (width - textWidth(label, 15)) / 2);
    clippedText(label, x + label_x, y + 9, width - label_x - 34, 15,
                count == 0U ? overlay : foreground);
    if (button(x + width - 32, y, 32, "›", count > 1U, lavender, ButtonStyle::quiet)) {
        index = (index + 1U) % count;
    }
}

void textEntry(int x, int y, int width, int field, int& focus, std::string& value,
               std::size_t limit, const char* placeholder) {
    const Rectangle bounds = rect(x, y, width, 34);
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (CheckCollisionPointRec(GetMousePosition(), bounds)) focus = field;
        else if (focus == field) focus = 0;
    }
    if (focus == field) {
        for (int character = GetCharPressed(); character > 0; character = GetCharPressed()) {
            if (character < 32 || character == 127) continue;
            int size = 0;
            const char* utf8 = CodepointToUTF8(character, &size);
            if (value.size() + static_cast<std::size_t>(size) <= limit) {
                value.append(utf8, static_cast<std::size_t>(size));
            }
        }
        if ((IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)) && !value.empty()) {
            auto start = value.size() - 1U;
            while (start > 0U && (static_cast<unsigned char>(value[start]) & 0xc0U) == 0x80U) --start;
            value.resize(start);
        }
        if (IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL)
            || IsKeyDown(KEY_LEFT_SUPER) || IsKeyDown(KEY_RIGHT_SUPER)) {
            if (IsKeyPressed(KEY_A)) value.clear();
            if (IsKeyPressed(KEY_V)) {
                if (const char* clipboard = GetClipboardText(); clipboard != nullptr) {
                    const std::string_view pasted(clipboard);
                    if (pasted.size() <= limit - value.size()
                        && pasted.find_first_of("\r\n\t") == std::string_view::npos) {
                        value.append(pasted);
                    }
                }
            }
        }
    }
    DrawRectangleRounded(bounds, 0.30F, 6, crust);
    if (focus == field) DrawRectangleLinesEx(bounds, 1.0F, lavender);
    const std::string label = value.empty() && focus != field ? placeholder : value;
    const int text_width = textWidth(label, 15);
    const int offset = std::max(0, text_width - (width - 22));
    BeginScissorMode(x + 8, y, width - 16, 34);
    text(label, x + 8 - offset, y + 9, 15, label == value ? foreground : overlay);
    if (focus == field && static_cast<int>(GetTime() * 2.0) % 2 == 0) {
        const int caret = x + 9 - offset + text_width;
        DrawLine(caret, y + 7, caret, y + 25, lavender);
    }
    EndScissorMode();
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

class Dashboard {
public:
    explicit Dashboard(Connection& connection) : connection_(connection) {}

    void update() {
        if (closed_) return;
        try {
            const bool connected = connection_.update([this](const Frame& frame) { receive(frame); });
            if (!connected && !closed_) {
                closed_ = true;
                status_ = "Connection closed before END";
                failed_ = true;
            }
        } catch (const std::exception& error) {
            closed_ = true;
            status_ = error.what();
            failed_ = true;
        }
        if (closed_) connection_.close();
    }

    void draw() {
        const int width = GetScreenWidth();
        const int height = GetScreenHeight();
        ClearBackground(base);
        DrawRectangle(0, 0, width, 72, crust);
        DrawRectangle(0, 71, width, 1, surface);
        DrawRectangleRounded(rect(20, 17, 40, 39), 0.24F, 6, surface);
        text("", 32, 25, 22, mauve);
        text("fil / Peripheral Console", 76, 15, 21, foreground, true);
        clippedText(network_, 76, 43, width - 338, 13, muted);
        const std::string state = closed_ ? "ENDED" : stopping_ ? "STOPPING" : hello_ ? "LIVE" : "CONNECTING";
        const Color state_color = closed_ ? overlay : stopping_ || !hello_ ? peach : green;
        const int state_x = width - 164 - textWidth(state, 13, true);
        DrawCircle(state_x - 10, 36, 4, state_color);
        text(state, state_x, 29, 13, state_color, true);
        if (button(width - 140, 19, 120, "  Stop", active(), red, ButtonStyle::quiet)) {
            stopping_ = request(MessageKind::stop, "Stop");
        }
        DrawRectangleRounded(rect(18, 89, rail_width, height - 144), 0.05F, 6, mantle);
        DrawRectangleRounded(rect(trace_left, 89, width - trace_left - 18, height - 144),
                             0.035F, 6, mantle);
        text("  Inputs", 36, 104, 17, lavender, true);
        if (button(36, 134, 155, "ADC / GPIO", true, teal,
                   can_tab_ ? ButtonStyle::quiet : ButtonStyle::selected)) {
            can_tab_ = false;
            input_focus_ = 0;
        }
        if (button(195, 134, 155, "CAN", true, teal,
                   can_tab_ ? ButtonStyle::selected : ButtonStyle::quiet)) {
            can_tab_ = true;
            input_focus_ = 0;
        }
        if (can_tab_) drawCan();
        else drawInputs();
        drawEvents(width, height);
        DrawRectangle(0, height - 39, width, 39, crust);
        DrawRectangle(0, height - 39, width, 1, surface);
        DrawCircle(23, height - 19, 3, failed_ ? red : teal);
        clippedText(status_, 36, height - 26, width - 55, 14, failed_ ? red : foreground);
    }

private:
    bool active() const { return hello_ && !closed_ && !stopping_; }

    bool request(MessageKind kind, std::string label, std::vector<std::uint8_t> payload = {}) {
        try {
            if (outstanding_.size() >= 64U) throw std::runtime_error("Waiting for server replies");
            do { ++request_id_; } while (request_id_ == 0U || outstanding_.contains(request_id_));
            connection_.send(Frame{kind, request_id_, std::move(payload)});
            status_ = label + " sent; waiting for server";
            failed_ = false;
            outstanding_.emplace(request_id_, std::move(label));
            return true;
        } catch (const std::exception& error) {
            status_ = error.what();
            failed_ = true;
            return false;
        }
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
            if (describe_id_ == 0U || frame.request_id != describe_id_) {
                throw std::runtime_error("Unexpected TARGETS");
            }
            boards_ = payload.names();
            buses_ = payload.names();
            outstanding_.erase(describe_id_);
            describe_id_ = 0U;
            status_ = "Connected";
            break;
        case MessageKind::reply: {
            const auto result = payload.number(2);
            const auto when = payload.number(8);
            const auto message = payload.text();
            const auto request = outstanding_.find(frame.request_id);
            if (request == outstanding_.end()) throw std::runtime_error("Unexpected REPLY");
            failed_ = result != 0U;
            status_ = request->second + (failed_
                ? ": " + (message.empty() ? std::to_string(result) : message)
                : " accepted at " + timeLabel(when));
            if (frame.request_id == describe_id_) describe_id_ = 0U;
            if (request->second == "Stop" && failed_) stopping_ = false;
            outstanding_.erase(request);
            break;
        }
        case MessageKind::trace: {
            Event event{payload.number(8), payload.number(8), payload.text(), payload.text(), {}, {}};
            const auto count = payload.number(2);
            for (std::uint64_t index = 0; index < count; ++index) {
                const auto key = payload.text();
                const auto value = payload.text();
                if ((event.type == "adc_sample" && key == "channel")
                    || ((event.type == "gpio_input" || event.type == "gpio_output") && key == "pin")) {
                    event.annotation = AnnotationKey{network_name_, event.source, value};
                }
                if (!event.fields.empty()) event.fields += "  ";
                event.fields += key + "=" + value;
            }
            if (events_.size() == 512U) events_.pop_front();
            if (scroll_ >= 1.0F && matchesFilter(event)) scroll_ += 1.0F;
            events_.push_back(std::move(event));
            break;
        }
        case MessageKind::end: {
            constexpr std::array reasons{"Stopped by client", "Input closed", "Duration reached",
                                         "All boards stopped", "Runtime failure"};
            const auto when = payload.number(8);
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
        constexpr int x = 36;
        constexpr int width = 314;
        const bool have_board = !boards_.empty();
        const std::string board = have_board ? boards_[board_] : "No board discovered";
        text("Board", x, 195, 14, muted);
        choices(x + 64, 186, width - 64, board, board_, boards_.size());

        DrawRectangle(x, 235, width, 1, surface);
        text("Analog input", x, 251, 17, foreground, true);
        text("ADC", x + width - textWidth("ADC", 13, true), 253, 13, teal, true);
        const std::string adc = "ADC" + std::to_string(adc_ + 1);
        choices(x, 285, 151, adc, adc_, 5);
        choices(x + 161, 285, 153, "Ch " + std::to_string(channel_), channel_, 20);
        const Rectangle slider = rect(x, 358, width, 39);
        const auto mouse = GetMousePosition();
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, slider)) {
            dragging_ = true;
        }
        if (IsMouseButtonUp(MOUSE_BUTTON_LEFT)) dragging_ = false;
        if (dragging_) {
            const float fraction = std::clamp((mouse.x - slider.x - 8.0F) / (slider.width - 16.0F),
                                              0.0F, 1.0F);
            adc_value_ = static_cast<std::size_t>(fraction * 4095.0F + 0.5F);
        }
        const std::string value = std::to_string(adc_value_) + " / 4095";
        text("Raw count", x, 338, 14, muted);
        text(value, x + width - textWidth(value, 14, true), 338, 14, teal, true);
        const int fill = static_cast<int>(adc_value_ * static_cast<std::size_t>(width - 16) / 4095U);
        DrawRectangleRounded(rect(x, 374, width, 6), 1.0F, 8, surface);
        if (fill > 0) DrawRectangle(x + 8, 374, fill, 6, teal);
        DrawCircle(x + 8 + fill, 377, dragging_ ? 9.0F : 7.0F, teal);
        if (button(x, 402, 46, "-1", adc_value_ > 0U)) --adc_value_;
        if (button(x + 54, 402, 46, "+1", adc_value_ < 4095U)) ++adc_value_;
        if (button(x + 110, 402, 204, "Apply ADC input", active() && have_board, teal,
                   ButtonStyle::primary)) {
            std::vector<std::uint8_t> payload;
            appendText(payload, boards_[board_]);
            appendText(payload, adc);
            appendNumber(payload, static_cast<std::uint32_t>(channel_), 1);
            appendNumber(payload, static_cast<std::uint32_t>(adc_value_), 2);
            request(MessageKind::adc_set, adc + " channel " + std::to_string(channel_)
                + " = " + std::to_string(adc_value_), std::move(payload));
        }

        if (have_board) {
            drawAnnotation(x, 450, 3, adc_label_, boards_[board_] + "." + adc, channel_);
        }

        DrawRectangle(x, 506, width, 1, surface);
        text("Digital input", x, 523, 17, foreground, true);
        text("GPIO", x + width - textWidth("GPIO", 13, true), 525, 13, teal, true);
        const std::string port = std::string("GPIO") + "ABCDEFG"[port_];
        choices(x, 556, 151, port, port_, 7);
        choices(x + 161, 556, 153, "Pin " + std::to_string(pin_), pin_, 16);
        constexpr std::array actions{"Low", "High", "Release"};
        constexpr std::array colors{lavender, green, muted};
        for (std::uint32_t action = 0; action < actions.size(); ++action) {
            if (!button(x + static_cast<int>(action) * 108, 600, 98, actions[action],
                        active() && have_board, colors[action])) continue;
            std::vector<std::uint8_t> payload;
            appendText(payload, boards_[board_]);
            appendText(payload, port);
            appendNumber(payload, static_cast<std::uint32_t>(pin_), 1);
            appendNumber(payload, action, 1);
            request(MessageKind::gpio_set, port + " pin " + std::to_string(pin_)
                + " " + actions[action], std::move(payload));
        }
        if (have_board) {
            drawAnnotation(x, 646, 4, gpio_label_, boards_[board_] + "." + port, pin_);
        }
    }

    void drawAnnotation(int x, int y, int field, LabelEditor& editor, const std::string& source,
                        std::size_t index) {
        AnnotationKey key{network_name_, source, std::to_string(index)};
        if (editor.key != key) {
            editor.draft = annotations_.get(key);
            editor.key = std::move(key);
            if (input_focus_ == field) input_focus_ = 0;
        }
        textEntry(x, y, 249, field, input_focus_, editor.draft, 120U, "Add a label");
        if (button(x + 257, y, 57, "Save", true, mauve, ButtonStyle::quiet)
            || (input_focus_ == field && IsKeyPressed(KEY_ENTER))) {
            try {
                annotations_.set(editor.key, editor.draft);
                status_ = editor.draft.empty() ? "Label cleared" : "Label saved: " + editor.draft;
                failed_ = false;
                input_focus_ = 0;
            } catch (const std::exception& error) {
                status_ = error.what();
                failed_ = true;
            }
        }
    }

    void drawCan() {
        constexpr int x = 36;
        constexpr int width = 314;
        text("Virtual CAN bus", x, 191, 14, muted);
        choices(x, 214, width, buses_.empty() ? "No bus configured" : buses_[bus_], bus_, buses_.size());
        DrawRectangle(x, 266, width, 1, surface);
        constexpr std::array formats{"Classic / 11-bit", "Classic / 29-bit",
                                     "CAN FD / 11-bit", "CAN FD / 29-bit"};
        text("Frame format", x, 283, 14, muted);
        choices(x, 306, width, formats[format_], format_, formats.size());
        if (button(x, 348, width, brs_ && format_ >= 2U ? "Bit-rate switching: on"
                                                        : "Bit-rate switching: off", format_ >= 2U)) {
            brs_ = !brs_;
        }
        text("Identifier · hex", x, 406, 14, muted);
        textEntry(x, 429, width, 1, input_focus_, can_id_, 32U, "123");
        text("Data bytes · hex", x, 487, 14, muted);
        textEntry(x, 510, width, 2, input_focus_, can_data_, 512U, "DE AD BE EF");
        if (button(x, 570, width, "Inject CAN frame", active() && !buses_.empty(), teal,
                   ButtonStyle::primary)) {
            injectCan();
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
        } catch (const std::exception& error) {
            status_ = error.what();
            failed_ = true;
        }
    }

    void drawEvents(int width, int height) {
        constexpr int x = trace_left + 18;
        const int right = width - 36;
        text("Live trace", x, 104, 17, lavender, true);
        if (button(right - 91, 96, 91, " Clear", !events_.empty(), muted, ButtonStyle::quiet)) {
            events_.clear();
            selected_.reset();
            scroll_ = 0;
        }

        constexpr std::array filters{"All", "ADC", "GPIO", "CAN"};
        for (std::size_t index = 0; index < filters.size(); ++index) {
            if (button(x + static_cast<int>(index) * 67, 134, 63, filters[index], true, lavender,
                       index == filter_ ? ButtonStyle::selected : ButtonStyle::quiet)) {
                filter_ = index;
                scroll_ = 0;
            }
        }

        constexpr int header_y = 184;
        constexpr int first_y = 215;
        constexpr int row_height = 29;
        const int details_y = height - 145;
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
            events_, [this](const Event& event) { return matchesFilter(event); }));
        const auto mouse = GetMousePosition();
        if (CheckCollisionPointRec(mouse, rect(x, first_y, right - x, details_y - first_y))) {
            scroll_ += GetMouseWheelMove() * 2.0F;
        }
        scroll_ = std::clamp(scroll_, 0.0F, static_cast<float>(std::max(0, count - rows)));
        const int scroll_rows = static_cast<int>(scroll_);
        int position = std::min(count, rows + scroll_rows);
        for (auto next = events_.rbegin(); next != events_.rend(); ++next) {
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
                    : next->type.starts_with("adc_") ? lavender
                    : next->type.starts_with("can_") ? peach : muted;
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
            const std::string hint = events_.empty() ? "Events appear here as the simulator emits them."
                                                    : "Choose another filter to see recent events.";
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
        } else {
            text("Select an event to inspect its payload", x + 10, details_y + 17, 13, overlay);
        }
        text(std::to_string(count) + " / " + std::to_string(events_.size()) + " events",
             x + 10, height - 80, 12, muted);
        const std::string follow = scroll_rows == 0 ? "Following latest" : "Scroll down to follow";
        text(follow, right - textWidth(follow, 12) - 8, height - 80, 12, scroll_rows == 0 ? teal : peach);
    }

    bool matchesFilter(const Event& event) const {
        constexpr std::array prefixes{"", "adc_", "gpio_", "can_"};
        return event.type.starts_with(prefixes[filter_]);
    }

    std::string eventLabel(const Event& event) const {
        return event.annotation ? annotations_.get(*event.annotation) : "";
    }

    Connection& connection_;
    bool hello_{false};
    bool stopping_{false};
    bool closed_{false};
    bool failed_{false};
    bool dragging_{false};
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
    std::optional<Event> selected_;
    std::size_t board_{0};
    std::size_t adc_{0};
    std::size_t channel_{0};
    std::size_t adc_value_{0};
    std::size_t port_{0};
    std::size_t pin_{0};
    std::size_t bus_{0};
    std::size_t format_{0};
    std::string can_id_{"123"};
    std::string can_data_;
    int input_focus_{0};
    fil::gui::Annotations annotations_;
    LabelEditor adc_label_;
    LabelEditor gpio_label_;
    std::size_t filter_{0};
    float scroll_{0.0F};
};

} // namespace

int main(int argc, char** argv) {
    const bool help = argc == 2 && (std::string_view(argv[1]) == "--help"
                                   || std::string_view(argv[1]) == "-h");
    if (help || argc > 3) {
        std::cout << "Usage: fil-gui [HOST [PORT]] (default 127.0.0.1:5555)\n";
        return help ? 0 : 2;
    }
    const auto port = fil::config::parseUnsigned(argc > 2 ? argv[2] : "5555");
    if (!port || port.value() == 0U || port.value() > 65535U) {
        std::cerr << "fil-gui: PORT must be in [1, 65535]\n";
        return 2;
    }
    try {
        const auto service = std::to_string(port.value());
        Connection connection(argc > 1 ? argv[1] : "127.0.0.1", service.c_str());
        Dashboard dashboard(connection);
        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT | FLAG_WINDOW_HIGHDPI);
        InitWindow(1240, 782, "fil - Peripheral Console");
        if (!IsWindowReady()) return 4;
        regular_font = loadUiFont("HackNerdFont-Regular.ttf");
        bold_font = loadUiFont("HackNerdFont-Bold.ttf");
        SetWindowMinSize(980, 746);
        SetTargetFPS(60);
        while (!WindowShouldClose()) {
            dashboard.update();
            BeginDrawing();
            dashboard.draw();
            EndDrawing();
        }
        UnloadFont(bold_font);
        UnloadFont(regular_font);
        CloseWindow();
    } catch (const std::exception& error) {
        std::cerr << "fil-gui: " << error.what() << '\n';
        return 4;
    }
}
