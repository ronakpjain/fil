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
constexpr Color foreground{205, 214, 244, 255};
constexpr Color muted{166, 173, 200, 255};
constexpr Color lavender{180, 190, 254, 255};
constexpr Color mauve{203, 166, 247, 255};
constexpr Color teal{148, 226, 213, 255};
constexpr Color green{166, 227, 161, 255};
constexpr Color red{243, 139, 168, 255};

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
    return std::to_string(ns / 1000U) + " us";
}

void text(const std::string& value, int x, int y, int size, Color color, bool strong = false) {
    DrawTextEx(strong ? bold_font : regular_font, value.c_str(),
               {static_cast<float>(x), static_cast<float>(y)}, static_cast<float>(size), 0.0F, color);
}

int textWidth(const std::string& value, int size, bool strong = false) {
    return static_cast<int>(MeasureTextEx(strong ? bold_font : regular_font,
                                         value.c_str(), static_cast<float>(size), 0.0F).x);
}

bool button(int x, int y, int width, const std::string& label, bool enabled = true,
            Color ink = foreground) {
    const Rectangle bounds{static_cast<float>(x), static_cast<float>(y),
                           static_cast<float>(width), 32.0F};
    const bool hover = enabled && CheckCollisionPointRec(GetMousePosition(), bounds);
    DrawRectangleRounded(bounds, 0.30F, 6, hover ? hover_surface : surface);
    BeginScissorMode(x + 5, y, width - 10, 32);
    text(label, x + 10, y + 7, 16, enabled ? ink : muted, true);
    EndScissorMode();
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

void choices(int x, int y, int width, const std::string& label, std::size_t& index,
             std::size_t count) {
    if (button(x, y, 34, "<", count > 1U)) index = (index + count - 1U) % count;
    button(x + 38, y, width - 76, label, false);
    if (button(x + width - 34, y, 34, ">", count > 1U)) index = (index + 1U) % count;
}

void textEntry(int x, int y, int width, int field, int& focus, std::string& value,
               std::size_t limit, const char* placeholder) {
    const Rectangle bounds{static_cast<float>(x), static_cast<float>(y),
                           static_cast<float>(width), 32.0F};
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
    const int text_width = textWidth(label, 16);
    const int offset = std::max(0, text_width - (width - 22));
    BeginScissorMode(x + 8, y, width - 16, 32);
    text(label, x + 8 - offset, y + 8, 16, label == value ? foreground : muted);
    if (focus == field) {
        const int caret = x + 9 - offset + text_width;
        DrawLine(caret, y + 7, caret, y + 25, lavender);
    }
    EndScissorMode();
}

struct Event {
    std::string type;
    std::string line;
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
        DrawRectangle(0, 0, width, 68, crust);
        DrawRectangle(0, 67, width, 1, surface);
        text("fil  /  Peripheral Console", 20, 16, 26, mauve);
        text(network_, 22, 49, 16, muted);
        if (button(width - 134, 19, 114, "Stop session", active(), red)) {
            stopping_ = request(MessageKind::stop, "Stop");
        }
        DrawRectangleRounded({20, 80, 330, static_cast<float>(height - 126)}, 0.06F, 6, mantle);
        DrawRectangleRounded({366, 80, static_cast<float>(width - 386),
                              static_cast<float>(height - 126)}, 0.04F, 6, mantle);
        if (button(36, 96, 143, "ADC / GPIO", can_tab_)) {
            can_tab_ = false;
            input_focus_ = 0;
        }
        if (button(189, 96, 143, "CAN", !can_tab_)) can_tab_ = true;
        DrawRectangle(can_tab_ ? 199 : 46, 124, 123, 2, mauve);
        if (can_tab_) drawCan();
        else drawInputs();
        drawEvents(width, height);
        BeginScissorMode(20, height - 37, width - 40, 30);
        text(status_, 20, height - 30, 16, failed_ ? red : green);
        EndScissorMode();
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
            network_ = network_name_ + "  |  " + std::to_string(boards) + " boards  /  "
                + std::to_string(buses) + " CAN buses";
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
            const auto when = payload.number(8);
            static_cast<void>(payload.number(8)); // sequence
            const auto source = payload.text();
            auto type = payload.text();
            auto line = timeLabel(when) + "  " + source + "  " + type;
            std::optional<AnnotationKey> annotation;
            const auto count = payload.number(2);
            for (std::uint64_t index = 0; index < count; ++index) {
                const auto key = payload.text();
                const auto value = payload.text();
                if ((type == "adc_sample" && key == "channel")
                    || ((type == "gpio_input" || type == "gpio_output") && key == "pin")) {
                    annotation = AnnotationKey{network_name_, source, value};
                }
                line += "  " + key + "=" + value;
            }
            if (events_.size() == 512U) events_.pop_front();
            if (line.size() > 512U) line.resize(512U);
            events_.push_back(Event{std::move(type), std::move(line), std::move(annotation)});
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
        constexpr int width = 298;
        const bool have_board = !boards_.empty();
        const std::string board = have_board ? boards_[board_] : "No board discovered";
        text("BOARD", x, 144, 15, lavender);
        choices(x, 166, width, board, board_, boards_.size());

        text("ADC  /  SET RAW INPUT", x, 214, 16, teal);
        const std::string adc = "ADC" + std::to_string(adc_ + 1);
        choices(x, 239, width, adc, adc_, 5);
        choices(x, 277, width, "Channel " + std::to_string(channel_), channel_, 20);
        const Rectangle slider{static_cast<float>(x), 325.0F, 298.0F, 28.0F};
        const auto mouse = GetMousePosition();
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, slider)) {
            dragging_ = true;
        }
        if (IsMouseButtonUp(MOUSE_BUTTON_LEFT)) dragging_ = false;
        if (dragging_) {
            const float fraction = std::clamp((mouse.x - slider.x) / slider.width, 0.0F, 1.0F);
            adc_value_ = static_cast<std::size_t>(fraction * 4095.0F + 0.5F);
        }
        DrawRectangleRounded(slider, 0.30F, 6, crust);
        DrawRectangle(x + 1, 351, static_cast<int>(adc_value_ * 296U / 4095U), 2, teal);
        text("Raw count: " + std::to_string(adc_value_) + " / 4095", x + 8, 332, 15, foreground);
        if (button(x, 363, 45, "-1", adc_value_ > 0U)) --adc_value_;
        if (button(x + 51, 363, 45, "+1", adc_value_ < 4095U)) ++adc_value_;
        if (button(x + 102, 363, 196, "Apply ADC input", active() && have_board, teal)) {
            std::vector<std::uint8_t> payload;
            appendText(payload, boards_[board_]);
            appendText(payload, adc);
            appendNumber(payload, static_cast<std::uint32_t>(channel_), 1);
            appendNumber(payload, static_cast<std::uint32_t>(adc_value_), 2);
            request(MessageKind::adc_set, adc + " channel " + std::to_string(channel_)
                + " = " + std::to_string(adc_value_), std::move(payload));
        }

        if (have_board) {
            drawAnnotation(x, 405, 3, adc_label_, boards_[board_] + "." + adc, channel_);
        }

        text("GPIO  /  EXTERNAL DRIVE", x, 459, 16, teal);
        const std::string port = std::string("GPIO") + "ABCDEFG"[port_];
        choices(x, 481, width, port, port_, 7);
        choices(x, 519, width, "Pin " + std::to_string(pin_), pin_, 16);
        constexpr std::array actions{"Low", "High", "Release"};
        for (std::uint32_t action = 0; action < actions.size(); ++action) {
            if (!button(x + static_cast<int>(action) * 101, 561, 96, actions[action],
                        active() && have_board, teal)) continue;
            std::vector<std::uint8_t> payload;
            appendText(payload, boards_[board_]);
            appendText(payload, port);
            appendNumber(payload, static_cast<std::uint32_t>(pin_), 1);
            appendNumber(payload, action, 1);
            request(MessageKind::gpio_set, port + " pin " + std::to_string(pin_)
                + " " + actions[action], std::move(payload));
        }
        if (have_board) {
            drawAnnotation(x, 603, 4, gpio_label_, boards_[board_] + "." + port, pin_);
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
        textEntry(x, y, 238, field, input_focus_, editor.draft, 120U, "Add a label");
        if (button(x + 244, y, 54, "Save") || (input_focus_ == field && IsKeyPressed(KEY_ENTER))) {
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
        constexpr int width = 298;
        text("VIRTUAL CAN BUS", x, 144, 15, lavender);
        choices(x, 166, width, buses_.empty() ? "No bus configured" : buses_[bus_], bus_, buses_.size());
        constexpr std::array formats{"Classic / 11-bit", "Classic / 29-bit",
                                     "CAN FD / 11-bit", "CAN FD / 29-bit"};
        text("FRAME FORMAT", x, 216, 15, teal);
        choices(x, 238, width, formats[format_], format_, formats.size());
        if (button(x, 276, width, brs_ && format_ >= 2U ? "Bit-rate switching: on"
                                                       : "Bit-rate switching: off", format_ >= 2U)) {
            brs_ = !brs_;
        }
        text("IDENTIFIER (HEX)", x, 328, 15, teal);
        textEntry(x, 350, width, 1, input_focus_, can_id_, 32U, "123");
        text("DATA BYTES (HEX)", x, 397, 15, teal);
        textEntry(x, 419, width, 2, input_focus_, can_data_, 512U, "DE AD BE EF (or leave empty)");
        if (button(x, 474, width, "Inject CAN frame", active() && !buses_.empty(), teal)) {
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
        constexpr int x = 382;
        text("LIVE TRACE", x, 96, 16, lavender);
        constexpr std::array filters{"All", "ADC", "GPIO", "CAN"};
        if (button(width - 196, 89, 101, filters[filter_])) {
            filter_ = (filter_ + 1U) % filters.size();
            scroll_ = 0;
        }
        if (button(width - 89, 89, 56, "Clear")) {
            events_.clear();
            scroll_ = 0;
        }
        const auto matches = [this](const Event& event) {
            constexpr std::array prefixes{"", "adc_", "gpio_", "can_"};
            return event.type.starts_with(prefixes[filter_]);
        };
        const auto count = static_cast<int>(std::ranges::count_if(events_, matches));
        const int rows = (height - 208) / 23;
        if (GetMouseX() >= 366 && GetMouseY() >= 128) {
            scroll_ += static_cast<int>(GetMouseWheelMove());
        }
        scroll_ = std::clamp(scroll_, 0, std::max(0, count - rows));
        BeginScissorMode(x, 125, width - x - 34, rows * 23);
        int position = count - std::max(0, count - rows - scroll_);
        for (auto next = events_.rbegin(); next != events_.rend(); ++next) {
            if (!matches(*next)) continue;
            --position;
            if (position < 0) break;
            if (position < rows) {
                const auto label = next->annotation ? annotations_.get(*next->annotation) : "";
                text(label.empty() ? next->line : label + "  |  " + next->line,
                     x, 128 + position * 23, 15, label.empty() ? foreground : mauve);
            }
        }
        if (count == 0) text("Waiting for matching trace events", x, 128, 16, muted);
        EndScissorMode();
        text("Recent 512 events  /  scroll to review", x, height - 72, 14, muted);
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
    int scroll_{0};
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
        InitWindow(1120, 760, "fil - Peripheral Console");
        if (!IsWindowReady()) return 4;
        regular_font = loadUiFont("HackNerdFont-Regular.ttf");
        bold_font = loadUiFont("HackNerdFont-Bold.ttf");
        SetWindowMinSize(840, 706);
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
