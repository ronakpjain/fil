#include "annotations.hpp"
#include "can_decoders.hpp"
#include "can_log.hpp"
#include "cpu_view.hpp"
#include "cpu_viz.hpp"
#include "csv.hpp"
#include "device_tree.hpp"
#include "masthead.hpp"
#include "monitor.hpp"
#include "peripheral_view.hpp"
#include "plot_view.hpp"
#include "sample_strip.hpp"
#include "signal_empty.hpp"
#include "signal_plot.hpp"
#include "sim_engine.hpp"
#include "trace_search.hpp"
#include "widgets.hpp"

#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"

#include <raylib.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

using namespace fil::gui::ui;

namespace {
using fil::gui::AnnotationKey;
using fil::gui::PaneKind;
using fil::gui::PaneLayout;
using fil::gui::SimEngine;
using fil::gui::SimSpeed;

constexpr int rail_width = 332;

Font loadUiFont(const char* filename) {
    std::vector<int> codepoints{0xf011, 0xf120, 0xf12d, 0xf1de, 0x25b8};
    // Latin, Greek, Cyrillic, and UI punctuation (including arrows and units).
    for (const auto& [first, last] : std::array{
             std::pair{32, 591}, std::pair{0x0370, 0x052f}, std::pair{0x2000, 0x2070}, std::pair{0x2190, 0x2199}}) {
        for (int point = first; point <= last; ++point) codepoints.push_back(point);
    }
    const auto path = std::string(GetApplicationDirectory()) + "fil-gui-fonts/" + filename;
    const Font font = LoadFontEx(path.c_str(), 28, codepoints.data(), static_cast<int>(codepoints.size()));
    SetTextureFilter(font.texture, TEXTURE_FILTER_BILINEAR);
    return font;
}

std::string timeLabel(std::uint64_t ns) { return cpu_detail::grouped(ns / 1000U) + " µs"; }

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

enum class Workspace { cpus, monitor, trace, can, signals, inspect, layout, dbc };
using fil::cli::detail::peripheralCatalog;

struct ProbeTarget {
    std::size_t board{};
    bool cpu{true};
    std::size_t device{};
    bool operator==(const ProbeTarget&) const = default;
};

struct PeripheralSample {
    std::uint64_t time_ns{};
    std::vector<std::uint32_t> registers;
    unsigned changes{};
};

constexpr std::array pane_titles{"GPIO", "ADC", "CAN"};
constexpr std::array pane_colors{teal, lavender, peach};

CpuSnapshot toLegacyCpuSnapshot(const fil::gui::FullCpuSnapshot& full) {
    return CpuSnapshot{full.time_ns, full.instructions, full.regs, full.xpsr, full.halted, full.symbol};
}

class Dashboard {
public:
    Dashboard(SimEngine& engine, fil::gui::CanDecoderPaths default_decoders)
        : engine_(engine), default_decoders_(std::move(default_decoders)) {}

    void onEngineLoaded() {
        network_name_ = engine_.networkName();
        const auto boards = engine_.boards().size();
        const auto buses = engine_.buses().size();
        network_ = network_name_ + "  ·  " + std::to_string(boards) +
                   (boards == 1U ? " CPU  ·  " : " CPUs  ·  ") + std::to_string(buses) +
                   (buses == 1U ? " CAN bus" : " CAN buses");
        if (board_ >= boards) board_ = 0U;
        if (bus_ >= buses) bus_ = 0U;
        latest_time_ns_ = engine_.simTimeNs();
        status_ = "Running in-process (" + engine_.configPath().filename().string() + ")";
        failed_ = false;
        try {
            decoders_.restore(network_name_, default_decoders_);
        } catch (const std::exception& error) {
            status_ = error.what();
            failed_ = true;
        }
        refreshDirectSnapshots();
    }

    void observeTrace(const fil::sim::TraceRecord& record) {
        Event event{record.time_ns, record.sequence, record.source, record.type, {}, {}};
        latest_time_ns_ = std::max(latest_time_ns_, event.time_ns);
        fil::gui::TraceFields monitor_fields;
        const bool monitor_event = event.type == "adc_sample" || event.type == "can_tx" || event.type == "can_rx";
        for (const auto& [key, value] : record.fields) {
            if ((event.type == "adc_sample" && key == "channel") ||
                ((event.type == "gpio_input" || event.type == "gpio_output") && key == "pin")) {
                event.annotation = AnnotationKey{network_name_, event.source, value};
            }
            if (!event.fields.empty()) event.fields += "  ";
            event.fields += key + "=" + value;
            if (monitor_event) monitor_fields.emplace_back(key, value);
        }
        if (monitor_event) {
            if (const auto* logged = history_.observe(event.time_ns, event.sequence, event.source, event.type,
                                                      monitor_fields);
                logged != nullptr && !signal_plots_.empty()) {
                if (const auto* decoder = decoders_.database(logged->bus)) {
                    for (auto& plot : signal_plots_) plot.observe(*logged, *decoder);
                }
            }
            if (event.type == "adc_sample" && !adc_chosen_ && !engine_.boards().empty() &&
                event.source == engine_.boards()[board_] + "." + adcName() && event.annotation) {
                const auto channel = fil::config::parseUnsigned((*event.annotation)[2]);
                if (channel && channel.value() < 20U) {
                    channel_ = static_cast<std::size_t>(channel.value());
                    adc_chosen_ = true;
                }
            }
        }
        if (events_.size() == 512U) events_.pop_front();
        if (!held_trace_ && scroll_ >= 1.0F && matchesFilter(event)) scroll_ += 1.0F;
        events_.push_back(std::move(event));
    }

    void update(double dt_seconds) {
        engine_.tick(dt_seconds);
        latest_time_ns_ = std::max(latest_time_ns_, engine_.simTimeNs());
        if (engine_.ended() && !reported_end_) {
            reported_end_ = true;
            failed_ = engine_.failed();
            status_ = engine_.endMessage().empty() ? "Simulation ended" : engine_.endMessage();
        }
        refreshDirectSnapshots();
    }

    void resetSimulation() {
        events_.clear();
        held_trace_.reset();
        selected_.reset();
        history_ = {};
        inspected_can_.reset();
        held_can_log_.reset();
        signal_plots_.clear();
        periph_samples_.clear();
        held_sample_.reset();
        cpu_viz_.held_sample.reset();
        reported_end_ = false;
        const auto res = engine_.reset();
        if (!res) {
            status_ = fil::formatError(res.error());
            failed_ = true;
            return;
        }
        onEngineLoaded();
        status_ = "Simulation reset";
        failed_ = false;
    }

    void setWorkspace(Workspace ws) { workspace_ = ws; }
    void setCpuSubView(CpuSubView sv) { cpu_viz_.subview = sv; }
    void setBoard(std::size_t idx) {
        if (idx < engine_.boards().size()) board_ = idx;
    }

    void draw() { drawAt(GetScreenWidth(), GetScreenHeight()); }

    void drawAt(int width, int height) {
        ClearBackground(mantle);
        const bool alive = engine_.loaded() && !engine_.ended();
        const std::string state = engine_.ended() ? (engine_.failed() ? "ERROR" : "ENDED")
                                                  : engine_.paused() ? "PAUSED" : "LIVE";
        const Color state_color = engine_.ended() ? (engine_.failed() ? red : overlay)
                                                  : engine_.paused() ? peach : green;
        const auto actions =
            drawMasthead(width, network_, state, state_color, controls_, alive, engine_.paused(), engine_.loaded());
        if (actions.toggle || (input_focus_.field == TextField::none && IsKeyPressed(KEY_I))) {
            controls_ = !controls_;
            input_focus_ = {};
            dragging_ = false;
        }
        const bool free_keys = input_focus_.field == TextField::none;
        if (alive && (actions.pause || (free_keys && IsKeyPressed(KEY_SPACE)))) {
            engine_.setPaused(!engine_.paused());
            if (!engine_.paused()) {
                cpu_viz_.held_sample.reset();
                held_sample_.reset();
            } else {
                engine_.sampleAllBoards();
            }
            status_ = engine_.paused() ? "Paused at " + timeLabel(engine_.simTimeNs()) : "Resumed";
            failed_ = false;
        }
        if (alive && (actions.step || (free_keys && IsKeyPressed(KEY_S)))) {
            const bool coarse = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            const std::uint64_t n = coarse ? 100U : 1U;
            engine_.stepInstructions(n, board_);
            cpu_viz_.held_sample.reset();
            held_sample_.reset();
            refreshDirectSnapshots();
            status_ = "Stepped " + std::to_string(n) + (n == 1U ? " instruction" : " instructions") + " on " +
                      (board_ < engine_.boards().size() ? engine_.boards()[board_] : "CPU");
            failed_ = false;
        }
        if (engine_.loaded() && (actions.reset || (free_keys && IsKeyPressed(KEY_R)))) {
            resetSimulation();
        }

        if (controls_) drawRail(height);
        const int left = controls_ ? rail_width + 16 : 8;
        panel(left, 48, width - left - 8, height - 88);
        drawWorkspace(left + 8, width, height);

        panel(8, height - 34, width - 16, 30, base);
        DrawCircle(20, height - 19, 3, failed_ ? red : teal);
        const auto clock = "SIM  " + timeLabel(latest_time_ns_);
        const int clock_x = width - 20 - textWidth(clock, 13, true);
        int status_limit = clock_x - 24;
        const char* hints = "1–6 Tabs   Space Pause   S Step   R Reset   H Hold";
        const int hint_w = captionWidth(hints, 14);
        const int hint_x = clock_x - 26 - hint_w;
        if (hint_x > 32 + textWidth(status_, 13) + 28) {
            caption(hints, hint_x, height - 26, 14, Fade(overlay, 0.78F));
            DrawLine(clock_x - 13, height - 26, clock_x - 13, height - 12, surface);
            status_limit = hint_x - 18;
        }
        clippedText(status_, 32, height - 26, std::max(0, status_limit - 32), 13, failed_ ? red : foreground);
        text(clock, clock_x, height - 26, 13, teal, true);
    }

private:
    void refreshDirectSnapshots() {
        if (!engine_.loaded() || engine_.boards().empty()) return;
        // Direct GPIO read (zero latency, side-effect-free).
        if (const auto gpio = engine_.readGpio(board_, port_)) {
            gpio_snapshot_ = GpioSnapshot{{board_, port_}, gpio->modes, gpio->levels, gpio->outputs, gpio->external};
        }
        // Sample active peripheral on Inspect tab when time advances or first load.
        if (workspace_ == Workspace::inspect && !probe_.cpu && !held_sample_) {
            const std::uint64_t now = engine_.simTimeNs();
            if (periph_samples_.empty() || periph_samples_.back().time_ns != now) {
                auto regs = engine_.readPeripheral(probe_.board, probe_.device);
                unsigned changes = 0U;
                if (!periph_samples_.empty() && periph_samples_.back().registers.size() == regs.size()) {
                    for (std::size_t i = 0U; i < regs.size(); ++i) {
                        changes += regs[i] != periph_samples_.back().registers[i] ? 1U : 0U;
                    }
                }
                if (periph_samples_.size() == 128U) periph_samples_.pop_front();
                periph_samples_.push_back(PeripheralSample{now, std::move(regs), changes});
            }
        }
    }

    void drawRail(int height) {
        panel(8, 48, rail_width, height - 88);
        if (workspace_ == Workspace::cpus) {
            const auto act = drawCpuFleetRail(8, 48, rail_width, height - 88, engine_, board_, cpu_viz_.fleet_scroll);
            if (act.set_speed) {
                engine_.setSpeed(*act.set_speed);
                if (engine_.paused()) engine_.setPaused(false);
            }
            if (act.step_instructions > 0U) {
                engine_.stepInstructions(act.step_instructions, board_);
                cpu_viz_.held_sample.reset();
                refreshDirectSnapshots();
                status_ = "Stepped " + std::to_string(act.step_instructions) +
                          (act.step_instructions == 1U ? " instruction" : " instructions");
                failed_ = false;
            }
            if (act.step_time_ns > 0U) {
                engine_.stepTimeNs(act.step_time_ns);
                cpu_viz_.held_sample.reset();
                refreshDirectSnapshots();
                status_ = "Advanced " + timeLabel(act.step_time_ns);
                failed_ = false;
            }
            if (act.reset) resetSimulation();
            if (act.selected_changed) {
                cpu_viz_.held_sample.reset();
                held_sample_.reset();
                refreshDirectSnapshots();
            }
            return;
        }
        if (workspace_ == Workspace::inspect) {
            const auto& boards = engine_.boards();
            caption("Target", 18, 60, 17, muted);
            choices(79, 55, 250, boards.empty() ? "No board" : boards[board_], board_, boards.size());
            const auto readValue = [&](std::size_t i) -> std::string {
                if (shown_probe_.board != board_) return {};
                if (shown_probe_.cpu) {
                    const auto& hist = engine_.cpuHistory(board_);
                    if (hist.empty()) return {};
                    const auto& sample = hist[std::min(held_sample_.value_or(hist.size() - 1U), hist.size() - 1U)];
                    return cpu_detail::wordHex(i == 16U ? sample.xpsr : sample.regs[i]);
                }
                if (periph_samples_.empty()) return {};
                const auto& sample = periph_samples_[std::min(held_sample_.value_or(periph_samples_.size() - 1U),
                                                              periph_samples_.size() - 1U)];
                return i < sample.registers.size() ? peripheral_detail::hexWord(sample.registers[i], 8) : std::string{};
            };
            const std::optional<std::size_t> active_reg =
                !probe_.cpu ? std::optional<std::size_t>{selected_register_} : std::nullopt;
            if (tree_.draw(18, 94, 311, height - 144, input_focus_, probe_.cpu, probe_.device, readValue, active_reg)) {
                input_focus_ = {};
            }
            return;
        }
        caption("Input controls", 18, 55, 20, foreground);
        constexpr std::array<const char*, 2> control_tabs{"ADC / GPIO", "CAN inject"};
        std::size_t tab_index = can_tab_ ? 1U : 0U;
        if (segmented(18, 82, 311, control_tabs, tab_index, peach, 30)) {
            can_tab_ = tab_index == 1U;
            input_focus_ = {};
        }
        if (can_tab_) drawCan();
        else drawInputs();
        drawControlSummary();
    }

    bool active() const { return engine_.loaded() && !engine_.ended(); }
    std::string portName() const { return std::string("GPIO") + "ABCDEFG"[port_]; }
    std::string adcName() const { return "ADC" + std::to_string(adc_ + 1U); }

    void drawInputs() {
        constexpr int x = 18;
        constexpr int width = 311;
        const auto& boards = engine_.boards();
        const bool have_board = !boards.empty();
        const std::string board = have_board ? boards[board_] : "No board discovered";
        caption("Board", x, 130, 17, muted);
        choices(x + 62, 125, width - 62, board, board_, boards.size());

        DrawRectangle(x, 166, width, 1, surface);
        caption("Analog input", x, 174, 18, lavender);
        const std::string adc = adcName();
        const auto previous_adc = adc_;
        const auto previous_channel = channel_;
        choices(x, 200, 151, adc, adc_, 5);
        choices(x + 159, 200, 152, "Ch " + std::to_string(channel_), channel_, 20);
        if (adc_ != previous_adc || channel_ != previous_channel) adc_chosen_ = true;
        caption("Raw count", x, 238, 16, muted);
        textEntry(x + 198, 232, 61, TextField::adc_count, input_focus_, adc_count_, 4U, "0", true);
        const Rectangle slider = rect(x, 257, width, 18);
        constexpr int track_inset = 6;
        const int track_w = width - track_inset * 2;
        const auto mouse = GetMousePosition();
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, slider)) dragging_ = true;
        if (IsMouseButtonUp(MOUSE_BUTTON_LEFT)) dragging_ = false;
        if (dragging_) {
            const float fraction =
                std::clamp((mouse.x - static_cast<float>(x + track_inset)) / static_cast<float>(track_w), 0.0F, 1.0F);
            adc_count_ = std::to_string(static_cast<unsigned>(fraction * 4095.0F + 0.5F));
        }
        unsigned value = 0U;
        const char* end = adc_count_.data() + adc_count_.size();
        const auto parsed = std::from_chars(adc_count_.data(), end, value);
        const bool valid_count = parsed.ec == std::errc{} && parsed.ptr == end && value <= 4095U;
        text("/ 4095", x + 265, 241, 13, valid_count ? muted : red);
        const bool slider_hover = CheckCollisionPointRec(mouse, slider);
        roundedFill(rect(x + track_inset, 264, track_w, 4), 2.0F, surface);
        if (valid_count) {
            const int fill = static_cast<int>(value * static_cast<unsigned>(track_w) / 4095U);
            roundedFill(rect(x + track_inset, 264, fill, 4), 2.0F, lavender);
            if (dragging_ || slider_hover) DrawCircle(x + track_inset + fill, 266, 9.0F, Fade(lavender, 0.22F));
            DrawCircle(x + track_inset + fill, 266, dragging_ ? 6.5F : 5.0F, lavender);
        }
        const bool coarse = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        const unsigned step = coarse ? 100U : 1U;
        if (valid_count && input_focus_.field == TextField::adc_count) {
            if (keyPressed(KEY_UP)) {
                value = std::min(4095U, value + step);
                adc_count_ = std::to_string(value);
                input_focus_.caret = input_focus_.anchor = adc_count_.size();
            } else if (keyPressed(KEY_DOWN)) {
                value = value > step ? value - step : 0U;
                adc_count_ = std::to_string(value);
                input_focus_.caret = input_focus_.anchor = adc_count_.size();
            }
        }
        if (button(x, 285, 40, coarse ? "-100" : "-1", valid_count && value > 0U)) {
            value = value > step ? value - step : 0U;
            adc_count_ = std::to_string(value);
        }
        if (button(x + 46, 285, 40, coarse ? "+100" : "+1", valid_count && value < 4095U)) {
            value = std::min(4095U, value + step);
            adc_count_ = std::to_string(value);
        }
        const bool can_apply = active() && have_board && valid_count;
        if (button(x + 94, 285, 217, "Apply ADC input", can_apply, lavender, ButtonStyle::primary) ||
            (can_apply && input_focus_.field == TextField::adc_count && enterPressed())) {
            const auto res = engine_.setAdc(board_, adc_, static_cast<std::uint8_t>(channel_),
                                            static_cast<std::uint16_t>(value));
            failed_ = !res;
            status_ = res ? (adc + " channel " + std::to_string(channel_) + " = " + std::to_string(value))
                          : fil::formatError(res.error());
        }

        if (have_board) {
            drawAnnotation(x, 321, TextField::adc_label, adc_label_, boards[board_] + "." + adc, channel_);
        }

        DrawRectangle(x, 365, width, 1, surface);
        caption("GPIO drive", x, 373, 18, teal);
        const std::string port = portName();
        choices(x, 400, 151, port, port_, 7);
        choices(x + 159, 400, 152, "Pin " + std::to_string(pin_), pin_, 16);
        constexpr std::array actions{"Low", "High", "Release"};
        constexpr std::array colors{lavender, green, muted};
        const bool have_gpio = gpio_snapshot_ && gpio_snapshot_->target == GpioTarget{board_, port_};
        const bool driven = have_gpio && (gpio_snapshot_->external & (1U << pin_)) != 0U;
        const bool pin_high = have_gpio && (gpio_snapshot_->levels & (1U << pin_)) != 0U;
        for (std::uint32_t action = 0; action < actions.size(); ++action) {
            const bool is_active = have_gpio && ((action == 0U && driven && !pin_high) ||
                                                 (action == 1U && driven && pin_high) ||
                                                 (action == 2U && !driven));
            const int bx = x + static_cast<int>(action) * 106;
            const bool clicked = button(bx, 436, 99, actions[action], active() && have_board, colors[action],
                                        is_active ? ButtonStyle::primary : ButtonStyle::normal);
            if (is_active) roundedOutline(rect(bx, 436, 99, 28), 4.0F, 1.0F, Fade(colors[action], 0.50F));
            if (!clicked) continue;
            const auto res = engine_.setGpio(board_, port_, static_cast<std::uint8_t>(pin_),
                                             static_cast<std::uint8_t>(action));
            failed_ = !res;
            status_ = res ? (port + " pin " + std::to_string(pin_) + " " + actions[action])
                          : fil::formatError(res.error());
            refreshDirectSnapshots();
        }
        if (have_board) {
            drawAnnotation(x, 472, TextField::gpio_label, gpio_label_, boards[board_] + "." + port, pin_);
        }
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
        const bool dirty = editor.draft != annotations_.get(editor.key);
        if (button(x + 254, y, 57, "Save", dirty, mauve, dirty ? ButtonStyle::primary : ButtonStyle::quiet) ||
            (dirty && input_focus_.field == field && enterPressed())) {
            try {
                annotations_.set(editor.key, editor.draft);
                status_ = editor.draft.empty() ? "Label cleared" : "Label saved: " + editor.draft;
                failed_ = false;
                input_focus_ = {};
            } catch (const std::exception& error) {
                status_ = error.what();
                failed_ = true;
            }
        }
    }

    void drawCan() {
        constexpr int x = 18;
        constexpr int width = 311;
        const auto& buses = engine_.buses();
        caption("Virtual CAN bus", x, 126, 16, muted);
        choices(x, 149, width, buses.empty() ? "No bus configured" : buses[bus_], bus_, buses.size());
        DrawRectangle(x, 189, width, 1, surface);
        constexpr std::array formats{"Classic / 11-bit", "Classic / 29-bit",
                                     "CAN FD / 11-bit", "CAN FD / 29-bit"};
        caption("Frame format", x, 199, 16, muted);
        choices(x, 223, width, formats[format_], format_, formats.size());
        if (button(x, 259, width, brs_ && format_ >= 2U ? "Bit-rate switching: on" : "Bit-rate switching: off",
                   format_ >= 2U, brs_ && format_ >= 2U ? peach : foreground,
                   brs_ && format_ >= 2U ? ButtonStyle::selected : ButtonStyle::normal)) {
            brs_ = !brs_;
        }
        caption("Identifier · hex", x, 304, 16, muted);
        textEntry(x, 328, width, TextField::can_id, input_focus_, can_id_, 32U, "123");
        caption("Data bytes · hex", x, 368, 16, muted);
        textEntry(x, 392, width, TextField::can_data, input_focus_, can_data_, 512U, "DE AD BE EF");
        if (IsKeyPressed(KEY_TAB)) {
            if (input_focus_.field == TextField::can_id) {
                input_focus_ = {TextField::can_data, can_data_.size(), 0U, 0};
            } else if (input_focus_.field == TextField::can_data) {
                input_focus_ = {TextField::can_id, can_id_.size(), 0U, 0};
            }
        }
        const bool can_inject = active() && !buses.empty();
        const bool submit = can_inject &&
                            (input_focus_.field == TextField::can_id || input_focus_.field == TextField::can_data) &&
                            enterPressed();
        if (button(x, 436, width, "Inject CAN frame", can_inject, peach, ButtonStyle::primary) || submit) {
            injectCan();
        }
    }

    void drawControlSummary() const {
        constexpr int x = 18;
        constexpr int width = 311;
        DrawRectangle(x, 516, width, 1, surface);
        caption("Live signals", x, 526, 18, foreground);
        const auto& boards = engine_.boards();
        const auto& buses = engine_.buses();
        if (boards.empty()) return;
        const auto& board = boards[board_];
        const auto adc = adcName() + "." + std::to_string(channel_);
        const auto& samples = history_.adc(board + "." + adcName(), channel_);
        const auto metric = [](int y, const std::string& name, const std::string& value, Color color) {
            DrawCircle(x + 5, y + 7, 3, color);
            text(name, x + 17, y, 14, foreground);
            text(value, x + width - textWidth(value, 14, true), y, 14, color, true);
        };
        metric(557, adc, samples.empty() ? "—" : std::to_string(samples.back().value) + " count", lavender);
        const auto gpio = portName() + "." + std::to_string(pin_);
        const bool current = gpio_snapshot_ && gpio_snapshot_->target == GpioTarget{board_, port_};
        const std::string level = !current ? "—" : (gpio_snapshot_->levels & (1U << pin_)) ? "High" : "Low";
        metric(583, gpio, level, teal);
        if (!buses.empty() && decoders_.loaded(buses[bus_])) {
            DrawLine(x, 611, x + width, 611, surface);
            caption("Decoder", x, 622, 16, muted);
            const auto name = decoders_.path(buses[bus_]).filename().string();
            const int name_w = std::min(width - 78, textWidth(name, 13) + 2);
            clippedText(name, x + width - name_w, 624, name_w, 13, peach);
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

            const auto res = engine_.injectCan(bus_, frame);
            failed_ = !res;
            status_ = res ? ("CAN 0x" + std::string(id) + " injected at " + timeLabel(engine_.simTimeNs()))
                          : fil::formatError(res.error());
        } catch (const std::exception& error) {
            status_ = error.what();
            failed_ = true;
        }
    }

    void drawWorkspace(int x, int width, int height) {
        const int available = width - x - 16;
        constexpr std::array tabs{"CPUs", "Dashboard", "Trace", "CAN", "Signals", "Inspect"};
        const int stride = std::min(121, available / static_cast<int>(tabs.size()));
        DrawLine(x, 89, x + available, 89, surface);
        for (std::size_t index = 0; index < tabs.size(); ++index) {
            const auto workspace = static_cast<Workspace>(index);
            const int left = x + static_cast<int>(index) * stride;
            const bool selected = workspace_ == workspace ||
                                  (workspace_ == Workspace::layout && workspace == Workspace::monitor) ||
                                  (workspace_ == Workspace::dbc && workspace == Workspace::can);
            const auto bounds = rect(left, 51, stride, 38);
            const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
            if (hover && !selected) roundedFill(rect(left + 2, 54, stride - 4, 32), 4.0F, Fade(hover_surface, 0.35F));
            if (selected) DrawRectangle(left + 4, 87, stride - 8, 2, peach);
            text(std::to_string(index + 1), left + 6, 64, 13, selected ? peach : overlay);
            caption(tabs[index], left + 21, 61, 17, selected ? peach : hover ? foreground : muted);
            if ((hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) ||
                (input_focus_.field == TextField::none && IsKeyPressed(KEY_ONE + static_cast<int>(index)))) {
                workspace_ = workspace;
                input_focus_ = {};
            }
        }
        if (workspace_ == Workspace::monitor) {
            if (button(x + available - 86, 56, 86, "Layout…", true, muted, ButtonStyle::quiet, 26)) {
                workspace_ = Workspace::layout;
                input_focus_ = {};
            }
        }
        if (input_focus_.field == TextField::none && IsKeyPressed(KEY_SLASH)) {
            while (GetCharPressed() > 0) {}
            if (workspace_ == Workspace::trace) {
                input_focus_ = {TextField::trace_search, trace_query_.size(), 0U, 0};
            } else if (workspace_ == Workspace::can) {
                input_focus_ = {TextField::can_filter, can_query_.size(), 0U, 0};
            } else if (workspace_ == Workspace::inspect) {
                controls_ = true;
                input_focus_ = {TextField::device_search, tree_.query.size(), 0U, 0};
            }
        }
        const bool nav_keys = input_focus_.field == TextField::none;
        if (workspace_ == Workspace::cpus) {
            if (drawCpuVizWorkspace(x, available, height, engine_, board_, cpu_viz_, nav_keys)) {
                status_ = "Copied CPU snapshot";
                failed_ = false;
            }
        } else if (workspace_ == Workspace::trace) drawEvents(x, width, height);
        else if (workspace_ == Workspace::inspect) drawInspector(x, available, height);
        else if (workspace_ == Workspace::layout) drawLayout(x, available);
        else if (workspace_ == Workspace::dbc) drawDecoderSettings(x, available);
        else if (workspace_ == Workspace::can) drawCanPane(x, 96, available, height - 147, true);
        else if (workspace_ == Workspace::signals) drawSignals(x, 96, available, height - 147);
        else drawMonitor(x, 96, available, height - 146);
    }

    void drawInspector(int x, int width, int height) {
        probe_.board = board_;
        if (probe_ != shown_probe_) {
            shown_probe_ = probe_;
            periph_samples_.clear();
            held_sample_.reset();
            selected_register_ = 0;
            register_scroll_ = 0;
            refreshDirectSnapshots();
        }
        if (tree_.picked_register) {
            selected_register_ = *tree_.picked_register;
            register_scroll_ = static_cast<float>(selected_register_);
            tree_.picked_register.reset();
        }
        const auto& device = peripheralCatalog[probe_.device];
        const auto title = probe_.cpu ? std::string{"CPU"} : std::string(device.name);
        const int title_width = textWidth(title, 15, true);
        text(title, x + 4, 102, 15, peach, true);
        const int right = x + width;

        const auto& cpu_hist = engine_.cpuHistory(board_);
        const std::size_t sample_count = probe_.cpu ? cpu_hist.size() : periph_samples_.size();
        const bool ready = sample_count > 0U;
        const bool toggle_hold =
            button(right - 93, 96, 93, held_sample_ ? "Latest" : "Hold", ready, peach,
                   held_sample_ ? ButtonStyle::selected : ButtonStyle::quiet) ||
            (ready && input_focus_.field == TextField::none && IsKeyPressed(KEY_H));
        if (toggle_hold) {
            if (held_sample_) held_sample_.reset();
            else held_sample_ = sample_count - 1U;
        }
        if (!ready) {
            clippedText(engine_.boards().empty() ? "No board discovered" : "Waiting for first sample",
                        x + 8, 155, width - 16, 14, muted);
            return;
        }
        auto index = std::min(held_sample_.value_or(sample_count - 1U), sample_count - 1U);
        std::array<std::uint64_t, 128> times{};
        std::array<unsigned, 128> changes{};
        const std::size_t strip_n = std::min<std::size_t>(sample_count, 128U);
        for (std::size_t i = 0; i < strip_n; ++i) {
            times[i] = probe_.cpu ? cpu_hist[i].time_ns : periph_samples_[i].time_ns;
            changes[i] = probe_.cpu ? cpu_hist[i].changes : periph_samples_[i].changes;
        }
        if (const auto scrub = drawSampleStrip(x, height - 84, width, std::span(times).first(strip_n),
                                               std::span(changes).first(strip_n), index, scrubbing_)) {
            index = *scrub;
            held_sample_ = index;
        }
        const bool nav_keys = input_focus_.field == TextField::none;
        if (button(right - 263, 96, 75, "Earlier", index > 0, lavender, ButtonStyle::quiet) ||
            (nav_keys && index > 0 && keyPressed(KEY_LEFT))) {
            held_sample_ = --index;
        }
        if (button(right - 184, 96, 82, "Later", index + 1 < sample_count, lavender, ButtonStyle::quiet) ||
            (nav_keys && index + 1 < sample_count && keyPressed(KEY_RIGHT))) {
            held_sample_ = ++index;
        }
        const std::uint64_t stamp_ns = probe_.cpu ? cpu_hist[index].time_ns : periph_samples_[index].time_ns;
        const auto timestamp = timeLabel(stamp_ns);
        const int stamp_x = x + title_width + 20;
        clippedText((held_sample_ ? "HELD  " : "") + timestamp, stamp_x, 104, right - 275 - stamp_x, 13,
                    held_sample_ ? peach : muted);
        if (probe_.cpu) {
            const int panel_h = height - 219;
            panel(x, 131, width, panel_h);
            const int view_height = width < 690 ? 388 : 348;
            const CpuSnapshot cur = toLegacyCpuSnapshot(cpu_hist[index]);
            const std::optional<CpuSnapshot> prior =
                index > 0U ? std::optional<CpuSnapshot>{toLegacyCpuSnapshot(cpu_hist[index - 1U])} : std::nullopt;
            if (drawCpuView(x, 131, width, view_height, cur, prior ? &*prior : nullptr)) {
                status_ = "Copied CPU snapshot";
                failed_ = false;
            }
            drawPcHistory(x + 14, 131 + view_height + 6, width - 28, 131 + panel_h - 8, cpu_hist, index);
        } else {
            const auto& cur_regs = periph_samples_[index].registers;
            const std::span<const std::uint32_t> before =
                index > 0U ? std::span<const std::uint32_t>(periph_samples_[index - 1U].registers)
                           : std::span<const std::uint32_t>{};
            if (drawPeripheralView(x, 131, width, height - 219, device, cur_regs, before,
                                   register_scroll_, selected_register_, nav_keys) &&
                selected_register_ < device.registers.size()) {
                status_ = "Copied " + std::string(device.name) + "." +
                          std::string(device.registers[selected_register_].name);
                failed_ = false;
            }
        }
    }

    void drawPcHistory(int x, int top, int width, int bottom,
                       const std::deque<fil::gui::FullCpuSnapshot>& history, std::size_t index) {
        DrawLine(x, top - 8, x + width, top - 8, Fade(surface, 0.7F));
        caption("Sampled PC", x + 4, top - 2, 15, muted);
        caption("Sim time", x + 116, top - 2, 15, muted);
        caption("Function", x + 266, top - 2, 15, muted);
        const int instr_header_w = captionWidth("Instructions", 15);
        caption("Instructions", x + width - 4 - instr_header_w, top - 2, 15, muted);
        DrawLine(x, top + 18, x + width, top + 18, Fade(surface, 0.55F));
        const int rows = std::min(static_cast<int>(index + 1), (bottom - top - 24) / 21);
        for (int row = 0; row < rows; ++row) {
            const auto slot = index - static_cast<std::size_t>(row);
            const auto& cpu = history[slot];
            const int y = top + 23 + row * 21;
            const auto bounds = rect(x, y, width, 20);
            const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
            if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) held_sample_ = slot;
            DrawRectangleRec(bounds, hover ? surface : row % 2 == 0 ? mantle : base);
            if (row == 0) DrawRectangle(x, y, 2, 20, peach);
            cpu_detail::drawHexWord(cpu.regs[15] & cpu_detail::thumb_mask, x + 6, y + 4, 13, row ? lavender : peach,
                                    true);
            clippedText(timeLabel(cpu.time_ns), x + 116, y + 4, 142, 13, muted);
            clippedText(cpu.symbol.empty() ? "—" : cpu.symbol, x + 266, y + 4, width - 404, 13, foreground);
            const auto instr = cpu_detail::grouped(cpu.instructions);
            const int instr_w = textWidth(instr, 13);
            clippedText(instr, x + width - 4 - instr_w, y + 4, instr_w + 2, 13, teal);
        }
    }

    void configureDecoder(const std::string& bus, const std::string& file) {
        try {
            decoders_.configure(bus, file);
            std::erase_if(signal_plots_, [&](const fil::gui::CanSignalPlot& plot) { return plot.key.bus == bus; });
            dbc_path_ = decoders_.path(bus).string();
            status_ = file.empty() ? "Showing raw CAN frames on " + bus : "Loaded DBC for " + bus;
            failed_ = false;
            input_focus_ = {};
        } catch (const std::exception& error) {
            status_ = error.what();
            failed_ = true;
        }
    }

    void drawDecoderSettings(int x, int width) {
        caption("CAN decoding", x, 114, 22, foreground);
        caption("Assign a DBC database to decode CAN frames and plot physical signals.", x, 143, 16, muted);
        if (button(x + width - 113, 112, 113, "Back to CAN", true, muted, ButtonStyle::quiet)) {
            workspace_ = Workspace::can;
            input_focus_ = {};
        }
        const auto& buses = engine_.buses();
        if (buses.empty()) { caption("No CAN buses in this session", x, 186, 16, muted); return; }
        caption("Bus", x, 188, 16, muted);
        choices(x + 48, 183, 210, buses[bus_], bus_, buses.size());
        const auto& bus = buses[bus_];
        if (dbc_bus_ != bus_) { dbc_bus_ = bus_; dbc_path_ = decoders_.path(bus).string(); input_focus_ = {}; }
        caption("DBC file", x, 232, 16, muted);
        textEntry(x, 256, width - 97, TextField::dbc_path, input_focus_, dbc_path_, 4096U, "Path to a .dbc file",
                  false, true);
        if ((button(x + width - 89, 256, 89, "Load", !dbc_path_.empty(), peach, ButtonStyle::primary) ||
             (input_focus_.field == TextField::dbc_path && enterPressed())) &&
            !dbc_path_.empty()) {
            configureDecoder(bus, dbc_path_);
        }
        if (IsFileDropped()) {
            const auto files = LoadDroppedFiles();
            if (files.count != 0U) { dbc_path_ = files.paths[0]; configureDecoder(bus, dbc_path_); }
            UnloadDroppedFiles(files);
        }
        const auto& active_path = decoders_.path(bus);
        const Rectangle card = rect(x, 302, width, 44);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.7F));
        DrawCircle(x + 16, 324, 3.5F, active_path.empty() ? overlay : decoders_.loaded(bus) ? green : red);
        clippedText(active_path.empty() ? "No decoder configured (raw frames)" :
                    std::string(decoders_.loaded(bus) ? "Loaded: " : "Unavailable: ") + active_path.string(),
                    x + 28, 317, width - 130, 13, active_path.empty() ? muted : peach);
        if (button(x + width - 97, 310, 89, "Remove", !active_path.empty(), muted, ButtonStyle::quiet)) {
            configureDecoder(bus, {});
        }
        caption("Paste a path or drop a .dbc file onto the window. Mappings are saved per network and bus.",
                x, 362, 15, overlay);
    }

    void saveLayout() {
        try {
            layout_.save();
            status_ = "Pane layout saved";
            failed_ = false;
        } catch (const std::exception& error) {
            status_ = error.what();
            failed_ = true;
        }
    }

    void drawLayout(int x, int width) {
        caption("Workspace layout", x, 112, 22, foreground);
        caption("Choose which panes to show on the dashboard and set their order.", x, 141, 16, muted);
        caption("Arrangement", x, 186, 16, muted);
        constexpr std::array<const char*, 2> modes{"Grid", "Stacked"};
        std::size_t mode = layout_.stacked ? 1U : 0U;
        if (segmented(x, 210, 228, modes, mode, teal, 30)) {
            layout_.stacked = mode == 1U;
            saveLayout();
        }
        if (button(x + width - 87, 211, 87, "Reset", true, muted, ButtonStyle::quiet)) { layout_ = {}; saveLayout(); }

        for (std::size_t index = 0; index < layout_.order.size(); ++index) {
            auto& entry = layout_.order[index];
            const int y = 262 + static_cast<int>(index) * 52;
            const auto kind = static_cast<std::size_t>(entry.kind);
            const Rectangle row_bounds = rect(x, y, width, 44);
            roundedFill(row_bounds, 5.0F, mantle);
            roundedOutline(row_bounds, 5.0F, 1.0F, Fade(surface, 0.7F));
            DrawCircle(x + 18, y + 22, 4.0F, entry.visible ? pane_colors[kind] : overlay);
            caption(pane_titles[kind], x + 32, y + 12, 19, entry.visible ? foreground : overlay);
            if (button(x + width - 191, y + 8, 87, entry.visible ? "Shown" : "Hidden", true,
                       entry.visible ? green : muted, entry.visible ? ButtonStyle::primary : ButtonStyle::normal)) {
                entry.visible = !entry.visible;
                saveLayout();
            }
            const bool move_up = button(x + width - 93, y + 8, 37, "↑", index > 0U, foreground, ButtonStyle::quiet);
            const bool move_down =
                button(x + width - 48, y + 8, 37, "↓", index + 1U < layout_.order.size(), foreground, ButtonStyle::quiet);
            if (move_up || move_down) {
                std::swap(entry, layout_.order[move_up ? index - 1U : index + 1U]);
                saveLayout();
                break;
            }
        }
        caption("Preview", x, 434, 16, muted);
        if (button(x + width - 157, 428, 157, "Open dashboard", true, peach, ButtonStyle::quiet)) {
            workspace_ = Workspace::monitor;
        }
        drawMonitor(x, 464, width, std::min(320, GetScreenHeight() - 526), true);
    }

    void drawMonitor(int x, int top, int width, int usable, bool preview = false) {
        std::array<PaneKind, 3> visible{};
        int count = 0;
        for (const auto& pane : layout_.order) {
            if (pane.visible) visible[static_cast<std::size_t>(count++)] = pane.kind;
        }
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
                roundedFill(bounds, 5.0F, Fade(color, 0.09F));
                roundedOutline(bounds, 5.0F, 1.0F, Fade(color, 0.45F));
                const int label_x = left + (pane_width - captionWidth(pane_titles[kind], 18)) / 2;
                caption(pane_titles[kind], label_x, y + pane_height / 2 - 9, 18, color);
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
        paneHeader(x, y, width, "GPIO pins", teal);
        choices(x + width - 137, y + 4, 124, port, port_, 7);
        const auto snapshot = gpio_snapshot_ && gpio_snapshot_->target == GpioTarget{board_, port_}
                                  ? &*gpio_snapshot_ : nullptr;
        constexpr std::array modes{"Input", "Output", "Alternate", "Analog"};
        const int columns = height >= 253 ? 2 : 4;
        const int rows = 16 / columns;
        const int cell = (width - 16) / columns;
        const int pitch = std::min(40, (height - 82) / rows);
        const int top = y + 41;
        for (int column = 1; column < columns; ++column) {
            const int divider = x + 8 + column * cell;
            DrawLine(divider, top, divider, top + rows * pitch, surface);
        }
        for (std::size_t pin = 0; pin < 16; ++pin) {
            const auto bit = 1U << pin;
            const bool high = snapshot && (snapshot->levels & bit) != 0U;
            const bool external = snapshot && (snapshot->external & bit) != 0U;
            const int left = x + 8 + static_cast<int>(pin) / rows * cell;
            const int row = static_cast<int>(pin) % rows;
            const int line = top + row * pitch;
            const int middle = line + pitch / 2;
            const auto bounds = rect(left + 1, line, cell - 2, pitch);
            const bool hover = CheckCollisionPointRec(GetMousePosition(), bounds);
            if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { pin_ = pin; can_tab_ = false; input_focus_ = {}; }
            const std::string name = std::string{'P', port.back()} + std::to_string(pin);
            const bool selected = pin_ == pin;
            if (selected || hover || row % 2 == 0) {
                DrawRectangleRec(bounds, selected ? Fade(peach, 0.10F) : hover ? surface : Fade(mantle, 0.5F));
            }
            if (selected) DrawRectangle(left + 1, line + 2, 2, pitch - 4, peach);
            if (snapshot) DrawCircle(left + 13, middle, 3.5F, high ? teal : hover_surface);
            else DrawCircleLines(left + 13, middle, 3.5F, overlay);
            if (external) DrawCircleLines(left + 13, middle, 6.0F, peach);
            text(name, left + 24, middle - 7, 14, selected ? peach : foreground, true);
            if (!snapshot) continue;
            const auto mode = (snapshot->modes >> (pin * 2U)) & 3U;
            if (cell >= 132) caption(modes[mode], left + 65, middle - 8, 15, muted);
            if (cell >= 176 || (cell < 132 && cell >= 94)) {
                text(high ? "HI" : "LO", left + cell - 30, middle - 7, 14, high ? teal : overlay, true);
            }
        }
        std::string details = "Waiting for port state";
        if (snapshot) {
            const auto bit = 1U << pin_;
            const auto mode = (snapshot->modes >> (pin_ * 2U)) & 3U;
            details = "P" + std::string(1, port.back()) + std::to_string(pin_) + " · " + modes[mode] +
                      ((snapshot->levels & bit) ? " · High" : " · Low");
            if ((snapshot->external & bit) != 0U) details += " · Driven";
            if (mode == 1U || mode == 2U) details += (snapshot->outputs & bit) ? " · Latch 1" : " · Latch 0";
        }
        DrawLine(x + 9, y + height - 36, x + width - 9, y + height - 36, surface);
        const auto& boards = engine_.boards();
        const std::string pin_label =
            boards.empty() ? std::string{} : annotations_.get({network_name_, boards[board_] + "." + port, std::to_string(pin_)});
        const bool show_legend = snapshot != nullptr && pin_label.empty() && width >= 340;
        const int details_width = width - 28 - (show_legend ? 116 : 0);
        const int details_y = pin_label.empty() ? y + height - 25 : y + height - 32;
        clippedText(details, x + 14, details_y, std::max(40, details_width), 13, muted);
        if (!pin_label.empty()) {
            clippedText(pin_label, x + 14, y + height - 16, width - 28, 11, mauve);
        } else if (show_legend) {
            const int legend_y = y + height - 18;
            const int driven_x = x + width - 58;
            const int high_x = driven_x - 52;
            DrawCircle(high_x, legend_y, 3.0F, teal);
            caption("High", high_x + 8, legend_y - 7, 13, overlay);
            DrawCircleLines(driven_x, legend_y, 4.5F, peach);
            caption("Driven", driven_x + 9, legend_y - 7, 13, overlay);
        }
    }

    void drawAdcPane(int x, int y, int width, int height) {
        paneHeader(x, y, width, width < 389 ? "ADC" : "ADC waveform", lavender);
        const auto previous_adc = adc_;
        const auto previous_channel = channel_;
        const int instance_width = width < 300 ? 112 : 124;
        const int channel_width = width < 300 ? 96 : 112;
        const int channel_x = x + width - 13 - channel_width;
        choices(channel_x - instance_width - 7, y + 4, instance_width, adcName(), adc_, 5);
        choices(channel_x, y + 4, channel_width, "Ch " + std::to_string(channel_), channel_, 20);
        if (adc_ != previous_adc || channel_ != previous_channel) adc_chosen_ = true;
        const auto& boards = engine_.boards();
        const auto source = boards.empty() ? std::string{} : boards[board_] + "." + adcName();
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
        roundedFill(rect(x + 14, y + 65, meter_width, 4), 2.0F, surface);
        if (!samples.empty()) {
            const float ratio = std::clamp(static_cast<float>(samples.back().value) / 4095.0F, 0.0F, 1.0F);
            const int fill = static_cast<int>(ratio * static_cast<float>(meter_width));
            if (fill > 0) roundedFill(rect(x + 14, y + 65, fill, 4), 2.0F, lavender);
        }
        const int bottom = y + height - 29;
        std::vector<fil::gui::PlotPoint> points;
        points.reserve(samples.size());
        for (const auto& sample : samples) points.push_back({sample.time_ns, static_cast<double>(sample.value), 0U});
        const auto end = samples.empty() ? latest_time_ns_ : samples.back().time_ns;
        drawPlot(left, top, right - left, bottom - top, points, {0.0, 4095.0}, end, 3, lavender, "count");
    }

    void drawCanPane(int x, int y, int width, int height, bool inspector = false) {
        if (inspector) panel(x, y, width, height);
        paneHeader(x, y, width, inspector ? "CAN bus monitor" : "CAN traffic", peach);
        const auto& buses = engine_.buses();
        choices(x + width - 159, y + 4, 145, buses.empty() ? "No bus" : buses[bus_], bus_, buses.size());
        const std::string bus = buses.empty() ? "" : buses[bus_];
        const auto& live = history_.can(bus);
        const auto* decoder = decoders_.database(bus);
        const int inspector_height = inspector ? 207 : 0;
        const int head = y + (inspector ? 79 : 43);
        const int row_height = 21;
        const int footer = y + height - 34 - inspector_height;
        const int first_row = head + 19;
        const int rows = std::max(0, (footer - first_row - 3) / row_height);
        const bool show_length = width >= 430;
        const bool show_time = inspector || width >= 745;
        const int id_x = x + (show_time ? 151 : 54);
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

        caption("Dir", x + 17, head - 3, 15, muted);
        if (show_time) caption("Time (ms)", x + 55, head - 3, 15, muted);
        caption("ID", id_x, head - 3, 15, muted);
        if (show_length) caption("Bytes", length_x, head - 3, 15, muted);
        caption(decoder ? "Message / data" : "Data", data_x, head - 3, 15, muted);
        if (split_data) caption("Raw bytes", payload_x, head - 3, 15, muted);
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
            DrawRectangleRec(bounds, hover || selected ? surface : row % 2 == 0 ? mantle : base);
            if (selected) DrawRectangle(x + 12, line, 2, row_height - 1, peach);
            const auto direction_color = frame.transmit ? peach : teal;
            roundedFill(rect(x + 15, line + 3, 26, 15), 3.0F, Fade(direction_color, 0.16F));
            text(frame.transmit ? "TX" : "RX", x + 21, line + 4, 12, direction_color, true);
            if (show_time) {
                const auto micros = frame.time_ns / 1000U;
                const auto fractional = std::to_string(1000U + micros % 1000U).substr(1);
                clippedText(std::to_string(micros / 1000U) + "." + fractional,
                            x + 55, line + 4, id_x - x - 63, 14, muted);
            }
            clippedText(frame.id, id_x, line + 4, (show_length ? length_x : data_x) - id_x - 6,
                        14, foreground, true);
            if (show_length) text(frame.length, length_x, line + 4, 14, frame.fd ? lavender : muted);
            const auto decoded = decoders_.decode(bus, frame);
            std::string data = frame.data.empty() ? "—" : frame.data;
            if (decoded) {
                data = decoded->name;
                if (!decoded->signals.empty()) {
                    const auto& signal = decoded->signals.front();
                    data += "  ·  " + signal.name + "=" + signal.value;
                }
            }
            if (split_data && decoded) clippedText(frame.data, payload_x, line + 4, payload_width, 14, muted);
            clippedText(data, data_x, line + 4, split_data && decoded ? payload_x - data_x - 8 : data_width,
                        14, decoded ? lavender : foreground, decoded.has_value());
            if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                inspected_can_ = std::pair{bus, frame};
                signal_scroll_ = 0;
                workspace_ = Workspace::can;
            }
        }
        if (inspector) {
            scrollbar(x + width - 8, first_row, rows * row_height, can_scroll_,
                      static_cast<float>(std::max(0, static_cast<int>(count) - rows)), rows, static_cast<int>(count));
            const auto total = held_can_log_ ? held_can_log_->size() : live.size();
            const auto summary = std::to_string(count) + " / " + std::to_string(total) +
                                 (held_can_log_ ? " frames  ·  Held" : " frames  ·  Live");
            text(summary, x + 14, footer + 10, 11, held_can_log_ ? peach : muted);
        } else {
            text("Select a frame to inspect", x + 14, footer + 10, 11, overlay);
        }
        if (button(x + width - 109, footer, 95, "DBC…", !buses.empty(), decoder ? peach : muted, ButtonStyle::quiet)) {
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
        constexpr std::array<const char*, 3> names{"All", "TX", "RX"};
        std::size_t dir_index = static_cast<std::size_t>(can_direction_);
        if (segmented(x + 12, y, 132, names, dir_index, peach, 28)) {
            can_direction_ = static_cast<fil::gui::CanDirection>(dir_index);
            can_scroll_ = 0.0F;
        }
        const auto previous_query = can_query_;
        textEntry(x + 151, y, width - 345, TextField::can_filter, input_focus_, can_query_,
                  128U, "Filter ID, message or source", false, true);
        if (can_query_ != previous_query) can_scroll_ = 0.0F;

        const float wheel = CheckCollisionPointRec(GetMousePosition(), table) ? GetMouseWheelMove() : 0.0F;
        const bool can_hold = held_can_log_ || !live.empty();
        const bool toggle_hold =
            button(x + width - 182, y, 74, held_can_log_ ? "Resume" : "Hold", can_hold, peach) ||
            (can_hold && input_focus_.field == TextField::none && IsKeyPressed(KEY_H));
        if (toggle_hold && held_can_log_) { held_can_log_.reset(); can_scroll_ = 0.0F; }
        auto matching = fil::gui::filterCanLog(held_can_log_ ? *held_can_log_ : live,
                                               can_direction_, can_query_, decoder);
        if (!held_can_log_ && ((toggle_hold && !live.empty()) ||
                               (wheel < 0.0F && matching.size() > static_cast<std::size_t>(visible_rows)))) {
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
        const Rectangle card = rect(x, y, width, 184);
        roundedFill(card, 5.0F, mantle);
        roundedOutline(card, 5.0F, 1.0F, Fade(surface, 0.70F));
        const int inner_x = x + 12;
        const int inner_w = width - 24;
        if (!inspected_can_ || inspected_can_->first != bus) {
            caption("Select a frame to inspect its payload and decoded signals", inner_x, y + 16, 15, muted);
            return;
        }
        const auto& frame = inspected_can_->second;
        const auto decoded = decoders_.decode(bus, frame);
        const auto title = frame.id + "  " + (decoded ? decoded->name : frame.source);
        const auto details = timeLabel(frame.time_ns) + (frame.transmit ? "  TX  " : "  RX  ") +
                             (frame.fd ? "FD  " : "") + frame.data;
        const Color dir_color = frame.transmit ? peach : teal;
        roundedFill(rect(inner_x, y + 12, 26, 16), 3.0F, Fade(dir_color, 0.16F));
        text(frame.transmit ? "TX" : "RX", inner_x + 6, y + 14, 12, dir_color, true);
        clippedText(title, inner_x + 34, y + 12, inner_w - 194, 15, peach, true);
        clippedText(details, inner_x, y + 36, inner_w, 12, muted);
        const auto& buses = engine_.buses();
        if (button(inner_x + inner_w - 150, y + 7, 72, "Reuse", !buses.empty(), peach, ButtonStyle::quiet)) {
            if (const auto found = std::ranges::find(buses, bus); found != buses.end()) {
                bus_ = static_cast<std::size_t>(found - buses.begin());
            }
            const bool extended = frame.payload && frame.payload->extended;
            format_ = (frame.fd ? 2U : 0U) + (extended ? 1U : 0U);
            brs_ = frame.payload && frame.payload->brs;
            std::string_view id(frame.id);
            if (id.starts_with("0x") || id.starts_with("0X")) id.remove_prefix(2);
            can_id_.assign(id);
            can_data_ = frame.data;
            controls_ = true;
            can_tab_ = true;
            input_focus_ = {};
            status_ = "Loaded CAN " + frame.id + " into inject controls";
            failed_ = false;
        }
        if (button(inner_x + inner_w - 72, y + 7, 72, "Copy", true, muted, ButtonStyle::quiet)) {
            auto summary = title + '\n' + details;
            if (decoded) {
                for (const auto& signal : decoded->signals) summary += '\n' + signal.name + " = " + signal.value;
            }
            SetClipboardText(summary.c_str());
            status_ = "Copied CAN frame " + frame.id;
            failed_ = false;
        }
        if (!decoded || decoded->signals.empty()) return;
        DrawLine(inner_x, y + 54, inner_x + inner_w, y + 54, Fade(surface, 0.65F));
        constexpr int rows = 6;
        const int count = static_cast<int>(decoded->signals.size());
        if (CheckCollisionPointRec(GetMousePosition(), rect(inner_x, y + 58, inner_w, rows * 19))) {
            signal_scroll_ -= static_cast<int>(GetMouseWheelMove());
        }
        signal_scroll_ = std::clamp(signal_scroll_, 0, std::max(0, count - rows));
        const int row_w = count > rows ? inner_w - 10 : inner_w;
        for (int row = 0; row < rows && row + signal_scroll_ < count; ++row) {
            const auto& signal = decoded->signals[static_cast<std::size_t>(row + signal_scroll_)];
            const int detail_y = y + 60 + row * 19;
            if (row % 2 == 0) DrawRectangle(inner_x, detail_y - 2, row_w, 19, base);
            clippedText(signal.name, inner_x + 6, detail_y, row_w / 2 - 12, 13, foreground);
            clippedText(signal.value, inner_x + row_w / 2, detail_y, row_w / 2 - 66, 13, lavender);
            if (button(inner_x + row_w - 56, detail_y - 2, 56, "Plot", std::isfinite(signal.physical_value),
                       lavender, ButtonStyle::quiet, 18)) {
                pinSignal(frame, *decoded, signal);
            }
        }
        scrollbar(inner_x + inner_w - 4, y + 58, rows * 19, static_cast<float>(signal_scroll_),
                  static_cast<float>(std::max(0, count - rows)), rows, count);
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
        if (signal_plots_.size() == 4U) {
            status_ = "Remove a plot in Signals before pinning another";
            failed_ = true;
            return;
        }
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
        constexpr std::array<const char*, 3> range_labels{"1 s", "3 s", "10 s"};
        std::size_t span_index = signal_span_ == 1U ? 0U : signal_span_ == 3U ? 1U : 2U;
        if (segmented(x + width - 170, y + 4, 156, range_labels, span_index, lavender, 28)) {
            signal_span_ = ranges[span_index];
        }
        if (signal_plots_.empty()) {
            if (drawSignalEmpty(x, y, width, height)) workspace_ = Workspace::can;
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
            if (CheckCollisionPointRec(mouse, plot_area)) {
                cursor = (mouse.x - plot_area.x) / plot_area.width;
                break;
            }
        }
        constexpr std::array colors{lavender, teal, peach, mauve};
        for (int index = 0; index < count; ++index) {
            const auto slot = static_cast<std::size_t>(index);
            const auto& plot = signal_plots_[slot];
            const auto color = colors[slot];
            const int top = y + 38 + slot_height * index;
            if (slot != 0U) DrawLine(x + 10, top - 1, x + width - 10, top - 1, surface);
            DrawRectangle(x + 15, top + 14, 10, 2, color);
            const auto title = plot.message + "." + plot.key.signal + "  ·  " + plot.key.source +
                               (plot.key.transmit ? " TX" : " RX");
            clippedText(title, x + 32, top + 8, width - 204, 13, foreground, true);
            const auto* current = plot.history.latest();
            const auto value = current == nullptr ? std::string("—") : plotNumber(current->value) +
                               (plot.unit.empty() ? "" : " " + plot.unit);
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
        if (button(right - 91, 96, 91, "Clear", !events_.empty(), muted, ButtonStyle::quiet)) {
            events_.clear();
            held_trace_.reset();
            selected_.reset();
            scroll_ = 0;
        }

        constexpr std::array<const char*, 4> filters{"All", "ADC", "GPIO", "CAN"};
        if (segmented(x, 96, 260, filters, filter_, lavender, 28)) scroll_ = 0;

        const bool can_hold = held_trace_ || !events_.empty();
        if (button(right - 280, 96, 82, held_trace_ ? "Resume" : "Hold", can_hold, peach,
                   held_trace_ ? ButtonStyle::selected : ButtonStyle::quiet) ||
            (can_hold && input_focus_.field == TextField::none && IsKeyPressed(KEY_H))) {
            if (held_trace_) { held_trace_.reset(); scroll_ = 0; }
            else held_trace_ = events_;
        }
        const auto& trace = held_trace_ ? *held_trace_ : events_;
        const bool narrow = right - x < 780;
        const auto previous_query = trace_query_;
        textEntry(narrow ? x : x + 274, narrow ? 130 : 96, narrow ? right - x : right - x - 562,
                  TextField::trace_search, input_focus_, trace_query_, 128U, "Search trace", false, true);
        if (previous_query != trace_query_) scroll_ = 0;
        const int header_y = narrow ? 164 : 130;
        const int first_y = header_y + 24;
        constexpr int row_height = 23;
        const int details_y = height - 134;
        const int rows = (details_y - first_y - 10) / row_height;
        const int source_x = x + 110;
        const int type_x = source_x + std::clamp((right - x) * 26 / 100, 135, 237);
        const int fields_x = type_x + 147;
        caption("Time (µs)", x + 10, header_y + 2, 15, muted);
        caption("Source", source_x, header_y + 2, 15, muted);
        caption("Event", type_x, header_y + 2, 15, muted);
        caption("Details", fields_x, header_y + 2, 15, muted);
        DrawLine(x, first_y - 4, right, first_y - 4, surface);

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
            status_ = "Copied " + std::to_string(count) + " trace events as CSV";
            failed_ = false;
        }
        const auto mouse = GetMousePosition();
        if (CheckCollisionPointRec(mouse, rect(x, first_y, right - x, details_y - first_y))) {
            scroll_ += GetMouseWheelMove() * 2.0F;
        }
        const float max_scroll = static_cast<float>(std::max(0, count - rows));
        scroll_ = std::clamp(scroll_, 0.0F, max_scroll);
        const int scroll_rows = static_cast<int>(scroll_);
        const int row_right = count > rows ? right - 10 : right;
        int position = std::min(count, rows + scroll_rows);
        for (auto next = trace.rbegin(); next != trace.rend(); ++next) {
            if (!matchesFilter(*next)) continue;
            --position;
            if (position < 0) break;
            if (position < rows) {
                const int y = first_y + position * row_height;
                const auto bounds = rect(x, y, row_right - x, row_height - 1);
                const bool hovered = CheckCollisionPointRec(mouse, bounds);
                if (hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) selected_ = *next;
                const bool selected = selected_ && selected_->sequence == next->sequence;
                DrawRectangleRec(bounds, hovered || selected ? surface : position % 2 == 0 ? base : mantle);
                if (selected) DrawRectangle(x, y, 2, row_height - 1, mauve);

                const auto label = eventLabel(*next);
                const Color category = next->type.starts_with("gpio_") ? teal
                    : next->type.starts_with("adc_") ? lavender : next->type.starts_with("can_") ? peach : muted;
                clippedText(cpu_detail::grouped(next->time_ns / 1000U), x + 10, y + 6,
                            source_x - x - 16, 13, muted);
                clippedText(next->source, source_x, y + 6, type_x - source_x - 12, 13, foreground);
                DrawCircle(type_x + 4, y + 12, 3.0F, category);
                clippedText(next->type, type_x + 13, y + 6, fields_x - type_x - 19, 13, category, true);
                clippedText(label.empty() ? next->fields : label + " · " + next->fields,
                            fields_x, y + 6, row_right - fields_x - 12, 13, label.empty() ? muted : mauve);
            }
        }
        scrollbar(right - 4, first_y, rows * row_height, max_scroll - scroll_, max_scroll, rows, count);
        if (count == 0) {
            const std::string headline = events_.empty() ? "No trace events yet" : "No matching events";
            const std::string hint = events_.empty() ? "Events appear here as the simulator emits them."
                                                     : "Choose another filter to see recent events.";
            const int center = (x + right) / 2;
            const int middle = (first_y + details_y) / 2;
            caption(headline.c_str(), center - captionWidth(headline.c_str(), 19) / 2, middle - 18, 19, foreground);
            caption(hint.c_str(), center - captionWidth(hint.c_str(), 15) / 2, middle + 10, 15, overlay);
        }

        const Rectangle detail_card = rect(x, details_y + 2, right - x, 62);
        roundedFill(detail_card, 5.0F, mantle);
        roundedOutline(detail_card, 5.0F, 1.0F, Fade(surface, 0.70F));
        if (selected_) {
            const auto label = eventLabel(*selected_);
            const auto title = selected_->source + " · " + selected_->type + " · " +
                               timeLabel(selected_->time_ns) + (label.empty() ? "" : " · " + label);
            clippedText(title, x + 12, details_y + 12, right - x - 102, 14, mauve, true);
            clippedText(selected_->fields, x + 12, details_y + 38, right - x - 24, 13, foreground);
            if (button(right - 80, details_y + 8, 72, "Copy", true, muted, ButtonStyle::quiet)) {
                SetClipboardText((title + "\n" + selected_->fields).c_str());
                status_ = "Copied trace event " + selected_->source + " " + selected_->type;
                failed_ = false;
            }
        } else {
            caption("Select an event to inspect its payload", x + 12, details_y + 24, 15, overlay);
        }
        text(std::to_string(count) + " / " + std::to_string(trace.size()) + " events",
             x + 10, height - 60, 12, muted);
        const bool following = !held_trace_ && scroll_rows == 0;
        if (!held_trace_ && scroll_rows > 0) {
            if (button(right - 114, height - 66, 110, "Jump to latest", true, peach, ButtonStyle::quiet, 22)) {
                scroll_ = 0.0F;
            }
        } else {
            const std::string follow = held_trace_ ? "Held snapshot" : "Following latest";
            text(follow, right - textWidth(follow, 12) - 8, height - 60, 12, following ? teal : peach);
        }
    }

    bool matchesFilter(const Event& event) const {
        constexpr std::array prefixes{"", "adc_", "gpio_", "can_"};
        if (trace_query_.empty()) return fil::gui::traceMatchesCategory(event.type, prefixes[filter_]);
        return fil::gui::traceMatches({event.source, event.type, eventLabel(event), event.fields},
                                      prefixes[filter_], trace_query_);
    }

    std::string eventLabel(const Event& event) const { return event.annotation ? annotations_.get(*event.annotation) : ""; }

    SimEngine& engine_;
    fil::gui::CanDecoderPaths default_decoders_;
    bool failed_{false};
    bool reported_end_{false};
    bool dragging_{false};
    bool adc_chosen_{false};
    bool controls_{true};
    bool can_tab_{false};
    bool brs_{false};
    std::string network_{"Loading simulation"};
    std::string network_name_;
    std::string status_{"Ready"};
    std::deque<Event> events_;
    std::optional<std::deque<Event>> held_trace_;
    std::string trace_query_;
    std::optional<Event> selected_;
    Workspace workspace_{Workspace::cpus};
    CpuVizState cpu_viz_;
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
    DeviceTree tree_;
    ProbeTarget probe_, shown_probe_;
    std::deque<PeripheralSample> periph_samples_;
    std::optional<std::size_t> held_sample_;
    bool scrubbing_{};
    std::size_t selected_register_{};
    float register_scroll_{};
    std::optional<GpioSnapshot> gpio_snapshot_;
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

std::filesystem::path defaultConfigPath() {
    namespace fs = std::filesystem;
    if (fs::exists("configs/networks/sensor_network.json")) return "configs/networks/sensor_network.json";
    if (fs::exists("configs/boards/sensor_node.json")) return "configs/boards/sensor_node.json";
    return "configs/networks/sensor_network.json";
}

} // namespace

int main(int argc, char** argv) {
    std::optional<std::filesystem::path> config_path;
    fil::gui::CanDecoderPaths default_decoders;
    bool strict_mmio = false;
    bool start_paused = false;
    SimSpeed start_speed = SimSpeed::realtime_1x;

    // Optional headless offscreen render capture (fixed-size RenderTexture).
    std::optional<std::string> render_shot;
    Workspace shot_tab = Workspace::cpus;
    CpuSubView shot_subview = CpuSubView::overview;
    int shot_width = 1240;
    int shot_height = 818;
    std::uint64_t shot_advance_ms = 250U;
    std::uint64_t shot_step_instr = 0U;

    for (int index = 1; index < argc; ++index) {
        const auto arg = std::string_view(argv[index]);
        if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: fil-gui [CONFIG] [--dbc BUS=FILE]... [--speed 0.1|0.5|1|max] [--paused] [--strict-mmio]\n"
                      << "Loads a FIL network or board JSON directly in-process.\n"
                      << "Default config: configs/networks/sensor_network.json.\n";
            return 0;
        }
        auto nextVal = [&](const char* opt) -> std::string_view {
            if (index + 1 >= argc) {
                std::cerr << "fil-gui: " << opt << " requires a value\n";
                std::exit(2);
            }
            return argv[++index];
        };
        if (arg == "--dbc") {
            const auto value = nextVal("--dbc");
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
        } else if (arg == "--strict-mmio") {
            strict_mmio = true;
        } else if (arg == "--paused") {
            start_paused = true;
        } else if (arg == "--speed") {
            const auto v = nextVal("--speed");
            if (v == "0.1") start_speed = SimSpeed::slow_0_1x;
            else if (v == "0.5") start_speed = SimSpeed::half_0_5x;
            else if (v == "1") start_speed = SimSpeed::realtime_1x;
            else if (v == "max") start_speed = SimSpeed::max_unpaced;
            else { std::cerr << "fil-gui: --speed must be 0.1, 0.5, 1, or max\n"; return 2; }
        } else if (arg == "--render-shot") {
            render_shot = std::string(nextVal("--render-shot"));
        } else if (arg == "--tab") {
            const auto t = nextVal("--tab");
            if (t == "cpus") shot_tab = Workspace::cpus;
            else if (t == "dashboard") shot_tab = Workspace::monitor;
            else if (t == "trace") shot_tab = Workspace::trace;
            else if (t == "can") shot_tab = Workspace::can;
            else if (t == "signals") shot_tab = Workspace::signals;
            else if (t == "inspect") shot_tab = Workspace::inspect;
            else { std::cerr << "fil-gui: unknown --tab: " << t << '\n'; return 2; }
        } else if (arg == "--subview") {
            const auto s = nextVal("--subview");
            if (s == "overview") shot_subview = CpuSubView::overview;
            else if (s == "pipeline") shot_subview = CpuSubView::pipeline;
            else if (s == "exceptions") shot_subview = CpuSubView::exceptions_fpu;
            else if (s == "profiling") shot_subview = CpuSubView::profiling;
            else { std::cerr << "fil-gui: unknown --subview: " << s << '\n'; return 2; }
        } else if (arg == "--width") {
            const auto w = fil::config::parseUnsigned(nextVal("--width"));
            if (!w || w.value() < 640U || w.value() > 3840U) { std::cerr << "fil-gui: invalid --width\n"; return 2; }
            shot_width = static_cast<int>(w.value());
        } else if (arg == "--height") {
            const auto h = fil::config::parseUnsigned(nextVal("--height"));
            if (!h || h.value() < 480U || h.value() > 2160U) { std::cerr << "fil-gui: invalid --height\n"; return 2; }
            shot_height = static_cast<int>(h.value());
        } else if (arg == "--advance-ms") {
            const auto ms = fil::config::parseUnsigned(nextVal("--advance-ms"));
            if (!ms) { std::cerr << "fil-gui: invalid --advance-ms\n"; return 2; }
            shot_advance_ms = ms.value();
        } else if (arg == "--step") {
            const auto st = fil::config::parseUnsigned(nextVal("--step"));
            if (!st) { std::cerr << "fil-gui: invalid --step\n"; return 2; }
            shot_step_instr = st.value();
        } else if (arg.starts_with('-') || config_path.has_value()) {
            std::cerr << "fil-gui: unexpected argument: " << arg << '\n';
            return 2;
        } else {
            config_path = std::filesystem::path(arg);
        }
    }

    const std::filesystem::path cfg = config_path.value_or(defaultConfigPath());
    if (!default_decoders.contains("sensors") && std::filesystem::exists("examples/sensor_node/sensor_node.dbc")) {
        const auto name = cfg.filename().string();
        if (name == "sensor_network.json" || name == "sensor_node.json") {
            default_decoders.emplace("sensors", "examples/sensor_node/sensor_node.dbc");
        }
    }

    try {
        SimEngine engine;
        Dashboard dashboard(engine, std::move(default_decoders));
        const auto loaded = engine.load(cfg, strict_mmio,
                                        [&](const fil::sim::TraceRecord& rec) { dashboard.observeTrace(rec); });
        if (!loaded) {
            std::cerr << "fil-gui: " << fil::formatError(loaded.error()) << '\n';
            return 4;
        }
        engine.setSpeed(start_speed);
        engine.setPaused(start_paused);
        dashboard.onEngineLoaded();

        if (render_shot) {
            SetTraceLogLevel(LOG_WARNING);
            SetConfigFlags(FLAG_WINDOW_HIDDEN);
            InitWindow(shot_width, shot_height, "fil - offscreen");
            if (!IsWindowReady()) return 4;
            regular_font = loadUiFont("HackNerdFont-Regular.ttf");
            bold_font = loadUiFont("HackNerdFont-Bold.ttf");
            label_font = loadUiFont("SourceSans3-Semibold.ttf");

            // Deterministically advance & sample history so sparklines and traces are populated.
            constexpr int slices = 32;
            const std::uint64_t total_ns = shot_advance_ms * 1'000'000ULL;
            const std::uint64_t step_ns = std::max<std::uint64_t>(100'000ULL, total_ns / slices);
            for (int i = 0; i < slices && !engine.ended(); ++i) engine.stepTimeNs(step_ns);
            if (shot_step_instr > 0U && !engine.ended()) engine.stepInstructions(shot_step_instr, 0U);
            engine.setPaused(start_paused);
            dashboard.setWorkspace(shot_tab);
            dashboard.setCpuSubView(shot_subview);
            dashboard.update(0.0);

            const RenderTexture2D target = LoadRenderTexture(shot_width, shot_height);
            BeginTextureMode(target);
            dashboard.drawAt(shot_width, shot_height);
            EndTextureMode();
            Image img = LoadImageFromTexture(target.texture);
            ImageFlipVertical(&img);
            const bool ok = ExportImage(img, render_shot->c_str());
            UnloadImage(img);
            UnloadRenderTexture(target);
            UnloadFont(label_font);
            UnloadFont(bold_font);
            UnloadFont(regular_font);
            CloseWindow();
            return ok ? 0 : 4;
        }

        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT | FLAG_WINDOW_HIGHDPI);
        InitWindow(1240, 818, "fil - CPU & Peripheral Console");
        if (!IsWindowReady()) return 4;
        SetExitKey(KEY_NULL);
        regular_font = loadUiFont("HackNerdFont-Regular.ttf");
        bold_font = loadUiFont("HackNerdFont-Bold.ttf");
        label_font = loadUiFont("SourceSans3-Semibold.ttf");
        SetWindowMinSize(980, 746);
        SetTargetFPS(60);
        while (!WindowShouldClose()) {
            dashboard.update(static_cast<double>(GetFrameTime()));
            BeginDrawing();
            dashboard.draw();
            EndDrawing();
        }
        UnloadFont(label_font);
        UnloadFont(bold_font);
        UnloadFont(regular_font);
        CloseWindow();
    } catch (const std::exception& error) {
        std::cerr << "fil-gui: " << error.what() << '\n';
        return 4;
    }
}
