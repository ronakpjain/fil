#include "fil/sim/stimulus.hpp"

#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/world.hpp"
#include "fil/stm32g4/peripheral.hpp"
#include "fil/stm32g4/stm32g4.hpp"
#include "../config/json_internal.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>

namespace fil::sim {
namespace {

using namespace config::detail;

constexpr std::uint64_t ns_per_ms = 1'000'000U;
constexpr std::uint64_t maximum_repeat_count = 100'000U;
constexpr std::size_t maximum_usart_bytes = 65'536U;

bool isValidFdLength(const std::size_t n) noexcept {
    return n <= 8U || n == 12U || n == 16U || n == 20U || n == 24U || n == 32U || n == 48U || n == 64U;
}

bool validWindow(const std::uint64_t at_ms, const std::uint64_t window_ms) noexcept {
    constexpr auto max_ms = std::numeric_limits<std::uint64_t>::max() / ns_per_ms;
    return at_ms <= max_ms && window_ms <= max_ms - at_ms;
}

const std::string* findField(const TraceRecord& record, const std::string_view name) noexcept {
    for (const auto& [k, v] : record.fields) if (k == name) return &v;
    return nullptr;
}

std::string hexId(const std::uint32_t id) {
    std::ostringstream out;
    out << "0x" << std::hex << id;
    return out.str();
}

Result<std::pair<std::uint64_t, std::uint32_t>> parseRepeat(
    const JsonValue::Object& event, const std::filesystem::path& path) {
    const JsonValue* repeat = find(event, "repeat");
    if (!repeat) return std::pair<std::uint64_t, std::uint32_t>{0U, 1U};
    auto obj = requireObject(*repeat, path, "stimulus event repeat");
    if (!obj) return obj.error();
    if (auto u = rejectUnknown(*obj.value(), path, {"every_ms", "count"}); !u) return u.error();
    auto every = requireUnsigned(*obj.value(), path, "every_ms");
    auto count = requireUnsigned(*obj.value(), path, "count");
    if (!every) return every.error();
    if (!count) return count.error();
    if (every.value() == 0U || count.value() < 2U || count.value() > maximum_repeat_count) {
        return configError(path, "stimulus repeat requires every_ms > 0 and count in [2, 100000]");
    }
    return std::pair<std::uint64_t, std::uint32_t>{every.value(), static_cast<std::uint32_t>(count.value())};
}

Result<std::pair<std::string, std::uint8_t>> parsePin(
    const std::string_view name, const std::filesystem::path& path) {
    if (name.size() < 3U || name[0] != 'P' || name[1] < 'A' || name[1] > 'G') {
        return configError(path, "stimulus GPIO pin must use a name from PA0 through PG15");
    }
    auto pin = config::parseUnsigned(name.substr(2U));
    if (!pin || pin.value() > 15U) {
        return configError(path, "stimulus GPIO pin number must be from 0 through 15");
    }
    return std::pair<std::string, std::uint8_t>{"GPIO" + std::string(1U, name[1]), static_cast<std::uint8_t>(pin.value())};
}

Result<std::vector<std::uint8_t>> parseBytes(
    const JsonValue& value, const std::filesystem::path& path,
    const std::string_view key, const std::size_t max_len) {
    auto arr = requireArray(value, path, "key '" + std::string(key) + "'");
    if (!arr) return arr.error();
    if (arr.value()->size() > max_len) {
        return configError(path, "key '" + std::string(key) + "' contains too many bytes");
    }
    std::vector<std::uint8_t> out;
    out.reserve(arr.value()->size());
    for (const JsonValue& el : *arr.value()) {
        auto v = numericValue(el, path, key);
        if (!v) return v.error();
        if (v.value() > 0xffU) return configError(path, "key '" + std::string(key) + "' byte exceeds 255");
        out.push_back(static_cast<std::uint8_t>(v.value()));
    }
    return out;
}

Result<bool> optionalBool(const JsonValue::Object& obj, const std::filesystem::path& path,
                          const std::string_view key, const bool fallback) {
    if (const JsonValue* f = find(obj, key)) return booleanValue(*f, path, key);
    return fallback;
}

Result<StimulusEvent> parseEvent(const JsonValue& value, const std::filesystem::path& path) {
    auto obj = requireObject(value, path, "stimulus event");
    if (!obj) return obj.error();
    const auto& o = *obj.value();
    auto type = requireString(o, path, "type");
    auto at_ms = requireUnsigned(o, path, "at_ms");
    auto rep = parseRepeat(o, path);
    if (!type) return type.error();
    if (!at_ms) return at_ms.error();
    if (!rep) return rep.error();
    constexpr auto max_ms = std::numeric_limits<std::uint64_t>::max() / ns_per_ms;
    if (at_ms.value() > max_ms || (rep.value().second > 1U
        && rep.value().first > (max_ms - at_ms.value()) / static_cast<std::uint64_t>(rep.value().second - 1U))) {
        return configError(path, "stimulus event time is too large");
    }

    StimulusEvent ev{at_ms.value(), rep.value().first, rep.value().second, {}};
    if (type.value() == "can") {
        if (auto u = rejectUnknown(o, path, {"type", "at_ms", "repeat", "bus", "id", "data", "extended", "fd", "brs"}); !u) return u.error();
        auto bus = requireString(o, path, "bus");
        auto id = requireUnsigned(o, path, "id");
        auto df = requireField(o, path, "data");
        if (!bus) return bus.error();
        if (!id) return id.error();
        if (!df) return df.error();
        if (id.value() > 0x1fffffffU) return configError(path, "CAN identifier exceeds 29-bit range");
        auto data = parseBytes(*df.value(), path, "data", 64U);
        if (!data) return data.error();
        auto ext = optionalBool(o, path, "extended", id.value() > 0x7ffU);
        auto fd = optionalBool(o, path, "fd", data.value().size() > 8U);
        auto brs = optionalBool(o, path, "brs", false);
        if (!ext) return ext.error();
        if (!fd) return fd.error();
        if (!brs) return brs.error();
        if (!ext.value() && id.value() > 0x7ffU) return configError(path, "standard CAN identifiers must fit in 11 bits");
        const std::size_t n = data.value().size();
        if ((!fd.value() && n > 8U) || (fd.value() && !isValidFdLength(n))) {
            return configError(path, "CAN payload length must be classic 0..8 or CAN-FD 0..8, 12, 16, 20, 24, 32, 48, or 64");
        }
        if (brs.value() && !fd.value()) return configError(path, "CAN bit-rate switching requires fd: true");
        ev.input = CanStimulus{std::move(bus).value(), static_cast<std::uint32_t>(id.value()),
                               ext.value(), fd.value(), brs.value(), std::move(data).value()};
    } else if (type.value() == "gpio") {
        if (auto u = rejectUnknown(o, path, {"type", "at_ms", "repeat", "board", "pin", "value"}); !u) return u.error();
        auto board = requireString(o, path, "board");
        auto pin_str = requireString(o, path, "pin");
        auto vf = requireField(o, path, "value");
        if (!board) return board.error();
        if (!pin_str) return pin_str.error();
        if (!vf) return vf.error();
        auto pin = parsePin(pin_str.value(), path);
        if (!pin) return pin.error();
        std::optional<bool> level;
        if (std::holds_alternative<bool>(vf.value()->storage)) {
            auto b = booleanValue(*vf.value(), path, "value");
            if (!b) return b.error();
            level = b.value();
        } else if (const auto* s = std::get_if<std::string>(&vf.value()->storage)) {
            if (*s != "release") return configError(path, "GPIO stimulus value must be true, false, or 'release'");
        } else {
            return configError(path, "GPIO stimulus value must be a boolean or 'release'");
        }
        ev.input = GpioStimulus{std::move(board).value(), std::move(pin.value().first), pin.value().second, level};
    } else if (type.value() == "adc") {
        if (auto u = rejectUnknown(o, path, {"type", "at_ms", "repeat", "board", "instance", "channel", "value"}); !u) return u.error();
        auto board = requireString(o, path, "board");
        auto inst = requireString(o, path, "instance");
        auto ch = requireUnsigned(o, path, "channel");
        auto val = requireUnsigned(o, path, "value");
        if (!board) return board.error();
        if (!inst) return inst.error();
        if (!ch) return ch.error();
        if (!val) return val.error();
        if (ch.value() > 19U || val.value() > 4095U) {
            return configError(path, "ADC stimulus requires channel 0..19 and value 0..4095");
        }
        ev.input = AdcStimulus{std::move(board).value(), std::move(inst).value(),
                               static_cast<std::uint8_t>(ch.value()), static_cast<std::uint16_t>(val.value())};
    } else if (type.value() == "usart_rx" || type.value() == "usart") {
        if (auto u = rejectUnknown(o, path, {"type", "at_ms", "repeat", "board", "instance", "bytes"}); !u) return u.error();
        auto board = requireString(o, path, "board");
        auto inst = requireString(o, path, "instance");
        auto bf = requireField(o, path, "bytes");
        if (!board) return board.error();
        if (!inst) return inst.error();
        if (!bf) return bf.error();
        auto bytes = parseBytes(*bf.value(), path, "bytes", maximum_usart_bytes);
        if (!bytes) return bytes.error();
        ev.input = UsartStimulus{std::move(board).value(), std::move(inst).value(), std::move(bytes).value()};
    } else {
        return configError(path, "unsupported stimulus event type '" + type.value() + "'");
    }
    return ev;
}

Result<Expectation> parseExpectation(const JsonValue& value, const std::filesystem::path& path) {
    auto obj = requireObject(value, path, "firmware output expectation");
    if (!obj) return obj.error();
    const auto& o = *obj.value();
    auto type = requireString(o, path, "type");
    if (!type) return type.error();
    auto at_ms = requireUnsigned(o, path, "at_ms");
    auto win_ms = requireUnsigned(o, path, "window_ms");
    if (type.value() == "can") {
        if (auto u = rejectUnknown(o, path, {"type", "bus", "id", "data", "extended", "at_ms", "window_ms"}); !u) return u.error();
        auto bus = requireString(o, path, "bus");
        auto id = requireUnsigned(o, path, "id");
        auto df = requireField(o, path, "data");
        if (!bus) return bus.error();
        if (!id) return id.error();
        if (!df) return df.error();
        if (!at_ms) return at_ms.error();
        if (!win_ms) return win_ms.error();
        if (id.value() > 0x1fffffffU || !validWindow(at_ms.value(), win_ms.value())) {
            return configError(path, "CAN expectation requires type 'can', a 29-bit ID, and a representable inclusive time window");
        }
        auto data = parseBytes(*df.value(), path, "data", 64U);
        if (!data) return data.error();
        auto ext = optionalBool(o, path, "extended", id.value() > 0x7ffU);
        if (!ext) return ext.error();
        if (!ext.value() && id.value() > 0x7ffU) return configError(path, "standard CAN identifiers must fit in 11 bits");
        if (!isValidFdLength(data.value().size())) {
            return configError(path, "CAN expectation payload length must be classic 0..8 or a legal CAN-FD length");
        }
        return Expectation{CanExpectation{std::move(bus).value(), static_cast<std::uint32_t>(id.value()),
                                          ext.value(), std::move(data).value(), at_ms.value(), win_ms.value()}};
    }
    if (type.value() == "gpio") {
        if (auto u = rejectUnknown(o, path, {"type", "board", "pin", "value", "at_ms", "window_ms"}); !u) return u.error();
        auto board = requireString(o, path, "board");
        auto pin_str = requireString(o, path, "pin");
        auto vf = requireField(o, path, "value");
        if (!board) return board.error();
        if (!pin_str) return pin_str.error();
        if (!vf) return vf.error();
        if (!at_ms) return at_ms.error();
        if (!win_ms) return win_ms.error();
        if (!validWindow(at_ms.value(), win_ms.value())) {
            return configError(path, "GPIO expectation requires a representable inclusive time window");
        }
        auto pin = parsePin(pin_str.value(), path);
        auto level = booleanValue(*vf.value(), path, "value");
        if (!pin) return pin.error();
        if (!level) return level.error();
        return Expectation{GpioExpectation{std::move(board).value(), std::move(pin.value().first),
                                           pin.value().second, level.value(), at_ms.value(), win_ms.value()}};
    }
    return configError(path, "unsupported expectation type '" + type.value() + "'");
}

Error targetError(const StimulusScript& s, std::string msg) {
    return Error{ErrorCategory::config, std::move(msg), SourceContext{s.source_path, 0U, 0U}};
}

Result<std::function<void()>> bindInput(const StimulusScript& script, const StimulusInput& input, World& world) {
    return std::visit([&](const auto& stim) -> Result<std::function<void()>> {
        using T = std::decay_t<decltype(stim)>;
        if constexpr (std::is_same_v<T, CanStimulus>) {
            auto* bus = world.canBus(stim.bus);
            if (!bus) return targetError(script, "stimulus '" + script.name + "' names undeclared CAN bus '" + stim.bus + "'");
            devices::CanFrame frame;
            frame.id = stim.id;
            frame.extended = stim.extended;
            frame.fd = stim.fd;
            frame.brs = stim.brs;
            const auto dlc = devices::lengthToDlc(stim.data.size());
            if (!dlc) return targetError(script, "stimulus '" + script.name + "' has invalid CAN payload length");
            frame.dlc = *dlc;
            std::copy(stim.data.begin(), stim.data.end(), frame.data.begin());
            if (auto v = devices::validate(frame); !v) {
                return targetError(script, "stimulus '" + script.name + "' has invalid CAN frame: " + v.error().message);
            }
            return std::function<void()>{[bus, frame, loop = &world.eventLoop()] {
                static_cast<void>(bus->inject(frame, loop->now()));
            }};
        } else {
            Board* board = world.board(stim.board);
            if (!board) return targetError(script, "stimulus '" + script.name + "' names unknown board '" + stim.board + "'");
            if constexpr (std::is_same_v<T, GpioStimulus>) {
                auto* gpio = board->peripherals().gpio(stim.port);
                if (!gpio) return targetError(script, "stimulus '" + script.name + "' names unknown GPIO port '" + stim.port + "' on '" + stim.board + "'");
                return std::function<void()>{[gpio, pin = stim.pin, lvl = stim.level] {
                    if (lvl) gpio->setInput(pin, *lvl); else gpio->releaseInput(pin);
                }};
            } else if constexpr (std::is_same_v<T, AdcStimulus>) {
                auto* adc = board->peripherals().adc(stim.instance);
                if (!adc) return targetError(script, "stimulus '" + script.name + "' names unknown ADC '" + stim.instance + "' on '" + stim.board + "'");
                return std::function<void()>{[adc, ch = stim.channel, v = stim.value] { adc->setChannelValue(ch, v); }};
            } else {
                auto* usart = board->peripherals().usart(stim.instance);
                if (!usart) return targetError(script, "stimulus '" + script.name + "' names unknown USART '" + stim.instance + "' on '" + stim.board + "'");
                auto bytes = std::make_shared<const std::vector<std::uint8_t>>(stim.bytes);
                return std::function<void()>{[usart, bytes] { usart->injectRx(*bytes); }};
            }
        }
    }, input);
}

} // namespace

Result<StimulusScript> loadStimulusScript(const std::filesystem::path& path) {
    const auto doc = loadConfigDocument(path, "stimulus script root", {"schema_version", "name", "events", "expect"});
    if (!doc) return doc.error();
    const auto& [source, obj] = doc.value();
    auto name = requireString(obj, source, "name");
    auto ef = requireField(obj, source, "events");
    if (!name) return name.error();
    if (!ef) return ef.error();
    auto events = requireArray(*ef.value(), source, "key 'events'");
    if (!events) return events.error();
    if (events.value()->empty()) return configError(source, "stimulus script must contain at least one event");

    StimulusScript script{std::move(name).value(), source, {}, {}};
    for (const JsonValue& ev : *events.value()) {
        auto p = parseEvent(ev, source);
        if (!p) return p.error();
        script.events.push_back(std::move(p).value());
    }
    if (const JsonValue* ex = find(obj, "expect")) {
        auto entries = requireArray(*ex, source, "key 'expect'");
        if (!entries) return entries.error();
        for (const JsonValue& entry : *entries.value()) {
            auto p = parseExpectation(entry, source);
            if (!p) return p.error();
            script.expect.push_back(std::move(p).value());
        }
    }
    return script;
}

Result<void> scheduleStimulusScript(const StimulusScript& script, World& world) {
    struct Bound { SimTimeNs at_ns; SimTimeNs every_ns; std::uint32_t count; std::function<void()> apply; };
    std::vector<Bound> bound;
    bound.reserve(script.events.size());
    constexpr auto max_ms = std::numeric_limits<SimTimeNs>::max() / ns_per_ms;
    for (const StimulusEvent& ev : script.events) {
        if (ev.repeat_count == 0U || (ev.repeat_count > 1U && ev.repeat_every_ms == 0U)) {
            return targetError(script, "stimulus '" + script.name + "' has an invalid repeat schedule");
        }
        if (ev.at_ms > max_ms || (ev.repeat_count > 1U
            && ev.repeat_every_ms > (max_ms - ev.at_ms) / static_cast<std::uint64_t>(ev.repeat_count - 1U))) {
            return targetError(script, "stimulus '" + script.name + "' event time is too large");
        }
        auto apply = bindInput(script, ev.input, world);
        if (!apply) return apply.error();
        bound.push_back({ev.at_ms * ns_per_ms, ev.repeat_every_ms * ns_per_ms, ev.repeat_count, std::move(apply).value()});
    }
    for (const Expectation& ex : script.expect) {
        const auto err = std::visit([&](const auto& s) -> std::optional<std::string> {
            if constexpr (std::is_same_v<std::decay_t<decltype(s)>, CanExpectation>) {
                if (!world.canBus(s.bus)) return "expectation names undeclared CAN bus '" + s.bus + "'";
            } else {
                Board* b = world.board(s.board);
                if (!b || !b->peripherals().gpio(s.port)) {
                    return "expectation names unknown GPIO port '" + s.port + "' on board '" + s.board + "'";
                }
            }
            return std::nullopt;
        }, ex);
        if (err) return targetError(script, "stimulus '" + script.name + "' " + *err);
    }
    for (const Bound& ev : bound) {
        auto apply = std::make_shared<const std::function<void()>>(ev.apply);
        for (std::uint32_t i = 0U; i < ev.count; ++i) {
            static_cast<void>(world.eventLoop().scheduleAt(
                ev.at_ns + static_cast<SimTimeNs>(i) * ev.every_ns, [apply] { (*apply)(); }));
        }
    }
    return {};
}

bool matchesCanExpectation(const CanExpectation& ex, const TraceRecord& rec) {
    if (!validWindow(ex.at_ms, ex.window_ms) || rec.type != "can_tx") return false;
    if (rec.time_ns < ex.at_ms * ns_per_ms || rec.time_ns > (ex.at_ms + ex.window_ms) * ns_per_ms) return false;
    const auto* bus = findField(rec, "bus");
    const auto* origin = findField(rec, "origin");
    const auto* id = findField(rec, "id");
    const auto* ext = findField(rec, "extended");
    const auto* data = findField(rec, "data");
    return bus && origin && id && ext && data && *bus == ex.bus && *origin != "external"
        && *id == hexId(ex.id) && *ext == (ex.extended ? "true" : "false")
        && *data == TraceRecorder::hexBytes(ex.data);
}

bool matchesGpioExpectation(const GpioExpectation& ex, const TraceRecord& rec) {
    if (!validWindow(ex.at_ms, ex.window_ms) || rec.type != "gpio_output") return false;
    if (rec.time_ns < ex.at_ms * ns_per_ms || rec.time_ns > (ex.at_ms + ex.window_ms) * ns_per_ms) return false;
    if (rec.source != ex.board + "." + ex.port) return false;
    const auto* pin = findField(rec, "pin");
    const auto* val = findField(rec, "value");
    return pin && val && *pin == std::to_string(ex.pin) && *val == (ex.level ? "1" : "0");
}

bool matchesExpectation(const Expectation& ex, const TraceRecord& rec) {
    return std::visit([&](const auto& s) {
        if constexpr (std::is_same_v<std::decay_t<decltype(s)>, CanExpectation>) return matchesCanExpectation(s, rec);
        else return matchesGpioExpectation(s, rec);
    }, ex);
}

std::uint64_t expectationStartMs(const Expectation& ex) noexcept {
    return std::visit([](const auto& s) { return s.at_ms; }, ex);
}
std::uint64_t expectationWindowMs(const Expectation& ex) noexcept {
    return std::visit([](const auto& s) { return s.window_ms; }, ex);
}

ExpectationEvaluator::ExpectationEvaluator(TraceRecorder& trace, std::vector<ExpectationCheck> checks)
    : trace_(&trace) {
    checks_.reserve(checks.size());
    for (auto& check : checks) {
        const auto at = expectationStartMs(check.expectation);
        const auto win = expectationWindowMs(check.expectation);
        if (!validWindow(at, win)) throw std::invalid_argument("expectation time window overflows simulated time");
        if ((at + win) * ns_per_ms == std::numeric_limits<std::uint64_t>::max()) {
            throw std::invalid_argument("expectation deadline overflows simulated time");
        }
        checks_.push_back(CheckState{std::move(check)});
    }
}

ExpectationEvaluator::~ExpectationEvaluator() { cancelDeadlines(); }

void ExpectationEvaluator::begin(const std::uint64_t now_ns, EventLoop& loop) {
    if (now_ns != loop.now()) throw std::invalid_argument("expectation start time must equal the event-loop time");
    if (lifecycle_ != Lifecycle::created) return;
    lifecycle_ = Lifecycle::running;
    loop_ = &loop;
    for (auto& st : checks_) {
        emit(st, CheckStatus::pending, loop.now());
        const auto deadline = (expectationStartMs(st.check.expectation)
            + expectationWindowMs(st.check.expectation)) * ns_per_ms + 1U;
        if (deadline > loop.now()) {
            deadline_events_.push_back(loop.scheduleAt(deadline, [this, deadline] { advance(deadline); }));
        }
    }
    advance(loop.now());
}

void ExpectationEvaluator::observe(const TraceRecord& record) {
    if (lifecycle_ != Lifecycle::running || (record.type != "can_tx" && record.type != "gpio_output")) return;
    const TraceRecord snap = record;
    for (auto& st : checks_) {
        if (st.status != CheckStatus::pending || !matchesExpectation(st.check.expectation, snap)) continue;
        transition(st, CheckStatus::pass);
        emit(st, CheckStatus::pass, snap.time_ns, &snap);
    }
}

bool ExpectationEvaluator::transition(CheckState& st, const CheckStatus next) noexcept {
    if (st.status != CheckStatus::pending) return false;
    st.status = next;
    return true;
}

void ExpectationEvaluator::advance(const std::uint64_t now_ns) {
    if (lifecycle_ != Lifecycle::running) return;
    if (loop_ && now_ns != loop_->now()) {
        throw std::invalid_argument("expectation advance time must equal the event-loop time");
    }
    for (auto& st : checks_) {
        if (st.status != CheckStatus::pending) continue;
        const auto end_ns = (expectationStartMs(st.check.expectation)
            + expectationWindowMs(st.check.expectation)) * ns_per_ms;
        if (now_ns > end_ns) {
            transition(st, CheckStatus::fail);
            emit(st, CheckStatus::fail, now_ns);
        }
    }
}

void ExpectationEvaluator::finish(const std::uint64_t now_ns) {
    if (lifecycle_ != Lifecycle::running) return;
    if (loop_ && now_ns != loop_->now()) {
        throw std::invalid_argument("expectation finish time must equal the event-loop time");
    }
    const auto at = loop_ ? loop_->now() : now_ns;
    advance(at);
    for (auto& st : checks_) {
        if (st.status != CheckStatus::pending) continue;
        transition(st, CheckStatus::incomplete);
        emit(st, CheckStatus::incomplete, at);
    }
    lifecycle_ = Lifecycle::finished;
    cancelDeadlines();
}

bool ExpectationEvaluator::hasFailures() const noexcept {
    return std::any_of(checks_.begin(), checks_.end(), [](const CheckState& s) {
        return s.status == CheckStatus::fail || s.status == CheckStatus::incomplete;
    });
}

std::string_view ExpectationEvaluator::status(const std::size_t index) const noexcept {
    return index < checks_.size() ? statusName(checks_[index].status) : std::string_view{};
}

void ExpectationEvaluator::cancelDeadlines() noexcept {
    if (loop_) for (const EventId id : deadline_events_) static_cast<void>(loop_->cancel(id));
    deadline_events_.clear();
}

void ExpectationEvaluator::emit(
    CheckState& st, const CheckStatus status, const std::uint64_t time_ns, const TraceRecord* matched) {
    const auto text = statusName(status);
    std::vector<TraceField> fields{
        {"check_id", "stimulus/" + std::to_string(st.check.stimulus_index) + "/"
            + st.check.script + "/expect/" + std::to_string(st.check.index)},
        {"script", st.check.script},
        {"stimulus_index", std::to_string(st.check.stimulus_index)},
        {"expect_index", std::to_string(st.check.index)},
        {"status", std::string(text)},
    };
    std::visit([&](const auto& ex) {
        if constexpr (std::is_same_v<std::decay_t<decltype(ex)>, CanExpectation>) {
            fields.emplace_back("expected_bus", ex.bus);
            fields.emplace_back("expected_id", hexId(ex.id));
            fields.emplace_back("expected_extended", ex.extended ? "true" : "false");
            fields.emplace_back("expected_data", TraceRecorder::hexBytes(ex.data));
        } else {
            fields.emplace_back("expected_board", ex.board);
            fields.emplace_back("expected_port", ex.port);
            fields.emplace_back("expected_pin", std::to_string(ex.pin));
            fields.emplace_back("expected_level", ex.level ? "1" : "0");
        }
        fields.emplace_back("window_start_ns", std::to_string(ex.at_ms * ns_per_ms));
        fields.emplace_back("window_end_ns", std::to_string((ex.at_ms + ex.window_ms) * ns_per_ms));
    }, st.check.expectation);
    if (matched) {
        auto f = [&](const std::string_view k) { const auto* p = findField(*matched, k); return p ? *p : std::string{}; };
        fields.emplace_back("matched_type", matched->type);
        fields.emplace_back("matched_source", matched->source);
        for (const char* k : {"bus", "id", "data", "origin", "pin", "value"}) {
            fields.emplace_back(std::string("matched_") + k, f(k));
        }
        fields.emplace_back("matched_time_ns", std::to_string(matched->time_ns));
    }
    static_cast<void>(trace_->record(time_ns, "expectation/" + st.check.script,
        "expectation_" + std::string(text), std::move(fields)));
}

std::string normalizeStimulusScript(const StimulusScript& script) {
    std::ostringstream out;
    out << "type: stimulus\nname: " << script.name
        << "\nsource: " << script.source_path.string()
        << "\nevents: " << script.events.size() << '\n';
    for (const auto& ev : script.events) {
        out << "event: at_ms=" << ev.at_ms;
        if (ev.repeat_count > 1U) out << " every_ms=" << ev.repeat_every_ms << " count=" << ev.repeat_count;
        out << '\n';
    }
    return out.str();
}

} // namespace fil::sim
