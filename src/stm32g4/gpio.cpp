#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <numeric>
#include <optional>
#include <string>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t moder = 0x00U, otyper = 0x04U, ospeedr = 0x08U, pupdr = 0x0cU;
constexpr std::uint32_t idr = 0x10U, odr = 0x14U, bsrr = 0x18U, afrl = 0x20U, afrh = 0x24U, brr = 0x28U;
constexpr std::uint8_t mode_input = 0U, mode_output = 1U, mode_alternate = 2U, mode_analog = 3U, pull_up = 1U;
constexpr std::int8_t unset_level = -1;

void setBit(std::uint16_t& field, const std::uint32_t pin, const bool high) noexcept {
    const auto mask = static_cast<std::uint16_t>(1U << pin);
    field = high ? static_cast<std::uint16_t>(field | mask) : static_cast<std::uint16_t>(field & ~mask);
}

} // namespace

GpioPeripheral::GpioPeripheral(std::string name, sim::EventLoop* const event_loop,
                               sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), 0x2cU, event_loop, trace) {
    const std::string_view port = this->name();
    // RM0440 §9.4.1/§9.4.3/§9.4.4: debug/USB pin electrical reset state.
    setResetValue(moder, port == "GPIOA" ? 0xabffffffU : port == "GPIOB" ? 0xfffffebfU : 0xffffffffU);
    setResetValue(ospeedr, port == "GPIOA" ? 0x0c000000U : 0U);
    setResetValue(pupdr, port == "GPIOA" ? 0x64000000U : port == "GPIOB" ? 0x00000100U : 0U);
    reset();
}

void GpioPeripheral::setInput(const std::uint32_t pin, const bool high) {
    if (pin >= 16U) return;
    setBit(external_input_mask_, pin, true);
    setBit(external_input_value_, pin, high);
    if (tracePasses("gpio_input")) traceEvent("gpio_input", {{"pin", std::to_string(pin)}, {"value", high ? "1" : "0"}});
    recomputePins(true);
}

void GpioPeripheral::releaseInput(const std::uint32_t pin) {
    if (pin >= 16U) return;
    setBit(external_input_mask_, pin, false);
    if (tracePasses("gpio_input")) traceEvent("gpio_input", {{"pin", std::to_string(pin)}, {"value", "release"}});
    recomputePins(true);
}

void GpioPeripheral::setBonded(const std::uint32_t pin, const bool is_bonded) {
    if (pin >= 16U) return;
    setBit(unbonded_mask_, pin, !is_bonded);
    recomputePins(true);
}

bool GpioPeripheral::bonded(const std::uint32_t pin) const noexcept { return pin < 16U && (unbonded_mask_ & (1U << pin)) == 0U; }
bool GpioPeripheral::output(const std::uint32_t pin) const noexcept { return pin < 16U && (registerValue(odr) & (1U << pin)) != 0U; }
void GpioPeripheral::setOutputCallback(OutputCallback callback) { output_callback_ = std::move(callback); }
void GpioPeripheral::setEdgeCallback(EdgeCallback callback) { edge_callback_ = std::move(callback); }
void GpioPeripheral::refreshPin(std::uint32_t) { recomputePins(true); }
void GpioPeripheral::refreshAllPins() { recomputePins(true); }
std::optional<std::uint8_t> GpioPeripheral::activeAlternateFunction(const std::uint32_t pin) const noexcept {
    return (pin < 16U && af_connected_[pin]) ? std::optional{af_numbers_[pin]} : std::nullopt;
}
std::uint32_t GpioPeripheral::contentionCount(const std::uint32_t pin) const noexcept { return pin < 16U ? contention_counts_[pin] : 0U; }
std::uint32_t GpioPeripheral::contentionCount() const noexcept {
    return std::accumulate(contention_counts_.begin(), contention_counts_.end(), std::uint32_t{0U});
}
GpioPortState GpioPeripheral::pinState() const noexcept {
    return {registerValue(moder), static_cast<std::uint16_t>(inputValue()),
            static_cast<std::uint16_t>(registerValue(odr)), external_input_mask_};
}

void GpioPeripheral::attachAlternateFunction(const std::uint32_t pin, const std::uint8_t af, GpioAfSignal signal) {
    if (pin >= 16U || af > 15U) return;
    af_signals_[afKey(pin, af)] = std::move(signal);
    recomputePins(true);
}

void GpioPeripheral::detachAlternateFunction(const std::uint32_t pin, const std::uint8_t af) {
    if (pin >= 16U || af > 15U) return;
    af_signals_.erase(afKey(pin, af));
    recomputePins(true);
}

std::uint32_t GpioPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    if (word_offset == idr) {
        const std::uint32_t value = inputValue();
        setRegister(idr, value);
        return value;
    }
    return (word_offset == bsrr || word_offset == brr) ? 0U : registerValue(word_offset);
}

void GpioPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                   const std::uint32_t value, const std::uint32_t write_mask,
                                   const mem::AccessContext&) {
    switch (word_offset) {
    case odr: case otyper: setRegister(word_offset, value & 0xffffU); break;
    case bsrr: {
        const std::uint32_t cmd = value & write_mask;
        setRegister(bsrr, 0U);
        setRegister(odr, (registerValue(odr) & ~((cmd >> 16U) & 0xffffU)) | (cmd & 0xffffU));
        break;
    }
    case brr:
        setRegister(brr, 0U);
        setRegister(odr, registerValue(odr) & ~(value & write_mask & 0xffffU));
        break;
    case idr: setRegister(idr, previous & 0xffffU); return;
    case moder: case ospeedr: case pupdr: case afrl: case afrh: break;
    default: return; // LCKR retains its written image; lock sequencing is not modeled.
    }
    recomputePins(true);
}

void GpioPeripheral::onReset() {
    af_connected_.fill(false); af_numbers_.fill(0U);
    af_input_levels_.fill(unset_level); output_levels_.fill(unset_level);
    contention_active_.fill(false); contention_counts_.fill(0U);
    last_inputs_ = 0U;
    recomputePins(false);
}

std::uint8_t GpioPeripheral::pinMode(const std::uint32_t pin) const noexcept {
    return pin >= 16U ? mode_input : static_cast<std::uint8_t>((registerValue(moder) >> (pin * 2U)) & 0x3U);
}
std::uint8_t GpioPeripheral::pinAlternateFunction(const std::uint32_t pin) const noexcept {
    return pin >= 16U ? 0U : static_cast<std::uint8_t>((registerValue(pin < 8U ? afrl : afrh) >> ((pin & 7U) * 4U)) & 0xfU);
}
std::uint32_t GpioPeripheral::afKey(const std::uint32_t pin, const std::uint8_t af) const noexcept { return (pin << 4U) | af; }
const GpioAfSignal* GpioPeripheral::afSignal(const std::uint32_t pin, const std::uint8_t af) const noexcept {
    if (pin >= 16U || af > 15U) return nullptr;
    const auto found = af_signals_.find(afKey(pin, af));
    return found == af_signals_.end() ? nullptr : &found->second;
}

GpioPeripheral::PinResolution GpioPeripheral::resolvePin(const std::uint32_t pin) const noexcept {
    PinResolution res;
    if (pin >= 16U || !bonded(pin)) return res;
    const std::uint32_t mask = 1U << pin;
    const std::uint8_t mode = pinMode(pin);
    if (mode == mode_analog) return res;

    res.external_drive = (external_input_mask_ & mask) != 0U;
    res.external_level = (external_input_value_ & mask) != 0U;
    std::optional<bool> driven;
    if (mode == mode_output) driven = (registerValue(odr) & mask) != 0U;
    else if (mode == mode_alternate) {
        if (const auto* sig = afSignal(pin, pinAlternateFunction(pin)); sig != nullptr && sig->output) {
            driven = sig->output(currentTime());
        }
    }
    if (driven && ((registerValue(otyper) & mask) == 0U || !*driven)) {
        res.internal_drive = true;
        res.internal_level = *driven;
    }
    if (res.external_drive) {
        res.level = res.external_level;
        res.contention = res.internal_drive && res.internal_level != res.external_level;
    } else {
        res.level = res.internal_drive ? res.internal_level
                                       : (((registerValue(pupdr) >> (pin * 2U)) & 0x3U) == pull_up);
    }
    return res;
}

std::int8_t GpioPeripheral::requestedOutputLevel(const std::uint32_t pin) const noexcept {
    if (pin >= 16U) return unset_level;
    if (pinMode(pin) == mode_alternate) {
        if (const auto* sig = afSignal(pin, pinAlternateFunction(pin)); sig != nullptr && sig->output) {
            if (const auto driven = sig->output(currentTime())) return *driven ? 1 : 0;
        }
    }
    return (registerValue(odr) & (1U << pin)) != 0U ? 1 : 0;
}

std::uint32_t GpioPeripheral::inputValue() const noexcept {
    std::uint32_t result = 0U;
    for (std::uint32_t pin = 0U; pin < 16U; ++pin) if (resolvePin(pin).level) result |= 1U << pin;
    return result & 0xffffU;
}

void GpioPeripheral::updateAfConnections() {
    const auto traceAf = [this](const std::uint32_t pin, const std::uint8_t af, const char* state) {
        if (tracePasses("gpio_af")) traceEvent("gpio_af", {{"pin", std::to_string(pin)}, {"af", std::to_string(af)}, {"state", state}});
    };
    for (std::uint32_t pin = 0U; pin < 16U; ++pin) {
        const bool wanted = pinMode(pin) == mode_alternate;
        const std::uint8_t af = wanted ? pinAlternateFunction(pin) : 0U;
        const bool available = wanted && afSignal(pin, af) != nullptr;
        if (af_connected_[pin] && (!available || af_numbers_[pin] != af)) {
            af_connected_[pin] = false;
            af_input_levels_[pin] = unset_level;
            traceAf(pin, af_numbers_[pin], "disconnected");
        }
        if (!af_connected_[pin] && available) {
            af_connected_[pin] = true;
            af_numbers_[pin] = af;
            af_input_levels_[pin] = unset_level;
            traceAf(pin, af, "connected");
        }
    }
}

void GpioPeripheral::recomputePins(const bool emit_events) {
    if (recomputing_) return;
    recomputing_ = true;
    updateAfConnections();

    std::uint32_t new_inputs = 0U;
    for (std::uint32_t pin = 0U; pin < 16U; ++pin) {
        const std::uint32_t mask = 1U << pin;
        const PinResolution res = resolvePin(pin);
        const bool is_bonded = bonded(pin);
        if (res.contention && !contention_active_[pin]) {
            ++contention_counts_[pin];
            if (tracePasses("gpio_contention")) {
                traceEvent("gpio_contention", {
                    {"pin", std::to_string(pin)}, {"internal", res.internal_level ? "1" : "0"},
                    {"external", res.external_level ? "1" : "0"},
                });
            }
        }
        contention_active_[pin] = res.contention;
        if (res.level) new_inputs |= mask;

        const std::int8_t req = requestedOutputLevel(pin), prev_out = output_levels_[pin];
        if (emit_events && is_bonded && req >= 0 && prev_out >= 0 && req != prev_out) {
            const bool high = req != 0;
            const GpioTransition tr{currentTime(), pin, high};
            if (retain_transitions_) transitions_.push_back(tr);
            if (tracePasses("gpio_output")) traceEvent("gpio_output", {{"pin", std::to_string(pin)}, {"value", high ? "1" : "0"}});
            if (output_callback_) output_callback_(pin, high, tr.time_ns);
        }
        output_levels_[pin] = req;

        if (emit_events && is_bonded && ((last_inputs_ & mask) != 0U) != res.level && edge_callback_) {
            edge_callback_(pin, res.level, currentTime());
        }
        if (!af_connected_[pin]) { af_input_levels_[pin] = unset_level; continue; }
        const std::int8_t level = res.level ? 1 : 0;
        if (emit_events && is_bonded && level != af_input_levels_[pin]) {
            af_input_levels_[pin] = level;
            if (const auto* sig = afSignal(pin, af_numbers_[pin]); sig != nullptr && sig->input) {
                const auto sink = sig->input; // Copy before invoking: sink may rewire the port.
                sink(res.level, currentTime());
            }
        } else if (!emit_events) {
            af_input_levels_[pin] = level;
        }
    }
    last_inputs_ = new_inputs & 0xffffU;
    recomputing_ = false;
}

} // namespace fil::stm32g4
