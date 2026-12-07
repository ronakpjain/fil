#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <optional>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t moder = 0x00;
constexpr std::uint32_t otyper = 0x04;
constexpr std::uint32_t ospeedr = 0x08;
constexpr std::uint32_t pupdr = 0x0c;
constexpr std::uint32_t idr = 0x10;
constexpr std::uint32_t odr = 0x14;
constexpr std::uint32_t bsrr = 0x18;
constexpr std::uint32_t afrl = 0x20;
constexpr std::uint32_t afrh = 0x24;
constexpr std::uint32_t brr = 0x28;

constexpr std::uint8_t mode_input = 0U;
constexpr std::uint8_t mode_output = 1U;
constexpr std::uint8_t mode_alternate = 2U;
constexpr std::uint8_t mode_analog = 3U;

constexpr std::uint8_t pull_up = 1U;

} // namespace

GpioPeripheral::GpioPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(name, 0x2c, event_loop, trace) {
    const std::uint32_t reset_moder = name == "GPIOA" ? 0xabffffffU
        : name == "GPIOB" ? 0xfffffebfU : 0xffffffffU;
    // RM0440 §9.4.3/§9.4.4: debug/USB pin electrical reset state.
    const std::uint32_t reset_ospeedr = name == "GPIOA" ? 0x0c000000U : 0U;
    const std::uint32_t reset_pupdr = name == "GPIOA" ? 0x64000000U
        : name == "GPIOB" ? 0x00000100U : 0U;
    setResetValue(moder, reset_moder);
    setResetValue(ospeedr, reset_ospeedr);
    setResetValue(pupdr, reset_pupdr);
    reset();
}

void GpioPeripheral::setInput(const std::uint32_t pin, const bool high) {
    if (pin >= 16U) {
        return;
    }
    const std::uint16_t mask = static_cast<std::uint16_t>(1U << pin);
    external_input_mask_ = static_cast<std::uint16_t>(external_input_mask_ | mask);
    if (high) {
        external_input_value_ = static_cast<std::uint16_t>(external_input_value_ | mask);
    } else {
        external_input_value_ = static_cast<std::uint16_t>(external_input_value_ & ~mask);
    }
    if (tracePasses("gpio_input")) traceEvent("gpio_input", {
        {"pin", std::to_string(pin)},
        {"value", high ? "1" : "0"},
    });
    recomputePins(true);
}

void GpioPeripheral::releaseInput(const std::uint32_t pin) {
    if (pin >= 16U) {
        return;
    }
    const std::uint16_t mask = static_cast<std::uint16_t>(1U << pin);
    external_input_mask_ = static_cast<std::uint16_t>(external_input_mask_ & ~mask);
    if (tracePasses("gpio_input")) traceEvent("gpio_input", {
        {"pin", std::to_string(pin)},
        {"value", "release"},
    });
    recomputePins(true);
}

void GpioPeripheral::setBonded(const std::uint32_t pin, const bool is_bonded) {
    if (pin >= 16U) {
        return;
    }
    const std::uint16_t mask = static_cast<std::uint16_t>(1U << pin);
    if (is_bonded) {
        unbonded_mask_ = static_cast<std::uint16_t>(unbonded_mask_ & ~mask);
    } else {
        unbonded_mask_ = static_cast<std::uint16_t>(unbonded_mask_ | mask);
    }
    recomputePins(true);
}

bool GpioPeripheral::bonded(const std::uint32_t pin) const noexcept {
    return pin < 16U && (unbonded_mask_ & (1U << pin)) == 0U;
}

bool GpioPeripheral::output(const std::uint32_t pin) const noexcept {
    return pin < 16U && (registerValue(odr) & (1U << pin)) != 0U;
}

void GpioPeripheral::setOutputCallback(OutputCallback callback) {
    output_callback_ = std::move(callback);
}

GpioPortState GpioPeripheral::pinState() const noexcept {
    return {registerValue(moder), static_cast<std::uint16_t>(inputValue()),
            static_cast<std::uint16_t>(registerValue(odr)), external_input_mask_};
}

void GpioPeripheral::setEdgeCallback(EdgeCallback callback) {
    edge_callback_ = std::move(callback);
}

void GpioPeripheral::attachAlternateFunction(
    const std::uint32_t pin,
    const std::uint8_t af,
    GpioAfSignal signal
) {
    if (pin >= 16U || af > 15U) {
        return;
    }
    af_signals_[afKey(pin, af)] = std::move(signal);
    recomputePins(true);
}

void GpioPeripheral::detachAlternateFunction(const std::uint32_t pin, const std::uint8_t af) {
    if (pin >= 16U || af > 15U) {
        return;
    }
    af_signals_.erase(afKey(pin, af));
    recomputePins(true);
}

std::optional<std::uint8_t> GpioPeripheral::activeAlternateFunction(
    const std::uint32_t pin
) const noexcept {
    if (pin >= 16U || !af_connected_[pin]) {
        return std::nullopt;
    }
    return af_numbers_[pin];
}

void GpioPeripheral::refreshPin(const std::uint32_t pin) {
    static_cast<void>(pin);
    recomputePins(true);
}

void GpioPeripheral::refreshAllPins() {
    recomputePins(true);
}

std::uint32_t GpioPeripheral::contentionCount(const std::uint32_t pin) const noexcept {
    return pin < 16U ? contention_counts_[pin] : 0U;
}

std::uint32_t GpioPeripheral::contentionCount() const noexcept {
    std::uint32_t total = 0U;
    for (const std::uint32_t count : contention_counts_) total += count;
    return total;
}

std::uint32_t GpioPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == idr) {
        const std::uint32_t value = inputValue();
        setRegister(idr, value);
        return value;
    }
    if (word_offset == bsrr || word_offset == brr) {
        return 0;
    }
    return registerValue(word_offset);
}

void GpioPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == odr) {
        // ODR is 16 bits; upper lanes are reserved and read as zero.
        setRegister(odr, value & 0xffffU);
        recomputePins(true);
    } else if (word_offset == bsrr) {
        const std::uint32_t command = value & write_mask;
        const std::uint32_t set_bits = command & 0xffffU;
        const std::uint32_t reset_bits = (command >> 16U) & 0xffffU;
        const std::uint32_t next = (registerValue(odr) & ~reset_bits) | set_bits;
        setRegister(bsrr, 0);
        setRegister(odr, next);
        recomputePins(true);
    } else if (word_offset == brr) {
        const std::uint32_t command = value & write_mask & 0xffffU;
        setRegister(brr, 0);
        setRegister(odr, registerValue(odr) & ~command);
        recomputePins(true);
    } else if (word_offset == idr) {
        // IDR is read-only: keep the last sampled value in backing storage.
        setRegister(idr, previous & 0xffffU);
    } else if (word_offset == otyper) {
        // RM0440 §9.4.2: bits 31:16 are reserved and read as zero.
        setRegister(otyper, value & 0xffffU);
        recomputePins(true);
    } else if (word_offset == moder ||
               word_offset == ospeedr || word_offset == pupdr ||
               word_offset == afrl || word_offset == afrh) {
        recomputePins(true);
    }
    // LCKR retains its written image; lock sequencing is not modeled.
}

void GpioPeripheral::onReset() {
    af_connected_.fill(false);
    af_numbers_.fill(0U);
    af_input_levels_.fill(static_cast<std::int8_t>(-1));
    output_levels_.fill(static_cast<std::int8_t>(-1));
    contention_active_.fill(false);
    contention_counts_.fill(0U);
    last_inputs_ = 0U;
    recomputePins(false);
}

std::uint8_t GpioPeripheral::pinMode(const std::uint32_t pin) const noexcept {
    if (pin >= 16U) return mode_input;
    return static_cast<std::uint8_t>((registerValue(moder) >> (pin * 2U)) & 0x3U);
}

std::uint8_t GpioPeripheral::pinAlternateFunction(const std::uint32_t pin) const noexcept {
    if (pin >= 16U) return 0U;
    const std::uint32_t offset = pin < 8U ? afrl : afrh;
    const std::uint32_t shift = (pin & 7U) * 4U;
    return static_cast<std::uint8_t>((registerValue(offset) >> shift) & 0xfU);
}

std::uint32_t GpioPeripheral::afKey(const std::uint32_t pin, const std::uint8_t af) const noexcept {
    return (pin << 4U) | af;
}

const GpioAfSignal* GpioPeripheral::afSignal(
    const std::uint32_t pin,
    const std::uint8_t af
) const noexcept {
    if (pin >= 16U || af > 15U) return nullptr;
    const auto found = af_signals_.find(afKey(pin, af));
    return found == af_signals_.end() ? nullptr : &found->second;
}

GpioPeripheral::PinResolution GpioPeripheral::resolvePin(const std::uint32_t pin) const noexcept {
    PinResolution resolution;
    if (pin >= 16U || !bonded(pin)) {
        return resolution;
    }

    const std::uint32_t mask = 1U << pin;
    const std::uint8_t mode = pinMode(pin);
    const bool odr_high = (registerValue(odr) & mask) != 0U;
    const bool open_drain = (registerValue(otyper) & mask) != 0U;

    resolution.external_drive = (external_input_mask_ & mask) != 0U;
    resolution.external_level = (external_input_value_ & mask) != 0U;

    if (mode == mode_output) {
        if (!open_drain) {
            resolution.internal_drive = true;
            resolution.internal_level = odr_high;
        } else if (!odr_high) {
            // An open-drain output only pulls low; a high ODR releases it.
            resolution.internal_drive = true;
            resolution.internal_level = false;
        }
    } else if (mode == mode_alternate) {
        const std::uint8_t af = pinAlternateFunction(pin);
        if (const GpioAfSignal* signal = afSignal(pin, af); signal != nullptr && signal->output) {
            const auto driven = signal->output(currentTime());
            if (driven.has_value()) {
                if (!open_drain) {
                    resolution.internal_drive = true;
                    resolution.internal_level = *driven;
                } else if (!*driven) {
                    resolution.internal_drive = true;
                    resolution.internal_level = false;
                }
            }
        }
    }

    if (mode == mode_analog) {
        // RM0440 §9.3.5: analog mode disconnects the digital input path, so an
        // external digital drive cannot appear in IDR.
        resolution.external_drive = false;
        resolution.level = false;
        return resolution;
    }
    if (resolution.external_drive) {
        resolution.level = resolution.external_level;
        resolution.contention = resolution.internal_drive &&
            resolution.internal_level != resolution.external_level;
        return resolution;
    }
    if (resolution.internal_drive) {
        resolution.level = resolution.internal_level;
        return resolution;
    }

    const std::uint8_t pull = static_cast<std::uint8_t>(
        (registerValue(pupdr) >> (pin * 2U)) & 0x3U
    );
    resolution.level = pull == pull_up;
    return resolution;
}

std::int8_t GpioPeripheral::requestedOutputLevel(const std::uint32_t pin) const noexcept {
    if (pin >= 16U) return static_cast<std::int8_t>(-1);
    const std::uint8_t mode = pinMode(pin);
    if (mode == mode_alternate) {
        const std::uint8_t af = pinAlternateFunction(pin);
        if (const GpioAfSignal* signal = afSignal(pin, af); signal != nullptr && signal->output) {
            const auto driven = signal->output(currentTime());
            if (driven.has_value()) return *driven ? 1 : 0;
        }
    }
    // Output records mirror the ODR latch even when MODER does not connect it
    // electrically; this preserves the established board-expectation contract.
    return (registerValue(odr) & (1U << pin)) != 0U ? 1 : 0;
}

std::uint32_t GpioPeripheral::inputValue() const noexcept {
    std::uint32_t result = 0U;
    for (std::uint32_t pin = 0; pin < 16U; ++pin) {
        if (resolvePin(pin).level) result |= 1U << pin;
    }
    return result & 0xffffU;
}

void GpioPeripheral::updateAfConnections() {
    for (std::uint32_t pin = 0; pin < 16U; ++pin) {
        const bool wanted = pinMode(pin) == mode_alternate;
        const std::uint8_t af = wanted ? pinAlternateFunction(pin) : 0U;
        const bool available = wanted && afSignal(pin, af) != nullptr;
        if (af_connected_[pin] && (!available || af_numbers_[pin] != af)) {
            af_connected_[pin] = false;
            af_input_levels_[pin] = static_cast<std::int8_t>(-1);
            if (tracePasses("gpio_af")) traceEvent("gpio_af", {
                {"pin", std::to_string(pin)},
                {"af", std::to_string(af_numbers_[pin])},
                {"state", "disconnected"},
            });
        }
        if (!af_connected_[pin] && available) {
            af_connected_[pin] = true;
            af_numbers_[pin] = af;
            af_input_levels_[pin] = static_cast<std::int8_t>(-1);
            if (tracePasses("gpio_af")) traceEvent("gpio_af", {
                {"pin", std::to_string(pin)},
                {"af", std::to_string(af)},
                {"state", "connected"},
            });
        }
    }
}

void GpioPeripheral::recomputePins(const bool emit_events) {
    if (recomputing_) {
        return;
    }
    recomputing_ = true;
    updateAfConnections();

    std::uint32_t new_inputs = 0U;
    for (std::uint32_t pin = 0; pin < 16U; ++pin) {
        const std::uint32_t mask = 1U << pin;
        const PinResolution resolution = resolvePin(pin);
        const bool is_bonded = bonded(pin);

        if (resolution.contention && !contention_active_[pin]) {
            ++contention_counts_[pin];
            if (tracePasses("gpio_contention")) traceEvent("gpio_contention", {
                {"pin", std::to_string(pin)},
                {"internal", resolution.internal_level ? "1" : "0"},
                {"external", resolution.external_level ? "1" : "0"},
            });
        }
        contention_active_[pin] = resolution.contention;

        if (resolution.level) new_inputs |= mask;

        const std::int8_t requested = requestedOutputLevel(pin);
        const std::int8_t previous_output = output_levels_[pin];
        // Output events describe the internally requested level, matching the
        // ODR/signal value rather than the electrically resolved pin level.
        if (emit_events && is_bonded && requested >= 0 && previous_output >= 0 &&
            requested != previous_output) {
            const bool high = requested != 0;
            const GpioTransition transition{currentTime(), pin, high};
            if (retain_transitions_) transitions_.push_back(transition);
            if (tracePasses("gpio_output")) traceEvent("gpio_output", {
                {"pin", std::to_string(pin)},
                {"value", high ? "1" : "0"},
            });
            if (output_callback_) output_callback_(pin, high, transition.time_ns);
        }
        output_levels_[pin] = requested;

        const bool old_level = (last_inputs_ & mask) != 0U;
        if (emit_events && is_bonded && old_level != resolution.level && edge_callback_) {
            edge_callback_(pin, resolution.level, currentTime());
        }

        if (af_connected_[pin]) {
            const std::int8_t level = resolution.level ? 1 : 0;
            if (emit_events && is_bonded && level != af_input_levels_[pin]) {
                af_input_levels_[pin] = level;
                const GpioAfSignal* signal = afSignal(pin, af_numbers_[pin]);
                if (signal != nullptr && signal->input) {
                    // Copy before invoking: the sink may rewire the port.
                    const auto sink = signal->input;
                    sink(resolution.level, currentTime());
                }
            } else if (!emit_events) {
                af_input_levels_[pin] = level;
            }
        } else {
            af_input_levels_[pin] = static_cast<std::int8_t>(-1);
        }
    }
    last_inputs_ = new_inputs & 0xffffU;
    recomputing_ = false;
}

} // namespace fil::stm32g4
