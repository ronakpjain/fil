#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace fil::stm32g4 {
namespace {

constexpr std::uint16_t key_unlock = 0x5555U;
constexpr std::uint16_t key_start = 0xccccU;
constexpr std::uint16_t key_reload = 0xaaaaU;

sim::SimTimeNs boundedDuration(const long double duration) noexcept {
    if (duration >= static_cast<long double>(std::numeric_limits<sim::SimTimeNs>::max())) {
        return std::numeric_limits<sim::SimTimeNs>::max();
    }
    return std::max<sim::SimTimeNs>(static_cast<sim::SimTimeNs>(std::ceil(duration)), 1U);
}

} // namespace

IwdgPeripheral::IwdgPeripheral(
    const bool reset_enabled,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral("IWDG", 0x14, event_loop, trace),
    reset_enabled_(reset_enabled),
    timeout_event_(event_loop) {
    setResetValue(0x04, 0U);
    setResetValue(0x08, 0x0fffU);
    setResetValue(0x0c, 0U);
    setResetValue(0x10, 0x0fffU);
    reset();
}

void IwdgPeripheral::setResetEnabled(const bool enabled) {
    reset_enabled_ = enabled;
}

std::uint32_t IwdgPeripheral::reloadTicks() const noexcept {
    return (registerValue(0x08) & 0x0fffU) + 1U;
}

sim::SimTimeNs IwdgPeripheral::timeoutDuration() const noexcept {
    const std::uint32_t divider_code = std::min(registerValue(0x04) & 0x7U, 6U);
    const std::uint64_t prescaler = std::uint64_t{4} << divider_code;
    return boundedDuration(
        static_cast<long double>(reloadTicks())
        * static_cast<long double>(prescaler) * 1000000000.0L / 32000.0L
    );
}

std::uint32_t IwdgPeripheral::counterValue() const noexcept {
    switch (state_) {
    case State::stopped:
        return 0U;
    case State::running:
        break;
    }
    const sim::SimTimeNs duration = timeoutDuration();
    const sim::SimTimeNs now = currentTime();
    const sim::SimTimeNs elapsed = now > reload_epoch_ns_ ? now - reload_epoch_ns_ : 0U;
    if (elapsed >= duration) return 0U;
    const std::uint64_t remaining_ns = duration - elapsed;
    const std::uint64_t ticks = reloadTicks();
    const std::uint64_t scaled = (remaining_ns * ticks + duration - 1U) / duration;
    return scaled == 0U ? 0U : static_cast<std::uint32_t>(scaled - 1U);
}

std::uint32_t IwdgPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == 0x00U) {
        return 0U;
    }
    if (word_offset == 0x0cU) {
        // PVU/RVU/WVU are synchronizers; modeled updates complete immediately.
        return 0U;
    }
    return registerValue(word_offset);
}

void IwdgPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(write_mask);
    static_cast<void>(context);
    if (word_offset == 0x00U) {
        applyKey(static_cast<std::uint16_t>(value));
        setRegister(0x00, 0U);
    } else if ((word_offset == 0x04U || word_offset == 0x08U || word_offset == 0x10U)
        && unlock_ == UnlockState::locked) {
        setRegister(word_offset, previous);
    } else if (word_offset == 0x04U) {
        setRegister(word_offset, value & 0x7U);
    } else if (word_offset == 0x08U || word_offset == 0x10U) {
        setRegister(word_offset, value & 0x0fffU);
    } else if (word_offset == 0x0cU) {
        setRegister(word_offset, previous);
    }
}

void IwdgPeripheral::onReset() {
    cancelTimeout();
    state_ = State::stopped;
    unlock_ = UnlockState::locked;
    reload_epoch_ns_ = 0U;
    reload_ticks_ = 0U;
    last_reset_counter_ = 0U;
}

void IwdgPeripheral::applyKey(const std::uint16_t key) {
    switch (key) {
    case key_unlock:
        unlock_ = UnlockState::key1_seen;
        return;
    case key_start:
        enterRunning();
        return;
    case key_reload:
        reloadIfRunning();
        return;
    default:
        return;
    }
}

void IwdgPeripheral::enterRunning() {
    switch (state_) {
    case State::stopped:
        state_ = State::running;
        break;
    case State::running:
        break;
    }
    reload();
}

void IwdgPeripheral::reloadIfRunning() {
    switch (state_) {
    case State::stopped:
        return;
    case State::running:
        break;
    }
    // A refresh before the window has opened is a reset condition. Starting
    // the watchdog is exempt because it enters through enterRunning().
    if (counterValue() > window()) {
        requestReset("window");
        return;
    }
    reload();
}

void IwdgPeripheral::reload() {
    cancelTimeout();
    traceEvent("watchdog_reload");
    switch (state_) {
    case State::stopped:
        return;
    case State::running:
        break;
    }
    reload_epoch_ns_ = currentTime();
    reload_ticks_ = reloadTicks();
    if (eventLoop() == nullptr) {
        return;
    }
    static_cast<void>(timeout_event_.scheduleAfter(timeoutDuration(), [this]() {
        requestReset("timeout");
    }));
}

void IwdgPeripheral::requestReset(const char* const reason) {
    const std::uint32_t counter = counterValue();
    last_reset_counter_ = counter;
    traceEvent(
        reason != nullptr && reason[0] == 'w' ? "watchdog_window_reset" : "watchdog_timeout",
        {{"counter", std::to_string(counter)}}
    );
    cancelTimeout();
    state_ = State::stopped;
    unlock_ = UnlockState::locked;
    if (reset_enabled_ && reset_callback_) reset_callback_();
}

WwdgPeripheral::WwdgPeripheral(
    const bool reset_enabled,
    const std::uint64_t peripheral_clock_hz,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral("WWDG", 0x0c, event_loop, trace),
    reset_enabled_(reset_enabled),
    peripheral_clock_hz_(peripheral_clock_hz == 0 ? 1U : peripheral_clock_hz),
    timeout_event_(event_loop),
    early_event_(event_loop) {
    setResetValue(0x00, 0x7fU);
    setResetValue(0x04, 0x7fU);
    setResetValue(0x08, 0U);
    reset();
}

void WwdgPeripheral::setResetEnabled(const bool enabled) {
    reset_enabled_ = enabled;
    armEvents();
}

sim::SimTimeNs WwdgPeripheral::tickPeriod() const noexcept {
    const std::uint64_t prescaler = std::uint64_t{1} << ((registerValue(0x04) >> 7U) & 0x3U);
    return boundedDuration(
        4096.0L * static_cast<long double>(prescaler)
        * 1000000000.0L / static_cast<long double>(peripheral_clock_hz_)
    );
}

std::uint32_t WwdgPeripheral::counterValue() const noexcept {
    switch (state_) {
    case State::stopped:
        return registerValue(0x00) & 0x7fU;
    case State::running:
        break;
    }
    const sim::SimTimeNs period = tickPeriod();
    const sim::SimTimeNs now = currentTime();
    const sim::SimTimeNs elapsed = now > reload_epoch_ns_ ? now - reload_epoch_ns_ : 0U;
    const std::uint64_t decrements = elapsed / period;
    if (decrements >= reload_counter_) return 0x3fU;
    return static_cast<std::uint32_t>(reload_counter_ - decrements);
}

std::uint32_t WwdgPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == 0x00U) {
        const std::uint32_t counter = counterValue() & 0x7fU;
        return counter | (state_ == State::running ? (1U << 7U) : 0U);
    }
    if (word_offset == 0x08U) {
        return registerValue(0x08) & 1U;
    }
    return registerValue(word_offset);
}

void WwdgPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(write_mask);
    static_cast<void>(context);
    if (word_offset == 0x00U) {
        applyControl(value);
    } else if (word_offset == 0x04U) {
        setRegister(0x04, value & 0x3ffU);
        if (state_ == State::running) armEvents();
        updateInterruptLevel();
    } else if (word_offset == 0x08U) {
        // EWIF is cleared by writing zero.
        setRegister(0x08, previous & value & 1U);
        updateInterruptLevel();
    }
}

void WwdgPeripheral::onReset() {
    state_ = State::stopped;
    cancelTimeout();
    reload_epoch_ns_ = 0U;
    reload_counter_ = 0U;
    last_reset_counter_ = 0U;
    updateInterruptLevel();
}

void WwdgPeripheral::applyControl(const std::uint32_t value) {
    const bool enabled = (value & (1U << 7U)) != 0U;
    const std::uint32_t requested = value & 0x7fU;
    switch (state_) {
    case State::stopped:
        setRegister(0x00, requested);
        if (!enabled) return;
        state_ = State::running;
        // T6 must be one for a valid WWDG start; clamp lower requests.
        reload_counter_ = std::max<std::uint32_t>(requested, 0x40U);
        reload();
        return;
    case State::running:
        if (!enabled) {
            state_ = State::stopped;
            setRegister(0x00, requested);
            cancelTimeout();
            return;
        }
        if (counterValue() > window()) {
            reload_counter_ = std::max<std::uint32_t>(requested, 0x40U);
            setRegister(0x00, reload_counter_);
            requestReset("window");
            return;
        }
        reload_counter_ = std::max<std::uint32_t>(requested, 0x40U);
        setRegister(0x00, reload_counter_);
        reload();
        return;
    }
}

void WwdgPeripheral::reload() {
    cancelTimeout();
    traceEvent("watchdog_reload");
    switch (state_) {
    case State::stopped:
        return;
    case State::running:
        break;
    }
    reload_epoch_ns_ = currentTime();
    if (reload_counter_ == 0U) reload_counter_ = registerValue(0x00) & 0x7fU;
    armEvents();
}

void WwdgPeripheral::armEvents() {
    cancelTimeout();
    switch (state_) {
    case State::stopped:
        return;
    case State::running:
        break;
    }
    if (eventLoop() == nullptr) return;

    // Capture the live counter so a mid-run CFR/reset-option change preserves
    // the current count instead of extending the deadline from T[6:0].
    const std::uint32_t live = counterValue() & 0x7fU;
    reload_counter_ = live;
    reload_epoch_ns_ = currentTime();
    const std::uint64_t counter = live;
    const std::uint64_t reset_steps = counter > 0x3fU ? counter - 0x3fU : 1U;
    static_cast<void>(timeout_event_.scheduleAfter(
        boundedDuration(
            static_cast<long double>(reset_steps) * 4096.0L
            * static_cast<long double>(std::uint64_t{1} << ((registerValue(0x04) >> 7U) & 0x3U))
            * 1000000000.0L / static_cast<long double>(peripheral_clock_hz_)
        ),
        [this]() { requestReset("timeout"); }
    ));

    if ((registerValue(0x04) & (1U << 9U)) != 0U) {
        const std::uint64_t early_steps = counter > 0x40U ? counter - 0x40U : 1U;
        static_cast<void>(early_event_.scheduleAfter(
            boundedDuration(
                static_cast<long double>(early_steps) * 4096.0L
                * static_cast<long double>(std::uint64_t{1} << ((registerValue(0x04) >> 7U) & 0x3U))
                * 1000000000.0L / static_cast<long double>(peripheral_clock_hz_)
            ),
            [this]() { raiseEarlyWakeup(); }
        ));
    }
}

void WwdgPeripheral::requestReset(const char* const reason) {
    const std::uint32_t counter = counterValue();
    last_reset_counter_ = counter;
    traceEvent(
        reason != nullptr && reason[0] == 'w' ? "watchdog_window_reset" : "watchdog_timeout",
        {{"counter", std::to_string(counter)}}
    );
    cancelTimeout();
    state_ = State::stopped;
    setRegister(0x00, registerValue(0x00) & 0x7fU);
    updateInterruptLevel();
    if (reset_enabled_ && reset_callback_) reset_callback_();
}

void WwdgPeripheral::raiseEarlyWakeup() {
    setRegister(0x08, registerValue(0x08) | 1U);
    traceEvent("watchdog_early_wakeup", {{"counter", std::to_string(counterValue())}});
    updateInterruptLevel();
    if (early_wakeup_callback_) early_wakeup_callback_(currentTime());
}

void WwdgPeripheral::updateInterruptLevel() {
    const bool enabled = (registerValue(0x04) & (1U << 9U)) != 0U;
    setInterruptLevel(0U, enabled && (registerValue(0x08) & 1U) != 0U);
}

void WwdgPeripheral::cancelTimeout() noexcept {
    timeout_event_.cancel();
    early_event_.cancel();
}

} // namespace fil::stm32g4
