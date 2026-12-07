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
    const std::uint32_t ticks = reload_ticks_ != 0U ? reload_ticks_ : reloadTicks();
    return boundedDuration(
        static_cast<long double>(ticks)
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
    const std::uint64_t ticks = reload_ticks_ != 0U ? reload_ticks_ : reloadTicks();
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
    } else if (word_offset == 0x08U) {
        setRegister(word_offset, value & 0x0fffU);
    } else if (word_offset == 0x10U) {
        setRegister(word_offset, value & 0x0fffU);
        // RM0440 §35.3.2: changing the window value reloads the counter.
        if (state_ == State::running) reload();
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
    // RM0440 §35.3.5: any key other than 0x5555 re-locks PR/RLR/WINR.
    unlock_ = key == key_unlock ? UnlockState::key1_seen : UnlockState::locked;
    switch (key) {
    case key_unlock:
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
    // RM0440 §35.3.1: starting the watchdog loads the reset value 0xFFF, not
    // the programmed RLR. RLR only applies to later refresh operations.
    cancelTimeout();
    reload_epoch_ns_ = currentTime();
    reload_ticks_ = 0x1000U;
    traceEvent("watchdog_reload");
    if (eventLoop() == nullptr) return;
    static_cast<void>(timeout_event_.scheduleAfter(timeoutDuration(), [this]() {
        requestReset("timeout");
    }));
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
    // RM0440 §36.5.2: WDGTB[2:0] is CFR bits 13:11.
    const std::uint64_t prescaler = std::uint64_t{1}
        << ((registerValue(0x04) >> 11U) & 0x7U);
    return boundedDuration(
        4096.0L * static_cast<long double>(prescaler)
        * 1000000000.0L / static_cast<long double>(peripheral_clock_hz_)
    );
}

std::uint32_t WwdgPeripheral::counterValue() const noexcept {
    if (reload_counter_ > 0x7fU) return 0x7fU;
    // RM0440 §36.3.3: the 7-bit down-counter is free-running even while the
    // watchdog is disabled and wraps modulo 128.
    const sim::SimTimeNs period = tickPeriod();
    const sim::SimTimeNs now = currentTime();
    const sim::SimTimeNs elapsed = now > reload_epoch_ns_ ? now - reload_epoch_ns_ : 0U;
    const std::uint64_t decrements = elapsed / period;
    const std::uint64_t wrapped = decrements % 128U;
    return static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(reload_counter_) + 128U - wrapped) % 128U);
}

std::uint32_t WwdgPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == 0x00U) {
        // WDGA is set-only; T[6:0] exposes the live free-running counter.
        return (counterValue() & 0x7fU)
            | (state_ == State::running ? (1U << 7U) : 0U);
    }
    if (word_offset == 0x08U) {
        // EWIF is set when the free-running counter reaches 0x40, also when
        // the watchdog is disabled (RM0440 §36.5.3). When EWI is disabled the
        // crossing is evaluated lazily on the status read; with EWI enabled
        // armEvents() raises it at the exact 0x40 boundary.
        const bool ewi = (registerValue(0x04) & (1U << 9U)) != 0U;
        if (!ewi && (counterValue() & 0x7fU) <= 0x40U) {
            setRegister(0x08, registerValue(0x08) | 1U);
        }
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
        // W[6:0] bits 6:0, EWI bit 9, WDGTB[2:0] bits 13:11.
        setRegister(0x04, value & 0x3a7fU);
        armEvents();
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
    // RM0440 Figure 530: the down-counter starts at 0x40 and free-runs. The
    // CR reset image is 0x7F, so begin there and count down from reset.
    reload_counter_ = 0x7fU;
    reload_epoch_ns_ = currentTime();
    last_reset_counter_ = 0U;
    updateInterruptLevel();
    armEvents();
}

void WwdgPeripheral::applyControl(const std::uint32_t value) {
    const bool requested_enable = (value & (1U << 7U)) != 0U;
    const std::uint32_t requested = value & 0x7fU;
    // A write to WWDG_CR loads T[6:0]; WDGA is set-only once enabled.
    switch (state_) {
    case State::stopped:
        reload_counter_ = requested;
        reload_epoch_ns_ = currentTime();
        setRegister(0x00, requested);
        if (!requested_enable) {
            armEvents();
            return;
        }
        // RM0440 §36.3.2/§36.5.1: T6 must be 1 when enabling, otherwise the
        // counter is already in the reset window and the watchdog resets.
        if ((requested & 0x40U) == 0U) {
            requestReset("software");
            return;
        }
        state_ = State::running;
        setRegister(0x00, requested | (1U << 7U));
        reload();
        return;
    case State::running:
        if ((requested & 0x40U) == 0U) {
            // Clearing T6 generates a software reset (RM0440 §36.3.3 note).
            reload_counter_ = requested;
            reload_epoch_ns_ = currentTime();
            requestReset("software");
            return;
        }
        if (counterValue() > window()) {
            reload_counter_ = requested;
            setRegister(0x00, requested | (1U << 7U));
            requestReset("window");
            return;
        }
        // WDGA cannot be cleared by software; a CR write only refreshes T.
        reload_counter_ = requested;
        reload_epoch_ns_ = currentTime();
        setRegister(0x00, (requested & 0x7fU) | (1U << 7U));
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
    armEvents();
}

void WwdgPeripheral::armEvents() {
    cancelTimeout();
    if (state_ != State::running) {
        // The counter still free-runs while WDGA=0 (counterValue computes the
        // phase lazily), but a disabled watchdog must not enqueue perpetual
        // scheduler events. EWIF is exposed lazily on WWDG_SR reads.
        return;
    }
    const std::uint32_t live = counterValue() & 0x7fU;
    reload_counter_ = live;
    reload_epoch_ns_ = currentTime();
    if (eventLoop() == nullptr) return;
    const std::uint64_t prescaler =
        std::uint64_t{1} << ((registerValue(0x04) >> 11U) & 0x7U);
    const long double tick_ns =
        4096.0L * static_cast<long double>(prescaler) * 1000000000.0L
        / static_cast<long double>(peripheral_clock_hz_);

    // EWIF is set whenever the counter reaches 0x40, even if EWI=0 and even
    // while the watchdog is disabled (RM0440 §36.5.3). The flag itself is
    // exposed lazily on SR reads; only an enabled EWI needs a scheduled edge.
    if ((registerValue(0x04) & (1U << 9U)) != 0U) {
        if (live == 0x40U) {
            // The counter is already at the early-wakeup value; EWIF is set
            // immediately and the reset follows one tick later.
            raiseEarlyWakeup();
        } else {
            std::uint64_t early_steps = live > 0x40U ? live - 0x40U
                : 128U + static_cast<std::uint64_t>(live) - 0x40U;
            if (early_steps == 0U) early_steps = 1U;
            static_cast<void>(early_event_.scheduleAfter(
                boundedDuration(static_cast<long double>(early_steps) * tick_ns),
                [this]() { raiseEarlyWakeup(); }
            ));
        }
    }

    if (state_ != State::running) return;
    const std::uint64_t reset_steps = live > 0x3fU
        ? static_cast<std::uint64_t>(live) - 0x3fU : 1U;
    static_cast<void>(timeout_event_.scheduleAfter(
        boundedDuration(static_cast<long double>(reset_steps) * tick_ns),
        [this]() { requestReset("timeout"); }
    ));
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
    // A watchdog reset restores the WWDG control register and counter.
    setRegister(0x00, 0x7fU);
    reload_counter_ = 0x7fU;
    reload_epoch_ns_ = currentTime();
    updateInterruptLevel();
    if (reset_enabled_ && reset_callback_) reset_callback_();
    armEvents();
}

void WwdgPeripheral::raiseEarlyWakeup() {
    setRegister(0x08, registerValue(0x08) | 1U);
    traceEvent("watchdog_early_wakeup", {{"counter", std::to_string(counterValue())}});
    updateInterruptLevel();
    if (early_wakeup_callback_) early_wakeup_callback_(currentTime());
    if (state_ == State::stopped) {
        // Keep the free-running EWIF cadence while disabled.
        armEvents();
    }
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
