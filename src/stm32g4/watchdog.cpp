#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace fil::stm32g4 {
namespace {

constexpr std::uint16_t key_unlock = 0x5555U, key_start = 0xccccU, key_reload = 0xaaaaU;

sim::SimTimeNs boundedDuration(const long double duration) noexcept {
    constexpr auto max_ns = std::numeric_limits<sim::SimTimeNs>::max();
    if (duration >= static_cast<long double>(max_ns)) return max_ns;
    return std::max<sim::SimTimeNs>(static_cast<sim::SimTimeNs>(std::ceil(duration)), 1U);
}

const char* resetEventName(const char* const reason) noexcept {
    return (reason != nullptr && reason[0] == 'w') ? "watchdog_window_reset" : "watchdog_timeout";
}

long double wwdgTickNs(const std::uint32_t cfr, const std::uint64_t clock_hz) noexcept {
    const std::uint64_t prescaler = std::uint64_t{1} << ((cfr >> 11U) & 0x7U);
    return 4096.0L * static_cast<long double>(prescaler) * 1e9L / static_cast<long double>(clock_hz);
}

template <typename Fn>
void armTimer(sim::EventLoop* const loop, sim::ScheduledEvent& event,
              const sim::SimTimeNs delay, Fn&& callback) {
    if (loop != nullptr) static_cast<void>(event.scheduleAfter(delay, callback));
}

} // namespace

IwdgPeripheral::IwdgPeripheral(const bool reset_enabled, sim::EventLoop* const event_loop,
                               sim::TraceRecorder* const trace)
    : RegisterPeripheral("IWDG", 0x14, event_loop, trace),
      reset_enabled_(reset_enabled), timeout_event_(event_loop) {
    setResetValue(0x04, 0U);
    setResetValue(0x08, 0x0fffU);
    setResetValue(0x0c, 0U);
    setResetValue(0x10, 0x0fffU);
    reset();
}

void IwdgPeripheral::setResetEnabled(const bool enabled) { reset_enabled_ = enabled; }
std::uint32_t IwdgPeripheral::reloadTicks() const noexcept { return (registerValue(0x08) & 0x0fffU) + 1U; }

sim::SimTimeNs IwdgPeripheral::timeoutDuration() const noexcept {
    const std::uint64_t prescaler = std::uint64_t{4} << std::min(registerValue(0x04) & 0x7U, 6U);
    const std::uint32_t ticks = reload_ticks_ != 0U ? reload_ticks_ : reloadTicks();
    return boundedDuration(
        static_cast<long double>(ticks) * static_cast<long double>(prescaler) * 1e9L / 32000.0L);
}

std::uint32_t IwdgPeripheral::counterValue() const noexcept {
    if (state_ != State::running) return 0U;
    const sim::SimTimeNs duration = timeoutDuration();
    const sim::SimTimeNs now = currentTime();
    const sim::SimTimeNs elapsed = now > reload_epoch_ns_ ? now - reload_epoch_ns_ : 0U;
    if (elapsed >= duration) return 0U;
    const std::uint64_t ticks = reload_ticks_ != 0U ? reload_ticks_ : reloadTicks();
    const std::uint64_t scaled = ((duration - elapsed) * ticks + duration - 1U) / duration;
    return scaled == 0U ? 0U : static_cast<std::uint32_t>(scaled - 1U);
}

std::uint32_t IwdgPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    return (word_offset == 0x00U || word_offset == 0x0cU) ? 0U : registerValue(word_offset);
}

void IwdgPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                   const std::uint32_t value, std::uint32_t, const mem::AccessContext&) {
    if (word_offset == 0x00U) { applyKey(static_cast<std::uint16_t>(value)); setRegister(0x00, 0U); return; }
    if (word_offset == 0x0cU) { setRegister(word_offset, previous); return; }
    if (word_offset != 0x04U && word_offset != 0x08U && word_offset != 0x10U) return;
    if (unlock_ == UnlockState::locked) { setRegister(word_offset, previous); return; }
    setRegister(word_offset, value & (word_offset == 0x04U ? 0x7U : 0x0fffU));
    if (word_offset == 0x10U && state_ == State::running) reload(); // RM0440 §35.3.2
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
    if (key == key_start) enterRunning();
    else if (key == key_reload) reloadIfRunning();
}

void IwdgPeripheral::enterRunning() {
    state_ = State::running;
    cancelTimeout();
    reload_epoch_ns_ = currentTime();
    reload_ticks_ = 0x1000U; // RM0440 §35.3.1: start loads 0xFFF, not programmed RLR.
    traceEvent("watchdog_reload");
    armTimer(eventLoop(), timeout_event_, timeoutDuration(), [this] { requestReset("timeout"); });
}

void IwdgPeripheral::reloadIfRunning() {
    if (state_ != State::running) return;
    if (counterValue() > window()) { requestReset("window"); return; }
    reload();
}

void IwdgPeripheral::reload() {
    cancelTimeout();
    traceEvent("watchdog_reload");
    if (state_ != State::running) return;
    reload_epoch_ns_ = currentTime();
    reload_ticks_ = reloadTicks();
    armTimer(eventLoop(), timeout_event_, timeoutDuration(), [this] { requestReset("timeout"); });
}

void IwdgPeripheral::requestReset(const char* const reason) {
    last_reset_counter_ = counterValue();
    traceEvent(resetEventName(reason), {{"counter", std::to_string(last_reset_counter_)}});
    cancelTimeout();
    state_ = State::stopped;
    unlock_ = UnlockState::locked;
    if (reset_enabled_ && reset_callback_) reset_callback_();
}

WwdgPeripheral::WwdgPeripheral(const bool reset_enabled, const std::uint64_t peripheral_clock_hz,
                               sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral("WWDG", 0x0c, event_loop, trace),
      reset_enabled_(reset_enabled),
      peripheral_clock_hz_(peripheral_clock_hz == 0U ? 1U : peripheral_clock_hz),
      timeout_event_(event_loop), early_event_(event_loop) {
    setResetValue(0x00, 0x7fU);
    setResetValue(0x04, 0x7fU);
    setResetValue(0x08, 0U);
    reset();
}

void WwdgPeripheral::setResetEnabled(const bool enabled) { reset_enabled_ = enabled; armEvents(); }
sim::SimTimeNs WwdgPeripheral::tickPeriod() const noexcept {
    return boundedDuration(wwdgTickNs(registerValue(0x04), peripheral_clock_hz_));
}

std::uint32_t WwdgPeripheral::counterValue() const noexcept {
    if (reload_counter_ > 0x7fU) return 0x7fU;
    const sim::SimTimeNs now = currentTime();
    const sim::SimTimeNs elapsed = now > reload_epoch_ns_ ? now - reload_epoch_ns_ : 0U;
    const std::uint64_t wrapped = (elapsed / tickPeriod()) % 128U;
    return static_cast<std::uint32_t>((static_cast<std::uint64_t>(reload_counter_) + 128U - wrapped) % 128U);
}

std::uint32_t WwdgPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    if (word_offset == 0x00U) return (counterValue() & 0x7fU) | (state_ == State::running ? 0x80U : 0U);
    if (word_offset == 0x08U) {
        if ((registerValue(0x04) & (1U << 9U)) == 0U && (counterValue() & 0x7fU) <= 0x40U) {
            setRegister(0x08, registerValue(0x08) | 1U);
        }
        return registerValue(0x08) & 1U;
    }
    return registerValue(word_offset);
}

void WwdgPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                   const std::uint32_t value, std::uint32_t, const mem::AccessContext&) {
    if (word_offset == 0x00U) { applyControl(value); return; }
    if (word_offset == 0x04U) { setRegister(0x04, value & 0x3a7fU); armEvents(); }
    else if (word_offset == 0x08U) { setRegister(0x08, previous & value & 1U); }
    else { return; }
    updateInterruptLevel();
}

void WwdgPeripheral::onReset() {
    state_ = State::stopped;
    cancelTimeout();
    reload_counter_ = 0x7fU;
    reload_epoch_ns_ = currentTime();
    last_reset_counter_ = 0U;
    updateInterruptLevel();
    armEvents();
}

void WwdgPeripheral::applyControl(const std::uint32_t value) {
    const std::uint32_t req = value & 0x7fU;
    const bool t6 = (req & 0x40U) != 0U;
    if (state_ == State::stopped) {
        reload_counter_ = req;
        reload_epoch_ns_ = currentTime();
        setRegister(0x00, req);
        if ((value & 0x80U) == 0U) { armEvents(); return; }
        if (!t6) { requestReset("software"); return; }
        state_ = State::running;
    } else {
        const bool early = t6 && counterValue() > window();
        reload_counter_ = req;
        if (!t6) { reload_epoch_ns_ = currentTime(); requestReset("software"); return; }
        if (early) { setRegister(0x00, req | 0x80U); requestReset("window"); return; }
        reload_epoch_ns_ = currentTime();
    }
    setRegister(0x00, req | 0x80U);
    reload();
}

void WwdgPeripheral::reload() {
    cancelTimeout();
    traceEvent("watchdog_reload");
    if (state_ != State::running) return;
    reload_epoch_ns_ = currentTime();
    armEvents();
}

void WwdgPeripheral::armEvents() {
    cancelTimeout();
    if (state_ != State::running) return;
    const std::uint32_t live = counterValue() & 0x7fU;
    reload_counter_ = live;
    reload_epoch_ns_ = currentTime();
    if (eventLoop() == nullptr) return;
    const long double tick_ns = wwdgTickNs(registerValue(0x04), peripheral_clock_hz_);
    if ((registerValue(0x04) & (1U << 9U)) != 0U) {
        if (live == 0x40U) raiseEarlyWakeup();
        else armTimer(eventLoop(), early_event_,
                      boundedDuration(static_cast<long double>((live + 64U) & 0x7fU) * tick_ns),
                      [this] { raiseEarlyWakeup(); });
    }
    if (state_ != State::running) return;
    const std::uint32_t reset_steps = live > 0x3fU ? (live - 0x3fU) : 1U;
    armTimer(eventLoop(), timeout_event_,
             boundedDuration(static_cast<long double>(reset_steps) * tick_ns),
             [this] { requestReset("timeout"); });
}

void WwdgPeripheral::requestReset(const char* const reason) {
    last_reset_counter_ = counterValue();
    traceEvent(resetEventName(reason), {{"counter", std::to_string(last_reset_counter_)}});
    cancelTimeout();
    state_ = State::stopped;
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
    if (state_ == State::stopped) armEvents();
}

void WwdgPeripheral::updateInterruptLevel() {
    setInterruptLevel(0U, (registerValue(0x04) & (1U << 9U)) != 0U && (registerValue(0x08) & 1U) != 0U);
}
void WwdgPeripheral::cancelTimeout() noexcept { timeout_event_.cancel(); early_event_.cancel(); }

} // namespace fil::stm32g4
