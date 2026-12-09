#include "fil/stm32g4/peripheral.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <utility>

namespace fil::stm32g4 {

namespace detail {
// Defined in rcc.cpp; the public header carries no PWR/RCC cross-reference.
void setOperatingVoltage(bool range2, bool range1_normal) noexcept;
std::uint64_t operatingProcClockHz() noexcept;
std::uint64_t operatingLimitHz() noexcept;
} // namespace detail

namespace {

constexpr std::uint32_t cr1 = 0x00U, cr2 = 0x04U, cr3 = 0x08U, cr4 = 0x0cU;
constexpr std::uint32_t sr1 = 0x10U, sr2 = 0x14U, scr = 0x18U, cr5 = 0x80U;
constexpr std::uint32_t lpms_mask = 0x7U, vos_mask = 3U << 9U, vos_range1 = 1U << 9U, vos_range2 = 2U << 9U;
constexpr std::uint32_t lpr = 1U << 14U, ewup_mask = 0x1fU, eiwul = 1U << 15U, wp_mask = 0x1fU;
constexpr std::uint32_t wuf_pin_mask = 0x1fU, wuf_internal = 1U << 15U, sbf = 1U << 8U;
constexpr std::uint32_t vosf = 1U << 10U, reglpf = 1U << 9U, reglps = 1U << 8U, flash_rdy = 1U << 7U;
constexpr std::uint32_t r1mode = 1U << 8U;

static_assert(static_cast<std::size_t>(PwrPeripheral::WakeupSource::wakeup_pin1) == 0U &&
              static_cast<std::size_t>(PwrPeripheral::WakeupSource::wakeup_pin5) == 4U &&
              static_cast<std::size_t>(PwrPeripheral::WakeupSource::internal) == 8U);

const char* sourceName(const PwrPeripheral::WakeupSource source) noexcept {
    constexpr std::array<const char*, 9> names{
        "wakeup_pin1", "wakeup_pin2", "wakeup_pin3", "wakeup_pin4", "wakeup_pin5",
        "rtc", "usart", "exti", "internal",
    };
    const auto i = static_cast<std::size_t>(source);
    return i < names.size() ? names[i] : "unknown";
}

const char* modeName(const PwrPeripheral::LowPowerMode mode) noexcept {
    constexpr std::array<const char*, 4> names{"stop0", "stop1", "standby", "shutdown"};
    const auto i = static_cast<std::size_t>(mode);
    return i < names.size() ? names[i] : "unknown";
}

template <typename Fn>
void scheduleOrImmediate(sim::EventLoop* const loop, sim::ScheduledEvent& event,
                         const sim::SimTimeNs delay_ns, Fn&& action) {
    if (loop == nullptr || delay_ns == 0U) action();
    else static_cast<void>(event.scheduleAfter(delay_ns, std::forward<Fn>(action)));
}

} // namespace

PwrPeripheral::PwrPeripheral(sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral("PWR", 0x84U, event_loop, trace),
      scaling_event_(event_loop), regulator_event_(event_loop) {
    // Reset in Range 1 normal mode (CR1.VOS=01, CR5.R1MODE=1) with CR3.EIWUL set.
    setResetValue(cr1, vos_range1);
    setResetValue(cr3, eiwul);
    setResetValue(cr5, r1mode);
    detail::setOperatingVoltage(false, true);
    reset();
}

PwrPeripheral::LowPowerMode PwrPeripheral::configuredLowPowerMode() const noexcept {
    constexpr std::array modes{
        LowPowerMode::stop0, LowPowerMode::stop1, LowPowerMode::stop0, LowPowerMode::standby,
    };
    const std::uint32_t lpms = registerValue(cr1) & lpms_mask;
    return lpms < modes.size() ? modes[lpms] : LowPowerMode::shutdown;
}

std::uint32_t PwrPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    return word_offset == scr ? 0U : registerValue(word_offset);
}

void PwrPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                  const std::uint32_t value, std::uint32_t, const mem::AccessContext&) {
    const auto applyVoltage = [&](const char* off, const std::uint32_t reg_val, const char* reason) {
        detail::setOperatingVoltage((registerValue(cr1) & vos_mask) == vos_range2,
                                    (registerValue(cr5) & r1mode) != 0U);
        if (detail::operatingProcClockHz() > detail::operatingLimitHz()) {
            traceEvent("clock_diagnostic", {{"offset", off}, {"value", std::to_string(reg_val)}, {"reason", reason}});
        }
    };
    const auto writePersistent = [&](const std::uint32_t off, const std::uint32_t masked) {
        setRegister(off, masked);
        setResetValue(off, masked);
    };

    switch (word_offset) {
    case cr1: {
        const std::uint32_t req = value & vos_mask;
        const std::uint32_t next = (value & ~vos_mask) |
            ((req == vos_range1 || req == vos_range2) ? req : (previous & vos_mask));
        setRegister(cr1, next);
        applyVoltage("0", next, "SYSCLK exceeds the selected PWR voltage-range limit");
        if ((next & vos_mask) != (previous & vos_mask)) beginVoltageScaling();
        if ((next & lpr) != 0U) {
            scaling_event_.cancel();
            regulator_event_.cancel();
            setRegulatorState(RegulatorState::low_power);
        } else if ((previous & lpr) != 0U) {
            regulator_event_.cancel();
            setRegulatorState(RegulatorState::low_power_wakeup);
            scheduleOrImmediate(eventLoop(), regulator_event_, regulator_wakeup_delay_ns_,
                                [this] { setRegulatorState(RegulatorState::ready); });
        }
        return;
    }
    case sr1: case sr2: setRegister(word_offset, previous); return;
    case scr:
        setRegister(sr1, registerValue(sr1) & ~(value & (wuf_pin_mask | sbf)));
        setResetValue(sr1, registerValue(sr1) & sbf);
        setRegister(scr, 0U);
        return;
    case cr3: writePersistent(cr3, value & (ewup_mask | eiwul | (0xfU << 8U) | (3U << 13U))); return;
    case cr4: writePersistent(cr4, value & (wp_mask | (3U << 8U))); return;
    case cr5:
        writePersistent(cr5, value & r1mode);
        applyVoltage("128", value & r1mode, "R1MODE limits SYSCLK below the current frequency");
        return;
    default: return;
    }
}

void PwrPeripheral::beginVoltageScaling() {
    scaling_event_.cancel();
    setRegulatorState(RegulatorState::scaling);
    traceEvent("power_voltage_scaling");
    scheduleOrImmediate(eventLoop(), scaling_event_, voltage_scaling_delay_ns_,
                        [this] { setRegulatorState(RegulatorState::ready); });
}

void PwrPeripheral::setRegulatorState(const RegulatorState state) {
    regulator_state_ = state;
    std::uint32_t status = (registerValue(sr2) & ~(vosf | reglpf | reglps | flash_rdy)) | flash_rdy | reglps;
    if (state == RegulatorState::scaling) status |= vosf;
    else if (state != RegulatorState::ready) status |= reglpf;
    setRegister(sr2, status);
}

bool PwrPeripheral::wakeupPinEnabled(const std::uint32_t pin) const noexcept {
    return pin >= 1U && pin <= 5U && (registerValue(cr3) & (1U << (pin - 1U))) != 0U;
}
bool PwrPeripheral::wakeupPinActive(const std::uint32_t pin, const bool high) const noexcept {
    if (pin == 0U || pin > 5U) return false;
    return ((registerValue(cr4) & (1U << (pin - 1U))) != 0U) ? !high : high;
}
bool PwrPeripheral::standbyFlag() const noexcept { return (registerValue(sr1) & sbf) != 0U; }
std::uint32_t PwrPeripheral::wakeupFlags() const noexcept { return registerValue(sr1) & (wuf_pin_mask | wuf_internal); }
void PwrPeripheral::updateWakeInterruptLevel() {}

bool PwrPeripheral::enterLowPower() {
    if (low_power_) return false;
    if ((registerValue(cr1) & lpms_mask) == 2U) {
        traceEvent("power_mode_rejected", {{"mode", "reserved_lpms_010"}});
        return false;
    }
    low_power_mode_ = configuredLowPowerMode();
    low_power_ = true;
    if (low_power_mode_ == LowPowerMode::standby) {
        setRegister(sr1, registerValue(sr1) | sbf);
        setResetValue(sr1, registerValue(sr1) & sbf);
    }
    traceEvent("power_mode_enter", {{"mode", modeName(low_power_mode_)}});
    if (power_mode_callback_) power_mode_callback_(low_power_mode_, true);
    return true;
}

bool PwrPeripheral::wake(const WakeupSource source) {
    const auto index = static_cast<std::size_t>(source);
    const bool is_pin = index < 5U;
    if (is_pin ? !wakeupPinEnabled(static_cast<std::uint32_t>(index + 1U))
               : (registerValue(cr3) & eiwul) == 0U) return false;
    setRegister(sr1, registerValue(sr1) | (is_pin ? (1U << index) : wuf_internal));
    if (!low_power_) return false;

    const LowPowerMode mode = low_power_mode_;
    if (mode == LowPowerMode::standby) {
        setRegister(sr1, registerValue(sr1) | sbf);
        setResetValue(sr1, registerValue(sr1) & sbf);
        setRegister(cr1, vos_range1);
        setRegister(cr2, 0U);
        detail::setOperatingVoltage(false, (registerValue(cr5) & r1mode) != 0U);
    }
    low_power_ = false;
    setRegulatorState(RegulatorState::ready);
    traceEvent("power_wakeup", {{"source", sourceName(source)}, {"mode", modeName(mode)}});
    if (wakeup_callback_) wakeup_callback_(source, currentTime());
    if (power_mode_callback_) power_mode_callback_(mode, false);
    return true;
}

bool PwrPeripheral::setWakeupPinLevel(const std::uint32_t pin, const bool high) {
    if (pin == 0U || pin > 5U || wakeup_pin_levels_[pin - 1U] == high) return false;
    wakeup_pin_levels_[pin - 1U] = high;
    return wakeupPinEnabled(pin) && wakeupPinActive(pin, high)
        && wake(static_cast<WakeupSource>(pin - 1U));
}

bool PwrPeripheral::setInternalWakeup(const bool asserted) {
    if (internal_wakeup_ == asserted) return false;
    internal_wakeup_ = asserted;
    if (!asserted) { setRegister(sr1, registerValue(sr1) & ~wuf_internal); return false; }
    return wake(WakeupSource::internal);
}

void PwrPeripheral::onReset() {
    scaling_event_.cancel();
    regulator_event_.cancel();
    regulator_state_ = RegulatorState::ready;
    low_power_ = false;
    low_power_mode_ = LowPowerMode::stop0;
    wakeup_pin_levels_.fill(false);
    internal_wakeup_ = false;
    detail::setOperatingVoltage(false, (registerValue(cr5) & r1mode) != 0U);
    setRegulatorState(RegulatorState::ready);
}

} // namespace fil::stm32g4
