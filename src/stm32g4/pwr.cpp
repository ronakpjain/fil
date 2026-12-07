#include "fil/stm32g4/peripheral.hpp"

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

constexpr std::uint32_t cr1 = 0x00U;
constexpr std::uint32_t cr2 = 0x04U;
constexpr std::uint32_t cr3 = 0x08U;
constexpr std::uint32_t cr4 = 0x0cU;
constexpr std::uint32_t sr1 = 0x10U;
constexpr std::uint32_t sr2 = 0x14U;
constexpr std::uint32_t scr = 0x18U;
constexpr std::uint32_t cr5 = 0x80U;

constexpr std::uint32_t lpms_mask = 0x7U;
constexpr std::uint32_t vos_mask = 3U << 9U;
constexpr std::uint32_t vos_range1 = 1U << 9U;
constexpr std::uint32_t vos_range2 = 2U << 9U;
constexpr std::uint32_t lpr = 1U << 14U;

constexpr std::uint32_t ewup_mask = 0x1fU; ///< CR3.EWUP1..EWUP5.
constexpr std::uint32_t eiwul = 1U << 15U;
constexpr std::uint32_t wp_mask = 0x1fU; ///< CR4.WP1..WP5.

constexpr std::uint32_t wuf_pin_mask = 0x1fU; ///< SR1.WUF1..WUF5.
constexpr std::uint32_t wuf_internal = 1U << 15U;
constexpr std::uint32_t sbf = 1U << 8U;

constexpr std::uint32_t vosf = 1U << 10U;
constexpr std::uint32_t reglpf = 1U << 9U;
constexpr std::uint32_t reglps = 1U << 8U;
constexpr std::uint32_t flash_rdy = 1U << 7U;
constexpr std::uint32_t r1mode = 1U << 8U;

bool pinSource(const PwrPeripheral::WakeupSource source, std::uint32_t& pin) noexcept {
    using Source = PwrPeripheral::WakeupSource;
    switch (source) {
    case Source::wakeup_pin1: pin = 1U; return true;
    case Source::wakeup_pin2: pin = 2U; return true;
    case Source::wakeup_pin3: pin = 3U; return true;
    case Source::wakeup_pin4: pin = 4U; return true;
    case Source::wakeup_pin5: pin = 5U; return true;
    default: return false;
    }
}

const char* sourceName(const PwrPeripheral::WakeupSource source) noexcept {
    using Source = PwrPeripheral::WakeupSource;
    switch (source) {
    case Source::wakeup_pin1: return "wakeup_pin1";
    case Source::wakeup_pin2: return "wakeup_pin2";
    case Source::wakeup_pin3: return "wakeup_pin3";
    case Source::wakeup_pin4: return "wakeup_pin4";
    case Source::wakeup_pin5: return "wakeup_pin5";
    case Source::rtc: return "rtc";
    case Source::usart: return "usart";
    case Source::exti: return "exti";
    case Source::internal: return "internal";
    }
    return "unknown";
}

const char* modeName(const PwrPeripheral::LowPowerMode mode) noexcept {
    using Mode = PwrPeripheral::LowPowerMode;
    switch (mode) {
    case Mode::stop0: return "stop0";
    case Mode::stop1: return "stop1";
    case Mode::standby: return "standby";
    case Mode::shutdown: return "shutdown";
    }
    return "unknown";
}

} // namespace

PwrPeripheral::PwrPeripheral(
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral("PWR", 0x84, event_loop, trace),
    scaling_event_(event_loop),
    regulator_event_(event_loop) {
    // STM32G4 resets in voltage-scaling range 1, which is required for flash
    // programming at the firmware's configured clock rate.
    setResetValue(cr1, vos_range1);
    // CR3.EIWUL is set after reset.
    setResetValue(cr3, eiwul);
    // CR5 at offset 0x80 resets to Range 1 normal mode. Firmware clears
    // R1MODE to enable boost before selecting a clock above 150 MHz.
    setResetValue(cr5, r1mode);
    detail::setOperatingVoltage(false, true);
    reset();
}

PwrPeripheral::LowPowerMode PwrPeripheral::configuredLowPowerMode() const noexcept {
    switch (registerValue(cr1) & lpms_mask) {
    case 0U: return LowPowerMode::stop0;
    case 1U: return LowPowerMode::stop1;
    case 3U: return LowPowerMode::standby;
    case 2U: return LowPowerMode::stop0; // Reserved encoding; rejected on entry.
    default: return LowPowerMode::shutdown;
    }
}

std::uint32_t PwrPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == scr) return 0U;
    return registerValue(word_offset);
}

void PwrPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == cr1) {
        // VOS accepts only Range 1 (01) and Range 2 (10); the other encodings
        // are forbidden and leave the programmed range unchanged.
        const std::uint32_t requested_vos = value & vos_mask;
        const std::uint32_t next_vos = (requested_vos == vos_range1 || requested_vos == vos_range2)
            ? requested_vos : (previous & vos_mask);
        const std::uint32_t next = (value & ~vos_mask) | next_vos;
        setRegister(cr1, next);

        detail::setOperatingVoltage(
            (next & vos_mask) == vos_range2,
            (registerValue(cr5) & r1mode) != 0U);
        if (detail::operatingProcClockHz() > detail::operatingLimitHz()) {
            traceEvent("clock_diagnostic", {
                {"offset", "0"},
                {"value", std::to_string(next)},
                {"reason", "SYSCLK exceeds the selected PWR voltage-range limit"},
            });
        }

        if ((next & vos_mask) != (previous & vos_mask)) beginVoltageScaling();

        if ((next & lpr) != 0U) {
            scaling_event_.cancel();
            regulator_event_.cancel();
            setRegulatorState(RegulatorState::low_power);
        } else if ((previous & lpr) != 0U) {
            regulator_event_.cancel();
            setRegulatorState(RegulatorState::low_power_wakeup);
            if (eventLoop() == nullptr || regulator_wakeup_delay_ns_ == 0U) {
                setRegulatorState(RegulatorState::ready);
            } else {
                static_cast<void>(regulator_event_.scheduleAfter(
                    regulator_wakeup_delay_ns_,
                    [this]() { setRegulatorState(RegulatorState::ready); }
                ));
            }
        }
        return;
    }

    if (word_offset == sr1 || word_offset == sr2) {
        // Status registers are read-only.
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset == scr) {
        // RM0440 §6.4.7: CWUF1..CWUF5 (bits 4:0) and CSBF (bit 8); there is no
        // CWUFI bit. WUFI drops only when all internal sources clear.
        const std::uint32_t clear = (value & (wuf_pin_mask | sbf));
        setRegister(sr1, registerValue(sr1) & ~clear);
        setResetValue(sr1, registerValue(sr1) & sbf);
        setRegister(scr, 0U);
        return;
    }
    if (word_offset == cr4) {
        const std::uint32_t next = value & (wp_mask | (3U << 8U));
        setRegister(cr4, next);
        // RM0440 §6.4.4: CR4 is not reset by PWRRST (nor on Standby exit).
        setResetValue(cr4, next);
        return;
    }
    if (word_offset == cr3) {
        const std::uint32_t next =
            value & (ewup_mask | eiwul | (0xfU << 8U) | (3U << 13U));
        setRegister(cr3, next);
        // RM0440 §6.4.3: CR3 is not reset by PWRRST (nor on Standby exit).
        setResetValue(cr3, next);
        return;
    }
    if (word_offset == cr5) {
        // RM0440 §6.4.22: PWR_CR5 is reset only by a power-on reset.
        const std::uint32_t next = value & r1mode;
        setRegister(cr5, next);
        setResetValue(cr5, next);
        detail::setOperatingVoltage(
            (registerValue(cr1) & vos_mask) == vos_range2,
            (next & r1mode) != 0U);
        if (detail::operatingProcClockHz() > detail::operatingLimitHz()) {
            traceEvent("clock_diagnostic", {
                {"offset", "128"},
                {"value", std::to_string(next)},
                {"reason", "R1MODE limits SYSCLK below the current frequency"},
            });
        }
        return;
    }
    // CR2 is permissive storage; generic register merge already ran.
    static_cast<void>(write_mask);
}

void PwrPeripheral::beginVoltageScaling() {
    scaling_event_.cancel();
    setRegulatorState(RegulatorState::scaling);
    traceEvent("power_voltage_scaling");
    if (eventLoop() == nullptr || voltage_scaling_delay_ns_ == 0U) {
        setRegulatorState(RegulatorState::ready);
        return;
    }
    static_cast<void>(scaling_event_.scheduleAfter(voltage_scaling_delay_ns_, [this]() {
        setRegulatorState(RegulatorState::ready);
    }));
}

void PwrPeripheral::setRegulatorState(const RegulatorState state) {
    regulator_state_ = state;
    std::uint32_t status = registerValue(sr2) & ~(vosf | reglpf | reglps | flash_rdy);
    // RM0440 §6.4.6: FLASH_RDY reads 1 whenever the flash is not in
    // power-down (the model never powers it down); REGLPS reports the
    // low-power regulator ready after POR or Standby.
    status |= flash_rdy;
    switch (state) {
    case RegulatorState::ready:
        status |= reglps;
        break;
    case RegulatorState::scaling:
        status |= vosf | reglps;
        break;
    case RegulatorState::low_power:
    case RegulatorState::low_power_wakeup:
        status |= reglpf | reglps;
        break;
    }
    setRegister(sr2, status);
}

bool PwrPeripheral::wakeupPinEnabled(const std::uint32_t pin) const noexcept {
    if (pin == 0U || pin > 5U) return false;
    return (registerValue(cr3) & (1U << (pin - 1U))) != 0U;
}

bool PwrPeripheral::wakeupPinActive(const std::uint32_t pin, const bool high) const noexcept {
    if (pin == 0U || pin > 5U) return false;
    const bool falling = (registerValue(cr4) & (1U << (pin - 1U))) != 0U;
    return falling ? !high : high;
}

bool PwrPeripheral::enterLowPower() {
    if (low_power_) return false;
    // RM0440 §6.4.1: LPMS=010 is reserved; do not silently enter Shutdown.
    if ((registerValue(cr1) & lpms_mask) == 2U) {
        traceEvent("power_mode_rejected", {{"mode", "reserved_lpms_010"}});
        return false;
    }
    low_power_mode_ = configuredLowPowerMode();
    low_power_ = true;
    if (low_power_mode_ == LowPowerMode::standby) {
        setRegister(sr1, registerValue(sr1) | sbf);
        // SBF survives every system reset until CSBF or a power-on reset.
        setResetValue(sr1, registerValue(sr1) & sbf);
    }
    traceEvent("power_mode_enter", {{"mode", modeName(low_power_mode_)}});
    if (power_mode_callback_) power_mode_callback_(low_power_mode_, true);
    return true;
}

bool PwrPeripheral::wake(const WakeupSource source) {
    std::uint32_t pin = 0U;
    const bool is_pin = pinSource(source, pin);
    if (is_pin) {
        if (!wakeupPinEnabled(pin)) return false;
    } else if (!is_pin && (registerValue(cr3) & eiwul) == 0U) {
        return false;
    }

    const std::uint32_t flag = is_pin ? (1U << (pin - 1U)) : wuf_internal;
    setRegister(sr1, registerValue(sr1) | flag);
    if (!low_power_) return false;

    const LowPowerMode mode = low_power_mode_;
    if (mode == LowPowerMode::standby) {
        setRegister(sr1, registerValue(sr1) | sbf);
        setResetValue(sr1, registerValue(sr1) & sbf);
        // RM0440 §6.4.1/§6.4.2: CR1 and CR2 are reset when exiting Standby.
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
    if (pin == 0U || pin > 5U) return false;
    const std::size_t index = pin - 1U;
    if (wakeup_pin_levels_[index] == high) return false;
    wakeup_pin_levels_[index] = high;
    if (!wakeupPinEnabled(pin) || !wakeupPinActive(pin, high)) return false;
    using Source = WakeupSource;
    constexpr Source sources[5]{
        Source::wakeup_pin1, Source::wakeup_pin2, Source::wakeup_pin3,
        Source::wakeup_pin4, Source::wakeup_pin5,
    };
    return wake(sources[index]);
}

bool PwrPeripheral::setInternalWakeup(const bool asserted) {
    if (internal_wakeup_ == asserted) return false;
    internal_wakeup_ = asserted;
    if (!asserted) {
        // WUFI drops once every internal wakeup source is cleared.
        setRegister(sr1, registerValue(sr1) & ~wuf_internal);
        return false;
    }
    return wake(WakeupSource::internal);
}

bool PwrPeripheral::standbyFlag() const noexcept {
    return (registerValue(sr1) & sbf) != 0U;
}

std::uint32_t PwrPeripheral::wakeupFlags() const noexcept {
    return registerValue(sr1) & (wuf_pin_mask | wuf_internal);
}

void PwrPeripheral::updateWakeInterruptLevel() {
    // PWR wakeup lines are routed through EXTI on STM32G4; the PWR register
    // model has no interrupt line of its own.
}

void PwrPeripheral::onReset() {
    scaling_event_.cancel();
    regulator_event_.cancel();
    regulator_state_ = RegulatorState::ready;
    low_power_ = false;
    low_power_mode_ = LowPowerMode::stop0;
    wakeup_pin_levels_.fill(false);
    internal_wakeup_ = false;
    // SBF is preserved through system resets via its reset-value image (see
    // enterLowPower/wake). WUF flags are cleared by the generic reset.
    detail::setOperatingVoltage(false, (registerValue(cr5) & r1mode) != 0U);
    setRegulatorState(RegulatorState::ready);
}

} // namespace fil::stm32g4
