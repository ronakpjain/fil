#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fil::stm32g4 {

/**
 * @brief Process-wide operating point shared by RCC, PWR and FLASH.
 *
 * RM0440 couples the maximum SYSCLK and the minimum flash wait states to the
 * PWR voltage range and R1MODE selection. The three peripherals are separate
 * MmioDevices with no cross-reference in the public header, so the operating
 * point is exchanged through this internal interface. A new RCC/PWR instance
 * restores its own defaults, which keeps standalone unit tests independent.
 */
namespace detail {

struct OperatingLimits {
    std::uint64_t sysclk_hz{16'000'000U};
    std::uint64_t hclk_hz{16'000'000U};
    bool range2{false};
    bool range1_normal{true};
};

OperatingLimits& operatingLimits() noexcept {
    static OperatingLimits limits;
    return limits;
}

std::uint64_t operatingLimitHz() noexcept {
    const OperatingLimits& limits = operatingLimits();
    if (limits.range2) return 26'000'000U;
    return limits.range1_normal ? 150'000'000U : 170'000'000U;
}

void setOperatingSystemClock(const std::uint64_t hz) noexcept {
    operatingLimits().sysclk_hz = hz;
}

void setOperatingHclk(const std::uint64_t hz) noexcept {
    operatingLimits().hclk_hz = hz;
}

void setOperatingVoltage(const bool range2, const bool range1_normal) noexcept {
    operatingLimits().range2 = range2;
    operatingLimits().range1_normal = range1_normal;
}

void resetOperatingVoltage() noexcept {
    setOperatingVoltage(false, true);
}

bool operatingRange2() noexcept { return operatingLimits().range2; }
bool operatingRange1Normal() noexcept { return operatingLimits().range1_normal; }
std::uint64_t operatingProcClockHz() noexcept { return operatingLimits().sysclk_hz; }
std::uint64_t operatingHclkHz() noexcept { return operatingLimits().hclk_hz; }

} // namespace detail

namespace {

constexpr std::uint32_t cr = 0x00;
constexpr std::uint32_t cfgr = 0x08;
constexpr std::uint32_t pllcfgr = 0x0c;
constexpr std::uint32_t cifr = 0x1c;
constexpr std::uint32_t cicr = 0x20;
constexpr std::uint32_t ahb1rstr = 0x28;
constexpr std::uint32_t ahb2rstr = 0x2c;
constexpr std::uint32_t ahb3rstr = 0x30;
constexpr std::uint32_t apb1rstr1 = 0x38;
constexpr std::uint32_t apb1rstr2 = 0x3c;
constexpr std::uint32_t apb2rstr = 0x40;
constexpr std::uint32_t ahb1enr = 0x48;
constexpr std::uint32_t ahb2enr = 0x4c;
constexpr std::uint32_t ahb3enr = 0x50;
constexpr std::uint32_t apb1enr1 = 0x58;
constexpr std::uint32_t apb1enr2 = 0x5c;
constexpr std::uint32_t apb2enr = 0x60;
constexpr std::uint32_t ccipr = 0x88;
constexpr std::uint32_t bdcr = 0x90;
constexpr std::uint32_t csr = 0x94;
constexpr std::uint32_t crrcr = 0x98;

constexpr std::uint32_t msion = 1U << 0U;
constexpr std::uint32_t msirdy = 1U << 1U;
constexpr std::uint32_t hsion = 1U << 8U;
constexpr std::uint32_t hsirdy = 1U << 10U;
constexpr std::uint32_t hseon = 1U << 16U;
constexpr std::uint32_t hserdy = 1U << 17U;
constexpr std::uint32_t csson = 1U << 19U;
constexpr std::uint32_t pllon = 1U << 24U;
constexpr std::uint32_t pllrdy = 1U << 25U;

constexpr std::uint32_t cssf = 1U << 8U;
constexpr std::uint32_t reset_cause_mask = 0xfe000000U; // OBLRSTF..LPWRRSTF.
constexpr std::uint32_t rmvf = 1U << 23U;
constexpr std::uint32_t iwdgrstf = 1U << 29U;
constexpr std::uint32_t wwdgrstf = 1U << 30U;
constexpr std::uint32_t pinrstf = 1U << 26U;
constexpr std::uint32_t borrstf = 1U << 27U;
constexpr std::uint32_t sftrstf = 1U << 28U;
constexpr std::uint32_t lpwrrstf = 1U << 31U;
constexpr std::uint32_t oblrstf = 1U << 25U;

constexpr std::uint64_t hsi_hz = 16'000'000U;
constexpr std::uint64_t lsi_hz = 32'000U;
constexpr std::uint64_t lse_hz = 32'768U;
constexpr std::uint64_t hsi48_hz = 48'000'000U;

enum NodeIndex : std::size_t {
    node_hsi,
    node_hse,
    node_lsi,
    node_lse,
    node_hsi48,
    node_pll,
    node_sysclk,
    node_ahb,
    node_apb1,
    node_apb2,
    node_adc12,
    node_adc345,
    node_fdcan,
    node_usb,
    node_rtc,
    node_count,
};
static_assert(node_count == 15U);

constexpr std::array<std::string_view, node_count> node_names{
    "HSI", "HSE", "LSI", "LSE", "HSI48", "PLL", "SYSCLK", "AHB", "APB1",
    "APB2", "ADC12", "ADC345", "FDCAN", "USB", "RTC",
};

constexpr std::array<std::uint32_t, 6> gate_registers{
    ahb1enr, ahb2enr, ahb3enr, apb1enr1, apb1enr2, apb2enr,
};
constexpr std::array<std::uint32_t, 6> reset_registers{
    ahb1rstr, ahb2rstr, ahb3rstr, apb1rstr1, apb1rstr2, apb2rstr,
};

bool contains(const auto& registers, const std::uint32_t offset) {
    return std::find(registers.begin(), registers.end(), offset) != registers.end();
}

std::string normalizedName(const std::string_view name) {
    std::string normalized;
    normalized.reserve(name.size());
    for (const char character : name) {
        normalized.push_back(static_cast<char>(
            std::tolower(static_cast<unsigned char>(character))
        ));
    }
    return normalized;
}

std::uint32_t ppreDivider(const std::uint32_t ppre) {
    switch (ppre & 0x7U) {
    case 4U: return 2U;
    case 5U: return 4U;
    case 6U: return 8U;
    case 7U: return 16U;
    default: return 1U;
    }
}

std::uint32_t hpreDivider(const std::uint32_t hpre) {
    static constexpr std::array<std::uint16_t, 16> divisors{
        1, 1, 1, 1, 1, 1, 1, 1, 2, 4, 8, 16, 64, 128, 256, 512,
    };
    return divisors[hpre & 0xfU];
}

} // namespace

RccPeripheral::RccPeripheral(
    const bool hse_present,
    const std::uint64_t hse_hz,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral("RCC", 0xa0, event_loop, trace),
    hse_present_(hse_present),
    hse_hz_(hse_hz == 0 ? 8000000U : hse_hz),
    hsi_ready_event_(event_loop),
    hse_ready_event_(event_loop),
    pll_ready_event_(event_loop),
    lsi_ready_event_(event_loop),
    lse_ready_event_(event_loop),
    hsi48_ready_event_(event_loop) {
    setResetValue(cr, hsion | hsirdy);
    setResetValue(cfgr, 0x5U); // HSI selected and reflected in SWS.
    // RM0440 §7.4.4: PLLCFGR resets with PLLN=16. §7.4.17/§7.4.18:
    // AHB1ENR.FLASHEN and APB1ENR1.RTCAPBEN are set after reset.
    setResetValue(pllcfgr, 0x00001000U);
    setResetValue(ahb1enr, 1U << 8U);
    setResetValue(apb1enr1, 1U << 10U);
    // RM0440 §7.4.28: BORRSTF and PINRSTF are set after a power-on reset.
    setResetValue(csr, borrstf | pinrstf);
    detail::setOperatingSystemClock(hsi_hz);
    detail::resetOperatingVoltage();

    // RM0440 §7.4.3/§7.4.6: CFGR.SWS and every CIFR flag are hardware
    // status; software writes are ignored. Hardware updates use setRegister().
    setReadOnlyMask(cfgr, 0x0cU);
    setReadOnlyMask(cifr, 0xffffffffU);

    for (std::size_t index = 0U; index < node_names.size(); ++index) {
        clock_nodes_[index].name = std::string(node_names[index]);
    }
    const auto link = [this](const NodeIndex source, const NodeIndex consumer) {
        clock_nodes_[source].consumers.push_back(&clock_nodes_[consumer]);
    };
    link(node_hsi, node_sysclk);
    link(node_hsi, node_pll);
    link(node_hse, node_sysclk);
    link(node_hse, node_pll);
    link(node_hse, node_rtc);
    link(node_lsi, node_rtc);
    link(node_lse, node_rtc);
    link(node_hsi48, node_usb);
    link(node_pll, node_sysclk);
    link(node_pll, node_adc12);
    link(node_pll, node_adc345);
    link(node_pll, node_fdcan);
    link(node_pll, node_usb);
    link(node_sysclk, node_ahb);
    link(node_sysclk, node_adc12);
    link(node_sysclk, node_adc345);
    link(node_ahb, node_apb1);
    link(node_ahb, node_apb2);
    link(node_apb1, node_fdcan);
    reset();
}

void RccPeripheral::setClockChangedCallback(std::function<void(std::uint64_t)> callback) {
    clock_changed_ = std::move(callback);
}

void RccPeripheral::forceSystemClockHz(const std::uint64_t hz) {
    system_clock_hz_ = hz;
    hclk_hz_ = hz;
    detail::setOperatingSystemClock(hz);
    detail::setOperatingHclk(hz);
    recomputeClockGraph();
    if (clock_changed_) clock_changed_(hz);
}

void RccPeripheral::setAdcClockChangedCallback(
    std::function<void(std::uint64_t, std::uint64_t, std::uint64_t, bool, bool, bool)> callback
) {
    adc_clock_changed_ = std::move(callback);
    if (adc_clock_changed_) {
        const std::uint32_t ahb2 = registerValue(ahb2enr);
        adc_clock_changed_(hclk_hz_, adc12_clock_hz_, adc345_clock_hz_,
            (ahb2 & (1U << 13U)) != 0U, (ahb2 & (1U << 14U)) != 0U,
            ((registerValue(cfgr) >> 4U) & 0x0fU) < 8U);
    }
}

void RccPeripheral::setAdcResetChangedCallback(std::function<void(bool, bool)> callback) {
    adc_reset_changed_ = std::move(callback);
    if (adc_reset_changed_) updateAdcResets();
}

void RccPeripheral::setClockDomainChangedCallback(ClockDomainCallback callback) {
    clock_domain_changed_ = std::move(callback);
}

void RccPeripheral::subscribeClockDomain(std::string_view name, ClockDomainCallback callback) {
    if (!callback) return;
    auto normalized = normalizedName(name);
    const auto current = clockDomain(normalized);
    auto notify = std::move(callback);
    clock_subscriptions_.push_back(ClockSubscription{std::move(normalized), notify});
    notify(current);
}

ClockDomain RccPeripheral::clockDomain(const std::string_view name) const {
    const auto normalized = normalizedName(name);
    const auto found = std::find_if(clock_domains_.begin(), clock_domains_.end(),
        [&normalized](const ClockDomain& domain) { return domain.name == normalized; });
    if (found != clock_domains_.end()) return *found;
    if (const ClockNode* node = clockNode(normalized); node != nullptr) {
        return ClockDomain{normalized, node->hz, node->enabled};
    }
    return ClockDomain{normalized, 0U, false};
}

const ClockNode* RccPeripheral::clockNode(const std::string_view name) const noexcept {
    const auto normalized = normalizedName(name);
    for (const ClockNode& node : clock_nodes_) {
        if (normalizedName(node.name) == normalized) return &node;
    }
    return nullptr;
}

void RccPeripheral::subscribeClockGate(
    std::string_view name,
    const std::uint32_t enable_register,
    const std::uint32_t enable_bit,
    ClockGateCallback callback
) {
    if (!callback || enable_bit >= 32U) return;
    const bool enabled = clockGateEnabled(enable_register, enable_bit);
    auto notify = std::move(callback);
    gate_subscriptions_.push_back(GateSubscription{
        std::string(name), enable_register, enable_bit, notify, enabled,
    });
    notify(enabled);
}

void RccPeripheral::subscribePeripheralReset(
    std::string_view name,
    const std::uint32_t reset_register,
    const std::uint32_t reset_bit,
    PeripheralResetCallback callback
) {
    if (!callback || reset_bit >= 32U) return;
    reset_subscriptions_.push_back(ResetSubscription{
        std::string(name), reset_register, reset_bit, std::move(callback),
    });
}

bool RccPeripheral::clockGateEnabled(
    const std::uint32_t enable_register,
    const std::uint32_t enable_bit
) const noexcept {
    if (enable_bit >= 32U) return false;
    return ((registerValue(enable_register) >> enable_bit) & 1U) != 0U;
}

bool RccPeripheral::resetAsserted(
    const std::uint32_t reset_register,
    const std::uint32_t reset_bit
) const noexcept {
    if (reset_bit >= 32U) return false;
    return ((registerValue(reset_register) >> reset_bit) & 1U) != 0U;
}

void RccPeripheral::setWatchdogResetCause(const bool window) {
    setResetCause(window ? ResetCause::window_watchdog : ResetCause::watchdog);
}

void RccPeripheral::setResetCause(const ResetCause cause) {
    std::uint32_t bit = 0U;
    switch (cause) {
    case ResetCause::watchdog: bit = iwdgrstf; break;
    case ResetCause::window_watchdog: bit = wwdgrstf; break;
    case ResetCause::software: bit = sftrstf; break;
    case ResetCause::pin: bit = pinrstf; break;
    case ResetCause::brownout: bit = borrstf; break;
    case ResetCause::low_power: bit = lpwrrstf; break;
    case ResetCause::option_byte: bit = oblrstf; break;
    }
    setRegister(csr, registerValue(csr) | bit);
    setResetValue(csr, registerValue(csr) & reset_cause_mask);
    traceEvent("reset_cause", {{"flag", std::to_string(bit)}});
}

std::uint32_t RccPeripheral::resetCauseFlags() const noexcept {
    return registerValue(csr) & reset_cause_mask;
}

void RccPeripheral::setHsePresent(const bool present) {
    if (hse_present_ == present) return;
    hse_present_ = present;
    if (!present) {
        setOscillatorReady(Oscillator::hse, false);
        return;
    }
    if ((registerValue(cr) & hseon) != 0U) setOscillatorEnabled(Oscillator::hse, true);
}

void RccPeripheral::setClockDiagnosticCallback(ClockDiagnosticCallback callback) {
    clock_diagnostic_callback_ = std::move(callback);
}

void RccPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);

    if (word_offset == pllcfgr && (registerValue(cr) & pllon) != 0U) {
        // RM0440 §7.4.4: PLLCFGR fields are write-protected while PLLON=1.
        diagnoseClock(word_offset, value, "PLLCFGR write ignored while PLLON");
        setRegister(pllcfgr, previous);
        return;
    }

    if (word_offset == csr) applyCsrWrite(previous, value, write_mask);

    const std::uint32_t current = word_offset == csr ? registerValue(csr) : value;
    updateOscillatorTransitions(word_offset, previous, current);

    if (word_offset == cr || word_offset == bdcr || word_offset == csr || word_offset == crrcr) {
        updateClockReadyBits();
    } else if (word_offset == cicr) {
        setRegister(cifr, registerValue(cifr) & ~current);
        setRegister(cicr, 0);
    }

    if (word_offset == cr || word_offset == cfgr || word_offset == pllcfgr) {
        updateSystemClock();
    }
    if (word_offset == cr || word_offset == cfgr || word_offset == pllcfgr
        || word_offset == ccipr || word_offset == ahb2enr) {
        updateAdcClocks();
    }
    if (word_offset == ahb2rstr) updateAdcResets();
    if (contains(reset_registers, word_offset)) {
        updatePeripheralResets(word_offset, previous, current);
    }
    if (contains(gate_registers, word_offset)) {
        updateClockGates(word_offset, current);
    }

    if (word_offset == cr || word_offset == cfgr || word_offset == pllcfgr
        || word_offset == ccipr || word_offset == bdcr || word_offset == csr
        || word_offset == crrcr || word_offset == ahb2enr) {
        recomputeClockGraph();
    }
}

void RccPeripheral::onReset() {
    for (const Oscillator oscillator : {
             Oscillator::hsi, Oscillator::hse, Oscillator::pll,
             Oscillator::lsi, Oscillator::lse, Oscillator::hsi48}) {
        cancelOscillatorEvent(oscillator);
    }

    const std::uint64_t previous_clock = system_clock_hz_;
    system_clock_hz_ = hsi_hz;
    hclk_hz_ = hsi_hz;
    detail::setOperatingSystemClock(hsi_hz);
    detail::setOperatingHclk(hsi_hz);
    adc12_clock_hz_ = 0U;
    adc345_clock_hz_ = 0U;
    hsi_ready_ = (registerValue(cr) & hsion) != 0U;
    hse_ready_ = false;
    pll_ready_ = false;
    lsi_ready_ = false;
    lse_ready_ = false;
    hsi48_ready_ = false;

    updateClockReadyBits();
    updateAdcClocks(true);
    updateAdcResets();
    recomputeClockGraph();
    if (previous_clock != system_clock_hz_ && clock_changed_) {
        traceEvent("clock_change", {{"frequency_hz", std::to_string(system_clock_hz_)}});
        clock_changed_(system_clock_hz_);
    }
}

void RccPeripheral::applyCsrWrite(
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask
) {
    static_cast<void>(write_mask);
    // RM0440 §7.4.28: bits 31:25 are hardware-owned reset flags; bit 23 is the
    // write-only RMVF strobe; only LSION (bit 0) is ordinary writable state.
    // LSIRDY (bit 1) is recomputed by updateClockReadyBits().
    std::uint32_t sanitized = (value & 1U) | (previous & reset_cause_mask);
    if ((value & rmvf) != 0U) {
        sanitized &= ~reset_cause_mask;
    }
    setRegister(csr, sanitized);
    // Reset-cause flags survive system resets until RMVF or a power-on reset.
    setResetValue(csr, sanitized & reset_cause_mask);
}

void RccPeripheral::updateOscillatorTransitions(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value
) {
    const auto transitioned = [previous, value](const std::uint32_t bit) {
        return ((previous ^ value) & bit) != 0U;
    };
    const auto enabled = [value](const std::uint32_t bit) {
        return (value & bit) != 0U;
    };

    if (word_offset == cr) {
        if (transitioned(hsion)) {
            const std::uint32_t cfgr_value = registerValue(cfgr);
            const std::uint32_t source = (cfgr_value >> 2U) & 0x3U;
            const bool used_directly = source == 1U;
            const bool used_indirectly = source == 3U
                && (registerValue(pllcfgr) & 0x3U) == 2U;
            if (!enabled(hsion) && (used_directly || used_indirectly)) {
                // RM0440 §7.4.1: hardware keeps HSION set while HSI16 is
                // used directly or indirectly as SYSCLK.
                setRegister(cr, registerValue(cr) | hsion);
            } else {
                setOscillatorEnabled(Oscillator::hsi, enabled(hsion));
            }
        }
        if (transitioned(hseon)) {
            setOscillatorEnabled(Oscillator::hse, enabled(hseon) && hse_present_);
        }
        if (transitioned(pllon)) {
            if (!enabled(pllon)) {
                setOscillatorEnabled(Oscillator::pll, false);
            } else {
                std::string reason;
                const bool valid = pllConfigurationValid(reason);
                if (!valid) {
                    diagnoseClock(pllcfgr, registerValue(pllcfgr), std::move(reason));
                }
                // RM0440 §7.4.4: PLLRDY cannot assert for an invalid or
                // out-of-range configuration.
                setOscillatorEnabled(Oscillator::pll, valid);
            }
        }
    } else if (word_offset == bdcr) {
        if (transitioned(1U << 0U)) setOscillatorEnabled(Oscillator::lse, enabled(1U << 0U));
    } else if (word_offset == csr) {
        if (transitioned(1U << 0U)) setOscillatorEnabled(Oscillator::lsi, enabled(1U << 0U));
    } else if (word_offset == crrcr) {
        if (transitioned(1U << 0U)) {
            setOscillatorEnabled(Oscillator::hsi48, enabled(1U << 0U));
        }
    } else if (word_offset == pllcfgr) {
        std::string reason;
        const bool valid = pllConfigurationValid(reason);
        if (!valid) diagnoseClock(pllcfgr, registerValue(pllcfgr), std::move(reason));
        if ((registerValue(cr) & pllon) != 0U) {
            // A live PLLCFGR change is only legal while PLLON=0 (checked in
            // storeRegister), so this path serves observers that rewrite the
            // backing register directly.
            setOscillatorEnabled(Oscillator::pll, valid);
        }
    }
}

void RccPeripheral::setOscillatorEnabled(const Oscillator oscillator, const bool enabled) {
    if (!enabled) {
        cancelOscillatorEvent(oscillator);
        setOscillatorReady(oscillator, false);
        return;
    }
    if (oscillatorReady(oscillator)) return;

    sim::SimTimeNs delay = 0U;
    switch (oscillator) {
    case Oscillator::hsi: delay = startup_delays_.hsi; break;
    case Oscillator::hse: delay = startup_delays_.hse; break;
    case Oscillator::pll: delay = startup_delays_.pll; break;
    case Oscillator::lsi: delay = startup_delays_.lsi; break;
    case Oscillator::lse: delay = startup_delays_.lse; break;
    case Oscillator::hsi48: delay = startup_delays_.hsi48; break;
    }

    if (delay == 0U || eventLoop() == nullptr) {
        setOscillatorReady(oscillator, true);
        return;
    }

    cancelOscillatorEvent(oscillator);
    static_cast<void>(oscillatorEvent(oscillator).scheduleAfter(delay, [this, oscillator] {
        setOscillatorReady(oscillator, true);
    }));
    updateClockReadyBits();
}

void RccPeripheral::setOscillatorReady(const Oscillator oscillator, const bool ready) {
    bool& target = oscillator == Oscillator::hsi ? hsi_ready_
        : oscillator == Oscillator::hse ? hse_ready_
        : oscillator == Oscillator::pll ? pll_ready_
        : oscillator == Oscillator::lsi ? lsi_ready_
        : oscillator == Oscillator::lse ? lse_ready_
        : hsi48_ready_;
    if (target == ready) return;
    target = ready;
    traceEvent("clock_ready", {
        {"oscillator", std::string(oscillatorName(oscillator))},
        {"ready", ready ? "1" : "0"},
    });
    updateClockReadyBits();
    updateSystemClock();
    updateAdcClocks();
    recomputeClockGraph();
}

bool RccPeripheral::oscillatorReady(const Oscillator oscillator) const noexcept {
    switch (oscillator) {
    case Oscillator::hsi: return hsi_ready_;
    case Oscillator::hse: return hse_ready_;
    case Oscillator::pll: return pll_ready_;
    case Oscillator::lsi: return lsi_ready_;
    case Oscillator::lse: return lse_ready_;
    case Oscillator::hsi48: return hsi48_ready_;
    }
    return false;
}

sim::ScheduledEvent& RccPeripheral::oscillatorEvent(const Oscillator oscillator) noexcept {
    switch (oscillator) {
    case Oscillator::hsi: return hsi_ready_event_;
    case Oscillator::hse: return hse_ready_event_;
    case Oscillator::pll: return pll_ready_event_;
    case Oscillator::lsi: return lsi_ready_event_;
    case Oscillator::lse: return lse_ready_event_;
    case Oscillator::hsi48: return hsi48_ready_event_;
    }
    return hsi_ready_event_;
}

void RccPeripheral::cancelOscillatorEvent(const Oscillator oscillator) noexcept {
    oscillatorEvent(oscillator).cancel();
}

const char* RccPeripheral::oscillatorName(const Oscillator oscillator) const noexcept {
    switch (oscillator) {
    case Oscillator::hsi: return "HSI";
    case Oscillator::hse: return "HSE";
    case Oscillator::pll: return "PLL";
    case Oscillator::lsi: return "LSI";
    case Oscillator::lse: return "LSE";
    case Oscillator::hsi48: return "HSI48";
    }
    return "unknown";
}

bool RccPeripheral::pllConfigurationValid(std::string& reason) const {
    const std::uint32_t config = registerValue(pllcfgr);
    const std::uint32_t source = config & 0x3U;
    if (source != 2U && source != 3U) {
        reason = "PLL source is reserved or disabled";
        return false;
    }
    if (source == 3U && !hse_present_) {
        reason = "PLL source HSE is unavailable";
        return false;
    }
    const std::uint64_t source_hz = source == 2U ? hsi_hz : hse_hz_;
    const std::uint64_t divider_m = ((config >> 4U) & 0x0fU) + 1U;
    // DS12288 Table 46: PLL input must stay in 2.66-16 MHz.
    if (source_hz < 2'660'000U * divider_m || source_hz > 16'000'000U * divider_m) {
        reason = "PLL input is outside the 2.66-16 MHz range";
        return false;
    }
    const std::uint64_t multiplier_n = (config >> 8U) & 0x7fU;
    if (multiplier_n < 8U) {
        reason = "PLLN is outside the supported range";
        return false;
    }
    const std::uint64_t vco_hz = (source_hz / divider_m) * multiplier_n;
    const bool range2 = detail::operatingRange2();
    const std::uint64_t vco_max = range2 ? 128'000'000U : 344'000'000U;
    if (vco_hz < 96'000'000U || vco_hz > vco_max) {
        reason = range2
            ? "PLL VCO is outside the 96-128 MHz Range 2 window"
            : "PLL VCO is outside the 96-344 MHz Range 1 window";
        return false;
    }
    const std::uint64_t output_max = detail::operatingLimitHz();
    if ((config & (1U << 16U)) != 0U) { // PLLPEN
        std::uint64_t p_divider = (config >> 27U) & 0x1fU;
        if (p_divider == 1U) {
            reason = "PLLP divider encoding is reserved";
            return false;
        }
        if (p_divider == 0U) p_divider = (config & (1U << 17U)) != 0U ? 17U : 7U;
        if (vco_hz / p_divider > output_max) {
            reason = "PLLP output exceeds the voltage-range limit";
            return false;
        }
    }
    if ((config & (1U << 20U)) != 0U) { // PLLQEN
        const std::uint64_t divider_q = 2U * (((config >> 21U) & 0x3U) + 1U);
        if (vco_hz / divider_q > output_max) {
            reason = "PLLQ output exceeds the voltage-range limit";
            return false;
        }
    }
    if ((config & (1U << 24U)) != 0U) { // PLLREN
        const std::uint64_t divider_r = 2U * (((config >> 25U) & 0x3U) + 1U);
        if (vco_hz / divider_r > output_max) {
            reason = "PLLR output exceeds the voltage-range limit";
            return false;
        }
    }
    reason.clear();
    return true;
}

void RccPeripheral::diagnoseClock(
    const std::uint32_t offset,
    const std::uint32_t value,
    std::string reason
) {
    ClockDiagnostic diagnostic{offset, value, std::move(reason)};
    last_clock_diagnostic_ = diagnostic;
    traceEvent("clock_diagnostic", {
        {"offset", std::to_string(diagnostic.offset)},
        {"value", std::to_string(diagnostic.value)},
        {"reason", diagnostic.reason},
    });
    if (clock_diagnostic_callback_) clock_diagnostic_callback_(diagnostic);
}

void RccPeripheral::updateClockReadyBits() {
    std::uint32_t value = registerValue(cr);
    value = (value & ~msirdy) | ((value & msion) != 0U ? msirdy : 0U);
    value = (value & ~hsirdy) | (((value & hsion) != 0U && hsi_ready_) ? hsirdy : 0U);
    value = (value & ~hserdy) | (((value & hseon) != 0U && hse_present_ && hse_ready_)
        ? hserdy : 0U);
    value = (value & ~pllrdy) | (((value & pllon) != 0U && pll_ready_) ? pllrdy : 0U);
    setRegister(cr, value);

    std::uint32_t backup = registerValue(bdcr);
    backup = (backup & ~(1U << 1U)) | (((backup & 1U) != 0U && lse_ready_) ? (1U << 1U) : 0U);
    setRegister(bdcr, backup);

    std::uint32_t low_speed = registerValue(csr);
    low_speed = (low_speed & ~(1U << 1U)) | (((low_speed & 1U) != 0U && lsi_ready_)
        ? (1U << 1U) : 0U);
    setRegister(csr, low_speed);

    std::uint32_t hsi48 = registerValue(crrcr);
    hsi48 = (hsi48 & ~(1U << 1U)) | (((hsi48 & 1U) != 0U && hsi48_ready_)
        ? (1U << 1U) : 0U);
    setRegister(crrcr, hsi48);
}

std::uint64_t RccPeripheral::pllClockHz() const noexcept {
    const std::uint32_t config = registerValue(pllcfgr);
    const std::uint32_t source_selector = config & 0x3U;
    std::uint64_t source_hz = 0;
    if (source_selector == 1U) {
        source_hz = 4000000; // Permissive fixed MSI estimate.
    } else if (source_selector == 2U) {
        source_hz = hsi_hz;
    } else if (source_selector == 3U) {
        source_hz = hse_hz_;
    }
    if (source_hz == 0) {
        return hsi_hz;
    }

    const std::uint64_t divider_m = ((config >> 4U) & 0x0fU) + 1U;
    const std::uint64_t multiplier_n = std::max<std::uint64_t>((config >> 8U) & 0x7fU, 1U);
    const std::uint64_t divider_r = 2U * (((config >> 25U) & 0x3U) + 1U);
    return (source_hz / divider_m) * multiplier_n / divider_r;
}

std::uint64_t RccPeripheral::pllQClockHz() const noexcept {
    const std::uint32_t config = registerValue(pllcfgr);
    const std::uint32_t source_selector = config & 0x3U;
    std::uint64_t source_hz = 0U;
    if (source_selector == 2U) source_hz = hsi_hz;
    if (source_selector == 3U && hse_present_) source_hz = hse_hz_;
    const std::uint64_t multiplier_n = (config >> 8U) & 0x7fU;
    if (source_hz == 0U || multiplier_n == 0U) return 0U;
    const std::uint64_t divider_m = ((config >> 4U) & 0x0fU) + 1U;
    // RM0440 §7.4.4: PLLQ[1:0] selects 2, 4, 6 or 8 (divider is 2*(Q+1)).
    const std::uint64_t divider_q = 2U * (((config >> 21U) & 0x3U) + 1U);
    return (source_hz / divider_m) * multiplier_n / divider_q;
}

std::uint64_t RccPeripheral::hclkClockHz() const noexcept {
    const std::uint32_t hpre = (registerValue(cfgr) >> 4U) & 0x0fU;
    return system_clock_hz_ / hpreDivider(hpre);
}

std::uint64_t RccPeripheral::apbClockHz(const std::uint32_t ppre_field) const noexcept {
    return hclk_hz_ / ppreDivider(ppre_field);
}

std::uint64_t RccPeripheral::timerClockHz(const std::uint32_t ppre_field) const noexcept {
    const std::uint64_t pclk = apbClockHz(ppre_field);
    return ppreDivider(ppre_field) == 1U ? pclk : pclk * 2U;
}

std::uint64_t RccPeripheral::usartClockHz(const std::uint32_t instance) const noexcept {
    if (instance == 0U || instance > 3U) return 0U;
    const std::uint32_t selector = (registerValue(ccipr) >> ((instance - 1U) * 2U)) & 0x3U;
    if (selector <= 1U) {
        return instance == 1U ? apbClockHz((registerValue(cfgr) >> 11U) & 0x7U)
                              : apbClockHz((registerValue(cfgr) >> 8U) & 0x7U);
    }
    if (selector == 2U) return system_clock_hz_;
    return hsi_ready_ ? hsi_hz : 0U;
}

std::uint64_t RccPeripheral::fdcanClockHz() const noexcept {
    switch ((registerValue(ccipr) >> 24U) & 0x3U) {
    case 0U: return (hse_present_ && hse_ready_) ? hse_hz_ : 0U;
    case 1U: {
        const std::uint32_t config = registerValue(pllcfgr);
        const std::uint32_t source = config & 0x3U;
        if (!pll_ready_ || (source != 2U && source != 3U)
            || (source == 3U && !hse_present_)
            || ((config >> 8U) & 0x7fU) < 8U) return 0U;
        return pllQClockHz();
    }
    case 2U: return apbClockHz((registerValue(cfgr) >> 8U) & 0x7U);
    default: return 0U;
    }
}

std::uint64_t RccPeripheral::usbClockHz() const noexcept {
    switch ((registerValue(ccipr) >> 26U) & 0x3U) {
    case 0U: return hsi48_ready_ ? hsi48_hz : 0U;
    case 1U: return pll_ready_ ? pllQClockHz() : 0U;
    default: return 0U;
    }
}

std::uint64_t RccPeripheral::rtcClockHz() const noexcept {
    switch ((registerValue(bdcr) >> 8U) & 0x3U) {
    case 0U: return 0U;
    case 1U: return lse_ready_ ? lse_hz : 0U;
    case 2U: return lsi_ready_ ? lsi_hz : 0U;
    default: return (hse_present_ && hse_ready_) ? hse_hz_ / 32U : 0U;
    }
}

std::uint64_t RccPeripheral::adcKernelClockHz(const std::uint32_t selector) const noexcept {
    if (selector == 0U || selector == 3U) return 0U;
    if (selector == 2U) return system_clock_hz_;
    const std::uint32_t config = registerValue(pllcfgr);
    const std::uint32_t source_selector = config & 0x3U;
    const std::uint32_t oscillator_state = registerValue(cr);
    if ((config & (1U << 16U)) == 0U
        || (oscillator_state & (pllon | pllrdy)) != (pllon | pllrdy)) return 0U;
    std::uint64_t source_hz = 0U;
    if (source_selector == 2U && (oscillator_state & hsirdy) != 0U) source_hz = hsi_hz;
    if (source_selector == 3U && (oscillator_state & hserdy) != 0U) source_hz = hse_hz_;
    if (source_hz == 0U) return 0U;
    const std::uint64_t divider_m = ((config >> 4U) & 0x0fU) + 1U;
    const std::uint64_t multiplier_n = std::max<std::uint64_t>((config >> 8U) & 0x7fU, 1U);
    std::uint64_t p_divider = (config >> 27U) & 0x1fU;
    if (p_divider == 1U) return 0U;
    if (p_divider == 0U) p_divider = (config & (1U << 17U)) != 0U ? 17U : 7U;
    return (source_hz * multiplier_n) / (divider_m * p_divider);
}

void RccPeripheral::updateAdcClocks(const bool force_callback) {
    const std::uint64_t previous_hclk = hclk_hz_;
    hclk_hz_ = hclkClockHz();
    detail::setOperatingHclk(hclk_hz_);
    const std::uint32_t ccipr_value = registerValue(ccipr);
    const std::uint32_t ahb2_value = registerValue(ahb2enr);
    const bool adc12_enabled = (ahb2_value & (1U << 13U)) != 0U;
    const bool adc345_enabled = (ahb2_value & (1U << 14U)) != 0U;
    const bool hpre_div1_allowed = ((registerValue(cfgr) >> 4U) & 0x0fU) < 8U;
    // AHB2ENR gates the bus-interface clock. The asynchronous conversion
    // kernel is a separate clock domain (RM0440 21.4.3, Figure 83).
    const std::uint64_t adc12 = adcKernelClockHz((ccipr_value >> 28U) & 0x3U);
    const std::uint64_t adc345 = adcKernelClockHz((ccipr_value >> 30U) & 0x3U);
    if (!force_callback && previous_hclk == hclk_hz_
        && adc12 == adc12_clock_hz_ && adc345 == adc345_clock_hz_
        && adc12_enabled == adc12_enabled_ && adc345_enabled == adc345_enabled_
        && hpre_div1_allowed == hpre_div1_allowed_) return;
    adc12_clock_hz_ = adc12;
    adc345_clock_hz_ = adc345;
    adc12_enabled_ = adc12_enabled;
    adc345_enabled_ = adc345_enabled;
    hpre_div1_allowed_ = hpre_div1_allowed;
    if (adc_clock_changed_) {
        adc_clock_changed_(hclk_hz_, adc12_clock_hz_, adc345_clock_hz_,
            adc12_enabled_, adc345_enabled_, hpre_div1_allowed_);
    }
}

void RccPeripheral::updateAdcResets() {
    if (!adc_reset_changed_) return;
    const std::uint32_t resets = registerValue(ahb2rstr);
    adc_reset_changed_((resets & (1U << 13U)) != 0U, (resets & (1U << 14U)) != 0U);
}

void RccPeripheral::updateClockGates(const std::uint32_t word_offset, const std::uint32_t value) {
    for (std::size_t index = 0U; index < gate_subscriptions_.size(); ++index) {
        auto& subscription = gate_subscriptions_[index];
        if (subscription.enable_register != word_offset) continue;
        const bool enabled = ((value >> subscription.enable_bit) & 1U) != 0U;
        if (enabled == subscription.last_enabled) continue;
        subscription.last_enabled = enabled;
        const auto callback = subscription.callback;
        callback(enabled);
    }
}

void RccPeripheral::updatePeripheralResets(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value
) {
    for (std::size_t index = 0U; index < reset_subscriptions_.size(); ++index) {
        const auto& subscription = reset_subscriptions_[index];
        if (subscription.reset_register != word_offset) continue;
        const std::uint32_t bit = 1U << subscription.reset_bit;
        if ((value & bit) == 0U || (previous & bit) != 0U) continue;
        traceEvent("peripheral_reset", {{"name", subscription.name}});
        const auto callback = subscription.callback;
        callback();
    }
}

void RccPeripheral::updateSystemClock() {
    const std::uint32_t config = registerValue(cfgr);
    const std::uint32_t selected = config & 0x3U;
    std::uint64_t next_clock = system_clock_hz_;
    std::uint32_t actual_source = (config >> 2U) & 0x3U;

    const auto accept = [this, selected](const std::uint64_t candidate,
                                         const std::uint64_t maximum,
                                         const char* const source) {
        if (candidate > maximum) {
            diagnoseClock(cfgr, selected,
                std::string(source) + " exceeds the voltage-range SYSCLK limit");
            return false;
        }
        return true;
    };
    const std::uint64_t maximum = detail::operatingLimitHz();

    if (selected == 0U) {
        // RM0440 §7.4.3: SW=00 is reserved; keep the current source.
        return;
    } else if (selected == 1U) {
        // Zero-delay startup retains the legacy immediate selection behavior;
        // configured delays defer the switch until the ready event fires.
        if (hsi_ready_ || startup_delays_.hsi == 0U) {
            next_clock = hsi_hz;
            actual_source = 1U;
        }
    } else if (selected == 2U) {
        if (hse_present_ && (hse_ready_ || startup_delays_.hse == 0U)) {
            if (accept(hse_hz_, maximum, "HSE")) {
                next_clock = hse_hz_;
                actual_source = 2U;
            }
        } else if (!hse_present_ && (registerValue(cr) & csson) != 0U) {
            // Clock security: an unavailable HSE switches the system to HSI.
            setRegister(cifr, registerValue(cifr) | cssf);
            setRegister(cfgr, (registerValue(cfgr) & ~0x0fU) | 0x5U);
            next_clock = hsi_hz;
            actual_source = 1U;
        } else if (!hse_present_) {
            next_clock = hsi_hz; // Permissive legacy fallback for an absent HSE.
            actual_source = 1U;
        }
    } else {
        std::string reason;
        // RM0440 §7.4.4: PLLR must be enabled (PLLREN) to feed SYSCLK.
        const std::uint32_t pll_config = registerValue(pllcfgr);
        if ((pll_config & (1U << 24U)) == 0U) {
            diagnoseClock(pllcfgr, pll_config, "PLLREN is clear; PLLR cannot feed SYSCLK");
        } else if (pllConfigurationValid(reason) && (pll_ready_ || startup_delays_.pll == 0U)) {
            const std::uint64_t pll_hz = pllClockHz();
            if (pll_hz != 0U && accept(pll_hz, maximum, "PLL")) {
                next_clock = pll_hz;
                actual_source = 3U;
            }
        } else if (!reason.empty()) {
            diagnoseClock(pllcfgr, pll_config, std::move(reason));
        }
    }

    // RM0440 §7.4.3: SWS reflects the clock that is actually feeding SYSCLK,
    // so a requested-but-incomplete switch leaves the previous source visible.
    setRegister(cfgr, (registerValue(cfgr) & ~0x0cU) | (actual_source << 2U));

    if (next_clock == 0U || next_clock == system_clock_hz_) {
        detail::setOperatingSystemClock(system_clock_hz_);
        return;
    }
    system_clock_hz_ = next_clock;
    detail::setOperatingSystemClock(system_clock_hz_);
    traceEvent("clock_change", {{"frequency_hz", std::to_string(system_clock_hz_)}});
    if (clock_changed_) clock_changed_(system_clock_hz_);
}

void RccPeripheral::recomputeClockGraph() {
    const std::uint32_t cr_value = registerValue(cr);
    const std::uint32_t cfgr_value = registerValue(cfgr);
    const std::uint64_t ahb_hz = hclk_hz_;
    const std::uint32_t ppre1 = (cfgr_value >> 8U) & 0x7U;
    const std::uint32_t ppre2 = (cfgr_value >> 11U) & 0x7U;
    const std::uint64_t apb1_hz = apbClockHz(ppre1);
    const std::uint64_t apb2_hz = apbClockHz(ppre2);
    const std::uint64_t tim1_hz = timerClockHz(ppre1);
    const std::uint64_t tim2_hz = timerClockHz(ppre2);
    const std::uint64_t usart1_hz = usartClockHz(1U);
    const std::uint64_t usart2_hz = usartClockHz(2U);
    const std::uint64_t usart3_hz = usartClockHz(3U);
    const std::uint64_t fdcan_hz = fdcanClockHz();
    const std::uint64_t usb_hz = usbClockHz();
    const std::uint64_t rtc_hz = rtcClockHz();

    std::array<std::uint64_t, node_count> hz{};
    std::array<bool, node_count> enabled{};
    hz[node_hsi] = ((cr_value & hsion) != 0U && hsi_ready_) ? hsi_hz : 0U;
    hz[node_hse] = ((cr_value & hseon) != 0U && hse_present_ && hse_ready_) ? hse_hz_ : 0U;
    hz[node_lsi] = ((registerValue(csr) & 1U) != 0U && lsi_ready_) ? lsi_hz : 0U;
    hz[node_lse] = ((registerValue(bdcr) & 1U) != 0U && lse_ready_) ? lse_hz : 0U;
    hz[node_hsi48] = ((registerValue(crrcr) & 1U) != 0U && hsi48_ready_) ? hsi48_hz : 0U;
    std::string pll_reason;
    const bool pll_valid = pllConfigurationValid(pll_reason);
    hz[node_pll] = ((cr_value & pllon) != 0U && pll_ready_ && pll_valid)
        ? pllClockHz() : 0U;
    hz[node_sysclk] = system_clock_hz_;
    hz[node_ahb] = ahb_hz;
    hz[node_apb1] = apb1_hz;
    hz[node_apb2] = apb2_hz;
    hz[node_adc12] = adc12_clock_hz_;
    hz[node_adc345] = adc345_clock_hz_;
    hz[node_fdcan] = fdcan_hz;
    hz[node_usb] = usb_hz;
    hz[node_rtc] = rtc_hz;
    for (std::size_t index = 0U; index < node_count; ++index) {
        enabled[index] = hz[index] != 0U;
        clock_nodes_[index].hz = hz[index];
        clock_nodes_[index].enabled = enabled[index];
    }

    std::vector<ClockDomain> next;
    next.reserve(node_count + 24U);
    const auto add = [&next](const std::string_view name, const std::uint64_t rate) {
        next.push_back(ClockDomain{std::string(name), rate, rate != 0U});
    };
    add("hsi", hz[node_hsi]);
    add("hse", hz[node_hse]);
    add("lsi", hz[node_lsi]);
    add("lse", hz[node_lse]);
    add("hsi48", hz[node_hsi48]);
    add("pll", hz[node_pll]);
    add("sysclk", hz[node_sysclk]);
    add("ahb", hz[node_ahb]);
    add("hclk", hz[node_ahb]);
    add("apb1", hz[node_apb1]);
    add("apb2", hz[node_apb2]);
    add("pclk", hz[node_apb1]);
    add("pclk1", hz[node_apb1]);
    add("pclk2", hz[node_apb2]);
    add("tim_clk", tim1_hz);
    add("tim_clk_apb1", tim1_hz);
    add("tim_clk_apb2", tim2_hz);
    add("usart1_clk", usart1_hz);
    add("usart2_clk", usart2_hz);
    add("usart3_clk", usart3_hz);
    add("uart_clk", usart1_hz);
    add("adc12_clk", hz[node_adc12]);
    add("adc345_clk", hz[node_adc345]);
    add("fdcan_clk", fdcan_hz);
    add("usb", usb_hz);
    add("usb48", usb_hz);
    add("rtc", rtc_hz);

    auto previous = std::move(clock_domains_);
    clock_domains_ = std::move(next);
    for (const ClockDomain& domain : clock_domains_) {
        const auto old = std::find_if(previous.begin(), previous.end(),
            [&domain](const ClockDomain& candidate) { return candidate.name == domain.name; });
        if (old != previous.end() && old->hz == domain.hz && old->enabled == domain.enabled) {
            continue;
        }
        for (std::size_t index = 0U; index < clock_subscriptions_.size(); ++index) {
            const auto& subscription = clock_subscriptions_[index];
            if (subscription.name != domain.name) continue;
            const auto callback = subscription.callback;
            if (callback) callback(domain);
        }
        if (clock_domain_changed_) clock_domain_changed_(domain);
    }
}

} // namespace fil::stm32g4
