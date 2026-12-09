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

// Process-wide operating point shared by RCC, PWR and FLASH (RM0440 VOS / R1MODE).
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
    const auto& l = operatingLimits();
    return l.range2 ? 26'000'000U : (l.range1_normal ? 150'000'000U : 170'000'000U);
}

void setOperatingSystemClock(const std::uint64_t hz) noexcept { operatingLimits().sysclk_hz = hz; }
void setOperatingHclk(const std::uint64_t hz) noexcept { operatingLimits().hclk_hz = hz; }
void setOperatingVoltage(const bool range2, const bool range1_normal) noexcept {
    operatingLimits().range2 = range2;
    operatingLimits().range1_normal = range1_normal;
}
void resetOperatingVoltage() noexcept { setOperatingVoltage(false, true); }
bool operatingRange2() noexcept { return operatingLimits().range2; }
bool operatingRange1Normal() noexcept { return operatingLimits().range1_normal; }
std::uint64_t operatingProcClockHz() noexcept { return operatingLimits().sysclk_hz; }
std::uint64_t operatingHclkHz() noexcept { return operatingLimits().hclk_hz; }

} // namespace detail

namespace {

enum Reg : std::uint32_t {
    cr = 0x00U, cfgr = 0x08U, pllcfgr = 0x0cU, cifr = 0x1cU, cicr = 0x20U,
    ahb1rstr = 0x28U, ahb2rstr = 0x2cU, ahb3rstr = 0x30U,
    apb1rstr1 = 0x38U, apb1rstr2 = 0x3cU, apb2rstr = 0x40U,
    ahb1enr = 0x48U, ahb2enr = 0x4cU, ahb3enr = 0x50U,
    apb1enr1 = 0x58U, apb1enr2 = 0x5cU, apb2enr = 0x60U,
    ccipr = 0x88U, bdcr = 0x90U, csr = 0x94U, crrcr = 0x98U,
};

enum CrBit : std::uint32_t {
    msion = 1U << 0U, msirdy = 1U << 1U, hsion = 1U << 8U, hsirdy = 1U << 10U,
    hseon = 1U << 16U, hserdy = 1U << 17U, csson = 1U << 19U,
    pllon = 1U << 24U, pllrdy = 1U << 25U,
};

enum CsrBit : std::uint32_t {
    cssf = 1U << 8U, rmvf = 1U << 23U, reset_cause_mask = 0xfe000000U,
    oblrstf = 1U << 25U, pinrstf = 1U << 26U, borrstf = 1U << 27U,
    sftrstf = 1U << 28U, iwdgrstf = 1U << 29U, wwdgrstf = 1U << 30U, lpwrrstf = 1U << 31U,
};

constexpr std::uint64_t hsi_hz = 16'000'000U;
constexpr std::uint64_t lsi_hz = 32'000U;
constexpr std::uint64_t lse_hz = 32'768U;
constexpr std::uint64_t hsi48_hz = 48'000'000U;

enum NodeIndex : std::size_t {
    node_hsi, node_hse, node_lsi, node_lse, node_hsi48, node_pll,
    node_sysclk, node_ahb, node_apb1, node_apb2,
    node_adc12, node_adc345, node_fdcan, node_usb, node_rtc, node_count,
};
static_assert(node_count == 15U);

constexpr std::array<std::string_view, node_count> node_names{
    "HSI", "HSE", "LSI", "LSE", "HSI48", "PLL", "SYSCLK", "AHB", "APB1",
    "APB2", "ADC12", "ADC345", "FDCAN", "USB", "RTC",
};

constexpr std::array<std::pair<NodeIndex, NodeIndex>, 19> node_edges{{
    {node_hsi, node_sysclk}, {node_hsi, node_pll}, {node_hse, node_sysclk},
    {node_hse, node_pll}, {node_hse, node_rtc}, {node_lsi, node_rtc},
    {node_lse, node_rtc}, {node_hsi48, node_usb}, {node_pll, node_sysclk},
    {node_pll, node_adc12}, {node_pll, node_adc345}, {node_pll, node_fdcan},
    {node_pll, node_usb}, {node_sysclk, node_ahb}, {node_sysclk, node_adc12},
    {node_sysclk, node_adc345}, {node_ahb, node_apb1}, {node_ahb, node_apb2},
    {node_apb1, node_fdcan},
}};

constexpr std::array<std::uint32_t, 6> gate_registers{
    ahb1enr, ahb2enr, ahb3enr, apb1enr1, apb1enr2, apb2enr,
};
constexpr std::array<std::uint32_t, 6> reset_registers{
    ahb1rstr, ahb2rstr, ahb3rstr, apb1rstr1, apb1rstr2, apb2rstr,
};

bool contains(const auto& regs, const std::uint32_t offset) noexcept {
    return std::find(regs.begin(), regs.end(), offset) != regs.end();
}

constexpr std::uint32_t setBitIf(
    const std::uint32_t value, const std::uint32_t mask, const bool cond
) noexcept {
    return cond ? (value | mask) : (value & ~mask);
}

std::string normalizedName(const std::string_view name) {
    std::string out;
    out.reserve(name.size());
    for (const char ch : name) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

std::uint32_t ppreDivider(const std::uint32_t ppre) noexcept {
    const std::uint32_t f = ppre & 0x7U;
    return (f & 4U) != 0U ? (1U << ((f & 3U) + 1U)) : 1U;
}

std::uint32_t hpreDivider(const std::uint32_t hpre) noexcept {
    static constexpr std::array<std::uint16_t, 16> divs{
        1, 1, 1, 1, 1, 1, 1, 1, 2, 4, 8, 16, 64, 128, 256, 512,
    };
    return divs[hpre & 0xfU];
}

std::uint64_t pllPDivider(const std::uint32_t cfg) noexcept {
    const std::uint64_t p = (cfg >> 27U) & 0x1fU;
    if (p == 1U) return 0U;
    return p == 0U ? ((cfg & (1U << 17U)) != 0U ? 17U : 7U) : p;
}

} // namespace

RccPeripheral::RccPeripheral(
    const bool hse_present, const std::uint64_t hse_hz,
    sim::EventLoop* const event_loop, sim::TraceRecorder* const trace
) : RegisterPeripheral("RCC", 0xa0, event_loop, trace),
    hse_present_(hse_present),
    hse_hz_(hse_hz == 0U ? 8'000'000U : hse_hz),
    hsi_ready_event_(event_loop), hse_ready_event_(event_loop), pll_ready_event_(event_loop),
    lsi_ready_event_(event_loop), lse_ready_event_(event_loop), hsi48_ready_event_(event_loop) {
    setResetValue(cr, hsion | hsirdy);
    setResetValue(cfgr, 0x5U);           // HSI selected and reflected in SWS.
    setResetValue(pllcfgr, 0x00001000U); // RM0440 §7.4.4: PLLN=16.
    setResetValue(ahb1enr, 1U << 8U);    // FLASHEN set after reset.
    setResetValue(apb1enr1, 1U << 10U);  // RTCAPBEN set after reset.
    setResetValue(csr, borrstf | pinrstf);
    detail::setOperatingSystemClock(hsi_hz);
    detail::resetOperatingVoltage();
    setReadOnlyMask(cfgr, 0x0cU);        // CFGR.SWS is hardware-owned.
    setReadOnlyMask(cifr, 0xffffffffU);  // CIFR flags are hardware-owned.

    for (std::size_t i = 0U; i < node_count; ++i) clock_nodes_[i].name = std::string(node_names[i]);
    for (const auto [src, dst] : node_edges) {
        clock_nodes_[src].consumers.push_back(&clock_nodes_[dst]);
    }
    reset();
}

void RccPeripheral::setClockChangedCallback(std::function<void(std::uint64_t)> cb) {
    clock_changed_ = std::move(cb);
}

void RccPeripheral::forceSystemClockHz(const std::uint64_t hz) {
    system_clock_hz_ = hclk_hz_ = hz;
    detail::setOperatingSystemClock(hz);
    detail::setOperatingHclk(hz);
    recomputeClockGraph();
    if (clock_changed_) clock_changed_(hz);
}

void RccPeripheral::setAdcClockChangedCallback(
    std::function<void(std::uint64_t, std::uint64_t, std::uint64_t, bool, bool, bool)> cb
) {
    adc_clock_changed_ = std::move(cb);
    if (!adc_clock_changed_) return;
    const std::uint32_t ahb2 = registerValue(ahb2enr);
    adc_clock_changed_(
        hclk_hz_, adc12_clock_hz_, adc345_clock_hz_,
        (ahb2 & (1U << 13U)) != 0U, (ahb2 & (1U << 14U)) != 0U,
        ((registerValue(cfgr) >> 4U) & 0x0fU) < 8U
    );
}

void RccPeripheral::setAdcResetChangedCallback(std::function<void(bool, bool)> cb) {
    adc_reset_changed_ = std::move(cb);
    if (adc_reset_changed_) updateAdcResets();
}

void RccPeripheral::setClockDomainChangedCallback(ClockDomainCallback cb) {
    clock_domain_changed_ = std::move(cb);
}

void RccPeripheral::subscribeClockDomain(const std::string_view name, ClockDomainCallback cb) {
    if (!cb) return;
    auto normalized = normalizedName(name);
    const auto current = clockDomain(normalized);
    clock_subscriptions_.push_back(ClockSubscription{std::move(normalized), cb});
    cb(current);
}

ClockDomain RccPeripheral::clockDomain(const std::string_view name) const {
    const auto normalized = normalizedName(name);
    const auto it = std::find_if(clock_domains_.begin(), clock_domains_.end(),
        [&normalized](const ClockDomain& d) { return d.name == normalized; });
    if (it != clock_domains_.end()) return *it;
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
    const std::string_view name, const std::uint32_t enable_register,
    const std::uint32_t enable_bit, ClockGateCallback cb
) {
    if (!cb || enable_bit >= 32U) return;
    const bool enabled = clockGateEnabled(enable_register, enable_bit);
    gate_subscriptions_.push_back(
        GateSubscription{std::string(name), enable_register, enable_bit, cb, enabled});
    cb(enabled);
}

void RccPeripheral::subscribePeripheralReset(
    const std::string_view name, const std::uint32_t reset_register,
    const std::uint32_t reset_bit, PeripheralResetCallback cb
) {
    if (!cb || reset_bit >= 32U) return;
    reset_subscriptions_.push_back(
        ResetSubscription{std::string(name), reset_register, reset_bit, std::move(cb)});
}

bool RccPeripheral::clockGateEnabled(
    const std::uint32_t reg, const std::uint32_t bit
) const noexcept {
    return bit < 32U && ((registerValue(reg) >> bit) & 1U) != 0U;
}

bool RccPeripheral::resetAsserted(
    const std::uint32_t reg, const std::uint32_t bit
) const noexcept {
    return bit < 32U && ((registerValue(reg) >> bit) & 1U) != 0U;
}

void RccPeripheral::setWatchdogResetCause(const bool window) {
    setResetCause(window ? ResetCause::window_watchdog : ResetCause::watchdog);
}

void RccPeripheral::setResetCause(const ResetCause cause) {
    static constexpr std::array<std::uint32_t, 7> bits{
        iwdgrstf, wwdgrstf, sftrstf, pinrstf, borrstf, lpwrrstf, oblrstf,
    };
    const std::uint32_t bit = bits[static_cast<std::size_t>(cause)];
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
    if (!present) setOscillatorReady(Oscillator::hse, false);
    else if ((registerValue(cr) & hseon) != 0U) setOscillatorEnabled(Oscillator::hse, true);
}

void RccPeripheral::setClockDiagnosticCallback(ClockDiagnosticCallback cb) {
    clock_diagnostic_callback_ = std::move(cb);
}

void RccPeripheral::storeRegister(
    const std::uint32_t word_offset, const std::uint32_t previous,
    const std::uint32_t value, const std::uint32_t, const mem::AccessContext&
) {
    if (word_offset == pllcfgr && (registerValue(cr) & pllon) != 0U) {
        // RM0440 §7.4.4: PLLCFGR fields are write-protected while PLLON=1.
        diagnoseClock(word_offset, value, "PLLCFGR write ignored while PLLON");
        setRegister(pllcfgr, previous);
        return;
    }

    if (word_offset == csr) {
        // Bits 31:25 are hardware reset flags; RMVF (bit 23) clears them; bit 0 is LSION.
        std::uint32_t sanitized = (value & 1U) | (previous & reset_cause_mask);
        if ((value & rmvf) != 0U) sanitized &= ~reset_cause_mask;
        setRegister(csr, sanitized);
        setResetValue(csr, sanitized & reset_cause_mask);
    }

    const std::uint32_t current = word_offset == csr ? registerValue(csr) : value;
    updateOscillatorTransitions(word_offset, previous, current);

    if (word_offset == cr || word_offset == bdcr || word_offset == csr || word_offset == crrcr) {
        updateClockReadyBits();
    } else if (word_offset == cicr) {
        setRegister(cifr, registerValue(cifr) & ~current);
        setRegister(cicr, 0U);
    }

    const bool core_reg = word_offset == cr || word_offset == cfgr || word_offset == pllcfgr;
    if (core_reg) updateSystemClock();
    if (core_reg || word_offset == ccipr || word_offset == ahb2enr) updateAdcClocks();
    if (word_offset == ahb2rstr) updateAdcResets();
    if (contains(reset_registers, word_offset)) {
        for (std::size_t i = 0U; i < reset_subscriptions_.size(); ++i) {
            const auto& sub = reset_subscriptions_[i];
            const std::uint32_t bit = 1U << sub.reset_bit;
            if (sub.reset_register != word_offset || (current & bit) == 0U || (previous & bit) != 0U) {
                continue;
            }
            traceEvent("peripheral_reset", {{"name", sub.name}});
            const auto cb = sub.callback;
            cb();
        }
    }
    if (contains(gate_registers, word_offset)) {
        for (std::size_t i = 0U; i < gate_subscriptions_.size(); ++i) {
            auto& sub = gate_subscriptions_[i];
            if (sub.enable_register != word_offset) continue;
            const bool enabled = ((current >> sub.enable_bit) & 1U) != 0U;
            if (enabled == sub.last_enabled) continue;
            sub.last_enabled = enabled;
            const auto cb = sub.callback;
            cb(enabled);
        }
    }
    if (core_reg || word_offset == ccipr || word_offset == bdcr || word_offset == csr
        || word_offset == crrcr || word_offset == ahb2enr) {
        recomputeClockGraph();
    }
}

void RccPeripheral::onReset() {
    for (const Oscillator osc : {
             Oscillator::hsi, Oscillator::hse, Oscillator::pll,
             Oscillator::lsi, Oscillator::lse, Oscillator::hsi48}) {
        oscillatorEvent(osc).cancel();
    }

    const std::uint64_t previous_clock = system_clock_hz_;
    system_clock_hz_ = hclk_hz_ = hsi_hz;
    detail::setOperatingSystemClock(hsi_hz);
    detail::setOperatingHclk(hsi_hz);
    adc12_clock_hz_ = adc345_clock_hz_ = 0U;
    hsi_ready_ = (registerValue(cr) & hsion) != 0U;
    hse_ready_ = pll_ready_ = lsi_ready_ = lse_ready_ = hsi48_ready_ = false;

    updateClockReadyBits();
    updateAdcClocks(true);
    updateAdcResets();
    recomputeClockGraph();
    if (previous_clock != system_clock_hz_ && clock_changed_) {
        traceEvent("clock_change", {{"frequency_hz", std::to_string(system_clock_hz_)}});
        clock_changed_(system_clock_hz_);
    }
}

void RccPeripheral::updateOscillatorTransitions(
    const std::uint32_t word_offset, const std::uint32_t previous, const std::uint32_t value
) {
    const auto toggled = [previous, value](const std::uint32_t bit) {
        return ((previous ^ value) & bit) != 0U;
    };
    const auto on = [value](const std::uint32_t bit) { return (value & bit) != 0U; };

    if (word_offset == cr) {
        if (toggled(hsion)) {
            const std::uint32_t sws = (registerValue(cfgr) >> 2U) & 0x3U;
            const bool in_use = sws == 1U || (sws == 3U && (registerValue(pllcfgr) & 0x3U) == 2U);
            if (!on(hsion) && in_use) setRegister(cr, registerValue(cr) | hsion);
            else setOscillatorEnabled(Oscillator::hsi, on(hsion));
        }
        if (toggled(hseon)) setOscillatorEnabled(Oscillator::hse, on(hseon) && hse_present_);
        if (toggled(pllon)) {
            if (!on(pllon)) {
                setOscillatorEnabled(Oscillator::pll, false);
            } else {
                std::string reason;
                const bool valid = pllConfigurationValid(reason);
                if (!valid) diagnoseClock(pllcfgr, registerValue(pllcfgr), std::move(reason));
                setOscillatorEnabled(Oscillator::pll, valid);
            }
        }
    } else if (word_offset == bdcr && toggled(1U)) {
        setOscillatorEnabled(Oscillator::lse, on(1U));
    } else if (word_offset == csr && toggled(1U)) {
        setOscillatorEnabled(Oscillator::lsi, on(1U));
    } else if (word_offset == crrcr && toggled(1U)) {
        setOscillatorEnabled(Oscillator::hsi48, on(1U));
    } else if (word_offset == pllcfgr) {
        std::string reason;
        const bool valid = pllConfigurationValid(reason);
        if (!valid) diagnoseClock(pllcfgr, registerValue(pllcfgr), std::move(reason));
        if ((registerValue(cr) & pllon) != 0U) setOscillatorEnabled(Oscillator::pll, valid);
    }
}

void RccPeripheral::setOscillatorEnabled(const Oscillator osc, const bool enabled) {
    if (!enabled) {
        oscillatorEvent(osc).cancel();
        setOscillatorReady(osc, false);
        return;
    }
    static constexpr std::array<bool RccPeripheral::*, 6> ready_fields{
        &RccPeripheral::hsi_ready_, &RccPeripheral::hse_ready_, &RccPeripheral::pll_ready_,
        &RccPeripheral::lsi_ready_, &RccPeripheral::lse_ready_, &RccPeripheral::hsi48_ready_,
    };
    const auto idx = static_cast<std::size_t>(osc);
    if (this->*ready_fields[idx]) return;

    static constexpr std::array<sim::SimTimeNs OscillatorStartupDelays::*, 6> delay_fields{
        &OscillatorStartupDelays::hsi, &OscillatorStartupDelays::hse,
        &OscillatorStartupDelays::pll, &OscillatorStartupDelays::lsi,
        &OscillatorStartupDelays::lse, &OscillatorStartupDelays::hsi48,
    };
    const sim::SimTimeNs delay = startup_delays_.*delay_fields[idx];
    if (delay == 0U || eventLoop() == nullptr) {
        setOscillatorReady(osc, true);
        return;
    }
    auto& ev = oscillatorEvent(osc);
    ev.cancel();
    static_cast<void>(ev.scheduleAfter(delay, [this, osc] { setOscillatorReady(osc, true); }));
    updateClockReadyBits();
}

void RccPeripheral::setOscillatorReady(const Oscillator osc, const bool ready) {
    static constexpr std::array<bool RccPeripheral::*, 6> ready_fields{
        &RccPeripheral::hsi_ready_, &RccPeripheral::hse_ready_, &RccPeripheral::pll_ready_,
        &RccPeripheral::lsi_ready_, &RccPeripheral::lse_ready_, &RccPeripheral::hsi48_ready_,
    };
    static constexpr std::array<const char*, 6> names{"HSI", "HSE", "PLL", "LSI", "LSE", "HSI48"};
    const auto idx = static_cast<std::size_t>(osc);
    bool& target = this->*ready_fields[idx];
    if (target == ready) return;
    target = ready;
    traceEvent("clock_ready", {{"oscillator", names[idx]}, {"ready", ready ? "1" : "0"}});
    updateClockReadyBits();
    updateSystemClock();
    updateAdcClocks();
    recomputeClockGraph();
}

sim::ScheduledEvent& RccPeripheral::oscillatorEvent(const Oscillator osc) noexcept {
    static constexpr std::array<sim::ScheduledEvent RccPeripheral::*, 6> events{
        &RccPeripheral::hsi_ready_event_, &RccPeripheral::hse_ready_event_,
        &RccPeripheral::pll_ready_event_, &RccPeripheral::lsi_ready_event_,
        &RccPeripheral::lse_ready_event_, &RccPeripheral::hsi48_ready_event_,
    };
    return this->*events[static_cast<std::size_t>(osc)];
}

bool RccPeripheral::pllConfigurationValid(std::string& reason) const {
    const auto fail = [&reason](const char* const msg) { reason = msg; return false; };
    const std::uint32_t cfg = registerValue(pllcfgr);
    const std::uint32_t src = cfg & 0x3U;
    if (src != 2U && src != 3U) return fail("PLL source is reserved or disabled");
    if (src == 3U && !hse_present_) return fail("PLL source HSE is unavailable");

    const std::uint64_t src_hz = src == 2U ? hsi_hz : hse_hz_;
    const std::uint64_t div_m = ((cfg >> 4U) & 0x0fU) + 1U;
    if (src_hz < 2'660'000U * div_m || src_hz > 16'000'000U * div_m) {
        return fail("PLL input is outside the 2.66-16 MHz range");
    }
    const std::uint64_t mul_n = (cfg >> 8U) & 0x7fU;
    if (mul_n < 8U) return fail("PLLN is outside the supported range");

    const std::uint64_t vco_hz = (src_hz / div_m) * mul_n;
    const bool range2 = detail::operatingRange2();
    if (vco_hz < 96'000'000U || vco_hz > (range2 ? 128'000'000U : 344'000'000U)) {
        return fail(range2
            ? "PLL VCO is outside the 96-128 MHz Range 2 window"
            : "PLL VCO is outside the 96-344 MHz Range 1 window");
    }

    const std::uint64_t out_max = detail::operatingLimitHz();
    if ((cfg & (1U << 16U)) != 0U) {
        const std::uint64_t div_p = pllPDivider(cfg);
        if (div_p == 0U) return fail("PLLP divider encoding is reserved");
        if (vco_hz / div_p > out_max) return fail("PLLP output exceeds the voltage-range limit");
    }
    if ((cfg & (1U << 20U)) != 0U
        && vco_hz / (2U * (((cfg >> 21U) & 0x3U) + 1U)) > out_max) {
        return fail("PLLQ output exceeds the voltage-range limit");
    }
    if ((cfg & (1U << 24U)) != 0U
        && vco_hz / (2U * (((cfg >> 25U) & 0x3U) + 1U)) > out_max) {
        return fail("PLLR output exceeds the voltage-range limit");
    }
    reason.clear();
    return true;
}

void RccPeripheral::diagnoseClock(
    const std::uint32_t offset, const std::uint32_t value, std::string reason
) {
    ClockDiagnostic diag{offset, value, std::move(reason)};
    last_clock_diagnostic_ = diag;
    traceEvent("clock_diagnostic", {
        {"offset", std::to_string(diag.offset)},
        {"value", std::to_string(diag.value)},
        {"reason", diag.reason},
    });
    if (clock_diagnostic_callback_) clock_diagnostic_callback_(diag);
}

void RccPeripheral::updateClockReadyBits() {
    std::uint32_t v = registerValue(cr);
    v = setBitIf(v, msirdy, (v & msion) != 0U);
    v = setBitIf(v, hsirdy, (v & hsion) != 0U && hsi_ready_);
    v = setBitIf(v, hserdy, (v & hseon) != 0U && hse_present_ && hse_ready_);
    v = setBitIf(v, pllrdy, (v & pllon) != 0U && pll_ready_);
    setRegister(cr, v);

    const auto sync = [this](const std::uint32_t reg, const bool ready) {
        const std::uint32_t cur = registerValue(reg);
        setRegister(reg, setBitIf(cur, 1U << 1U, (cur & 1U) != 0U && ready));
    };
    sync(bdcr, lse_ready_);
    sync(csr, lsi_ready_);
    sync(crrcr, hsi48_ready_);
}

std::uint64_t RccPeripheral::pllClockHz() const noexcept {
    const std::uint32_t cfg = registerValue(pllcfgr);
    const std::uint32_t sel = cfg & 0x3U;
    const std::uint64_t src_hz = sel == 1U ? 4'000'000U
        : sel == 2U ? hsi_hz : (sel == 3U ? hse_hz_ : 0U);
    if (src_hz == 0U) return hsi_hz;
    const std::uint64_t m = ((cfg >> 4U) & 0x0fU) + 1U;
    const std::uint64_t n = std::max<std::uint64_t>((cfg >> 8U) & 0x7fU, 1U);
    const std::uint64_t r = 2U * (((cfg >> 25U) & 0x3U) + 1U);
    return (src_hz / m) * n / r;
}

std::uint64_t RccPeripheral::pllQClockHz() const noexcept {
    const std::uint32_t cfg = registerValue(pllcfgr);
    const std::uint32_t sel = cfg & 0x3U;
    const std::uint64_t src_hz = sel == 2U ? hsi_hz : (sel == 3U && hse_present_ ? hse_hz_ : 0U);
    const std::uint64_t n = (cfg >> 8U) & 0x7fU;
    if (src_hz == 0U || n == 0U) return 0U;
    const std::uint64_t m = ((cfg >> 4U) & 0x0fU) + 1U;
    const std::uint64_t q = 2U * (((cfg >> 21U) & 0x3U) + 1U);
    return (src_hz / m) * n / q;
}

std::uint64_t RccPeripheral::adcKernelClockHz(const std::uint32_t selector) const noexcept {
    if (selector == 0U || selector == 3U) return 0U;
    if (selector == 2U) return system_clock_hz_;
    const std::uint32_t cfg = registerValue(pllcfgr);
    const std::uint32_t osc = registerValue(cr);
    if ((cfg & (1U << 16U)) == 0U || (osc & (pllon | pllrdy)) != (pllon | pllrdy)) return 0U;
    const std::uint32_t src = cfg & 0x3U;
    const std::uint64_t src_hz = (src == 2U && (osc & hsirdy) != 0U) ? hsi_hz
        : ((src == 3U && (osc & hserdy) != 0U) ? hse_hz_ : 0U);
    const std::uint64_t p = pllPDivider(cfg);
    if (src_hz == 0U || p == 0U) return 0U;
    const std::uint64_t m = ((cfg >> 4U) & 0x0fU) + 1U;
    const std::uint64_t n = std::max<std::uint64_t>((cfg >> 8U) & 0x7fU, 1U);
    return (src_hz * n) / (m * p);
}

void RccPeripheral::updateAdcClocks(const bool force_callback) {
    const std::uint64_t prev_hclk = hclk_hz_;
    const std::uint32_t hpre = (registerValue(cfgr) >> 4U) & 0x0fU;
    hclk_hz_ = system_clock_hz_ / hpreDivider(hpre);
    detail::setOperatingHclk(hclk_hz_);
    const std::uint32_t ccipr_val = registerValue(ccipr);
    const std::uint32_t ahb2_val = registerValue(ahb2enr);
    const bool adc12_en = (ahb2_val & (1U << 13U)) != 0U;
    const bool adc345_en = (ahb2_val & (1U << 14U)) != 0U;
    const bool hpre_div1 = hpre < 8U;
    const std::uint64_t adc12 = adcKernelClockHz((ccipr_val >> 28U) & 0x3U);
    const std::uint64_t adc345 = adcKernelClockHz((ccipr_val >> 30U) & 0x3U);
    if (!force_callback && prev_hclk == hclk_hz_
        && adc12 == adc12_clock_hz_ && adc345 == adc345_clock_hz_
        && adc12_en == adc12_enabled_ && adc345_en == adc345_enabled_
        && hpre_div1 == hpre_div1_allowed_) {
        return;
    }
    adc12_clock_hz_ = adc12;
    adc345_clock_hz_ = adc345;
    adc12_enabled_ = adc12_en;
    adc345_enabled_ = adc345_en;
    hpre_div1_allowed_ = hpre_div1;
    if (adc_clock_changed_) {
        adc_clock_changed_(
            hclk_hz_, adc12_clock_hz_, adc345_clock_hz_,
            adc12_enabled_, adc345_enabled_, hpre_div1_allowed_);
    }
}

void RccPeripheral::updateAdcResets() {
    if (!adc_reset_changed_) return;
    const std::uint32_t resets = registerValue(ahb2rstr);
    adc_reset_changed_((resets & (1U << 13U)) != 0U, (resets & (1U << 14U)) != 0U);
}

void RccPeripheral::updateSystemClock() {
    const std::uint32_t cfg = registerValue(cfgr);
    const std::uint32_t selected = cfg & 0x3U;
    if (selected == 0U) return; // RM0440 §7.4.3: SW=00 is reserved.

    std::uint64_t next_clock = system_clock_hz_;
    std::uint32_t actual_source = (cfg >> 2U) & 0x3U;
    const std::uint64_t maximum = detail::operatingLimitHz();
    const auto accept = [this, selected, maximum](const std::uint64_t hz, const char* const src) {
        if (hz <= maximum) return true;
        diagnoseClock(cfgr, selected, std::string(src) + " exceeds the voltage-range SYSCLK limit");
        return false;
    };

    if (selected == 1U) {
        if (hsi_ready_ || startup_delays_.hsi == 0U) {
            next_clock = hsi_hz;
            actual_source = 1U;
        }
    } else if (selected == 2U) {
        if (hse_present_ && (hse_ready_ || startup_delays_.hse == 0U)) {
            if (accept(hse_hz_, "HSE")) {
                next_clock = hse_hz_;
                actual_source = 2U;
            }
        } else if (!hse_present_) {
            if ((registerValue(cr) & csson) != 0U) {
                setRegister(cifr, registerValue(cifr) | cssf);
                setRegister(cfgr, (registerValue(cfgr) & ~0x0fU) | 0x5U);
            }
            next_clock = hsi_hz;
            actual_source = 1U;
        }
    } else {
        std::string reason;
        const std::uint32_t pll_cfg = registerValue(pllcfgr);
        if ((pll_cfg & (1U << 24U)) == 0U) {
            diagnoseClock(pllcfgr, pll_cfg, "PLLREN is clear; PLLR cannot feed SYSCLK");
        } else if (pllConfigurationValid(reason) && (pll_ready_ || startup_delays_.pll == 0U)) {
            const std::uint64_t pll_hz = pllClockHz();
            if (pll_hz != 0U && accept(pll_hz, "PLL")) {
                next_clock = pll_hz;
                actual_source = 3U;
            }
        } else if (!reason.empty()) {
            diagnoseClock(pllcfgr, pll_cfg, std::move(reason));
        }
    }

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
    const std::uint32_t cr_val = registerValue(cr);
    const std::uint32_t cfgr_val = registerValue(cfgr);
    const std::uint32_t ccipr_val = registerValue(ccipr);
    const std::uint32_t ppre1 = (cfgr_val >> 8U) & 0x7U;
    const std::uint32_t ppre2 = (cfgr_val >> 11U) & 0x7U;
    const std::uint64_t apb1_hz = hclk_hz_ / ppreDivider(ppre1);
    const std::uint64_t apb2_hz = hclk_hz_ / ppreDivider(ppre2);
    const std::uint64_t tim1_hz = ppreDivider(ppre1) == 1U ? apb1_hz : apb1_hz * 2U;
    const std::uint64_t tim2_hz = ppreDivider(ppre2) == 1U ? apb2_hz : apb2_hz * 2U;

    const auto usart_hz = [&](const std::uint32_t inst) noexcept -> std::uint64_t {
        const std::uint32_t sel = (ccipr_val >> ((inst - 1U) * 2U)) & 0x3U;
        if (sel <= 1U) return inst == 1U ? apb2_hz : apb1_hz;
        return sel == 2U ? system_clock_hz_ : (hsi_ready_ ? hsi_hz : 0U);
    };
    const std::uint64_t usart1_hz = usart_hz(1U);
    const std::uint64_t usart2_hz = usart_hz(2U);
    const std::uint64_t usart3_hz = usart_hz(3U);

    const std::uint64_t fdcan_hz = [&]() noexcept -> std::uint64_t {
        switch ((ccipr_val >> 24U) & 0x3U) {
        case 0U: return (hse_present_ && hse_ready_) ? hse_hz_ : 0U;
        case 1U: {
            const std::uint32_t cfg = registerValue(pllcfgr);
            const std::uint32_t src = cfg & 0x3U;
            if (!pll_ready_ || (src != 2U && src != 3U)
                || (src == 3U && !hse_present_) || ((cfg >> 8U) & 0x7fU) < 8U) {
                return 0U;
            }
            return pllQClockHz();
        }
        case 2U: return apb1_hz;
        default: return 0U;
        }
    }();
    const std::uint32_t usb_sel = (ccipr_val >> 26U) & 0x3U;
    const std::uint64_t usb_hz = usb_sel == 0U ? (hsi48_ready_ ? hsi48_hz : 0U)
        : (usb_sel == 1U && pll_ready_ ? pllQClockHz() : 0U);
    const std::uint32_t rtc_sel = (registerValue(bdcr) >> 8U) & 0x3U;
    const std::uint64_t rtc_hz = rtc_sel == 1U ? (lse_ready_ ? lse_hz : 0U)
        : rtc_sel == 2U ? (lsi_ready_ ? lsi_hz : 0U)
        : (rtc_sel == 3U && hse_present_ && hse_ready_ ? hse_hz_ / 32U : 0U);

    std::string pll_reason;
    const bool pll_valid = pllConfigurationValid(pll_reason);
    const std::array<std::uint64_t, node_count> hz{
        ((cr_val & hsion) != 0U && hsi_ready_) ? hsi_hz : 0U,
        ((cr_val & hseon) != 0U && hse_present_ && hse_ready_) ? hse_hz_ : 0U,
        ((registerValue(csr) & 1U) != 0U && lsi_ready_) ? lsi_hz : 0U,
        ((registerValue(bdcr) & 1U) != 0U && lse_ready_) ? lse_hz : 0U,
        ((registerValue(crrcr) & 1U) != 0U && hsi48_ready_) ? hsi48_hz : 0U,
        ((cr_val & pllon) != 0U && pll_ready_ && pll_valid) ? pllClockHz() : 0U,
        system_clock_hz_, hclk_hz_, apb1_hz, apb2_hz,
        adc12_clock_hz_, adc345_clock_hz_, fdcan_hz, usb_hz, rtc_hz,
    };
    for (std::size_t i = 0U; i < node_count; ++i) {
        clock_nodes_[i].hz = hz[i];
        clock_nodes_[i].enabled = hz[i] != 0U;
    }

    const std::array<std::pair<std::string_view, std::uint64_t>, 27> domains{{
        {"hsi", hz[node_hsi]}, {"hse", hz[node_hse]}, {"lsi", hz[node_lsi]},
        {"lse", hz[node_lse]}, {"hsi48", hz[node_hsi48]}, {"pll", hz[node_pll]},
        {"sysclk", hz[node_sysclk]}, {"ahb", hz[node_ahb]}, {"hclk", hz[node_ahb]},
        {"apb1", hz[node_apb1]}, {"apb2", hz[node_apb2]}, {"pclk", hz[node_apb1]},
        {"pclk1", hz[node_apb1]}, {"pclk2", hz[node_apb2]}, {"tim_clk", tim1_hz},
        {"tim_clk_apb1", tim1_hz}, {"tim_clk_apb2", tim2_hz}, {"usart1_clk", usart1_hz},
        {"usart2_clk", usart2_hz}, {"usart3_clk", usart3_hz}, {"uart_clk", usart1_hz},
        {"adc12_clk", hz[node_adc12]}, {"adc345_clk", hz[node_adc345]},
        {"fdcan_clk", fdcan_hz}, {"usb", usb_hz}, {"usb48", usb_hz}, {"rtc", rtc_hz},
    }};
    std::vector<ClockDomain> next;
    next.reserve(domains.size());
    for (const auto [name, rate] : domains) {
        next.push_back(ClockDomain{std::string(name), rate, rate != 0U});
    }

    auto previous = std::move(clock_domains_);
    clock_domains_ = std::move(next);
    for (const ClockDomain& domain : clock_domains_) {
        const auto old = std::find_if(previous.begin(), previous.end(),
            [&domain](const ClockDomain& c) { return c.name == domain.name; });
        if (old != previous.end() && old->hz == domain.hz && old->enabled == domain.enabled) {
            continue;
        }
        for (std::size_t i = 0U; i < clock_subscriptions_.size(); ++i) {
            const auto& sub = clock_subscriptions_[i];
            if (sub.name != domain.name) continue;
            const auto cb = sub.callback;
            if (cb) cb(domain);
        }
        if (clock_domain_changed_) clock_domain_changed_(domain);
    }
}

} // namespace fil::stm32g4
