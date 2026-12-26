#include "fil/cortexm/system_control.hpp"
#include "fil/debug/itm.hpp"

#include <bit>
#include <cstdint>
#include <string>

namespace fil::cortexm {
namespace {
constexpr std::uint32_t system_base = 0xe0000000U;

template <std::size_t N>
std::uint32_t readPriorityWord(const std::array<std::uint8_t, N>& arr, const std::size_t off) noexcept {
    return static_cast<std::uint32_t>(arr[off])
        | (static_cast<std::uint32_t>(arr[off + 1U]) << 8U)
        | (static_cast<std::uint32_t>(arr[off + 2U]) << 16U)
        | (static_cast<std::uint32_t>(arr[off + 3U]) << 24U);
}

template <std::size_t N>
void writePriorityWord(std::array<std::uint8_t, N>& arr, const std::size_t off,
                       const std::uint32_t value, const std::uint32_t lane_mask) noexcept {
    for (std::size_t i = 0U; i < 4U; ++i) {
        if ((lane_mask & (0xffU << (i * 8U))) != 0U) { arr[off + i] = static_cast<std::uint8_t>(value >> (i * 8U)) & 0xf0U; }
    }
}
} // namespace

SystemControl::SystemControl(const std::uint32_t vector_base) { reset(vector_base); }

void SystemControl::reset(const std::uint32_t vector_base) {
    nvic_enable_.fill(0); nvic_pending_.fill(0); nvic_active_.fill(0);
    nvic_lines_.fill(0); nvic_priority_.fill(0); system_priority_.fill(0);
    systick_ctrl_ = systick_load_ = systick_value_ = systick_cycles_to_wrap_ = systick_cycle_remainder_ = 0U;
    systick_count_flag_ = false;
    vtor_ = vector_base & 0xffffff80U;
    aircr_ = scr_ = shcsr_ = cfsr_ = hfsr_ = mmfar_ = bfar_ = cpacr_ = demcr_ = 0U;
    cpacr_configured_ = false;
    itm_trace_enable_ = itm_trace_control_ = 0U;
    ccr_ = 0x00000200U;
    fpccr_ = fpccr_aspen | fpccr_lspen;
    fpcar_ = fpdcsr_ = dfsr_ = afsr_ = 0U;
    fpb_ctrl_ = 0x00000150U;
    fpb_comparators_.fill(0);
    dwt_ctrl_ = 0x40000000U;
    dwt_cyccnt_ = 0U;
    active_exception_ = 0U;
    nmi_pending_ = pendsv_pending_ = systick_pending_ = external_pending_enabled_ = reset_requested_ = false;
    csselr_ = m33_mpu_ctrl_ = m33_mpu_rnr_ = m33_mpu_rbar_ = m33_mpu_rlar_ = 0U;
    m33_rbar_.fill(0); m33_rlar_.fill(0);
    m33_mair0_ = m33_mair1_ = 0U;
    m33_sau_ctrl_ = m33_sau_rnr_ = m33_sau_rbar_ = m33_sau_rlar_ = 0U;
}

void SystemControl::advanceCycles(const std::uint64_t cycles) {
    if ((dwt_ctrl_ & 1U) != 0U) dwt_cyccnt_ += static_cast<std::uint32_t>(cycles);
    if ((systick_ctrl_ & 1U) == 0U || systick_load_ == 0U || cycles == 0U) return;
    std::uint64_t ticks = cycles;
    if ((systick_ctrl_ & 4U) == 0U) {
        const std::uint64_t total = cycles + systick_cycle_remainder_;
        ticks = total / 8U;
        systick_cycle_remainder_ = static_cast<std::uint32_t>(total % 8U);
    } else { systick_cycle_remainder_ = 0U; }
    if (ticks == 0U) return;
    const std::uint32_t period = systick_load_ + 1U;
    if (systick_cycles_to_wrap_ == 0U) systick_cycles_to_wrap_ = period;
    if (ticks < systick_cycles_to_wrap_) {
        systick_cycles_to_wrap_ -= static_cast<std::uint32_t>(ticks);
        systick_value_ = systick_cycles_to_wrap_ - 1U;
        return;
    }
    const std::uint64_t rem = (ticks - systick_cycles_to_wrap_) % period;
    systick_count_flag_ = true;
    if ((systick_ctrl_ & 2U) != 0U) systick_pending_ = true;
    systick_cycles_to_wrap_ = rem == 0U ? period : period - static_cast<std::uint32_t>(rem);
    systick_value_ = systick_cycles_to_wrap_ - 1U;
}

std::optional<std::uint64_t> SystemControl::cyclesUntilSysTickInterrupt() const noexcept {
    if (systick_pending_) return 0U;
    if ((systick_ctrl_ & 3U) != 3U || systick_load_ == 0U) return std::nullopt;
    const std::uint64_t ticks = systick_cycles_to_wrap_ == 0U ? static_cast<std::uint64_t>(systick_load_) + 1U : systick_cycles_to_wrap_;
    return (systick_ctrl_ & 4U) != 0U ? ticks : ticks * 8U - systick_cycle_remainder_;
}

void SystemControl::pend(const std::uint16_t n) {
    if (n == static_cast<std::uint16_t>(ExceptionNumber::nmi)) nmi_pending_ = true;
    else if (n == static_cast<std::uint16_t>(ExceptionNumber::pend_sv)) pendsv_pending_ = true;
    else if (n == static_cast<std::uint16_t>(ExceptionNumber::sys_tick)) systick_pending_ = true;
    else if (n >= 16U && n < 256U) {
        const auto irq = static_cast<std::uint16_t>(n - 16U);
        nvic_pending_[irq / 32U] |= std::uint32_t{1} << (irq % 32U);
        refreshPendingSummary();
    }
}

void SystemControl::setInterruptLine(const std::uint16_t irq, const bool asserted) {
    if (irq >= 240U) return;
    const std::uint32_t mask = std::uint32_t{1} << (irq % 32U);
    auto& lines = nvic_lines_[irq / 32U];
    const bool was = (lines & mask) != 0U;
    lines = asserted ? (lines | mask) : (lines & ~mask);
    if (asserted && !was) nvic_pending_[irq / 32U] |= mask;
    refreshPendingSummary();
}

void SystemControl::clearPending(const std::uint16_t n) {
    if (n == static_cast<std::uint16_t>(ExceptionNumber::nmi)) nmi_pending_ = false;
    else if (n == static_cast<std::uint16_t>(ExceptionNumber::pend_sv)) pendsv_pending_ = false;
    else if (n == static_cast<std::uint16_t>(ExceptionNumber::sys_tick)) systick_pending_ = false;
    else if (n >= 16U && n < 256U) {
        const auto irq = static_cast<std::uint16_t>(n - 16U);
        nvic_pending_[irq / 32U] &= ~(std::uint32_t{1} << (irq % 32U));
        refreshPendingSummary();
    }
}

void SystemControl::enter(const std::uint16_t n) {
    active_exception_ = n;
    if (n >= 16U && n < 256U) nvic_active_[(n - 16U) / 32U] |= std::uint32_t{1} << ((n - 16U) % 32U);
    clearPending(n);
}

void SystemControl::resume(const std::uint16_t n) noexcept { active_exception_ = n; }

void SystemControl::leave(const std::uint16_t n) {
    if (n >= 16U && n < 256U) nvic_active_[(n - 16U) / 32U] &= ~(std::uint32_t{1} << ((n - 16U) % 32U));
    if (active_exception_ == n) active_exception_ = 0U;
    refreshPendingSummary();
}

void SystemControl::refreshPendingSummary() noexcept {
    external_pending_enabled_ = false;
    for (std::size_t i = 0U; i < nvic_pending_.size(); ++i) {
        nvic_pending_[i] |= nvic_lines_[i] & ~nvic_active_[i];
        if ((nvic_pending_[i] & nvic_enable_[i]) != 0U) external_pending_enabled_ = true;
    }
}

bool SystemControl::isPending(const std::uint16_t n) const noexcept {
    if (n == static_cast<std::uint16_t>(ExceptionNumber::nmi)) return nmi_pending_;
    if (n == static_cast<std::uint16_t>(ExceptionNumber::pend_sv)) return pendsv_pending_;
    if (n == static_cast<std::uint16_t>(ExceptionNumber::sys_tick)) return systick_pending_;
    if (n < 16U || n >= 256U) return false;
    return (nvic_pending_[(n - 16U) / 32U] & (std::uint32_t{1} << ((n - 16U) % 32U))) != 0U;
}

bool SystemControl::isEnabled(const std::uint16_t n) const noexcept {
    if (n < 16U) return true;
    if (n >= 256U) return false;
    return (nvic_enable_[(n - 16U) / 32U] & (std::uint32_t{1} << ((n - 16U) % 32U))) != 0U;
}

std::uint8_t SystemControl::priority(const std::uint16_t n) const noexcept {
    if (n >= 4U && n <= 15U) return system_priority_[n - 4U];
    if (n >= 16U && n < 256U) return nvic_priority_[n - 16U];
    return 0U;
}

std::int32_t SystemControl::exceptionPriority(const std::uint16_t n) const noexcept {
    if (n == static_cast<std::uint16_t>(ExceptionNumber::nmi)) return -2;
    if (n == static_cast<std::uint16_t>(ExceptionNumber::hard_fault)) return -1;
    return static_cast<std::int32_t>(priority(n));
}

bool SystemControl::canTake(
    const std::uint16_t n, const std::uint32_t primask, const std::uint32_t basepri, const std::uint32_t faultmask) const noexcept {
    if (n == static_cast<std::uint16_t>(ExceptionNumber::nmi)) {
        return active_exception_ != static_cast<std::uint16_t>(ExceptionNumber::nmi);
    }
    if (faultmask != 0U) return false;
    if (n == static_cast<std::uint16_t>(ExceptionNumber::hard_fault)) {
        return active_exception_ != static_cast<std::uint16_t>(ExceptionNumber::nmi)
            && active_exception_ != static_cast<std::uint16_t>(ExceptionNumber::hard_fault);
    }
    if (primask != 0U) return false;
    if (active_exception_ != 0U && exceptionPriority(active_exception_) <= exceptionPriority(n)) return false;
    const std::uint32_t masked = basepri & 0xf0U;
    return masked == 0U || priority(n) < masked;
}

bool SystemControl::faultEnabled(const std::uint16_t n) const noexcept {
    if (n == static_cast<std::uint16_t>(ExceptionNumber::memory_management)) return memFaultEnabled();
    if (n == static_cast<std::uint16_t>(ExceptionNumber::bus_fault)) return busFaultEnabled();
    if (n == static_cast<std::uint16_t>(ExceptionNumber::usage_fault)) return usageFaultEnabled();
    return true;
}

std::optional<std::uint16_t> SystemControl::nextPending(
    const std::uint32_t primask, const std::uint32_t basepri, const std::uint32_t faultmask) const {
    if (!hasEnabledPending()) return std::nullopt;
    std::optional<std::uint16_t> best;
    std::int32_t best_prio = 0x100;
    const auto consider = [&](const std::uint16_t n) {
        if (!isPending(n) || !isEnabled(n) || !canTake(n, primask, basepri, faultmask)) return;
        const std::int32_t p = exceptionPriority(n);
        if (!best || p < best_prio || (p == best_prio && n < *best)) { best = n; best_prio = p; }
    };
    for (const auto n : {ExceptionNumber::nmi, ExceptionNumber::hard_fault, ExceptionNumber::pend_sv, ExceptionNumber::sys_tick}) {
        consider(static_cast<std::uint16_t>(n));
    }
    for (std::size_t w = 0U; w < nvic_pending_.size(); ++w) {
        for (std::uint32_t c = nvic_pending_[w] & nvic_enable_[w]; c != 0U; c &= c - 1U) {
            consider(static_cast<std::uint16_t>(16U + w * 32U + static_cast<std::size_t>(std::countr_zero(c))));
        }
    }
    return best;
}

bool SystemControl::consumeResetRequest() noexcept { const bool r = reset_requested_; reset_requested_ = false; return r; }

bool SystemControl::fpuEnabled() const noexcept { return (cpacr_ & 0x00f00000U) == 0x00f00000U; }
bool SystemControl::fpuAccessAllowed() const noexcept { return !cpacr_configured_ || fpuEnabled(); }

mem::BusFault SystemControl::accessFault(
    const std::uint32_t offset, const mem::AccessSize size, const mem::AccessContext& context, std::string message) {
    return {mem::BusFaultReason::device_error, system_base + offset, size, context, "cortexm-system", std::move(message)};
}

std::uint32_t SystemControl::readWord(const std::uint32_t off) {
    if (off >= 0x2008U && off < 0x2028U) return fpb_comparators_[(off - 0x2008U) / 4U];
    if (off >= 0xe100U && off < 0xe120U) return nvic_enable_[(off - 0xe100U) / 4U];
    if (off >= 0xe180U && off < 0xe1a0U) return nvic_enable_[(off - 0xe180U) / 4U];
    if (off >= 0xe200U && off < 0xe220U) return nvic_pending_[(off - 0xe200U) / 4U];
    if (off >= 0xe280U && off < 0xe2a0U) return nvic_pending_[(off - 0xe280U) / 4U];
    if (off >= 0xe300U && off < 0xe320U) return nvic_active_[(off - 0xe300U) / 4U];
    if (off >= 0xe400U && off < 0xe4f0U) return readPriorityWord(nvic_priority_, off - 0xe400U);
    if (off >= 0xed18U && off < 0xed24U) return readPriorityWord(system_priority_, off - 0xed18U);
    switch (off) {
    case 0x0e00U: return itm_trace_enable_;
    case 0xe004U: return 3U;
    case 0x0e80U: return itm_trace_control_;
    case 0x1000U: return dwt_ctrl_;
    case 0x1004U: return dwt_cyccnt_;
    case 0x2000U: return fpb_ctrl_;
    case 0xe010U: {
        const std::uint32_t v = (systick_ctrl_ & 7U) | (systick_count_flag_ ? (1U << 16U) : 0U);
        systick_count_flag_ = false;
        return v;
    }
    case 0xe014U: return systick_load_;
    case 0xe018U: return systick_value_;
    case 0xe01cU: return 0x3e8U;
    case 0xed00U: return cpu::mcuProfile(profile_).cpuid;
    case 0xed04U: {
        std::uint32_t v = active_exception_;
        if (nmi_pending_) v |= 1U << 31U;
        if (pendsv_pending_) v |= 1U << 28U;
        if (systick_pending_) v |= 1U << 26U;
        for (std::size_t i = 0U; i < nvic_pending_.size(); ++i) {
            if ((nvic_pending_[i] & nvic_enable_[i]) != 0U) { v |= 1U << 22U; break; }
        }
        if (const auto p = nextPending(0, 0, 0)) { v |= static_cast<std::uint32_t>(*p) << 12U; if (*p >= 16U) v |= 1U << 23U; }
        if (active_exception_ != 0U) {
            std::uint32_t cnt = 0U;
            for (const auto w : nvic_active_) cnt += static_cast<std::uint32_t>(std::popcount(w));
            if (cnt <= 1U) v |= 1U << 11U;
        }
        return v;
    }
    case 0xed08U: return vtor_;
    case 0xed0cU: return 0xfa050000U | (aircr_ & 0x00000700U);
    case 0xed10U: return scr_;
    case 0xed14U: return ccr_;
    case 0xed24U: return shcsr_;
    case 0xed28U: return cfsr_;
    case 0xed2cU: return hfsr_;
    case 0xed30U: return dfsr_;
    case 0xed34U: return mmfar_;
    case 0xed38U: return bfar_;
    case 0xed3cU: return afsr_;
    case 0xed88U: return cpacr_;
    case 0xedfcU: return demcr_;
    case 0xef34U: return fpccr_;
    case 0xef38U: return fpcar_;
    case 0xef3cU: return fpdcsr_;
    case 0xed78U: // CLIDR: Cortex-M7 has separate L1 instruction and data caches.
        return profile_ == cpu::MProfile::m7 ? 0x00000003U : 0U;
    case 0xed7cU: // CTR: 64-byte instruction and data cache lines.
        return profile_ == cpu::MProfile::m7 ? 0x80004004U : 0U;
    case 0xed80U: { // CCSIDR: 32 KiB, 4-way, 64-byte-line L1 cache selected by CSSELR.
        if (profile_ != cpu::MProfile::m7 || (csselr_ & ~1U) != 0U) return 0U;
        return (127U << 13U) | (3U << 3U) | 3U;
    }
    case 0xed84U: return profile_ == cpu::MProfile::m7 ? csselr_ : 0U;
    // ARMv8-M Mainline MPU and SAU register blocks (Cortex-M33).
    case 0xed90U: return profile_ == cpu::MProfile::m33 ? 0x00001000U : 0U; // 16 unified regions.
    case 0xed94U: return profile_ == cpu::MProfile::m33 ? m33_mpu_ctrl_ : 0U;
    case 0xed98U: return profile_ == cpu::MProfile::m33 ? m33_mpu_rnr_ : 0U;
    case 0xed9cU: return profile_ == cpu::MProfile::m33 ? m33_mpu_rbar_ : 0U;
    case 0xeda0U: return profile_ == cpu::MProfile::m33 ? m33_mpu_rlar_ : 0U;
    case 0xeda4U: return profile_ == cpu::MProfile::m33 ? m33_rbar_[0] : 0U;
    case 0xeda8U: return profile_ == cpu::MProfile::m33 ? m33_rlar_[0] : 0U;
    case 0xedacU: return profile_ == cpu::MProfile::m33 ? m33_rbar_[1] : 0U;
    case 0xedb0U: return profile_ == cpu::MProfile::m33 ? m33_rlar_[1] : 0U;
    case 0xedb4U: return profile_ == cpu::MProfile::m33 ? m33_rbar_[2] : 0U;
    case 0xedb8U: return profile_ == cpu::MProfile::m33 ? m33_rlar_[2] : 0U;
    case 0xedc0U: return profile_ == cpu::MProfile::m33 ? m33_mair0_ : 0U;
    case 0xedc4U: return profile_ == cpu::MProfile::m33 ? m33_mair1_ : 0U;
    case 0xedd0U: return profile_ == cpu::MProfile::m33 ? 0x00000008U : 0U; // 8 SAU regions.
    case 0xedd4U: return profile_ == cpu::MProfile::m33 ? m33_sau_ctrl_ : 0U;
    case 0xedd8U: return profile_ == cpu::MProfile::m33 ? m33_sau_rnr_ : 0U;
    case 0xeddcU: return profile_ == cpu::MProfile::m33 ? m33_sau_rbar_ : 0U;
    case 0xede0U: return profile_ == cpu::MProfile::m33 ? m33_sau_rlar_ : 0U;
    default: return 0U;
    }
}

void SystemControl::writeWord(const std::uint32_t off, const std::uint32_t val, const std::uint32_t mask) {
    const auto merge = [=](const std::uint32_t old) { return (old & ~mask) | (val & mask); };
    if (off >= 0x2008U && off < 0x2028U) { fpb_comparators_[(off - 0x2008U) / 4U] = merge(fpb_comparators_[(off - 0x2008U) / 4U]); return; }
    if (off >= 0xe100U && off < 0xe120U) { nvic_enable_[(off - 0xe100U) / 4U] |= val & mask; refreshPendingSummary(); return; }
    if (off >= 0xe180U && off < 0xe1a0U) { nvic_enable_[(off - 0xe180U) / 4U] &= ~(val & mask); refreshPendingSummary(); return; }
    if (off >= 0xe200U && off < 0xe220U) { nvic_pending_[(off - 0xe200U) / 4U] |= val & mask; refreshPendingSummary(); return; }
    if (off >= 0xe280U && off < 0xe2a0U) { nvic_pending_[(off - 0xe280U) / 4U] &= ~(val & mask); refreshPendingSummary(); return; }
    if (off >= 0xe400U && off < 0xe4f0U) { writePriorityWord(nvic_priority_, off - 0xe400U, val, mask); return; }
    if (off >= 0xed18U && off < 0xed24U) { writePriorityWord(system_priority_, off - 0xed18U, val, mask); return; }
    switch (off) {
    case 0x0e00U: if (itm_ports_) itm_trace_enable_ = merge(itm_trace_enable_); break;
    case 0x0e80U: if (itm_ports_) itm_trace_control_ = merge(itm_trace_control_); break;
    case 0x1000U: dwt_ctrl_ = merge(dwt_ctrl_); break;
    case 0x1004U: dwt_cyccnt_ = merge(dwt_cyccnt_); break;
    case 0x2000U: fpb_ctrl_ = (fpb_ctrl_ & ~0x00000101U) | (merge(fpb_ctrl_) & 0x00000101U); break;
    case 0xe010U: {
        const bool was = (systick_ctrl_ & 1U) != 0U;
        systick_ctrl_ = merge(systick_ctrl_) & 7U;
        if ((systick_ctrl_ & 1U) == 0U || !was) systick_cycles_to_wrap_ = 0U;
        systick_cycle_remainder_ = 0U;
        break;
    }
    case 0xe014U: systick_load_ = merge(systick_load_) & 0x00ffffffU; break;
    case 0xe018U: systick_value_ = systick_cycles_to_wrap_ = systick_cycle_remainder_ = 0U; systick_count_flag_ = false; break;
    case 0xed04U:
        if (val & (1U << 31U)) nmi_pending_ = true;
        if (val & (1U << 28U)) pendsv_pending_ = true;
        if (val & (1U << 27U)) pendsv_pending_ = false;
        if (val & (1U << 26U)) systick_pending_ = true;
        if (val & (1U << 25U)) systick_pending_ = false;
        break;
    case 0xed08U: vtor_ = merge(vtor_) & 0xffffff80U; break;
    case 0xed0cU:
        if ((val >> 16U) == 0x05faU) { aircr_ = val & 0x00000700U; if (val & (1U << 2U)) reset_requested_ = true; }
        break;
    case 0xed10U: scr_ = merge(scr_); break;
    case 0xed14U: ccr_ = merge(ccr_); break;
    case 0xed24U: shcsr_ = merge(shcsr_); break;
    case 0xed28U: cfsr_ &= ~(val & mask); break;
    case 0xed2cU: hfsr_ &= ~(val & mask); break;
    case 0xed30U: dfsr_ &= ~(val & mask); break;
    case 0xed34U: mmfar_ = merge(mmfar_); break;
    case 0xed38U: bfar_ = merge(bfar_); break;
    case 0xed3cU: afsr_ = merge(afsr_); break;
    case 0xed88U: cpacr_ = merge(cpacr_); cpacr_configured_ = true; break;
    case 0xedfcU: demcr_ = merge(demcr_); break;
    case 0xef00U: if (const auto irq = static_cast<std::uint16_t>(val & 0x1ffU); irq < 240U) pend(irq + 16U); break;
    case 0xef34U: fpccr_ = (merge(fpccr_) & fpccr_writable_mask) | (fpccr_ & (fpccr_lspact | fpccr_thread)); break;
    case 0xef38U: fpcar_ = merge(fpcar_) & ~7U; break;
    case 0xef3cU: fpdcsr_ = merge(fpdcsr_); break;
    case 0xed84U:
        if (profile_ == cpu::MProfile::m7) csselr_ = merge(csselr_) & 0xfU;
        break;
    case 0xed94U:
        if (profile_ == cpu::MProfile::m33) m33_mpu_ctrl_ = merge(m33_mpu_ctrl_) & 7U;
        break;
    case 0xed98U:
        if (profile_ == cpu::MProfile::m33) m33_mpu_rnr_ = merge(m33_mpu_rnr_) & 0xffU;
        break;
    case 0xed9cU:
        if (profile_ == cpu::MProfile::m33) m33_mpu_rbar_ = merge(m33_mpu_rbar_);
        break;
    case 0xeda0U:
        if (profile_ == cpu::MProfile::m33) m33_mpu_rlar_ = merge(m33_mpu_rlar_) & ~3U;
        break;
    case 0xeda4U:
        if (profile_ == cpu::MProfile::m33) m33_rbar_[0] = merge(m33_rbar_[0]);
        break;
    case 0xeda8U:
        if (profile_ == cpu::MProfile::m33) m33_rlar_[0] = merge(m33_rlar_[0]) & ~3U;
        break;
    case 0xedacU:
        if (profile_ == cpu::MProfile::m33) m33_rbar_[1] = merge(m33_rbar_[1]);
        break;
    case 0xedb0U:
        if (profile_ == cpu::MProfile::m33) m33_rlar_[1] = merge(m33_rlar_[1]) & ~3U;
        break;
    case 0xedb4U:
        if (profile_ == cpu::MProfile::m33) m33_rbar_[2] = merge(m33_rbar_[2]);
        break;
    case 0xedb8U:
        if (profile_ == cpu::MProfile::m33) m33_rlar_[2] = merge(m33_rlar_[2]) & ~3U;
        break;
    case 0xedc0U:
        if (profile_ == cpu::MProfile::m33) m33_mair0_ = merge(m33_mair0_);
        break;
    case 0xedc4U:
        if (profile_ == cpu::MProfile::m33) m33_mair1_ = merge(m33_mair1_);
        break;
    case 0xedd4U:
        if (profile_ == cpu::MProfile::m33) m33_sau_ctrl_ = merge(m33_sau_ctrl_) & 3U;
        break;
    case 0xedd8U:
        if (profile_ == cpu::MProfile::m33) m33_sau_rnr_ = merge(m33_sau_rnr_) & 0xffU;
        break;
    case 0xeddcU:
        if (profile_ == cpu::MProfile::m33) m33_sau_rbar_ = merge(m33_sau_rbar_);
        break;
    case 0xede0U:
        if (profile_ == cpu::MProfile::m33) m33_sau_rlar_ = merge(m33_sau_rlar_) & ~3U;
        break;
    default: break;
    }
}

bool SystemControl::itmPortEnabled(const std::uint32_t off) const noexcept {
    return (demcr_ & (1U << 24U)) != 0U && (itm_trace_control_ & 1U) != 0U && (itm_trace_enable_ & (1U << (off / 4U))) != 0U;
}

mem::MemoryResult<std::uint64_t> SystemControl::read(
    const std::uint32_t off, const mem::AccessSize size, const mem::AccessContext& ctx) {
    const std::uint32_t w = mem::byteCount(size);
    if (!mem::validAccessSize(size) || w > 4U || (off & 3U) + w > 4U || off > 0x000fffffU - (w - 1U)) {
        return accessFault(off, size, ctx, "unsupported or cross-register system-control read");
    }
    if (itm_ports_ && off < debug::ItmStimulusPorts::aperture_size) {
        return itmPortEnabled(off) ? itm_ports_->read(off, size, ctx) : mem::MemoryResult<std::uint64_t>{std::uint64_t{0}};
    }
    return (readWord(off & ~3U) >> ((off & 3U) * 8U)) & static_cast<std::uint32_t>(mem::accessWidthMask(size));
}

mem::MemoryResult<std::uint64_t> SystemControl::write(
    const std::uint32_t off, const mem::AccessSize size, const std::uint64_t val, const mem::AccessContext& ctx) {
    const std::uint32_t w = mem::byteCount(size);
    if (!mem::validAccessSize(size) || w > 4U || (off & 3U) + w > 4U || off > 0x000fffffU - (w - 1U)) {
        return accessFault(off, size, ctx, "unsupported or cross-register system-control write");
    }
    if (itm_ports_ && off < debug::ItmStimulusPorts::aperture_size) {
        return itmPortEnabled(off) ? itm_ports_->write(off, size, val, ctx) : mem::MemoryResult<std::uint64_t>{std::uint64_t{0}};
    }
    const std::uint32_t sh = (off & 3U) * 8U;
    writeWord(off & ~3U, static_cast<std::uint32_t>(val) << sh, static_cast<std::uint32_t>(mem::accessWidthMask(size)) << sh);
    return std::uint64_t{0};
}
} // namespace fil::cortexm
