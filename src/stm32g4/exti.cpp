#include "fil/stm32g4/peripheral.hpp"

#include <bit>
#include <cstdint>
#include <unordered_map>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t memrmp = 0x00U, cfgr1 = 0x04U, exticr1 = 0x08U, exticr4 = 0x14U;
constexpr std::uint32_t scsr = 0x18U, cfgr2 = 0x1cU, swpr = 0x20U, skr = 0x24U, reserved_swpr2 = 0x28U;

// Bank 1 starts at 0x00, bank 2 at 0x20 with identical relative register offsets.
constexpr std::uint32_t imr_off = 0x00U, emr_off = 0x04U, rtsr_off = 0x08U;
constexpr std::uint32_t ftsr_off = 0x0cU, swier_off = 0x10U, pr_off = 0x14U, bank2_base = 0x20U;

// RM0440 §15.5: IMR2/EMR2 cover 32-37,40-43 (0xF3F); RTSR2/FTSR2/SWIER2/PR2 cover 32,33,40,41 (0x303).
constexpr std::uint32_t bank2_valid_mask = 0xf3fU, bank2_configurable_mask = 0x303U;
constexpr std::uint32_t bank1_trigger_mask = 0xe07fffffU;
constexpr std::uint32_t imr1_reset_value = 0x1f840000U, imr2_reset_value = 0x00000c3cU;
constexpr std::uint32_t modeled_line_count = 44U;

bool configurableLine(const std::uint32_t line) noexcept {
    return line <= 17U || (line >= 19U && line <= 22U) ||
           (line >= 29U && line <= 33U) || line == 40U || line == 41U;
}

// SKR two-write unlock stage per instance (0 locked, 1 after 0xCA, 2 unlocked).
std::unordered_map<const SyscfgPeripheral*, std::uint32_t> syscfg_key_stages;

} // namespace

SyscfgPeripheral::SyscfgPeripheral(std::string name, sim::EventLoop* const event_loop,
                                   sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), 0x400U, event_loop, trace) {
    setResetValue(cfgr1, 0x7c000000U); // RM0440 §10.2.2: FPU_IE[5:2] set.
    reset();
}

std::int32_t SyscfgPeripheral::portForLine(const std::uint32_t line) const noexcept {
    if (line > 15U) return -1;
    const std::uint32_t port = (peekRegister(exticr1 + (line / 4U) * 4U) >> ((line % 4U) * 4U)) & 0xfU;
    return port > 6U ? -1 : static_cast<std::int32_t>(port);
}

std::uint32_t SyscfgPeripheral::memoryRemap() const noexcept { return peekRegister(memrmp) & 0x7U; }
bool SyscfgPeripheral::flashBankMode() const noexcept { return (peekRegister(memrmp) & (1U << 8U)) != 0U; }
std::uint32_t SyscfgPeripheral::config2Locks() const noexcept { return peekRegister(cfgr2) & 0x0fU; }
std::uint32_t SyscfgPeripheral::sram2WriteProtection() const noexcept { return peekRegister(swpr); }
std::uint32_t SyscfgPeripheral::sram2WriteProtection2() const noexcept { return 0U; }

void SyscfgPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                     const std::uint32_t value, const std::uint32_t write_mask,
                                     const mem::AccessContext&) {
    if (word_offset >= exticr1 && word_offset <= exticr4) {
        setRegister(word_offset, value & 0xffffU);
        return;
    }
    switch (word_offset) {
    case memrmp: setRegister(memrmp, value & 0x107U); return;
    case cfgr1: setRegister(cfgr1, value & 0xfcff0301U); return;
    case cfgr2: {
        // Lock bits [3:0] are set-only until reset; SPF (bit 8) is W1C.
        const std::uint32_t written = value & write_mask;
        setRegister(cfgr2, ((previous | (written & 0x0fU)) & 0x10fU) & ~(written & (1U << 8U)));
        return;
    }
    case scsr:
        if ((value & 1U) != 0U && syscfg_key_stages[this] == 2U) {
            setRegister(scsr, 1U);
            traceEvent("syscfg_ccm_erase");
            setRegister(scsr, 0U);
        } else {
            setRegister(scsr, previous & 0x3U);
        }
        return;
    case swpr: setRegister(swpr, previous | (value & write_mask)); return;
    case reserved_swpr2: setRegister(reserved_swpr2, 0U); return;
    case skr: {
        auto& stage = syscfg_key_stages[this];
        const std::uint32_t key = value & 0xffU;
        stage = key == 0xcaU ? 1U : ((key == 0x53U && stage == 1U) ? 2U : 0U);
        setRegister(skr, 0U);
        return;
    }
    default: return;
    }
}

void SyscfgPeripheral::onReset() { swpr_unlocked_ = false; syscfg_key_stages[this] = 0U; }

ExtiPeripheral::ExtiPeripheral(std::string name, sim::EventLoop* const event_loop,
                               sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), 0x400U, event_loop, trace) {
    setResetValue(imr_off, imr1_reset_value);
    setResetValue(bank2_base + imr_off, imr2_reset_value);
    reset();
}

std::uint32_t ExtiPeripheral::bankRegisterOffset(const std::uint32_t line, const std::uint32_t first_off,
                                                 const std::uint32_t second_off) noexcept {
    return line < secondBankFirstLine ? first_off : second_off;
}
std::uint32_t ExtiPeripheral::lineBit(const std::uint32_t line) noexcept { return 1U << (line % 32U); }
std::uint32_t ExtiPeripheral::pendingRegisterValue(const std::uint32_t line) const noexcept {
    return registerValue(bankRegisterOffset(line, pr_off, bank2_base + pr_off));
}
std::uint32_t ExtiPeripheral::maskRegisterValue(const std::uint32_t line) const noexcept {
    return registerValue(bankRegisterOffset(line, imr_off, bank2_base + imr_off));
}

void ExtiPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                   const std::uint32_t value, const std::uint32_t write_mask,
                                   const mem::AccessContext&) {
    const bool second = word_offset >= bank2_base;
    const std::uint32_t base = second ? bank2_base : 0U, reg = word_offset - base;
    const std::uint32_t mask_valid = second ? bank2_valid_mask : 0xffffffffU;
    const std::uint32_t trig_valid = second ? bank2_configurable_mask : bank1_trigger_mask;

    switch (reg) {
    case swier_off: {
        const std::uint32_t set_bits = (value & write_mask) & registerValue(base + imr_off) & trig_valid;
        if (set_bits != 0U) {
            setRegister(base + pr_off, registerValue(base + pr_off) | set_bits);
            const std::uint32_t emr = registerValue(base + emr_off);
            const std::uint32_t first_line = second ? secondBankFirstLine : 0U;
            for (std::uint32_t bits = set_bits; bits != 0U; bits &= bits - 1U) {
                const auto i = static_cast<std::uint32_t>(std::countr_zero(bits));
                const std::uint32_t line = first_line + i;
                if ((emr & (1U << i)) != 0U) latchEvent(line);
                traceEvent("exti_pending", {{"line", std::to_string(line)}, {"source", "software"}});
            }
        }
        setRegister(word_offset, 0U);
        break;
    }
    case pr_off: {
        const std::uint32_t clear_bits = (value & write_mask) & trig_valid;
        setRegister(word_offset, previous & ~clear_bits);
        if (clear_bits != 0U) traceEvent("exti_clear", {{"mask", std::to_string(clear_bits)}});
        break;
    }
    case imr_off: setRegister(word_offset, value & mask_valid); break;
    case emr_off: setRegister(word_offset, value & mask_valid); return;
    case rtsr_off: case ftsr_off: setRegister(word_offset, value & trig_valid); return;
    default: return;
    }
    updateInterruptLevels();
}

void ExtiPeripheral::onReset() {
    event_latch_ = 0U;
    line_state_.fill(LineState::idle);
    for (std::uint32_t line = 0U; line < 8U; ++line) setInterruptLevel(line, false);
}

void ExtiPeripheral::transitionLine(std::uint32_t, LineEvent) noexcept {}
void ExtiPeripheral::resyncPendingLines() noexcept {}
void ExtiPeripheral::clearEventLatch(const std::uint64_t mask) noexcept { event_latch_ &= ~mask; }
bool ExtiPeripheral::linePending(const std::uint32_t line) const noexcept { return linePendingEnabled(line); }

void ExtiPeripheral::notifyGpioEdge(const std::uint32_t port, const std::uint32_t pin, const bool high) {
    if (pin > 15U || port > 6U) return;
    if (syscfg_ != nullptr) {
        const std::int32_t routed = syscfg_->portForLine(pin);
        if (routed < 0 || static_cast<std::uint32_t>(routed) != port) return;
    }
    notifyLine(pin, high);
}

void ExtiPeripheral::notifyLine(const std::uint32_t line, const bool high) {
    if (line >= modeled_line_count) return;
    const std::uint32_t base = line < secondBankFirstLine ? 0U : bank2_base, bit = lineBit(line);
    const std::uint32_t emr = registerValue(base + emr_off);
    if (!configurableLine(line)) {
        if ((emr & bit) != 0U) latchEvent(line);
        return;
    }
    const std::uint32_t trig_reg = high ? (base + rtsr_off) : (base + ftsr_off);
    if ((registerValue(trig_reg) & bit) == 0U) return;
    setRegister(base + pr_off, registerValue(base + pr_off) | bit);
    traceEvent("exti_pending", {{"line", std::to_string(line)}, {"source", high ? "rising" : "falling"}});
    if ((emr & bit) != 0U) latchEvent(line);
    updateInterruptLevels();
}

void ExtiPeripheral::latchEvent(const std::uint32_t line) {
    if (line >= modeled_line_count) return;
    const std::uint64_t bit = std::uint64_t{1U} << line;
    if ((event_latch_ & bit) != 0U) return;
    event_latch_ |= bit;
    if (tracePasses("exti_event")) traceEvent("exti_event", {{"line", std::to_string(line)}});
    if (event_callback_) event_callback_(line, currentTime());
}

bool ExtiPeripheral::linePendingEnabled(const std::uint32_t line) const noexcept {
    if (line >= modeled_line_count || !configurableLine(line)) return false;
    const std::uint32_t bit = lineBit(line);
    return (pendingRegisterValue(line) & bit) != 0U && (maskRegisterValue(line) & bit) != 0U;
}

void ExtiPeripheral::updateInterruptLevels() {
    const std::uint32_t b1 = registerValue(pr_off) & registerValue(imr_off);
    for (std::uint32_t i = 0U; i < 5U; ++i) setInterruptLevel(i, (b1 & (1U << i)) != 0U);
    setInterruptLevel(5U, (b1 & 0x03e0U) != 0U);
    setInterruptLevel(6U, (b1 & 0xfc00U) != 0U);
    const std::uint32_t b2 = registerValue(bank2_base + pr_off) &
                             registerValue(bank2_base + imr_off) & bank2_configurable_mask;
    setInterruptLevel(7U, b2 != 0U);
}

} // namespace fil::stm32g4
