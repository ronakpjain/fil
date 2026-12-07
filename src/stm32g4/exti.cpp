#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <unordered_map>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t exticr1 = 0x08;
constexpr std::uint32_t exticr2 = 0x0c;
constexpr std::uint32_t exticr3 = 0x10;
constexpr std::uint32_t exticr4 = 0x14;

constexpr std::uint32_t memrmp = 0x00;
constexpr std::uint32_t cfgr1 = 0x04;
constexpr std::uint32_t cfgr2 = 0x1c;
constexpr std::uint32_t scsr = 0x18;
constexpr std::uint32_t swpr = 0x20;
constexpr std::uint32_t skr = 0x24;
constexpr std::uint32_t reserved_swpr2 = 0x28;

constexpr std::uint32_t imr1 = 0x00;
constexpr std::uint32_t emr1 = 0x04;
constexpr std::uint32_t rtsr1 = 0x08;
constexpr std::uint32_t ftsr1 = 0x0c;
constexpr std::uint32_t swier1 = 0x10;
constexpr std::uint32_t pr1 = 0x14;

constexpr std::uint32_t imr2 = 0x20;
constexpr std::uint32_t emr2 = 0x24;
constexpr std::uint32_t rtsr2 = 0x28;
constexpr std::uint32_t ftsr2 = 0x2c;
constexpr std::uint32_t swier2 = 0x30;
constexpr std::uint32_t pr2 = 0x34;

// RM0440 §15.5: IMR2/EMR2 cover lines 32-37 and 40-43 (mask 0xF3F);
// RTSR2/FTSR2/SWIER2/PR2 only exist for configurable lines 32,33,40,41
// (mask 0x303). IMR1/EMR1 direct lines 18 and 23-28 are enabled after reset.
constexpr std::uint32_t bank2_valid_mask = 0xf3fU;
constexpr std::uint32_t bank2_configurable_mask = 0x303U;
constexpr std::uint32_t bank1_trigger_mask = 0xe07fffffU;
constexpr std::uint32_t imr1_reset_value = 0x1f840000U;
constexpr std::uint32_t imr2_reset_value = 0x00000c3cU;
constexpr std::uint32_t modeled_line_count = 44U;

bool configurableLine(const std::uint32_t line) noexcept {
    return line <= 17U || (line >= 19U && line <= 22U)
        || (line >= 29U && line <= 33U) || line == 40U || line == 41U;
}

/** @brief SKR two-write state (0 locked, 1 after 0xCA, 2 unlocked). */
struct SyscfgKeyState {
    std::uint32_t stage{0U};
};
std::unordered_map<const SyscfgPeripheral*, SyscfgKeyState> syscfg_key_states;

SyscfgKeyState& syscfgState(const SyscfgPeripheral* const syscfg) {
    return syscfg_key_states[syscfg];
}

} // namespace

SyscfgPeripheral::SyscfgPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x400, event_loop, trace) {
    // RM0440 §10.2.2: CFGR1 resets to 0x7C000000 (FPU_IE[5:2] set).
    setResetValue(cfgr1, 0x7c000000U);
    reset();
}

std::int32_t SyscfgPeripheral::portForLine(const std::uint32_t line) const noexcept {
    if (line > 15U) return -1;
    const std::uint32_t reg = line / 4U;
    const std::uint32_t field = line % 4U;
    const std::uint32_t offsets[4] = {exticr1, exticr2, exticr3, exticr4};
    const std::uint32_t value = peekRegister(offsets[reg]);
    const std::uint32_t port = (value >> (field * 4U)) & 0xFU;
    // RM0440: 0=PA,1=PB,2=PC,3=PD,4=PE,5=PF,6=PG. Values 7-15 are reserved;
    // treat them as unrouted so edges never pend.
    if (port > 6U) return -1;
    return static_cast<std::int32_t>(port);
}

std::uint32_t SyscfgPeripheral::memoryRemap() const noexcept {
    return peekRegister(memrmp) & 0x7U;
}

bool SyscfgPeripheral::flashBankMode() const noexcept {
    return (peekRegister(memrmp) & (1U << 8U)) != 0U;
}

std::uint32_t SyscfgPeripheral::config2Locks() const noexcept {
    return peekRegister(cfgr2) & 0x0fU;
}

std::uint32_t SyscfgPeripheral::sram2WriteProtection() const noexcept {
    return peekRegister(swpr);
}

std::uint32_t SyscfgPeripheral::sram2WriteProtection2() const noexcept {
    // SWPR2 does not exist on STM32G474 (RM0440 §10.2.11 ends at SKR).
    return 0U;
}

void SyscfgPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == memrmp) {
        // MEM_MODE[2:0] and FB_MODE[8]; reserved bits read as zero.
        setRegister(memrmp, value & 0x107U);
        return;
    }
    if (word_offset == cfgr1) {
        // FPU_IE[5:0], I2C1-4/PB6-9 FMP, ANASWVDD, BOOSTEN, FWDIS.
        setRegister(cfgr1, value & 0xfcff0301U);
        return;
    }
    if (word_offset >= exticr1 && word_offset <= exticr4) {
        setRegister(word_offset, value & 0xffffU);
        return;
    }
    if (word_offset == cfgr2) {
        // CFGR2 lock bits (CLL/SPL/PVDL/ECCL) can only be set until reset;
        // SPF is write-one-to-clear and has no modeled error source.
        const std::uint32_t written = value & write_mask;
        std::uint32_t next = (previous | (written & 0x0fU)) & 0x10fU;
        if ((written & (1U << 8U)) != 0U) next &= ~(1U << 8U);
        setRegister(cfgr2, next);
        return;
    }
    if (word_offset == scsr) {
        // RM0440 §10.2.7: CCMER is writable only after the SKR 0xCA/0x53
        // sequence; it self-clears when the erase completes. CCMBSY is
        // read-only. The functional model completes the erase immediately.
        auto& state = syscfgState(this);
        const bool erase_requested = (value & 1U) != 0U;
        if (erase_requested && state.stage == 2U) {
            setRegister(scsr, 1U);
            traceEvent("syscfg_ccm_erase");
            setRegister(scsr, 0U);
        } else {
            setRegister(scsr, previous & 0x3U);
        }
        return;
    }
    if (word_offset == swpr) {
        // RM0440 §10.2.9: page protection bits are set-only and do not need
        // the SKR key; only a system reset clears them.
        setRegister(swpr, previous | (value & write_mask));
        return;
    }
    if (word_offset == reserved_swpr2) {
        // SWPR2 does not exist on STM32G474.
        setRegister(reserved_swpr2, 0U);
        return;
    }
    if (word_offset == skr) {
        // RM0440 §10.2.10: write 0xCA then 0x53; a wrong key re-locks.
        auto& state = syscfgState(this);
        const std::uint32_t key = value & 0xffU;
        if (key == 0xcaU) {
            state.stage = 1U;
        } else if (key == 0x53U && state.stage == 1U) {
            state.stage = 2U;
        } else {
            state.stage = 0U;
        }
        setRegister(skr, 0U);
        return;
    }
}

void SyscfgPeripheral::onReset() {
    swpr_unlocked_ = false;
    syscfgState(this).stage = 0U;
}

ExtiPeripheral::ExtiPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x400, event_loop, trace) {
    // RM0440 §15.5.1/§15.5.7: direct lines are unmasked after reset.
    setResetValue(imr1, imr1_reset_value);
    setResetValue(imr2, imr2_reset_value);
    reset();
}

std::uint32_t ExtiPeripheral::bankRegisterOffset(
    const std::uint32_t line,
    const std::uint32_t first_bank_offset,
    const std::uint32_t second_bank_offset
) noexcept {
    return line < secondBankFirstLine ? first_bank_offset : second_bank_offset;
}

std::uint32_t ExtiPeripheral::lineBit(const std::uint32_t line) noexcept {
    return 1U << (line % 32U);
}

std::uint32_t ExtiPeripheral::pendingRegisterValue(const std::uint32_t line) const noexcept {
    return registerValue(bankRegisterOffset(line, pr1, pr2));
}

std::uint32_t ExtiPeripheral::maskRegisterValue(const std::uint32_t line) const noexcept {
    return registerValue(bankRegisterOffset(line, imr1, imr2));
}

void ExtiPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == swier1 || word_offset == swier2) {
        // RM0440 §15.5.5/§15.5.11: SWIER sets PR only for a configurable line
        // that is enabled in IMR. SWIER reads back zero.
        const bool second_bank = word_offset == swier2;
        const std::uint32_t valid = second_bank
            ? bank2_configurable_mask : bank1_trigger_mask;
        const std::uint32_t requested = (value & write_mask) & valid;
        const std::uint32_t pending = second_bank ? pr2 : pr1;
        const std::uint32_t imr = registerValue(second_bank ? imr2 : imr1);
        const std::uint32_t set_bits = requested & imr & valid;
        const std::uint32_t first_line = second_bank ? secondBankFirstLine : 0U;
        if (set_bits != 0U) {
            setRegister(pending, registerValue(pending) | set_bits);
            const std::uint32_t emr = registerValue(second_bank ? emr2 : emr1);
            for (std::uint32_t index = 0; index < 32U; ++index) {
                const std::uint32_t bit = 1U << index;
                if ((set_bits & bit) == 0U) continue;
                const std::uint32_t line = first_line + index;
                if ((emr & bit) != 0U) latchEvent(line);
                traceEvent("exti_pending", {
                    {"line", std::to_string(line)},
                    {"source", "software"},
                });
            }
        }
        setRegister(word_offset, 0);
        updateInterruptLevels();
        return;
    }
    if (word_offset == pr1 || word_offset == pr2) {
        // PR is W1C (rc_w1). Only configurable lines have a pending bit.
        const bool second_bank = word_offset == pr2;
        const std::uint32_t valid = second_bank
            ? bank2_configurable_mask : bank1_trigger_mask;
        const std::uint32_t clear_bits = (value & write_mask) & valid;
        setRegister(word_offset, previous & ~clear_bits);
        if (clear_bits != 0U) {
            traceEvent("exti_clear", {{"mask", std::to_string(clear_bits)}});
        }
        updateInterruptLevels();
        return;
    }
    if (word_offset == imr1 || word_offset == imr2) {
        const bool second_bank = word_offset == imr2;
        setRegister(word_offset,
            second_bank ? (value & bank2_valid_mask) : value);
        updateInterruptLevels();
        return;
    }
    if (word_offset == emr1 || word_offset == emr2) {
        const bool second_bank = word_offset == emr2;
        setRegister(word_offset,
            second_bank ? (value & bank2_valid_mask) : value);
        return;
    }
    if (word_offset == rtsr1 || word_offset == ftsr1) {
        setRegister(word_offset, value & bank1_trigger_mask);
        return;
    }
    if (word_offset == rtsr2 || word_offset == ftsr2) {
        setRegister(word_offset, value & bank2_configurable_mask);
        return;
    }
    // Other offsets are generic storage with no modeled lines.
}

void ExtiPeripheral::onReset() {
    event_latch_ = 0U;
    line_state_.fill(LineState::idle);
    for (std::uint32_t line = 0; line < 8U; ++line) {
        setInterruptLevel(line, false);
    }
}

void ExtiPeripheral::transitionLine(const std::uint32_t line, const LineEvent event) noexcept {
    // Pending state is derived directly from PR/IMR, so no shadow line state
    // is needed. Kept as a no-op for the private declaration.
    static_cast<void>(line);
    static_cast<void>(event);
}

void ExtiPeripheral::resyncPendingLines() noexcept {
    // Pending state is always read from PR/IMR on demand.
}

void ExtiPeripheral::notifyGpioEdge(
    const std::uint32_t port,
    const std::uint32_t pin,
    const bool high
) {
    if (pin > 15U || port > 6U) return;
    if (syscfg_ != nullptr) {
        const std::int32_t routed = syscfg_->portForLine(pin);
        if (routed < 0 || static_cast<std::uint32_t>(routed) != port) return;
    }
    notifyLine(pin, high);
}

void ExtiPeripheral::notifyLine(const std::uint32_t line, const bool high) {
    if (line >= modeled_line_count) return;
    const std::uint32_t bit = lineBit(line);
    const std::uint32_t emr = registerValue(bankRegisterOffset(line, emr1, emr2));
    if (!configurableLine(line)) {
        // Direct lines have no pending bit; their status comes from the
        // peripheral. Keep the model's event-mask path.
        if ((emr & bit) != 0U) latchEvent(line);
        return;
    }
    const std::uint32_t rtsr = registerValue(bankRegisterOffset(line, rtsr1, rtsr2));
    const std::uint32_t ftsr = registerValue(bankRegisterOffset(line, ftsr1, ftsr2));
    const bool rising_armed = (rtsr & bit) != 0U;
    const bool falling_armed = (ftsr & bit) != 0U;
    const bool triggered = (high && rising_armed) || (!high && falling_armed);
    if (!triggered) return;

    const std::uint32_t pending = bankRegisterOffset(line, pr1, pr2);
    setRegister(pending, registerValue(pending) | bit);
    traceEvent("exti_pending", {
        {"line", std::to_string(line)},
        {"source", high ? "rising" : "falling"},
    });
    if ((emr & bit) != 0U) latchEvent(line);
    updateInterruptLevels();
}

void ExtiPeripheral::latchEvent(const std::uint32_t line) {
    if (line >= modeled_line_count) return;
    const std::uint64_t bit = std::uint64_t{1U} << line;
    if ((event_latch_ & bit) != 0U) return;
    event_latch_ |= bit;
    if (tracePasses("exti_event")) traceEvent("exti_event", {
        {"line", std::to_string(line)},
    });
    if (event_callback_) event_callback_(line, currentTime());
}

void ExtiPeripheral::clearEventLatch(const std::uint64_t mask) noexcept {
    event_latch_ &= ~mask;
}

bool ExtiPeripheral::linePendingEnabled(const std::uint32_t line) const noexcept {
    if (line >= modeled_line_count || !configurableLine(line)) return false;
    const std::uint32_t bit = lineBit(line);
    return (pendingRegisterValue(line) & bit) != 0U
        && (maskRegisterValue(line) & bit) != 0U;
}

bool ExtiPeripheral::linePending(const std::uint32_t line) const noexcept {
    return linePendingEnabled(line);
}

void ExtiPeripheral::updateInterruptLevels() {
    // Lines 0-4 have dedicated NVIC IRQs; 5-9 share one; 10-15 share another.
    // RegisterPeripheral supports 8 lines; line 7 aggregates bank-2 lines 32-39.
    for (std::uint32_t dedicated = 0; dedicated < 5U; ++dedicated) {
        setInterruptLevel(dedicated, linePendingEnabled(dedicated));
    }
    bool shared_5_9 = false;
    for (std::uint32_t line = 5U; line <= 9U; ++line) {
        if (linePendingEnabled(line)) {
            shared_5_9 = true;
            break;
        }
    }
    setInterruptLevel(5, shared_5_9);
    bool shared_10_15 = false;
    for (std::uint32_t line = 10U; line <= 15U; ++line) {
        if (linePendingEnabled(line)) {
            shared_10_15 = true;
            break;
        }
    }
    setInterruptLevel(6, shared_10_15);
    // RM0440 §15.5.12: bank-2 pending exists only for the configurable lines
    // 32, 33, 40 and 41 (mask 0x303). The model aggregates them onto its spare
    // device-local line 7; stm32g4.cpp must map that line to a real NVIC IRQ.
    const std::uint32_t bank2_pending =
        registerValue(pr2) & registerValue(imr2) & bank2_configurable_mask;
    setInterruptLevel(7, bank2_pending != 0U);
}

} // namespace fil::stm32g4
