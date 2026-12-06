#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t exticr1 = 0x08;
constexpr std::uint32_t exticr2 = 0x0c;
constexpr std::uint32_t exticr3 = 0x10;
constexpr std::uint32_t exticr4 = 0x14;

constexpr std::uint32_t memrmp = 0x00;
constexpr std::uint32_t cfgr2 = 0x1c;
constexpr std::uint32_t swpr = 0x20;
constexpr std::uint32_t skr = 0x24;
constexpr std::uint32_t swpr2 = 0x28;
constexpr std::uint32_t swpr_unlock_key = 0x5a5aU;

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

constexpr std::uint32_t second_bank_bits = 0xffU;

} // namespace

SyscfgPeripheral::SyscfgPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x400, event_loop, trace) {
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
    return peekRegister(swpr2);
}

void SyscfgPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == cfgr2) {
        // CFGR2 lock bits (CLL/SPL/PVDL/ECCL) can only be set until reset;
        // SPF is write-one-to-clear and has no modeled error source.
        const std::uint32_t written = value & write_mask;
        std::uint32_t next = (previous | (written & 0x0fU)) & 0x10fU;
        if ((written & (1U << 8U)) != 0U) next &= ~(1U << 8U);
        setRegister(cfgr2, next);
        return;
    }
    if (word_offset == skr) {
        // A full 0x5A5A key unlocks CCM SRAM write-protection writes.
        swpr_unlocked_ = (value & write_mask) == swpr_unlock_key;
        setRegister(skr, 0);
        return;
    }
    if (word_offset == swpr || word_offset == swpr2) {
        // Protection bits are set-only while unlocked; a locked register
        // ignores writes and the bits remain until system reset.
        setRegister(word_offset,
            swpr_unlocked_ ? (previous | (value & write_mask)) : previous);
        return;
    }
}

void SyscfgPeripheral::onReset() {
    swpr_unlocked_ = false;
}

ExtiPeripheral::ExtiPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x400, event_loop, trace) {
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
        // SWIER is W1S: writing 1 pends the corresponding PR bit.
        const bool second_bank = word_offset == swier2;
        const std::uint32_t set_bits = (value & write_mask) &
            (second_bank ? second_bank_bits : 0xffffffffU);
        const std::uint32_t pending = second_bank ? pr2 : pr1;
        if (set_bits != 0U) {
            setRegister(pending, registerValue(pending) | set_bits);
            const std::uint32_t emr = registerValue(bankRegisterOffset(
                second_bank ? secondBankFirstLine : 0U, emr1, emr2
            ));
            const std::uint32_t first_line = second_bank ? secondBankFirstLine : 0U;
            const std::uint32_t line_count = second_bank ? 8U : 32U;
            for (std::uint32_t index = 0; index < line_count; ++index) {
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
        resyncPendingLines();
        updateInterruptLevels();
        return;
    }
    if (word_offset == pr1 || word_offset == pr2) {
        // PR is W1C (rc_w1): writing 1 clears, writing 0 has no effect.
        // `value` is the merged register image; the written ones are
        // `value & write_mask`, while the base must be `previous`.
        const bool second_bank = word_offset == pr2;
        const std::uint32_t clear_bits = (value & write_mask) &
            (second_bank ? second_bank_bits : 0xffffffffU);
        const std::uint32_t new_pr = previous & ~clear_bits;
        setRegister(word_offset, new_pr);
        const std::uint32_t first_line = second_bank ? secondBankFirstLine : 0U;
        const std::uint32_t line_count = second_bank ? 8U : 32U;
        for (std::uint32_t index = 0; index < line_count; ++index) {
            if ((clear_bits & (1U << index)) != 0U) {
                transitionLine(first_line + index, LineEvent::cleared);
            }
        }
        if (clear_bits != 0U) {
            traceEvent("exti_clear", {
                {"mask", std::to_string(clear_bits)},
            });
        }
        updateInterruptLevels();
        return;
    }
    if (word_offset == imr1 || word_offset == imr2) {
        const bool second_bank = word_offset == imr2;
        const std::uint32_t mask = registerValue(word_offset);
        const std::uint32_t first_line = second_bank ? secondBankFirstLine : 0U;
        const std::uint32_t line_count = second_bank ? 8U : 32U;
        for (std::uint32_t index = 0; index < line_count; ++index) {
            const std::uint32_t line = first_line + index;
            transitionLine(line,
                (mask & (1U << index)) != 0U ? LineEvent::unmask : LineEvent::mask);
        }
        updateInterruptLevels();
        return;
    }
    if (word_offset == emr1 || word_offset == rtsr1 || word_offset == ftsr1 ||
        word_offset == emr2 || word_offset == rtsr2 || word_offset == ftsr2) {
        updateInterruptLevels();
        return;
    }
    // Other offsets are generic storage with no modeled lines.
}

void ExtiPeripheral::onReset() {
    event_latch_ = 0U;
    resyncPendingLines();
    for (std::uint32_t line = 0; line < 8U; ++line) {
        setInterruptLevel(line, false);
    }
}

void ExtiPeripheral::transitionLine(const std::uint32_t line, const LineEvent event) noexcept {
    if (line >= lineCount) return;
    switch (line_state_[line]) {
    case LineState::idle:
        switch (event) {
        case LineEvent::request: line_state_[line] = LineState::pending_masked; break;
        case LineEvent::unmask: line_state_[line] = LineState::armed; break;
        case LineEvent::cleared:
        case LineEvent::mask: break;
        }
        return;
    case LineState::armed:
        switch (event) {
        case LineEvent::request: line_state_[line] = LineState::pending; break;
        case LineEvent::mask: line_state_[line] = LineState::idle; break;
        case LineEvent::cleared:
        case LineEvent::unmask: break;
        }
        return;
    case LineState::pending:
        switch (event) {
        case LineEvent::cleared: line_state_[line] = LineState::armed; break;
        case LineEvent::mask: line_state_[line] = LineState::pending_masked; break;
        case LineEvent::request:
        case LineEvent::unmask: break;
        }
        return;
    case LineState::pending_masked:
        switch (event) {
        case LineEvent::cleared: line_state_[line] = LineState::idle; break;
        case LineEvent::unmask: line_state_[line] = LineState::pending; break;
        case LineEvent::request:
        case LineEvent::mask: break;
        }
        return;
    }
}

void ExtiPeripheral::resyncPendingLines() noexcept {
    for (std::uint32_t line = 0; line < lineCount; ++line) {
        const std::uint32_t bit = lineBit(line);
        const bool latched = (pendingRegisterValue(line) & bit) != 0U;
        const bool enabled = (maskRegisterValue(line) & bit) != 0U;
        line_state_[line] = latched
            ? (enabled ? LineState::pending : LineState::pending_masked)
            : (enabled ? LineState::armed : LineState::idle);
    }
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
    if (line >= lineCount) return;
    const std::uint32_t bit = lineBit(line);
    const std::uint32_t rtsr = registerValue(bankRegisterOffset(line, rtsr1, rtsr2));
    const std::uint32_t ftsr = registerValue(bankRegisterOffset(line, ftsr1, ftsr2));
    const bool rising_armed = (rtsr & bit) != 0U;
    const bool falling_armed = (ftsr & bit) != 0U;
    const bool triggered = (high && rising_armed) || (!high && falling_armed);
    if (!triggered) return;

    transitionLine(line, LineEvent::request);
    const std::uint32_t pending = bankRegisterOffset(line, pr1, pr2);
    setRegister(pending, registerValue(pending) | bit);
    traceEvent("exti_pending", {
        {"line", std::to_string(line)},
        {"source", high ? "rising" : "falling"},
    });
    const std::uint32_t emr = registerValue(bankRegisterOffset(line, emr1, emr2));
    if ((emr & bit) != 0U) latchEvent(line);
    updateInterruptLevels();
}

void ExtiPeripheral::latchEvent(const std::uint32_t line) {
    if (line >= lineCount) return;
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
    if (line >= lineCount) return false;
    switch (line_state_[line]) {
    case LineState::pending:
        return true;
    case LineState::idle:
    case LineState::armed:
    case LineState::pending_masked:
        return false;
    }
    return false;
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
    bool second_bank = false;
    for (std::uint32_t line = secondBankFirstLine; line < lineCount; ++line) {
        if (linePendingEnabled(line)) {
            second_bank = true;
            break;
        }
    }
    setInterruptLevel(7, second_bank);
}

} // namespace fil::stm32g4
