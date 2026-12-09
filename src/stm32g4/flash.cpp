#include "fil/stm32g4/peripheral.hpp"

#include "fil/common/format.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <utility>

namespace fil::stm32g4 {

namespace detail {
bool operatingRange2() noexcept;
bool operatingRange1Normal() noexcept;
std::uint64_t operatingHclkHz() noexcept;
} // namespace detail

namespace {

enum Reg : std::uint32_t {
    acr = 0x00U, keyr = 0x08U, optkeyr = 0x0cU,
    sr = 0x10U, cr = 0x14U, eccr = 0x18U, optr = 0x20U,
};

enum CrBit : std::uint32_t {
    pg = 1U << 0U, per = 1U << 1U, mer1 = 1U << 2U, bker = 1U << 11U,
    mer2 = 1U << 15U, strt = 1U << 16U, optstrt = 1U << 17U, fstpg = 1U << 18U,
    eopie = 1U << 24U, errie = 1U << 25U, obl_launch = 1U << 27U,
    option_lock = 1U << 30U, lock = 1U << 31U,
    self_clearing_control = strt | optstrt | obl_launch,
    erase_select = per | mer1 | mer2,
};

enum SrBit : std::uint32_t {
    eop = 1U << 0U, operr = 1U << 1U, progerr = 1U << 3U, wrperr = 1U << 4U,
    pgaerr = 1U << 5U, sizerr = 1U << 6U, pgserr = 1U << 7U, misserr = 1U << 8U,
    fasterr = 1U << 9U, rderr = 1U << 14U, optverr = 1U << 15U, busy_bit = 1U << 16U,
    sequence_error_mask = operr | progerr | wrperr | pgaerr | sizerr | pgserr | misserr | fasterr,
    error_mask = sequence_error_mask | rderr | optverr,
};

constexpr std::uint32_t address_ecc = 0x7ffffU;
constexpr std::uint32_t ecccie = 1U << 24U;
constexpr std::uint32_t eccc = 1U << 30U;
constexpr std::uint32_t eccd = 1U << 31U;
constexpr std::uint32_t optr_dbank = 1U << 22U;

constexpr std::uint32_t flash_key1 = 0x45670123U;
constexpr std::uint32_t flash_key2 = 0xcdef89abU;
constexpr std::uint32_t opt_key1 = 0x08192a3bU;
constexpr std::uint32_t opt_key2 = 0x4c5d6e7fU;
constexpr std::uint32_t default_option_bytes = 0xFFEFF8AAU; // RM0440 Table 11: DBANK=1.

// RM0440 §3.3.3 Table 9 minimum wait states for HCLK and voltage range.
std::uint32_t minimumWaitStates(
    const std::uint64_t hclk_hz, const bool range2, const bool range1_normal
) noexcept {
    static constexpr std::array<std::uint64_t, 3> r2{12'000'000U, 24'000'000U, 26'000'000U};
    static constexpr std::array<std::uint64_t, 5> r1n{
        30'000'000U, 60'000'000U, 90'000'000U, 120'000'000U, 150'000'000U,
    };
    static constexpr std::array<std::uint64_t, 5> r1b{
        34'000'000U, 68'000'000U, 102'000'000U, 136'000'000U, 170'000'000U,
    };
    const std::span<const std::uint64_t> table = range2
        ? std::span<const std::uint64_t>(r2)
        : (range1_normal ? std::span<const std::uint64_t>(r1n)
                         : std::span<const std::uint64_t>(r1b));
    for (std::size_t i = 0U; i < table.size(); ++i) {
        if (hclk_hz <= table[i]) return static_cast<std::uint32_t>(i);
    }
    return 15U;
}

std::uint32_t pageNumber(const std::uint32_t control) noexcept { return (control >> 3U) & 0x7fU; }

void updateBankGeometry(
    const std::uint32_t optr_val, const std::uint32_t single_size,
    std::uint32_t& page_size, std::uint32_t& bank_size
) noexcept {
    const bool dual = (optr_val & optr_dbank) != 0U;
    page_size = dual ? 2048U : 4096U;
    bank_size = dual ? single_size / 2U : single_size;
}

const char* eraseSequenceError(const std::uint32_t next, const bool dual_bank) noexcept {
    if ((next & pg) != 0U && (next & erase_select) != 0U) return "pg_with_erase";
    if ((next & fstpg) != 0U && (next & erase_select) != 0U) return "fstpg_with_erase";
    if ((next & per) != 0U && (next & (mer1 | mer2)) != 0U) return "per_with_mass_erase";
    if (!dual_bank && (((next & mer1) != 0U) ^ ((next & mer2) != 0U))) return "single_bank_mer";
    if (!dual_bank && (next & bker) != 0U) return "single_bank_bker";
    return nullptr;
}

} // namespace

FlashPeripheral::FlashPeripheral(sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral("FLASH", 0x40, event_loop, trace),
      operation_event_(event_loop) {
    // RM0440 §3.7.1 category-3 reset: 1 WS, prefetch off, I/D caches enabled.
    setResetValue(acr, 0x00040601U);
    setResetValue(cr, lock | option_lock);
    setResetValue(optr, default_option_bytes);
    reset();
}

void FlashPeripheral::setPageEraseCallback(PageEraseCallback cb) {
    page_erase_callback_ = std::move(cb);
}
void FlashPeripheral::setOptionReloadCallback(OptionReloadCallback cb) {
    option_reload_callback_ = std::move(cb);
}
void FlashPeripheral::setProgramCallback(ProgramCallback cb) {
    program_callback_ = std::move(cb);
}

void FlashPeripheral::clearProgramStage() noexcept {
    program_stage_ = ProgramStage::idle;
    staged_program_address_ = staged_low_word_ = 0U;
}

void FlashPeripheral::rejectProgram(
    const std::uint32_t error_bit, const char* const reason, const std::uint32_t address
) {
    clearProgramStage();
    std::uint32_t status = registerValue(sr) | error_bit;
    if ((registerValue(cr) & errie) != 0U) status |= operr;
    setRegister(sr, status);
    traceEvent("flash_program_error", {
        {"address", hexValue(address)},
        {"reason", reason == nullptr ? "invalid" : reason},
        {"status", hexValue(registerValue(sr))},
    });
    updateInterruptLevel();
}

void FlashPeripheral::beginProgram(const std::uint32_t address, const std::uint64_t data) {
    clearProgramStage();
    program_address_ = address & ~7U;
    program_data_ = data;
    program_has_data_ = true;
    traceEvent("flash_program_staged", {
        {"address", hexValue(program_address_)}, {"data", hexValue(program_data_)},
    });
    startOperation(Operation::program, registerValue(cr));
}

void FlashPeripheral::programData(
    const std::uint32_t address, const mem::AccessSize size, const std::uint64_t value
) {
    if (operation_ != Operation::none) {
        traceEvent("flash_program_ignored", {{"address", hexValue(address)}, {"reason", "busy"}});
        return;
    }
    if ((registerValue(cr) & lock) != 0U) return rejectProgram(wrperr, "locked", address);
    if (detail::operatingRange2()) return rejectProgram(pgserr, "vos_range2", address);
    if ((registerValue(sr) & sequence_error_mask) != 0U) {
        return rejectProgram(pgserr, "previous_error", address);
    }
    if ((registerValue(cr) & (pg | fstpg)) == 0U) return rejectProgram(pgserr, "pg_clear", address);

    if (size == mem::AccessSize::word) {
        if ((address & 3U) != 0U) return rejectProgram(pgaerr, "misaligned_word", address);
        const std::uint32_t dw_addr = address & ~7U;
        const std::uint32_t offset = address & 7U;
        if (offset == 0U) {
            if (program_stage_ != ProgramStage::idle) {
                return rejectProgram(pgserr, "duplicate_low_word", address);
            }
            program_stage_ = ProgramStage::low_word;
            staged_program_address_ = dw_addr;
            staged_low_word_ = static_cast<std::uint32_t>(value);
            traceEvent("flash_program_low_word", {
                {"address", hexValue(address)}, {"data", hexValue(staged_low_word_)},
            });
            return;
        }
        if (offset == 4U) {
            if (program_stage_ != ProgramStage::low_word || staged_program_address_ != dw_addr) {
                return rejectProgram(pgserr, "high_word_without_low", address);
            }
            const std::uint64_t data = static_cast<std::uint64_t>(staged_low_word_)
                | (static_cast<std::uint64_t>(static_cast<std::uint32_t>(value)) << 32U);
            return beginProgram(dw_addr, data);
        }
        return rejectProgram(pgaerr, "word_offset", address);
    }
    if (size == mem::AccessSize::doubleword) {
        if ((address & 7U) != 0U) return rejectProgram(pgaerr, "misaligned_doubleword", address);
        if (program_stage_ != ProgramStage::idle) {
            return rejectProgram(pgserr, "doubleword_after_low_word", address);
        }
        return beginProgram(address, value);
    }
    rejectProgram(sizerr, "unsupported_size", address);
}

bool FlashPeripheral::busy() const noexcept { return (registerValue(sr) & busy_bit) != 0U; }
bool FlashPeripheral::eccCorrectionFlag() const noexcept { return (registerValue(eccr) & eccc) != 0U; }
bool FlashPeripheral::eccDoubleErrorFlag() const noexcept { return (registerValue(eccr) & eccd) != 0U; }
std::uint32_t FlashPeripheral::eccErrorAddress() const noexcept {
    return flash_base_ + (registerValue(eccr) & address_ecc);
}

void FlashPeripheral::injectEccError(const std::uint32_t address, const bool double_error) {
    std::uint32_t next = registerValue(eccr) & ~(eccc | eccd | address_ecc);
    next |= ((address - flash_base_) & address_ecc) | (double_error ? eccd : eccc);
    setRegister(eccr, next);
    updateInterruptLevel();
    traceEvent("flash_ecc_error", {
        {"address", hexValue(address)}, {"double", double_error ? "1" : "0"},
    });
}

std::uint32_t FlashPeripheral::loadRegister(
    const std::uint32_t word_offset, const mem::AccessContext&
) {
    return (word_offset == keyr || word_offset == optkeyr) ? 0U : registerValue(word_offset);
}

void FlashPeripheral::storeRegister(
    const std::uint32_t word_offset, const std::uint32_t previous,
    const std::uint32_t value, const std::uint32_t write_mask, const mem::AccessContext&
) {
    switch (word_offset) {
    case acr: {
        constexpr std::uint32_t writable =
            0x0fU | (1U << 8U) | (1U << 9U) | (1U << 10U) | (1U << 11U) | (1U << 12U) | (1U << 18U);
        const std::uint32_t mask = writable & write_mask;
        const std::uint32_t next = (previous & ~mask)
            | ((value & mask) & ~((1U << 11U) | (1U << 12U)));
        setRegister(acr, next);
        acr_ = next;
        const std::uint32_t req = minimumWaitStates(
            detail::operatingHclkHz(), detail::operatingRange2(), detail::operatingRange1Normal());
        if ((next & 0x0fU) < req) {
            traceEvent("clock_diagnostic", {
                {"offset", "0"}, {"value", std::to_string(next)},
                {"reason", "FLASH_ACR.LATENCY is below the minimum for HCLK"},
            });
        }
        if (((previous ^ next) & (0x0fU | (1U << 8U) | (1U << 9U) | (1U << 10U))) != 0U
            && ++acr_generation_ == 0U) {
            acr_generation_ = 1U;
        }
        break;
    }
    case keyr:
        if (advanceKeySequence(key_sequence_, value, flash_key1, flash_key2)) {
            setRegister(cr, registerValue(cr) & ~lock);
        }
        setRegister(keyr, 0U);
        break;
    case optkeyr:
        if (advanceKeySequence(option_key_sequence_, value, opt_key1, opt_key2)) {
            setRegister(cr, registerValue(cr) & ~option_lock);
        }
        setRegister(optkeyr, 0U);
        break;
    case sr:
        setRegister(sr, (previous & ~(value & write_mask)) & ~busy_bit);
        updateInterruptLevel();
        break;
    case eccr: {
        std::uint32_t next = previous & ~(value & (eccc | eccd));
        setRegister(eccr, (next & ~ecccie) | (value & ecccie));
        updateInterruptLevel();
        break;
    }
    case optr:
        setRegister(optr, (registerValue(cr) & option_lock) != 0U ? previous : value);
        break;
    case cr: {
        if ((previous & lock) != 0U || busy()) { setRegister(cr, previous); return; }
        std::uint32_t next = value;
        if ((previous & option_lock) != 0U || (next & lock) != 0U) next |= option_lock;
        setRegister(cr, next);
        if ((next & (pg | fstpg)) == 0U && operation_ == Operation::none) clearProgramStage();

        const auto reject = [this](const char* const reason) {
            traceEvent("flash_sequence_error", {{"reason", reason}});
            setRegister(sr, registerValue(sr) | pgserr);
            updateInterruptLevel();
        };
        const auto env_ok = [&]() {
            if (detail::operatingRange2()) { reject("vos_range2"); return false; }
            if ((registerValue(sr) & sequence_error_mask) != 0U) {
                reject("previous_error");
                return false;
            }
            return true;
        };

        if ((next & strt) != 0U && operation_ == Operation::none) {
            if (const char* err = eraseSequenceError(next, (option_bits_ & optr_dbank) != 0U)) {
                reject(err);
            } else if (env_ok() && (next & erase_select) != 0U) {
                startOperation(Operation::erase, next);
            }
        }
        if ((next & optstrt) != 0U && (registerValue(cr) & option_lock) == 0U
            && operation_ == Operation::none && env_ok()) {
            startOperation(Operation::option_program, next);
        }
        if ((next & obl_launch) != 0U && operation_ == Operation::none) {
            if ((registerValue(cr) & option_lock) == 0U) {
                setRegister(cr, registerValue(cr) & ~obl_launch);
                applyOptionBytes();
            } else {
                reject("obl_launch_locked");
            }
        }
        if (!busy() && operation_ == Operation::none) {
            setRegister(cr, registerValue(cr) & ~self_clearing_control);
        }
        updateInterruptLevel();
        break;
    }
    default:
        break;
    }
}

void FlashPeripheral::startOperation(const Operation operation, const std::uint32_t control) {
    operation_ = operation;
    operation_control_ = control;
    setRegister(sr, registerValue(sr) | busy_bit);
    updateInterruptLevel();

    const char* const name = operation == Operation::erase ? "erase"
        : operation == Operation::program ? "program" : "option_program";
    traceEvent("flash_operation_start", {
        {"operation", name},
        {"bank", (control & bker) != 0U ? "1" : "0"},
        {"page", std::to_string(pageNumber(control))},
    });
    if (eventLoop() == nullptr || operation_duration_ns_ == 0U) {
        completeOperation();
        return;
    }
    static_cast<void>(operation_event_.scheduleAfter(
        operation_duration_ns_, [this]() { completeOperation(); }));
}

void FlashPeripheral::completeOperation() {
    if (operation_ == Operation::none) return;
    const Operation op = operation_;
    const std::uint32_t control = operation_control_;
    const std::uint32_t prog_addr = program_address_;
    const std::uint64_t prog_data = program_data_;
    const bool has_data = program_has_data_;
    operation_ = Operation::none;
    operation_control_ = program_address_ = 0U;
    program_data_ = 0U;
    program_has_data_ = false;

    bool ok = true;
    if (op == Operation::erase && page_erase_callback_) {
        if ((control & (mer1 | mer2)) != 0U) {
            const bool dual = (option_bits_ & optr_dbank) != 0U;
            const bool b1 = (control & mer1) != 0U;
            const bool b2 = (control & mer2) != 0U;
            const std::uint32_t first = (dual && !b1 && b2) ? 1U : 0U;
            const std::uint32_t banks = (dual && b1 && b2) ? 2U : 1U;
            const std::uint32_t pages = page_size_ == 0U ? 0U : bank_size_ / page_size_;
            for (std::uint32_t b = first; b < first + banks && ok; ++b) {
                for (std::uint32_t p = 0U; p < pages && ok; ++p) {
                    const std::uint32_t base = flash_base_ + b * bank_size_ + p * page_size_;
                    if (!page_erase_callback_(base, page_size_)) ok = false;
                }
            }
        } else {
            const std::uint32_t bank = (control & bker) != 0U ? 1U : 0U;
            const std::uint32_t base =
                flash_base_ + bank * bank_size_ + pageNumber(control) * page_size_;
            ok = static_cast<bool>(page_erase_callback_(base, page_size_));
        }
    } else if (op == Operation::program && has_data && program_callback_) {
        ok = static_cast<bool>(program_callback_(prog_addr, prog_data));
    }

    std::uint32_t status = registerValue(sr) & ~busy_bit;
    const std::uint32_t cur_cr = registerValue(cr);
    if (ok && (cur_cr & eopie) != 0U) status |= eop;
    else if (!ok && (cur_cr & errie) != 0U) status |= operr;
    setRegister(sr, status);
    setRegister(cr, cur_cr & ~self_clearing_control);
    if (ok && op == Operation::option_program) applyOptionBytes();

    const char* const ok_str = ok ? "1" : "0";
    if (op == Operation::erase) {
        traceEvent("flash_erase_complete", {
            {"bank", (control & bker) != 0U ? "1" : "0"},
            {"page", std::to_string(pageNumber(control))}, {"success", ok_str},
        });
    } else if (op == Operation::program) {
        traceEvent("flash_program_complete", {
            {"address", hexValue(prog_addr)}, {"data", hexValue(prog_data)}, {"success", ok_str},
        });
    } else {
        traceEvent("flash_operation_complete", {{"operation", "option_program"}, {"success", ok_str}});
    }
    updateInterruptLevel();
}

void FlashPeripheral::applyOptionBytes() {
    option_bits_ = registerValue(optr);
    ++option_reload_count_;
    updateBankGeometry(option_bits_, single_bank_size_, page_size_, bank_size_);
    traceEvent("flash_option_reload", {
        {"option_bytes", hexValue(option_bits_)},
        {"dbank", (option_bits_ & optr_dbank) != 0U ? "1" : "0"},
    });
    if (option_reload_callback_) option_reload_callback_(option_bits_);
}

void FlashPeripheral::updateInterruptLevel() {
    const std::uint32_t status = registerValue(sr);
    const std::uint32_t control = registerValue(cr);
    const std::uint32_t ecc = registerValue(eccr);
    const bool asserted = ((status & eop) != 0U && (control & eopie) != 0U)
        || ((status & error_mask) != 0U && (control & errie) != 0U)
        || ((ecc & (eccc | eccd)) != 0U && (ecc & ecccie) != 0U);
    setInterruptLevel(0U, asserted);
}

bool FlashPeripheral::advanceKeySequence(
    KeySequence& sequence, const std::uint32_t value,
    const std::uint32_t first_key, const std::uint32_t second_key
) noexcept {
    if (sequence == KeySequence::first_key_seen && value == second_key) {
        sequence = KeySequence::idle;
        return true;
    }
    sequence = value == first_key ? KeySequence::first_key_seen : KeySequence::idle;
    return false;
}

void FlashPeripheral::onReset() {
    key_sequence_ = option_key_sequence_ = KeySequence::idle;
    operation_event_.cancel();
    operation_ = Operation::none;
    operation_control_ = program_address_ = 0U;
    program_data_ = 0U;
    program_has_data_ = false;
    clearProgramStage();
    acr_ = registerValue(acr);
    if (++acr_generation_ == 0U) acr_generation_ = 1U;
    setRegister(sr, registerValue(sr) & ~busy_bit);
    option_bits_ = registerValue(optr);
    updateBankGeometry(option_bits_, single_bank_size_, page_size_, bank_size_);
    option_reload_count_ = 0U;
    updateInterruptLevel();
}

} // namespace fil::stm32g4
