#include "fil/stm32g4/peripheral.hpp"

#include "fil/common/format.hpp"

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <string>
#include <utility>

namespace fil::stm32g4 {

namespace detail {
bool operatingRange2() noexcept;
bool operatingRange1Normal() noexcept;
std::uint64_t operatingHclkHz() noexcept;
} // namespace detail

namespace {

constexpr std::uint32_t acr = 0x00;
constexpr std::uint32_t keyr = 0x08;
constexpr std::uint32_t optkeyr = 0x0c;
constexpr std::uint32_t sr = 0x10;
constexpr std::uint32_t cr = 0x14;
constexpr std::uint32_t eccr = 0x18;
constexpr std::uint32_t optr = 0x20;
constexpr std::uint32_t busy_bit = 1U << 16U;
constexpr std::uint32_t lock = 1U << 31U;
constexpr std::uint32_t option_lock = 1U << 30U;

// FLASH_CR operation, interrupt and option bits (STM32G4 RM0440).
constexpr std::uint32_t pg = 1U << 0U;          ///< Program enable.
constexpr std::uint32_t per = 1U << 1U;         ///< Page erase enable.
constexpr std::uint32_t mer1 = 1U << 2U;        ///< Mass erase bank 1.
constexpr std::uint32_t bker = 1U << 11U;       ///< Bank select for page erase.
constexpr std::uint32_t mer2 = 1U << 15U;       ///< Mass erase bank 2.
constexpr std::uint32_t strt = 1U << 16U;       ///< Start erase.
constexpr std::uint32_t optstrt = 1U << 17U;    ///< Start option-byte programming.
constexpr std::uint32_t fstpg = 1U << 18U;      ///< Fast programming.
constexpr std::uint32_t eopie = 1U << 24U;      ///< End-of-operation interrupt enable.
constexpr std::uint32_t errie = 1U << 25U;      ///< Error interrupt enable.
constexpr std::uint32_t obl_launch = 1U << 27U; ///< Option-byte loader launch.
constexpr std::uint32_t self_clearing_control = strt | optstrt | obl_launch;
constexpr std::uint32_t erase_select = per | mer1 | mer2;

// FLASH_SR status and error bits.
constexpr std::uint32_t eop = 1U << 0U;      ///< End of operation.
constexpr std::uint32_t operr = 1U << 1U;    ///< Operation error.
constexpr std::uint32_t progerr = 1U << 3U;  ///< Programming error.
constexpr std::uint32_t wrperr = 1U << 4U;   ///< Write protection error.
constexpr std::uint32_t pgaerr = 1U << 5U;   ///< Programming alignment error.
constexpr std::uint32_t sizerr = 1U << 6U;   ///< Size error.
constexpr std::uint32_t pgserr = 1U << 7U;   ///< Programming sequence error.
constexpr std::uint32_t misserr = 1U << 8U;  ///< Fast programming data miss.
constexpr std::uint32_t fasterr = 1U << 9U;  ///< Fast programming error.
constexpr std::uint32_t rderr = 1U << 14U;   ///< Read error.
constexpr std::uint32_t optverr = 1U << 15U; ///< Option validity error.
constexpr std::uint32_t error_mask =
    operr | progerr | wrperr | pgaerr | sizerr | pgserr | misserr | fasterr | rderr | optverr;
constexpr std::uint32_t sequence_error_mask =
    operr | progerr | wrperr | pgaerr | sizerr | pgserr | misserr | fasterr;

// FLASH_ECCR fields.
constexpr std::uint32_t address_ecc = 0x7ffffU;
constexpr std::uint32_t ecccie = 1U << 24U;
constexpr std::uint32_t eccc = 1U << 30U; ///< Single-bit error corrected.
constexpr std::uint32_t eccd = 1U << 31U; ///< Double-bit error detected.

// FLASH_OPTR.DBANK controls whether the configured bank is split in two.
constexpr std::uint32_t optr_dbank = 1U << 22U;

// RM0440 unlock key sequences, written in order.
constexpr std::uint32_t flash_unlock_key1 = 0x45670123U;
constexpr std::uint32_t flash_unlock_key2 = 0xcdef89abU;
constexpr std::uint32_t option_unlock_key1 = 0x08192a3bU;
constexpr std::uint32_t option_unlock_key2 = 0x4c5d6e7fU;

// RM0440 §3.4.1/Table 11 ST production user option image: DBANK=1 (two
// 256-Kbyte banks of 2-Kbyte pages), BOR level 4, watchdog software mode.
constexpr std::uint32_t default_option_bytes = 0xFFEFF8AAU;

/** @brief RM0440 §3.3.3 Table 9 minimum wait states for the operating point. */
std::uint32_t minimumWaitStates(
    const std::uint64_t hclk_hz, const bool range2, const bool range1_normal
) noexcept {
    static constexpr std::uint64_t range2_thresholds[]{12'000'000U, 24'000'000U, 26'000'000U};
    static constexpr std::uint64_t normal_thresholds[]{
        30'000'000U, 60'000'000U, 90'000'000U, 120'000'000U, 150'000'000U};
    static constexpr std::uint64_t boost_thresholds[]{
        34'000'000U, 68'000'000U, 102'000'000U, 136'000'000U, 170'000'000U};
    const std::uint64_t* thresholds = boost_thresholds;
    std::size_t count = std::size(boost_thresholds);
    if (range2) {
        thresholds = range2_thresholds;
        count = std::size(range2_thresholds);
    } else if (range1_normal) {
        thresholds = normal_thresholds;
        count = std::size(normal_thresholds);
    }
    for (std::size_t index = 0U; index < count; ++index) {
        if (hclk_hz <= thresholds[index]) return static_cast<std::uint32_t>(index);
    }
    return 15U;
}

/** @brief Reconstructs the flat page number from the contiguous CR PNB field. */
std::uint32_t pageNumberFromControl(const std::uint32_t control) {
    return (control >> 3U) & 0x7fU;
}

} // namespace

FlashPeripheral::FlashPeripheral(
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral("FLASH", 0x40, event_loop, trace),
    operation_event_(event_loop) {
    // RM0440 §3.7.1 category-3 reset: 1 WS, prefetch off, I/D caches enabled.
    setResetValue(acr, 0x00040601U);
    setResetValue(cr, lock | option_lock);
    setResetValue(optr, default_option_bytes);
    reset();
}

void FlashPeripheral::setPageEraseCallback(PageEraseCallback callback) {
    page_erase_callback_ = std::move(callback);
}

void FlashPeripheral::setOptionReloadCallback(OptionReloadCallback callback) {
    option_reload_callback_ = std::move(callback);
}

void FlashPeripheral::setProgramCallback(ProgramCallback callback) {
    program_callback_ = std::move(callback);
}

void FlashPeripheral::clearProgramStage() noexcept {
    program_stage_ = ProgramStage::idle;
    staged_program_address_ = 0U;
    staged_low_word_ = 0U;
}

void FlashPeripheral::rejectProgram(
    const std::uint32_t error_bit,
    const char* const reason,
    const std::uint32_t address
) {
    clearProgramStage();
    std::uint32_t status = registerValue(sr) | error_bit;
    if ((registerValue(cr) & errie) != 0U) status |= operr;
    setRegister(sr, status);
    traceEvent(
        "flash_program_error",
        {
            {"address", hexValue(address)},
            {"reason", reason == nullptr ? "invalid" : reason},
            {"status", hexValue(registerValue(sr))},
        }
    );
    updateInterruptLevel();
}

void FlashPeripheral::beginProgram(
    const std::uint32_t address,
    const std::uint64_t data
) {
    clearProgramStage();
    program_address_ = address & ~7U;
    program_data_ = data;
    program_has_data_ = true;
    traceEvent(
        "flash_program_staged",
        {
            {"address", hexValue(program_address_)},
            {"data", hexValue(program_data_)},
        }
    );
    startOperation(Operation::program, registerValue(cr));
}

void FlashPeripheral::programData(
    const std::uint32_t address,
    const mem::AccessSize size,
    const std::uint64_t value
) {
    if (operation_ != Operation::none) {
        traceEvent(
            "flash_program_ignored",
            {
                {"address", hexValue(address)},
                {"reason", "busy"},
            }
        );
        return;
    }
    if ((registerValue(cr) & lock) != 0U) {
        rejectProgram(wrperr, "locked", address);
        return;
    }
    if (detail::operatingRange2()) {
        // RM0440 §3.3.2: program/erase are not possible in voltage Range 2.
        rejectProgram(pgserr, "vos_range2", address);
        return;
    }
    if ((registerValue(sr) & sequence_error_mask) != 0U) {
        // A previous operation error must be cleared before a new operation.
        rejectProgram(pgserr, "previous_error", address);
        return;
    }
    if ((registerValue(cr) & (pg | fstpg)) == 0U) {
        rejectProgram(pgserr, "pg_clear", address);
        return;
    }

    if (size == mem::AccessSize::word) {
        if ((address & 3U) != 0U) {
            rejectProgram(pgaerr, "misaligned_word", address);
            return;
        }
        const std::uint32_t doubleword_address = address & ~7U;
        const std::uint32_t offset = address & 7U;
        if (offset == 0U) {
            if (program_stage_ != ProgramStage::idle) {
                rejectProgram(pgserr, "duplicate_low_word", address);
                return;
            }
            program_stage_ = ProgramStage::low_word;
            staged_program_address_ = doubleword_address;
            staged_low_word_ = static_cast<std::uint32_t>(value);
            traceEvent(
                "flash_program_low_word",
                {
                    {"address", hexValue(address)},
                    {"data", hexValue(staged_low_word_)},
                }
            );
            return;
        }
        if (offset == 4U) {
            if (program_stage_ != ProgramStage::low_word
                || staged_program_address_ != doubleword_address) {
                rejectProgram(pgserr, "high_word_without_low", address);
                return;
            }
            const std::uint64_t data =
                static_cast<std::uint64_t>(staged_low_word_)
                | (static_cast<std::uint64_t>(static_cast<std::uint32_t>(value)) << 32U);
            beginProgram(doubleword_address, data);
            return;
        }
        rejectProgram(pgaerr, "word_offset", address);
        return;
    }

    if (size == mem::AccessSize::doubleword) {
        if ((address & 7U) != 0U) {
            rejectProgram(pgaerr, "misaligned_doubleword", address);
            return;
        }
        if (program_stage_ != ProgramStage::idle) {
            rejectProgram(pgserr, "doubleword_after_low_word", address);
            return;
        }
        beginProgram(address, value);
        return;
    }

    rejectProgram(sizerr, "unsupported_size", address);
}

bool FlashPeripheral::busy() const noexcept {
    return (registerValue(sr) & busy_bit) != 0U;
}

bool FlashPeripheral::eccCorrectionFlag() const noexcept {
    return (registerValue(eccr) & eccc) != 0U;
}

bool FlashPeripheral::eccDoubleErrorFlag() const noexcept {
    return (registerValue(eccr) & eccd) != 0U;
}

std::uint32_t FlashPeripheral::eccErrorAddress() const noexcept {
    return flash_base_ + (registerValue(eccr) & address_ecc);
}

void FlashPeripheral::injectEccError(const std::uint32_t address, const bool double_error) {
    std::uint32_t next = registerValue(eccr) & ~(eccc | eccd | address_ecc);
    next |= (address - flash_base_) & address_ecc;
    next |= double_error ? eccd : eccc;
    setRegister(eccr, next);
    updateInterruptLevel();
    traceEvent(
        "flash_ecc_error",
        {
            {"address", hexValue(address)},
            {"double", double_error ? "1" : "0"},
        }
    );
}

std::uint32_t FlashPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == keyr || word_offset == optkeyr) {
        return 0;
    }
    return registerValue(word_offset);
}

void FlashPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == acr) {
        // RM0440 FLASH_ACR: LATENCY[3:0] (4 bits, values 0-15), PRFTEN(8),
        // ICEN(9), DCEN(10), ICRST(11), DCRST(12), DBG_SWEN(18, rw reset 1).
        // Reset bits clear immediately (no cached lines are modelled); RUN_PD
        // and SLEEP_PD require the power-down key and are not modelled.
        // LATENCY/PRFTEN/ICEN/DCEN changes bump the generation so loop proofs
        // fail closed across ACR rewrites.
        constexpr std::uint32_t writable =
            0x0fU | (1U << 8U) | (1U << 9U) | (1U << 10U) | (1U << 11U)
            | (1U << 12U) | (1U << 18U);
        const std::uint32_t masked = value & writable & write_mask;
        std::uint32_t next = (previous & ~(writable & write_mask))
            | (masked & ~((1U << 11U) | (1U << 12U)));
        setRegister(acr, next);
        acr_ = next;
        const std::uint32_t required = minimumWaitStates(
            detail::operatingHclkHz(),
            detail::operatingRange2(),
            detail::operatingRange1Normal());
        if ((next & 0x0fU) < required) {
            traceEvent("clock_diagnostic", {
                {"offset", "0"},
                {"value", std::to_string(next)},
                {"reason", "FLASH_ACR.LATENCY is below the minimum for HCLK"},
            });
        }
        if (((previous ^ next) & (0x0fU | (1U << 8U) | (1U << 9U) | (1U << 10U))) != 0U) {
            ++acr_generation_;
            if (acr_generation_ == 0U) acr_generation_ = 1U;
        }
        return;
    }
    if (word_offset == keyr) {
        if (advanceKeySequence(key_sequence_, value, flash_unlock_key1, flash_unlock_key2)) {
            setRegister(cr, registerValue(cr) & ~lock);
        }
        setRegister(keyr, 0);
    } else if (word_offset == optkeyr) {
        if (advanceKeySequence(
                option_key_sequence_, value, option_unlock_key1, option_unlock_key2)) {
            setRegister(cr, registerValue(cr) & ~option_lock);
        }
        setRegister(optkeyr, 0);
    } else if (word_offset == sr) {
        setRegister(sr, (previous & ~(value & write_mask)) & ~busy_bit);
        updateInterruptLevel();
    } else if (word_offset == eccr) {
        // ECCC/ECCD are write-one-to-clear; ADDR_ECC is read-only and ECCIE
        // is an ordinary read/write enable bit.
        std::uint32_t next = previous & ~(value & (eccc | eccd));
        next = (next & ~ecccie) | (value & ecccie);
        setRegister(eccr, next);
        updateInterruptLevel();
    } else if (word_offset == optr) {
        if ((registerValue(cr) & option_lock) != 0U) {
            setRegister(optr, previous);
        } else {
            setRegister(optr, value);
        }
    } else if (word_offset == cr && ((previous & lock) != 0U || busy())) {
        // RM0440 §3.3.5: CR writes are ignored while LOCK=1 or BSY=1.
        setRegister(cr, previous);
    } else if (word_offset == cr) {
        // Command strobes stay set while BSY=1 and are cleared at completion.
        std::uint32_t next = value;
        // OPTLOCK is set-only and also set by LOCK; OPTKEYR alone clears it.
        if ((previous & option_lock) != 0U || (next & lock) != 0U) {
            next |= option_lock;
        }
        setRegister(cr, next);
        if ((next & (pg | fstpg)) == 0U && operation_ == Operation::none) {
            // Leaving program mode discards any half-staged doubleword.
            clearProgramStage();
        }
        const auto reject_operation = [this](const char* const reason) {
            std::uint32_t status = registerValue(sr) | pgserr;
            traceEvent("flash_sequence_error", {{"reason", reason}});
            setRegister(sr, status);
            updateInterruptLevel();
        };
        if ((next & strt) != 0U && operation_ == Operation::none) {
            const bool erase_requested = (next & erase_select) != 0U;
            const bool pgs_are_erase = (next & pg) != 0U
                && (next & erase_select) != 0U;
            const bool fast_and_erase = (next & fstpg) != 0U
                && (next & erase_select) != 0U;
            const bool mixed_per_bank = (next & per) != 0U
                && (next & (mer1 | mer2)) != 0U;
            const bool dual_bank = (option_bits_ & optr_dbank) != 0U;
            const bool single_bank_mer = !dual_bank
                && (((next & mer1) != 0U) ^ ((next & mer2) != 0U));
            const bool single_bank_bker = !dual_bank && (next & bker) != 0U;
            if (pgs_are_erase || fast_and_erase || mixed_per_bank
                || single_bank_mer || single_bank_bker) {
                reject_operation(pgs_are_erase ? "pg_with_erase"
                    : fast_and_erase ? "fstpg_with_erase"
                    : mixed_per_bank ? "per_with_mass_erase"
                    : single_bank_mer ? "single_bank_mer"
                    : "single_bank_bker");
            } else if (detail::operatingRange2()) {
                reject_operation("vos_range2");
            } else if ((registerValue(sr) & sequence_error_mask) != 0U) {
                reject_operation("previous_error");
            } else if (erase_requested) {
                startOperation(Operation::erase, next);
            }
        }
        if ((next & optstrt) != 0U
            && (registerValue(cr) & option_lock) == 0U
            && operation_ == Operation::none) {
            if (detail::operatingRange2()) {
                reject_operation("vos_range2");
            } else if ((registerValue(sr) & sequence_error_mask) != 0U) {
                reject_operation("previous_error");
            } else {
                startOperation(Operation::option_program, next);
            }
        }
        if ((next & obl_launch) != 0U && operation_ == Operation::none) {
            // RM0440 §3.4.4: OBL_LAUNCH requires OPTLOCK=0. A real device
            // generates a system reset after loading; the emulator applies the
            // option image in place (board reset wiring is out of this file).
            if ((registerValue(cr) & option_lock) == 0U) {
                setRegister(cr, registerValue(cr) & ~obl_launch);
                applyOptionBytes();
            } else {
                reject_operation("obl_launch_locked");
            }
        }
        if (!busy() && operation_ == Operation::none) {
            setRegister(cr, registerValue(cr) & ~self_clearing_control);
        }
        updateInterruptLevel();
    }
}

void FlashPeripheral::startOperation(
    const Operation operation,
    const std::uint32_t control
) {
    operation_ = operation;
    operation_control_ = control;
    setRegister(sr, registerValue(sr) | busy_bit);
    updateInterruptLevel();

    const char* const name = operation == Operation::erase ? "erase"
        : operation == Operation::program ? "program" : "option_program";
    traceEvent(
        "flash_operation_start",
        {
            {"operation", name},
            {"bank", (control & bker) != 0U ? "1" : "0"},
            {"page", std::to_string(pageNumberFromControl(control))},
        }
    );

    // Without a scheduler there is no simulated time to advance; the model
    // completes synchronously so standalone users remain deterministic.
    if (eventLoop() == nullptr || operation_duration_ns_ == 0U) {
        completeOperation();
        return;
    }
    static_cast<void>(operation_event_.scheduleAfter(operation_duration_ns_, [this]() {
        completeOperation();
    }));
}

void FlashPeripheral::completeOperation() {
    if (operation_ == Operation::none) return;
    const Operation operation = operation_;
    const std::uint32_t control = operation_control_;
    const std::uint32_t program_address = program_address_;
    const std::uint64_t program_data = program_data_;
    const bool program_has_data = program_has_data_;
    operation_ = Operation::none;
    operation_control_ = 0U;
    program_address_ = 0U;
    program_data_ = 0U;
    program_has_data_ = false;

    bool succeeded = true;
    if (operation == Operation::erase && page_erase_callback_) {
        const bool mass = (control & (mer1 | mer2)) != 0U;
        const bool dual_bank = (option_bits_ & optr_dbank) != 0U;
        if (mass) {
            std::uint32_t first_bank = 0U;
            std::uint32_t banks = 1U;
            if (dual_bank) {
                const bool bank1 = (control & mer1) != 0U;
                const bool bank2 = (control & mer2) != 0U;
                if (bank1 && bank2) {
                    banks = 2U;
                } else if (bank2) {
                    first_bank = 1U;
                }
            }
            const std::uint32_t pages =
                page_size_ == 0U ? 0U : bank_size_ / page_size_;
            for (std::uint32_t bank = first_bank;
                 bank < first_bank + banks && succeeded; ++bank) {
                for (std::uint32_t page = 0U; page < pages; ++page) {
                    const std::uint32_t page_base =
                        flash_base_ + bank * bank_size_ + page * page_size_;
                    if (!page_erase_callback_(page_base, page_size_)) {
                        succeeded = false;
                        break;
                    }
                }
            }
        } else {
            const std::uint32_t bank = (control & bker) != 0U ? 1U : 0U;
            const std::uint32_t page = pageNumberFromControl(control);
            const std::uint32_t page_base =
                flash_base_ + bank * bank_size_ + page * page_size_;
            succeeded = static_cast<bool>(page_erase_callback_(page_base, page_size_));
        }
    } else if (operation == Operation::program
        && program_has_data
        && program_callback_) {
        succeeded = static_cast<bool>(program_callback_(program_address, program_data));
    }

    std::uint32_t status = registerValue(sr) & ~busy_bit;
    // RM0440 §3.7.5: EOP is set only with EOPIE, OPERR only with ERRIE; the
    // preceding error flags are preserved until software clears them.
    if (succeeded) {
        if ((registerValue(cr) & eopie) != 0U) status |= eop;
    } else {
        if ((registerValue(cr) & errie) != 0U) status |= operr;
    }
    setRegister(sr, status);
    // STRT/OPTSTRT are cleared by hardware when the operation completes.
    setRegister(cr, registerValue(cr) & ~self_clearing_control);

    if (succeeded && operation == Operation::option_program) {
        applyOptionBytes();
    }

    if (operation == Operation::erase) {
        traceEvent(
            "flash_erase_complete",
            {
                {"bank", (control & bker) != 0U ? "1" : "0"},
                {"page", std::to_string(pageNumberFromControl(control))},
                {"success", succeeded ? "1" : "0"},
            }
        );
    } else if (operation == Operation::program) {
        traceEvent(
            "flash_program_complete",
            {
                {"address", hexValue(program_address)},
                {"data", hexValue(program_data)},
                {"success", succeeded ? "1" : "0"},
            }
        );
    } else {
        traceEvent(
            "flash_operation_complete",
            {
                {"operation", "option_program"},
                {"success", succeeded ? "1" : "0"},
            }
        );
    }
    updateInterruptLevel();
}

void FlashPeripheral::cancelOperation() noexcept {
    operation_event_.cancel();
    operation_ = Operation::none;
    operation_control_ = 0U;
    program_address_ = 0U;
    program_data_ = 0U;
    program_has_data_ = false;
    clearProgramStage();
}

void FlashPeripheral::applyOptionBytes() {
    option_bits_ = registerValue(optr);
    ++option_reload_count_;
    // RM0440 §3.3.1: DBANK=1 splits the configured flash into two banks of
    // 2-Kbyte pages; DBANK=0 is one bank of 4-Kbyte pages.
    const bool dual_bank = (option_bits_ & optr_dbank) != 0U;
    page_size_ = dual_bank ? 2048U : 4096U;
    bank_size_ = dual_bank ? single_bank_size_ / 2U : single_bank_size_;
    traceEvent(
        "flash_option_reload",
        {
            {"option_bytes", hexValue(option_bits_)},
            {"dbank", dual_bank ? "1" : "0"},
        }
    );
    if (option_reload_callback_) option_reload_callback_(option_bits_);
}

void FlashPeripheral::updateInterruptLevel() {
    const std::uint32_t status = registerValue(sr);
    const std::uint32_t control = registerValue(cr);
    const std::uint32_t ecc = registerValue(eccr);
    const bool end_of_operation = (status & eop) != 0U && (control & eopie) != 0U;
    const bool operation_error = (status & error_mask) != 0U && (control & errie) != 0U;
    const bool ecc_error = (ecc & (eccc | eccd)) != 0U && (ecc & ecccie) != 0U;
    setInterruptLevel(0U, end_of_operation || operation_error || ecc_error);
}

bool FlashPeripheral::advanceKeySequence(
    KeySequence& sequence,
    const std::uint32_t value,
    const std::uint32_t first_key,
    const std::uint32_t second_key
) noexcept {
    switch (sequence) {
    case KeySequence::first_key_seen:
        if (value == second_key) {
            sequence = KeySequence::idle;
            return true;
        }
        break;
    case KeySequence::idle:
        break;
    }
    sequence = value == first_key ? KeySequence::first_key_seen : KeySequence::idle;
    return false;
}

void FlashPeripheral::onReset() {
    key_sequence_ = KeySequence::idle;
    option_key_sequence_ = KeySequence::idle;
    cancelOperation();
    acr_ = registerValue(acr);
    ++acr_generation_;
    if (acr_generation_ == 0U) acr_generation_ = 1U;
    setRegister(sr, registerValue(sr) & ~busy_bit);
    option_bits_ = registerValue(optr);
    const bool dual_bank = (option_bits_ & optr_dbank) != 0U;
    page_size_ = dual_bank ? 2048U : 4096U;
    bank_size_ = dual_bank ? single_bank_size_ / 2U : single_bank_size_;
    option_reload_count_ = 0U;
    updateInterruptLevel();
}

} // namespace fil::stm32g4
