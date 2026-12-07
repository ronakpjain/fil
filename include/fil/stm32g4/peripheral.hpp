#pragma once

/** @file peripheral.hpp
 *  @brief Deterministic STM32G4 register-backed peripheral foundations.
 */

#include "fil/common/inline_buffer.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/sim/event_loop.hpp"
#include "fil/sim/trace.hpp"

#include <array>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::stm32g4 {

/**
 * @brief Per-word access policy for the generic register bank.
 *
 * Masks are disjoint in normal use. When they overlap, read-as-zero and
 * read-only writes win over write-one-to-clear and write-one-to-set, and
 * write-one-to-set wins over write-one-to-clear. Reserved bits are diagnostic
 * only; combine them with read-only/read-as-zero when hardware ignores them.
 */
struct RegisterAccess {
    std::uint32_t writable{0xffffffffU};    ///< Bits eligible for ordinary writes.
    std::uint32_t write_one_to_clear{0};    ///< Written ones clear these bits.
    std::uint32_t write_one_to_set{0};      ///< Written ones set these bits.
    std::uint32_t read_only{0};             ///< Writes are ignored; reads unchanged.
    std::uint32_t read_as_zero{0};          ///< Writes are ignored; reads return zero.
    std::uint32_t reserved{0};              ///< Written ones emit a diagnostic.
};

/** @brief Diagnostic snapshot for a write that touched reserved register bits. */
struct ReservedRegisterWrite {
    sim::SimTimeNs time_ns{0};
    std::uint32_t offset{0};
    std::uint32_t previous{0};
    std::uint32_t value{0};
    std::uint32_t write_mask{0};
    std::uint32_t reserved_mask{0};
    std::uint32_t pc{0};
};

/**
 * @brief Reusable little-endian 32-bit register-block MMIO implementation.
 *
 * Accesses of every MemoryBus width are merged at byte granularity. Derived
 * peripherals override per-word hooks only for registers with side effects.
 * Per-word access policies and optional callbacks provide W1C/W1S, read-only,
 * read-as-zero, reserved-bit diagnostics and clear-on-read behavior without a
 * subclass for each register.
 */
class RegisterPeripheral : public mem::MmioDevice {
public:
    using InterruptLevelCallback = std::function<void(std::uint32_t line, bool asserted)>;
    using RegisterWriteHook = std::function<void(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    )>;
    using RegisterReadHook = std::function<std::uint32_t(
        std::uint32_t word_offset,
        std::uint32_t value,
        const mem::AccessContext& context
    )>;

    RegisterPeripheral(
        std::string name,
        std::uint32_t register_block_size,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~RegisterPeripheral() override;

    RegisterPeripheral(const RegisterPeripheral&) = delete;
    RegisterPeripheral& operator=(const RegisterPeripheral&) = delete;
    RegisterPeripheral(RegisterPeripheral&&) = delete;
    RegisterPeripheral& operator=(RegisterPeripheral&&) = delete;

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(
        std::uint32_t offset,
        mem::AccessSize size,
        const mem::AccessContext& context
    ) override;

    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(
        std::uint32_t offset,
        mem::AccessSize size,
        std::uint64_t value,
        const mem::AccessContext& context
    ) override;

    [[nodiscard]] std::string_view name() const noexcept override { return name_; }
    [[nodiscard]] std::uint32_t size() const noexcept { return block_size_; }

    /** @brief Restores every register to its configured reset value. */
    void reset();

    /** @brief Reads stored state without invoking device side effects. */
    [[nodiscard]] std::uint32_t peekRegister(std::uint32_t word_offset) const noexcept;

    /** @brief Replaces the access policy for one aligned register word. */
    void configureRegister(std::uint32_t word_offset, RegisterAccess access) noexcept;
    /** @brief Gets one register's policy, or the permissive default when out of range. */
    [[nodiscard]] RegisterAccess registerAccess(std::uint32_t word_offset) const noexcept;
    /** @brief Restricts ordinary writes to the selected bits. */
    void setWritableMask(std::uint32_t word_offset, std::uint32_t mask) noexcept;
    /** @brief Marks bits that a written one clears (write-one-to-clear). */
    void setWriteOneToClearMask(std::uint32_t word_offset, std::uint32_t mask) noexcept;
    /** @brief Marks bits that a written one sets (write-one-to-set). */
    void setWriteOneToSetMask(std::uint32_t word_offset, std::uint32_t mask) noexcept;
    /** @brief Marks bits whose writes are ignored while reads stay unchanged. */
    void setReadOnlyMask(std::uint32_t word_offset, std::uint32_t mask) noexcept;
    /** @brief Marks bits that read as zero and ignore writes. */
    void setReadAsZeroMask(std::uint32_t word_offset, std::uint32_t mask) noexcept;
    /** @brief Marks bits that emit a trace diagnostic when written as one. */
    void setReservedMask(std::uint32_t word_offset, std::uint32_t mask) noexcept;

    /**
     * @brief Installs an optional per-word write callback.
     *
     * The callback runs after generic storage and storeRegister(), observes the
     * final stored value, and may perform side effects. A derived peripheral may
     * also call its protected setRegister() to override the stored value.
     */
    void setRegisterWriteHook(std::uint32_t word_offset, RegisterWriteHook hook);
    /** @brief Installs an optional per-word read callback that returns the exposed value. */
    void setRegisterReadHook(std::uint32_t word_offset, RegisterReadHook hook);
    void clearRegisterWriteHook(std::uint32_t word_offset) noexcept;
    void clearRegisterReadHook(std::uint32_t word_offset) noexcept;

    /** @brief Number of writes that touched reserved bits since the last reset of diagnostics. */
    [[nodiscard]] std::uint64_t reservedWriteCount() const noexcept {
        return reserved_write_count_;
    }
    /** @brief Most recent reserved-bit write diagnostic, when one has occurred. */
    [[nodiscard]] const std::optional<ReservedRegisterWrite>& lastReservedWrite() const noexcept {
        return last_reserved_write_;
    }
    void clearReservedWriteDiagnostics() noexcept {
        reserved_write_count_ = 0U;
        last_reserved_write_.reset();
    }

    /** @brief Replaces the recorder used by future side-effect traces. */
    void setTraceRecorder(sim::TraceRecorder* trace) noexcept { trace_ = trace; }

    /** @brief Observes level-sensitive interrupt requests, one callback per changed line. */
    void setInterruptLevelCallback(InterruptLevelCallback callback);
    [[nodiscard]] bool irqLevel(std::uint32_t line) const noexcept {
        return line < interrupt_levels_.size() && interrupt_levels_[line];
    }
    /** Install internal IRQ wiring that only updates interrupt-controller state.
     * It must not throw, schedule events, access CPU state or invoke observers.
     * Installing an ordinary callback revokes this permission.
     */
    void setDeviceLocalInterruptLevelCallback(InterruptLevelCallback callback);
    [[nodiscard]] std::uint64_t interruptLevelCallbackGeneration() const noexcept {
        return interrupt_level_callback_generation_;
    }

    /** @brief Qualifies future trace sources as `prefix.device`; empty restores the device name. */
    void setTraceSourcePrefix(std::string_view prefix);

    /** @brief Gets the fully qualified source used by future trace events. */
    [[nodiscard]] std::string_view traceSource() const noexcept { return trace_source_; }

protected:
    [[nodiscard]] std::uint32_t interruptLevelMask() const noexcept {
        return static_cast<std::uint32_t>(interrupt_levels_.to_ulong());
    }
    [[nodiscard]] bool deviceLocalInterruptRouting() const noexcept {
        return !interrupt_level_callback_ || interrupt_level_callback_device_local_;
    }
    [[nodiscard]] virtual std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    );

    virtual void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    );

    virtual void onReset();

    void setResetValue(std::uint32_t word_offset, std::uint32_t value) noexcept;
    void setRegister(std::uint32_t word_offset, std::uint32_t value) noexcept;
    [[nodiscard]] std::uint32_t registerValue(std::uint32_t word_offset) const noexcept;
    [[nodiscard]] const std::uint32_t* registerStorage(std::uint32_t word_offset) const noexcept;
    [[nodiscard]] sim::SimTimeNs currentTime() const noexcept;
    [[nodiscard]] sim::EventLoop* eventLoop() const noexcept { return event_loop_; }
    [[nodiscard]] bool traceEnabled() const noexcept {
        return trace_ != nullptr && trace_->enabled();
    }

    [[nodiscard]] bool traceObserverActive() const noexcept {
        return traceEnabled() && trace_->hasObserver();
    }

    /// Reports whether a trace type would be recorded (enabled and allowlisted).
    /// Producers of hot event types must check this before building fields.
    [[nodiscard]] bool tracePasses(std::string_view type) const noexcept {
        return traceEnabled() && trace_->passesFilter(type);
    }

    void traceEvent(std::string type, std::vector<sim::TraceField> fields = {});
    void setInterruptLevel(std::uint32_t line, bool asserted);

private:
    [[nodiscard]] mem::BusFault accessFault(
        std::uint32_t offset,
        mem::AccessSize size,
        const mem::AccessContext& context,
        std::string message
    ) const;

    [[nodiscard]] bool validRegisterOffset(std::uint32_t word_offset) const noexcept;
    [[nodiscard]] std::uint32_t applyReadPolicy(
        std::uint32_t word_offset,
        std::uint32_t value,
        const mem::AccessContext& context
    );
    void diagnoseReservedWrite(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t written,
        std::uint32_t write_mask,
        std::uint32_t reserved_mask,
        const mem::AccessContext& context
    );

    std::string name_;
    std::string trace_source_;
    std::uint32_t block_size_{0};
    InlineBuffer<std::uint32_t, 64U> registers_;
    InlineBuffer<std::uint32_t, 64U> reset_values_;
    InlineBuffer<RegisterAccess, 64U> register_access_;
    std::map<std::uint32_t, std::shared_ptr<const RegisterWriteHook>> write_hooks_;
    std::map<std::uint32_t, std::shared_ptr<const RegisterReadHook>> read_hooks_;
    std::uint64_t reserved_write_count_{0U};
    std::optional<ReservedRegisterWrite> last_reserved_write_;
    sim::EventLoop* event_loop_{nullptr};
    sim::TraceRecorder* trace_{nullptr};
    std::bitset<8U> interrupt_levels_{};
    InterruptLevelCallback interrupt_level_callback_;
    bool interrupt_level_callback_device_local_{false};
    std::uint64_t interrupt_level_callback_generation_{0U};
};

struct PeripheralAccess {
    sim::SimTimeNs time_ns{0};
    bool write{false};
    std::uint32_t offset{0};
    mem::AccessSize size{mem::AccessSize::byte};
    std::uint64_t value{0};
    std::uint32_t pc{0};
};

/** @brief Sparse, optionally strict fallback that preserves unknown writes. */
class UnknownMmioDevice final : public mem::MmioDevice {
public:
    explicit UnknownMmioDevice(
        std::string name = "unknown-mmio",
        std::uint32_t absolute_base = 0,
        bool strict = false,
        std::uint64_t default_read_value = 0,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(
        std::uint32_t offset,
        mem::AccessSize size,
        const mem::AccessContext& context
    ) override;
    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(
        std::uint32_t offset,
        mem::AccessSize size,
        std::uint64_t value,
        const mem::AccessContext& context
    ) override;
    [[nodiscard]] std::string_view name() const noexcept override { return name_; }

    void setStrict(bool strict) noexcept { strict_ = strict; }
    [[nodiscard]] bool strict() const noexcept { return strict_; }
    [[nodiscard]] const std::vector<PeripheralAccess>& accesses() const noexcept { return accesses_; }
    void setTraceSourcePrefix(std::string_view prefix);
    void clear();

private:
    [[nodiscard]] mem::BusFault fault(
        std::uint32_t offset,
        mem::AccessSize size,
        const mem::AccessContext& context,
        std::string message
    ) const;
    [[nodiscard]] sim::SimTimeNs currentTime() const noexcept;
    void traceAccess(const PeripheralAccess& access);

    std::string name_;
    std::string trace_source_;
    std::uint32_t absolute_base_{0};
    bool strict_{false};
    std::uint64_t default_read_value_{0};
    sim::EventLoop* event_loop_{nullptr};
    sim::TraceRecorder* trace_{nullptr};
    std::map<std::uint32_t, std::uint8_t> bytes_;
    std::vector<PeripheralAccess> accesses_;
};

/** @brief One computed RCC clock-domain rate delivered to subscribers. */
struct ClockDomain {
    std::string name;
    std::uint64_t hz{0};
    bool enabled{false};
};

/** @brief One source/divider node in the RCC clock graph. */
struct ClockNode {
    std::string name;
    std::uint64_t hz{0};
    bool enabled{false};
    std::vector<ClockNode*> consumers;
};

/** @brief Structured rejection of invalid RCC clock programming. */
struct ClockDiagnostic {
    std::uint32_t offset{0};
    std::uint32_t value{0};
    std::string reason;
};

/** @brief Reset cause recorded in RCC_CSR by a board restart path. */
enum class ResetCause : std::uint8_t {
    watchdog,
    window_watchdog,
    software,
    pin,
    brownout,
    low_power,
    option_byte,
};

class RccPeripheral final : public RegisterPeripheral {
public:
    using ClockDomainCallback = std::function<void(const ClockDomain&)>;
    using ClockGateCallback = std::function<void(bool enabled)>;
    using PeripheralResetCallback = std::function<void()>;
    using ClockDiagnosticCallback = std::function<void(const ClockDiagnostic&)>;

    /** @brief Deterministic oscillator/PLL startup delays; zero preserves immediate readiness. */
    struct OscillatorStartupDelays {
        sim::SimTimeNs hsi{0};
        sim::SimTimeNs hse{0};
        sim::SimTimeNs pll{0};
        sim::SimTimeNs lsi{0};
        sim::SimTimeNs lse{0};
        sim::SimTimeNs hsi48{0};
    };

    explicit RccPeripheral(
        bool hse_present = true,
        std::uint64_t hse_hz = 8000000,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    [[nodiscard]] std::uint64_t systemClockHz() const noexcept { return system_clock_hz_; }
    [[nodiscard]] std::uint64_t hclkHz() const noexcept { return hclk_hz_; }

    /** @brief Legacy notification used by timers before the named clock graph existed. */
    void setClockChangedCallback(std::function<void(std::uint64_t)> callback);
    /** @brief Test/benchmark override of the computed clock graph rate. */
    void forceSystemClockHz(std::uint64_t hz);
    /** Reports HCLK and independently gated ADC12/ADC345 kernel clocks. */
    void setAdcClockChangedCallback(
        std::function<void(std::uint64_t, std::uint64_t, std::uint64_t, bool, bool, bool)> callback
    );
    void setAdcResetChangedCallback(std::function<void(bool, bool)> callback);

    /** @brief Observes every named-domain rate/enable transition. */
    void setClockDomainChangedCallback(ClockDomainCallback callback);
    /** @brief Subscribes one named domain and immediately reports its current value. */
    void subscribeClockDomain(std::string_view name, ClockDomainCallback callback);
    /** @brief Looks up a computed domain; unknown names report a disabled zero rate. */
    [[nodiscard]] ClockDomain clockDomain(std::string_view name) const;
    [[nodiscard]] const std::vector<ClockDomain>& clockDomains() const noexcept {
        return clock_domains_;
    }

    /** @brief Looks up one graph node (case-insensitive) or null when unknown. */
    [[nodiscard]] const ClockNode* clockNode(std::string_view name) const noexcept;
    [[nodiscard]] const std::array<ClockNode, 15>& clockNodes() const noexcept {
        return clock_nodes_;
    }

    /**
     * @brief Observes one RCC gate bit and immediately reports its current state.
     *
     * The register offsets are RCC-relative (AHB1/2/3ENR, APB1ENR1/2, APB2ENR).
     */
    void subscribeClockGate(
        std::string_view name,
        std::uint32_t enable_register,
        std::uint32_t enable_bit,
        ClockGateCallback callback
    );

    /**
     * @brief Calls back on the rising edge of one RCC reset bit.
     *
     * The register offsets are RCC-relative (AHB1/2/3RSTR, APB1RSTR1/2,
     * APB2RSTR). Only the selected peripheral/group is reset by the subscriber.
     */
    void subscribePeripheralReset(
        std::string_view name,
        std::uint32_t reset_register,
        std::uint32_t reset_bit,
        PeripheralResetCallback callback
    );

    [[nodiscard]] bool clockGateEnabled(
        std::uint32_t enable_register,
        std::uint32_t enable_bit
    ) const noexcept;
    [[nodiscard]] bool resetAsserted(
        std::uint32_t reset_register,
        std::uint32_t reset_bit
    ) const noexcept;

    /** @brief Sets IWDGRSTF (false) or WWDGRSTF (true) after a board restart. */
    void setWatchdogResetCause(bool window);
    /** @brief Sets one CSR reset-cause flag without disturbing the others. */
    void setResetCause(ResetCause cause);
    /** @brief Reads the modeled CSR reset-cause flag mask. */
    [[nodiscard]] std::uint32_t resetCauseFlags() const noexcept;

    void setOscillatorStartupDelays(const OscillatorStartupDelays& delays) noexcept {
        startup_delays_ = delays;
    }
    [[nodiscard]] const OscillatorStartupDelays& oscillatorStartupDelays() const noexcept {
        return startup_delays_;
    }

    /** @brief Simulates HSE loss for CSS tests and board-level fault injection. */
    void setHsePresent(bool present);

    [[nodiscard]] const std::optional<ClockDiagnostic>& lastClockDiagnostic() const noexcept {
        return last_clock_diagnostic_;
    }
    void setClockDiagnosticCallback(ClockDiagnosticCallback callback);

protected:
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    enum class Oscillator : std::uint8_t {
        hsi,
        hse,
        pll,
        lsi,
        lse,
        hsi48,
    };

    struct ClockSubscription {
        std::string name;
        ClockDomainCallback callback;
    };

    struct GateSubscription {
        std::string name;
        std::uint32_t enable_register{0};
        std::uint32_t enable_bit{0};
        ClockGateCallback callback;
        bool last_enabled{false};
    };

    struct ResetSubscription {
        std::string name;
        std::uint32_t reset_register{0};
        std::uint32_t reset_bit{0};
        PeripheralResetCallback callback;
    };

    void updateClockReadyBits();
    void updateSystemClock();
    void updateAdcClocks(bool force_callback = false);
    void updateAdcResets();
    void recomputeClockGraph();
    void updateClockGates(std::uint32_t word_offset, std::uint32_t value);
    void updatePeripheralResets(std::uint32_t word_offset, std::uint32_t previous, std::uint32_t value);
    void applyCsrWrite(std::uint32_t previous, std::uint32_t value, std::uint32_t write_mask);
    void updateOscillatorTransitions(std::uint32_t word_offset, std::uint32_t previous, std::uint32_t value);
    void setOscillatorEnabled(Oscillator oscillator, bool enabled);
    void setOscillatorReady(Oscillator oscillator, bool ready);
    [[nodiscard]] bool oscillatorReady(Oscillator oscillator) const noexcept;
    [[nodiscard]] sim::ScheduledEvent& oscillatorEvent(Oscillator oscillator) noexcept;
    void cancelOscillatorEvent(Oscillator oscillator) noexcept;
    [[nodiscard]] const char* oscillatorName(Oscillator oscillator) const noexcept;
    [[nodiscard]] bool pllConfigurationValid(std::string& reason) const;
    void diagnoseClock(std::uint32_t offset, std::uint32_t value, std::string reason);
    [[nodiscard]] std::uint64_t pllClockHz() const noexcept;
    [[nodiscard]] std::uint64_t pllQClockHz() const noexcept;
    [[nodiscard]] std::uint64_t hclkClockHz() const noexcept;
    [[nodiscard]] std::uint64_t apbClockHz(std::uint32_t ppre_field) const noexcept;
    [[nodiscard]] std::uint64_t timerClockHz(std::uint32_t ppre_field) const noexcept;
    [[nodiscard]] std::uint64_t usartClockHz(std::uint32_t instance) const noexcept;
    [[nodiscard]] std::uint64_t fdcanClockHz() const noexcept;
    [[nodiscard]] std::uint64_t usbClockHz() const noexcept;
    [[nodiscard]] std::uint64_t rtcClockHz() const noexcept;
    [[nodiscard]] std::uint64_t adcKernelClockHz(std::uint32_t selector) const noexcept;

    bool hse_present_{true};
    std::uint64_t hse_hz_{8000000};
    std::uint64_t system_clock_hz_{16000000};
    std::uint64_t hclk_hz_{16000000};
    std::uint64_t adc12_clock_hz_{0};
    std::uint64_t adc345_clock_hz_{0};
    bool adc12_enabled_{false};
    bool adc345_enabled_{false};
    bool hpre_div1_allowed_{true};
    bool hsi_ready_{true};
    bool hse_ready_{false};
    bool pll_ready_{false};
    bool lsi_ready_{false};
    bool lse_ready_{false};
    bool hsi48_ready_{false};
    OscillatorStartupDelays startup_delays_{};
    sim::ScheduledEvent hsi_ready_event_;
    sim::ScheduledEvent hse_ready_event_;
    sim::ScheduledEvent pll_ready_event_;
    sim::ScheduledEvent lsi_ready_event_;
    sim::ScheduledEvent lse_ready_event_;
    sim::ScheduledEvent hsi48_ready_event_;
    std::array<ClockNode, 15> clock_nodes_{};
    std::vector<ClockDomain> clock_domains_;
    std::vector<ClockSubscription> clock_subscriptions_;
    ClockDomainCallback clock_domain_changed_;
    std::vector<GateSubscription> gate_subscriptions_;
    std::vector<ResetSubscription> reset_subscriptions_;
    std::optional<ClockDiagnostic> last_clock_diagnostic_;
    ClockDiagnosticCallback clock_diagnostic_callback_;
    std::function<void(std::uint64_t)> clock_changed_;
    std::function<void(std::uint64_t, std::uint64_t, std::uint64_t, bool, bool, bool)> adc_clock_changed_;
    std::function<void(bool, bool)> adc_reset_changed_;
};

class FlashPeripheral final : public RegisterPeripheral {
public:
    /**
     * @brief Erases one flash page through the installed memory backing.
     *
     * The callback receives the absolute page base address and its size in
     * bytes. Returning an error sets a modeled operation-error flag instead of
     * EOP.
     */
    using PageEraseCallback = std::function<Result<void>(std::uint32_t page_base, std::uint32_t page_size)>;
    /**
     * @brief Programs one aligned 64-bit flash doubleword at operation completion.
     *
     * @param address 8-byte aligned absolute address.
     * @param data Little-endian doubleword assembled from the staged low/high
     *             words, or supplied directly by an aligned 64-bit access.
     * Returning an error sets FLASH_SR.PROGERR and suppresses EOP.
     */
    using ProgramCallback = std::function<Result<void>(std::uint32_t address, std::uint64_t data)>;
    /** @brief Observes an option-byte reload with the freshly applied OPTR image. */
    using OptionReloadCallback = std::function<void(std::uint32_t option_bits)>;

    explicit FlashPeripheral(sim::EventLoop* event_loop = nullptr, sim::TraceRecorder* trace = nullptr);

    /** @brief Busy interval used for erase/program operations (default 1 ms). */
    void setOperationDuration(sim::SimTimeNs duration_ns) noexcept {
        operation_duration_ns_ = duration_ns;
    }
    [[nodiscard]] sim::SimTimeNs operationDuration() const noexcept {
        return operation_duration_ns_;
    }
    /** @brief True while FLASH_SR.BSY is set. */
    [[nodiscard]] bool busy() const noexcept;

    /** @brief Last option image applied by an option-byte reload. */
    [[nodiscard]] std::uint32_t optionBytes() const noexcept { return option_bits_; }
    [[nodiscard]] std::uint64_t optionReloadCount() const noexcept {
        return option_reload_count_;
    }
    /** @brief Installs a callback invoked whenever OBL applies an option image. */
    void setOptionReloadCallback(OptionReloadCallback callback);

    /** @brief Installs the backing callback that programs one flash doubleword. */
    void setProgramCallback(ProgramCallback callback);

    /**
     * @brief Feeds a CPU data write targeting mapped flash into the FLASH state machine.
     *
     * Programming requires unlocked FLASH_CR with PG set. A 32-bit access must
     * be the low word followed by the high word at base+4; an aligned 64-bit
     * access is accepted directly. The callback runs only when the scheduled
     * programming interval completes.
     */
    void programData(std::uint32_t address, mem::AccessSize size, std::uint64_t value);

    /**
     * @brief Injects a single-bit ECC correction or double-bit detection event.
     *
     * Sets FLASH_ECCR.ECCx (and ADDR_ECC) exactly as a data read would, so
     * firmware error handlers and ECC interrupt routing can be tested.
     */
    void injectEccError(std::uint32_t address, bool double_error = false);
    [[nodiscard]] bool eccCorrectionFlag() const noexcept;
    [[nodiscard]] bool eccDoubleErrorFlag() const noexcept;
    [[nodiscard]] std::uint32_t eccErrorAddress() const noexcept;

    /**
     * @brief Programmed FLASH_ACR.LATENCY, even when below the HCLK requirement.
     * See docs/real_timing_audit.md for the DS12288 table.
     */
    [[nodiscard]] std::uint32_t waitStates() const noexcept { return acr_ & 0xfU; }
    [[nodiscard]] bool prefetchEnabled() const noexcept { return (acr_ & (1U << 8U)) != 0U; }
    [[nodiscard]] bool instructionCacheEnabled() const noexcept {
        return (acr_ & (1U << 9U)) != 0U;
    }
    [[nodiscard]] std::uint32_t flashAcr() const noexcept { return acr_; }
    /** @brief Generation for timing-proof invalidation on ACR changes. */
    [[nodiscard]] std::uint64_t acrGeneration() const noexcept { return acr_generation_; }

    /** @brief DS12288 Range-1 HCLK wait-state table. */
    [[nodiscard]] static std::uint32_t requiredWaitStates(std::uint64_t hclk_hz) noexcept {
        if (hclk_hz <= 30'000'000U) return 0U;
        if (hclk_hz <= 60'000'000U) return 1U;
        if (hclk_hz <= 90'000'000U) return 2U;
        if (hclk_hz <= 120'000'000U) return 3U;
        return 4U;
    }

    /** @brief Address geometry for stable fetch-timing snapshots. */
    [[nodiscard]] std::uint32_t flashBase() const noexcept { return flash_base_; }
    [[nodiscard]] std::uint32_t bankSize() const noexcept { return bank_size_; }

    /** @brief True for flash bank bytes and the boot alias. */
    [[nodiscard]] bool isFlashAddress(std::uint32_t address) const noexcept {
        if (address >= flash_base_ && address < flash_base_ + bank_size_) return true;
        return address < bank_size_;
    }

    /**
     * @brief Simplified ART fetch stall: sequential cached/prefetched flash hits cost 0;
     * other flash fetches pay LATENCY. SRAM/ROM and data-cache effects are out of scope.
     */
    [[nodiscard]] std::uint32_t fetchStallCycles(
        std::uint32_t pc, bool sequential
    ) const noexcept {
        if (!isFlashAddress(pc)) return 0U;
        const std::uint32_t wait = waitStates();
        if (wait == 0U) return 0U;
        if (sequential && (prefetchEnabled() || instructionCacheEnabled())) return 0U;
        return wait;
    }

    /** @brief Installs the backing callback that physically erases pages. */
    void setPageEraseCallback(PageEraseCallback callback);

    /**
     * @brief Configures how CR page numbers map to absolute flash addresses.
     * @param flash_base First address of flash bank 0.
     * @param page_size Size in bytes of one flash page.
     * @param bank_size Size in bytes of one flash bank.
     */
    void setEraseGeometry(
        std::uint32_t flash_base,
        std::uint32_t page_size,
        std::uint32_t bank_size
    ) noexcept {
        flash_base_ = flash_base;
        page_size_ = page_size;
        single_bank_size_ = bank_size;
        bank_size_ = bank_size;
    }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Position in the RM0440 two-write unlock sequence for KEYR/OPTKEYR. */
    enum class KeySequence : std::uint8_t { idle, first_key_seen };
    /** @brief In-flight operation owned by the single FLASH state machine. */
    enum class Operation : std::uint8_t { none, erase, program, option_program };
    /** @brief Ordered 32-bit staging state for one doubleword programming operation. */
    enum class ProgramStage : std::uint8_t { idle, low_word };

    /** @brief Starts an erase/program busy interval (or completes synchronously). */
    void startOperation(Operation operation, std::uint32_t control);
    /** @brief Applies the backing effect, updates SR and drops BSY. */
    void completeOperation();
    void cancelOperation() noexcept;
    /** @brief Starts a data-backed program of one aligned doubleword. */
    void beginProgram(std::uint32_t address, std::uint64_t data);
    /** @brief Records a programming validation/sequence error and clears staging. */
    void rejectProgram(std::uint32_t error_bit, const char* reason, std::uint32_t address);
    void clearProgramStage() noexcept;
    /** @brief Applies OPTR boot/protection/DBANK fields and notifies observers. */
    void applyOptionBytes();
    /** @brief Recomputes the single FLASH interrupt line from SR/CR/ECCR. */
    void updateInterruptLevel();
    /** @brief Advances one key write; true when the second key completes the sequence. */
    static bool advanceKeySequence(
        KeySequence& sequence,
        std::uint32_t value,
        std::uint32_t first_key,
        std::uint32_t second_key
    ) noexcept;

    KeySequence key_sequence_{KeySequence::idle};
    KeySequence option_key_sequence_{KeySequence::idle};
    std::uint32_t acr_{0};
    std::uint64_t acr_generation_{1};
    PageEraseCallback page_erase_callback_;
    ProgramCallback program_callback_;
    OptionReloadCallback option_reload_callback_;
    ProgramStage program_stage_{ProgramStage::idle};
    std::uint32_t staged_program_address_{0U};
    std::uint32_t staged_low_word_{0U};
    std::uint32_t program_address_{0U};
    std::uint64_t program_data_{0U};
    bool program_has_data_{false};
    std::uint32_t flash_base_{0x08000000U};
    std::uint32_t page_size_{4096U};
    std::uint32_t bank_size_{512U * 1024U};
    std::uint32_t single_bank_size_{512U * 1024U};
    std::uint32_t option_bits_{0xFFAFF8AAU};
    std::uint64_t option_reload_count_{0U};
    sim::ScheduledEvent operation_event_;
    sim::SimTimeNs operation_duration_ns_{1'000'000U};
    Operation operation_{Operation::none};
    std::uint32_t operation_control_{0U};
};

/** @brief Deterministic power-control, low-power and wakeup model. */
class PwrPeripheral final : public RegisterPeripheral {
public:
    /** @brief Deep-sleep destination selected by CR1.LPMS. */
    enum class LowPowerMode : std::uint8_t {
        stop0,
        stop1,
        standby,
        shutdown,
    };
    /** @brief Modeled wakeup producers mapped onto SR1 wakeup flags. */
    enum class WakeupSource : std::uint8_t {
        wakeup_pin1,
        wakeup_pin2,
        wakeup_pin3,
        wakeup_pin4,
        wakeup_pin5,
        rtc,
        usart,
        exti,
        internal,
    };
    using WakeupCallback = std::function<void(WakeupSource, sim::SimTimeNs time_ns)>;
    using PowerModeCallback = std::function<void(LowPowerMode mode, bool entered)>;

    explicit PwrPeripheral(sim::EventLoop* event_loop = nullptr, sim::TraceRecorder* trace = nullptr);

    /** @brief Voltage-scaling completion delay used with a connected event loop. */
    void setVoltageScalingDelay(sim::SimTimeNs delay_ns) noexcept {
        voltage_scaling_delay_ns_ = delay_ns;
    }
    /** @brief Low-power regulator wakeup delay used with a connected event loop. */
    void setRegulatorWakeupDelay(sim::SimTimeNs delay_ns) noexcept {
        regulator_wakeup_delay_ns_ = delay_ns;
    }

    [[nodiscard]] LowPowerMode configuredLowPowerMode() const noexcept;
    [[nodiscard]] bool inLowPower() const noexcept { return low_power_; }
    /** @brief Enters the mode selected by CR1.LPMS through the device state machine. */
    bool enterLowPower();
    /** @brief Injects an enabled wakeup event; returns true when it woke the device. */
    bool wake(WakeupSource source);
    /** @brief Drives a WKUP pin level and detects the configured active edge. */
    bool setWakeupPinLevel(std::uint32_t pin, bool high);
    /** @brief Sets the internal wakeup line (RTC, USART, EXTI aggregation, ...). */
    bool setInternalWakeup(bool asserted);

    void setWakeupCallback(WakeupCallback callback) {
        wakeup_callback_ = std::move(callback);
    }
    void setPowerModeCallback(PowerModeCallback callback) {
        power_mode_callback_ = std::move(callback);
    }

    [[nodiscard]] bool standbyFlag() const noexcept;
    [[nodiscard]] std::uint32_t wakeupFlags() const noexcept;

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Explicit voltage/regulator transition state. */
    enum class RegulatorState : std::uint8_t {
        ready,
        scaling,
        low_power,
        low_power_wakeup,
    };

    void setRegulatorState(RegulatorState state);
    void beginVoltageScaling();
    void updateWakeInterruptLevel();
    [[nodiscard]] bool wakeupPinEnabled(std::uint32_t pin) const noexcept;
    [[nodiscard]] bool wakeupPinActive(std::uint32_t pin, bool high) const noexcept;

    sim::ScheduledEvent scaling_event_;
    sim::ScheduledEvent regulator_event_;
    sim::SimTimeNs voltage_scaling_delay_ns_{10'000U};
    sim::SimTimeNs regulator_wakeup_delay_ns_{10'000U};
    RegulatorState regulator_state_{RegulatorState::ready};
    bool low_power_{false};
    LowPowerMode low_power_mode_{LowPowerMode::stop0};
    std::array<bool, 5> wakeup_pin_levels_{};
    bool internal_wakeup_{false};
    WakeupCallback wakeup_callback_;
    PowerModeCallback power_mode_callback_;
};

/**
 * @brief CRC-32/MPEG-2 unit: MSB-first 32-bit updates, configurable POL/INIT,
 * no reflection or final XOR. CR.RESET reloads INIT.
 */
class CrcPeripheral final : public RegisterPeripheral {
public:
    explicit CrcPeripheral(sim::EventLoop* event_loop = nullptr, sim::TraceRecorder* trace = nullptr);

    /** @brief Gets the current CRC calculation result. */
    [[nodiscard]] std::uint32_t crc() const noexcept { return crc_; }
    /** @brief Gets the configured polynomial. */
    [[nodiscard]] std::uint32_t polynomial() const noexcept { return poly_; }
    /** @brief Gets the configured initial value. */
    [[nodiscard]] std::uint32_t initValue() const noexcept { return init_; }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    void update(std::uint32_t data_word);

    std::uint32_t crc_{0xffffffffU};
    std::uint32_t init_{0xffffffffU};
    std::uint32_t poly_{0x04c11db7U};
};

struct GpioTransition {
    sim::SimTimeNs time_ns{0};
    std::uint32_t pin{0};
    bool high{false};
};

struct GpioPortState {
    std::uint32_t modes;
    std::uint16_t input_levels;
    std::uint16_t output_latch;
    std::uint16_t external_mask;
};

/**
 * @brief Optional peripheral signal attached to one GPIO pin/alternate-function pair.
 *
 * `output` is polled when the pin's electrical level is resolved; a disengaged
 * result (or an unset callback) releases the pin. `input` receives the
 * resolved pin level while this signal is connected, so a peripheral reads
 * exactly what an input pin would sample.
 */
struct GpioAfSignal {
    std::function<std::optional<bool>(sim::SimTimeNs time_ns)> output;
    std::function<void(bool high, sim::SimTimeNs time_ns)> input;
};

/** @brief STM32G4 GPIO port with electrical input resolution and output callbacks. */
class GpioPeripheral final : public RegisterPeripheral {
public:
    using OutputCallback = std::function<void(std::uint32_t pin, bool high, sim::SimTimeNs time_ns)>;
    using EdgeCallback = std::function<void(std::uint32_t pin, bool high, sim::SimTimeNs time_ns)>;

    explicit GpioPeripheral(
        std::string name = "GPIO",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    /** @brief Drives a pin externally (push-pull). Overrides pulls and internal output. */
    void setInput(std::uint32_t pin, bool high);
    /** @brief Releases an external drive, returning the pin to its internal state. */
    void releaseInput(std::uint32_t pin);
    /** @brief Marks a package pin as bonded (default) or unbonded. */
    void setBonded(std::uint32_t pin, bool bonded);
    [[nodiscard]] bool bonded(std::uint32_t pin) const noexcept;
    [[nodiscard]] bool output(std::uint32_t pin) const noexcept;
    /** @brief Observe the port without performing a firmware MMIO access. */
    [[nodiscard]] GpioPortState pinState() const noexcept;
    void setOutputCallback(OutputCallback callback);
    /** @brief Observes every pin level change (external inputs and outputs) for EXTI edge detection. */
    void setEdgeCallback(EdgeCallback callback);
    void setRetainTransitions(bool retain) noexcept { retain_transitions_ = retain; }
    [[nodiscard]] const std::vector<GpioTransition>& transitions() const noexcept { return transitions_; }
    void clearTransitions() noexcept { transitions_.clear(); }

    /**
     * @brief Attaches a peripheral signal to a pin and AF number.
     *
     * The signal only drives/samples the pin while MODER selects alternate
     * function mode and AFR selects that AF number. Reattaching replaces the
     * previous signal for the pair.
     */
    void attachAlternateFunction(std::uint32_t pin, std::uint8_t af, GpioAfSignal signal);
    void detachAlternateFunction(std::uint32_t pin, std::uint8_t af);
    /** @brief AF number currently connected through MODER/AFR, if any. */
    [[nodiscard]] std::optional<std::uint8_t> activeAlternateFunction(std::uint32_t pin) const noexcept;
    /** @brief Re-samples one pin's attached AF output and refreshes edges/input sinks. */
    void refreshPin(std::uint32_t pin);
    void refreshAllPins();

    /** @brief Number of times external and internal drivers entered conflict. */
    [[nodiscard]] std::uint32_t contentionCount(std::uint32_t pin) const noexcept;
    [[nodiscard]] std::uint32_t contentionCount() const noexcept;

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    struct PinResolution {
        bool level{false};
        bool internal_drive{false};
        bool internal_level{false};
        bool external_drive{false};
        bool external_level{false};
        bool contention{false};
    };

    [[nodiscard]] std::uint8_t pinMode(std::uint32_t pin) const noexcept;
    [[nodiscard]] std::uint8_t pinAlternateFunction(std::uint32_t pin) const noexcept;
    [[nodiscard]] std::uint32_t afKey(std::uint32_t pin, std::uint8_t af) const noexcept;
    [[nodiscard]] const GpioAfSignal* afSignal(std::uint32_t pin, std::uint8_t af) const noexcept;
    [[nodiscard]] PinResolution resolvePin(std::uint32_t pin) const noexcept;
    [[nodiscard]] std::int8_t requestedOutputLevel(std::uint32_t pin) const noexcept;
    [[nodiscard]] std::uint32_t inputValue() const noexcept;
    void updateAfConnections();
    void recomputePins(bool emit_events);

    std::uint16_t external_input_mask_{0};
    std::uint16_t external_input_value_{0};
    std::uint16_t unbonded_mask_{0};
    OutputCallback output_callback_;
    EdgeCallback edge_callback_;
    bool retain_transitions_{true};
    std::vector<GpioTransition> transitions_;

    std::map<std::uint32_t, GpioAfSignal> af_signals_;
    std::array<bool, 16> af_connected_{};
    std::array<std::uint8_t, 16> af_numbers_{};
    std::array<std::int8_t, 16> af_input_levels_{};
    std::array<std::int8_t, 16> output_levels_{};
    std::array<bool, 16> contention_active_{};
    std::array<std::uint32_t, 16> contention_counts_{};
    std::uint32_t last_inputs_{0};
    bool recomputing_{false};
};

struct UsartTxByte {
    sim::SimTimeNs time_ns{0};
    std::uint8_t value{0};
};

/** @brief Per-byte receiver impairment applied when a scripted byte arrives. */
enum class UsartRxError : std::uint8_t {
    none,    ///< Clean frame.
    parity,  ///< Parity mismatch.
    framing, ///< Invalid stop bit.
    noise,   ///< Noise detected while sampling.
};

/** @brief STM32G4 USART model with optional baud-derived frame timing. */
class UsartPeripheral final : public RegisterPeripheral {
public:
    using TxCallback = std::function<void(std::uint8_t value, sim::SimTimeNs time_ns)>;
    using RxProvider = std::function<std::optional<std::uint8_t>(sim::SimTimeNs time_ns)>;
    using InterruptCallback = std::function<void()>;
    using DmaRequestCallback = std::function<void(bool transmit)>;
    using RtsCallback = std::function<void(bool asserted)>;
    /** @brief Observes the USART TX pin electrical level for GPIO alternate-function routing. */
    using LineCallback = std::function<void(bool high, sim::SimTimeNs time_ns)>;

    explicit UsartPeripheral(
        std::string name = "USART",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~UsartPeripheral() override;

    void injectRx(std::span<const std::uint8_t> bytes);
    void injectRx(std::uint8_t byte);
    /** @brief Injects one byte and records the requested line impairment. */
    void injectRxWithError(std::uint8_t byte, UsartRxError error);
    /** @brief Queues a break frame (zero data with framing error) on the receiver. */
    void injectBreak();
    /** @brief Applies an impairment to the next injected byte. */
    void setRxErrorInjection(UsartRxError error) noexcept { next_rx_error_ = error; }
    void setTxCallback(TxCallback callback);
    void setRxProvider(RxProvider provider);
    void setInterruptCallback(InterruptCallback callback);
    void setDmaRequestCallback(DmaRequestCallback callback);
    void setDmaSuppress(bool suppress) noexcept { dma_suppress_ = suppress; }
    void setRtsCallback(RtsCallback callback);
    [[nodiscard]] bool dmaTxEnabled() const noexcept { return (peekRegister(0x08) & (1U << 7U)) != 0U; }
    [[nodiscard]] bool dmaRxEnabled() const noexcept { return (peekRegister(0x08) & (1U << 6U)) != 0U; }
    [[nodiscard]] bool hasRxData() const noexcept { return !rx_queue_.empty(); }
    void setIdleGap(sim::SimTimeNs idle_gap_ns) noexcept { idle_gap_ns_ = idle_gap_ns; }
    void setRetainTxLog(bool retain) noexcept { retain_tx_log_ = retain; }
    [[nodiscard]] const std::vector<UsartTxByte>& txLog() const noexcept { return tx_log_; }
    void clearTxLog() noexcept { tx_log_.clear(); }

    /** @brief Sets the peripheral clock used with BRR to derive the baud rate. */
    void setInputClockHz(std::uint64_t frequency_hz) noexcept;
    [[nodiscard]] std::uint64_t inputClockHz() const noexcept { return input_clock_hz_; }
    /**
     * @brief Gates the peripheral clock without losing register or transfer state.
     *
     * Disabling freezes TX/RX/IDLE deadlines; enabling resumes them from the
     * remaining simulated delay. A zero rate through setInputClockHz() also
     * gates the clock, and a later non-zero rate resumes it.
     */
    void setClockEnabled(bool enabled);
    [[nodiscard]] bool clockEnabled() const noexcept { return clock_enabled_; }
    /** @brief Observes every TX pin level transition; installing it enables edge scheduling. */
    void setTxLineCallback(LineCallback callback);
    /** @brief Polled electrical level of the TX pin (idle high when not transmitting). */
    [[nodiscard]] bool txLineLevel() const noexcept;
    /** @brief Drives the RX pin from a GPIO alternate-function input. */
    void setRxLine(bool high);
    void setRxLine(bool high, sim::SimTimeNs time_ns);
    [[nodiscard]] bool rxLineLevel() const noexcept { return rx_line_high_; }
    /** @brief Duration of one configured data bit in nanoseconds. */
    [[nodiscard]] sim::SimTimeNs bitDurationNs() const noexcept;
    /**
     * @brief Overrides automatic baud timing.
     *
     * Without an override, timing is active when the USART is enabled and BRR
     * is non-zero. A zero BRR keeps the historical instantaneous byte model.
     */
    void setBaudTimingEnabled(bool enabled) noexcept { timing_override_ = enabled; }
    [[nodiscard]] bool baudTimingEnabled() const noexcept;
    /** @brief Current BRR-derived baud rate, or zero when timing is unavailable. */
    [[nodiscard]] std::uint32_t baudRate() const noexcept;
    /** @brief Duration of one configured character frame, including start/stop. */
    [[nodiscard]] sim::SimTimeNs frameDurationNs() const noexcept;
    /** @brief Drives the CTS input used when CR3.CTSE is set. */
    void setCts(bool high);
    [[nodiscard]] bool ctsInput() const noexcept { return cts_high_; }
    [[nodiscard]] bool rtsAsserted() const noexcept { return rts_asserted_; }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Explicit idle-line detector state for the receive path. */
    enum class IdleLineState : std::uint8_t {
        disarmed, ///< No idle-line completion event is scheduled.
        armed,    ///< An idle-line completion event is scheduled.
    };
    /** @brief One scripted receiver byte with its serial arrival deadline. */
    struct TimedRxByte {
        sim::SimTimeNs arrival_ns{0};
        std::uint8_t value{0};
        std::uint32_t error_flags{0};
        bool is_break{false};
    };

    void refillRx();
    void updateStatus();
    void updateRts();
    void signalInterruptIfEnabled();
    void signalDmaRequests();
    void scheduleIdle();
    void cancelIdle() noexcept;

    [[nodiscard]] std::uint32_t dataBits() const noexcept;
    [[nodiscard]] std::uint32_t stopTenths() const noexcept;
    [[nodiscard]] std::uint32_t frameTenths() const noexcept;
    [[nodiscard]] std::uint64_t durationForTenths(std::uint32_t tenths) const noexcept;
    [[nodiscard]] bool canTransmit() const noexcept;
    void beginTimedTx(std::uint8_t byte, sim::SimTimeNs now);
    void beginTimedBreak(sim::SimTimeNs now);
    void scheduleTx(std::uint64_t at_ns);
    void completeTimedTx(sim::SimTimeNs now);
    void startNextTimedTx(sim::SimTimeNs now);
    void cancelTimedTx() noexcept;
    void emitTxByte(std::uint8_t byte, sim::SimTimeNs time_ns);
    void enqueueTimedRx(std::uint8_t byte, std::uint32_t error_flags, bool is_break);
    void scheduleTimedRx();
    void deliverDueRx(sim::SimTimeNs now);
    void armIdle(sim::SimTimeNs deadline_ns);
    void pauseTimedClock(sim::SimTimeNs now);
    void resumeTimedClock(sim::SimTimeNs now);
    [[nodiscard]] bool txLineAt(sim::SimTimeNs time_ns) const noexcept;
    void publishTxLine(sim::SimTimeNs now);
    void scheduleTxLine(std::uint64_t at_ns);
    void txLineEvent(sim::SimTimeNs now);
    void scheduleRxLineSample(std::uint64_t at_ns);
    void rxLineEvent(sim::SimTimeNs now);
    void deliverLineRx(std::uint32_t data, std::uint32_t error_flags);

    std::deque<std::uint8_t> rx_queue_;
    std::deque<TimedRxByte> rx_scheduled_;
    std::deque<std::uint8_t> tx_queue_;
    std::vector<UsartTxByte> tx_log_;
    bool retain_tx_log_{true};
    TxCallback tx_callback_;
    RxProvider rx_provider_;
    InterruptCallback interrupt_callback_;
    DmaRequestCallback dma_request_callback_;
    RtsCallback rts_callback_;
    bool dma_suppress_{false};
    sim::SimTimeNs idle_gap_ns_{1000000};
    sim::ScheduledEvent idle_event_;
    IdleLineState idle_state_{IdleLineState::disarmed};

    std::uint64_t input_clock_hz_{16'000'000U};
    bool clock_enabled_{true};
    std::optional<bool> timing_override_;
    sim::ScheduledEvent tx_event_;
    sim::ScheduledEvent rx_event_;
    bool tx_shift_active_{false};
    bool tx_break_active_{false};
    bool break_pending_{false};
    std::uint8_t tx_shift_byte_{0};
    bool cts_high_{true};
    bool rts_asserted_{false};
    UsartRxError next_rx_error_{UsartRxError::none};

    // Clock-gate pause bookkeeping.
    sim::SimTimeNs idle_deadline_ns_{0};
    sim::SimTimeNs idle_remaining_ns_{0};
    bool idle_paused_{false};
    sim::SimTimeNs tx_deadline_ns_{0};
    sim::SimTimeNs tx_remaining_ns_{0};
    bool tx_paused_{false};
    sim::SimTimeNs rx_pause_start_ns_{0};
    bool rx_paused_{false};

    // TX pin waveform.
    LineCallback tx_line_callback_;
    sim::ScheduledEvent tx_line_event_;
    sim::SimTimeNs tx_frame_start_ns_{0};
    sim::SimTimeNs tx_frame_duration_ns_{0};
    sim::SimTimeNs tx_line_deadline_ns_{0};
    sim::SimTimeNs tx_line_remaining_ns_{0};
    bool tx_line_paused_{false};
    std::uint32_t tx_line_boundary_{0};
    bool tx_line_level_{true};

    // RX pin sampler.
    sim::ScheduledEvent rx_line_event_;
    bool rx_line_high_{true};
    bool rx_line_active_{false};
    sim::SimTimeNs rx_line_start_ns_{0};
    sim::SimTimeNs rx_line_deadline_ns_{0};
    sim::SimTimeNs rx_line_pause_start_ns_{0};
    bool rx_line_paused_{false};
    std::uint32_t rx_line_sample_{0};
    std::uint32_t rx_line_data_{0};
    bool rx_line_parity_bit_{false};
};

struct TimerUpdate {
    sim::SimTimeNs time_ns{0};
    std::uint32_t count_before_update{0};
};

/** @brief Output-compare mode selected by CCMRx.OCxM. */
enum class TimerChannelMode : std::uint8_t {
    Frozen,
    ActiveOnMatch,
    InactiveOnMatch,
    Toggle,
    Pwm1,
    Pwm2,
    ForcedActive,
    ForcedInactive,
};

/** @brief Active-level selection from CCER.CCxP/CCxNP. */
enum class TimerPolarity : std::uint8_t { ActiveHigh, ActiveLow };

/** @brief Timer DMA request source; the board maps this to a DMAMUX request ID. */
enum class TimerDmaRequest : std::uint8_t {
    Update = 0,
    Compare1,
    Compare2,
    Compare3,
    Compare4,
    Commutation,
    Trigger,
};

/**
 * @brief Interrupt line layout.
 *
 * Combined keeps every source on line 0 for compatibility with one-line board
 * wiring. SplitAdvanced places break/update/trigger/commutation on line 0 and
 * capture/compare on line 1, matching advanced-timer BRK/UP/TRG/COM and CC IRQs.
 */
enum class TimerIrqLayout : std::uint8_t { Combined, SplitAdvanced };

/** @brief Per-channel compare, capture, preload and output state. */
struct TimerChannelState {
    bool enabled = false;
    bool complementary = false;
    bool preload = false;
    bool fast_enable = false;
    TimerChannelMode mode = TimerChannelMode::Frozen;
    TimerPolarity polarity = TimerPolarity::ActiveHigh;
    TimerPolarity complementary_polarity = TimerPolarity::ActiveHigh;
    bool idle_off_state = false;

    std::uint32_t ccr = 0;        ///< Active compare/capture register.
    std::uint32_t ccr_shadow = 0; ///< Preload value transferred on update.
    bool ocref = false;
    bool ocref_shadow = false;

    // Capture side.
    bool capture_mode = false;
    std::uint8_t input_filter = 0;
    std::uint8_t input_prescaler = 0;
    bool capture_pending = false;
    std::uint32_t captured = 0;
    bool overcapture = false;

    // Output side (reference active levels before polarity).
    bool output_active = false;
    bool complementary_active = false;
    bool output_level = false;             ///< Published electrical level.
    bool complementary_level = false;      ///< Published electrical level.

    // Internal event helpers.
    bool compare_armed = true;
    bool input_level = false;
    bool pending_edge = false;
    bool pending_rising = false;
    std::uint8_t filter_samples = 0;
    std::uint8_t prescaler_phase = 0;
    std::uint64_t dead_time_generation = 0;
};

struct TimerCompareMatch {
    sim::SimTimeNs time_ns{0};
    std::uint32_t channel{0};
    std::uint32_t counter{0};
    std::uint32_t ccr{0};
};

struct TimerCaptureEvent {
    sim::SimTimeNs time_ns{0};
    std::uint32_t channel{0};
    std::uint32_t captured{0};
    bool overcapture{false};
};

/**
 * @brief STM32G4 general-purpose/advanced timer with compare, PWM, capture,
 *        dead-time, break and TRGO models driven by simulated time.
 *
 * The counter is derived from a rephaseable epoch so register writes and
 * clock changes never lose the current count. One event loop deadline covers
 * the earliest compare or update boundary; dead-time transitions use one
 * generation-checked deadline per channel.
 */
class TimerPeripheral final : public RegisterPeripheral {
public:
    using InterruptCallback = std::function<void()>;
    using UpdateCallback = std::function<void(sim::SimTimeNs time_ns)>;
    using CompareCallback = std::function<void(const TimerCompareMatch& match)>;
    using CaptureCallback = std::function<void(const TimerCaptureEvent& capture)>;
    using TriggerCallback = std::function<void(std::uint32_t source, sim::SimTimeNs time_ns)>;
    using OutputCallback = std::function<void(
        std::uint32_t channel, bool complementary, bool high, sim::SimTimeNs time_ns)>;
    using DmaRequestCallback = std::function<void(TimerDmaRequest request, sim::SimTimeNs time_ns)>;

    explicit TimerPeripheral(
        std::string name = "TIM",
        std::uint64_t input_clock_hz = 16000000,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~TimerPeripheral() override;

    void setInputClockHz(std::uint64_t frequency_hz);
    [[nodiscard]] std::uint64_t inputClockHz() const noexcept { return input_clock_hz_; }
    void setInterruptCallback(InterruptCallback callback);
    void setUpdateCallback(UpdateCallback callback);
    void setCompareCallback(CompareCallback callback);
    void setCaptureCallback(CaptureCallback callback);
    void setTriggerCallback(TriggerCallback callback);
    void setOutputCallback(OutputCallback callback);
    /** @brief Observes DIER-enabled timer DMA requests; the board maps these to DMAMUX IDs. */
    void setDmaRequestCallback(DmaRequestCallback callback);
    /** @brief Selects combined (default) or split advanced-timer interrupt lines. */
    void setIrqLayout(TimerIrqLayout layout);
    [[nodiscard]] TimerIrqLayout irqLayout() const noexcept { return irq_layout_; }
    void setRetainUpdates(bool retain) noexcept { retain_updates_ = retain; }
    [[nodiscard]] const std::vector<TimerUpdate>& updates() const noexcept { return updates_; }

    /** @brief Live counter sample for observers that do not perform MMIO. */
    [[nodiscard]] std::uint32_t counterValue() const noexcept { return liveCounter(); }
    [[nodiscard]] TimerChannelState channelState(std::uint32_t channel) const noexcept;
    /** @brief Published main output electrical level after polarity and MOE. */
    [[nodiscard]] bool channelOutput(std::uint32_t channel) const noexcept;
    /** @brief Published complementary output electrical level. */
    [[nodiscard]] bool complementaryOutput(std::uint32_t channel) const noexcept;
    [[nodiscard]] bool outputEnabled() const noexcept {
        return advanced_timer_ ? moe_ : true;
    }
    [[nodiscard]] bool breakActive() const noexcept { return break_state_; }
    [[nodiscard]] bool isAdvancedTimer() const noexcept { return advanced_timer_; }

    /** @brief Drives one timer input capture pin, running edge detect/filter/prescaler. */
    void setCaptureInput(std::uint32_t channel, bool high);
    /** @brief Drives the break input; polarity comes from BDTR.BKP. */
    void setBreakInput(bool high);
    /** @brief Drives the selected external trigger input (SMCR.TS=ETRF). */
    void setExternalTriggerInput(bool high);
    /**
     * @brief Drives one internal TRGI source level.
     *
     * Source numbers follow RM0440 TS: 0..3 = ITR0..ITR3, 4 = TI1F_ED,
     * 5 = TI1FP1, 6 = TI2FP2, 7 = ETRF. Only the source selected by SMCR.TS
     * affects the slave-mode state machine.
     */
    void setInternalTriggerInput(std::uint32_t source, bool high);

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    static constexpr std::uint32_t channel_count = 6U;

    void captureCounter();
    [[nodiscard]] std::uint32_t liveCounterAt(sim::SimTimeNs now) const noexcept;
    [[nodiscard]] std::uint32_t liveCounter() const noexcept { return liveCounterAt(currentTime()); }
    [[nodiscard]] std::uint64_t counterTicksSinceEpoch(sim::SimTimeNs now) const noexcept;
    void rephase(sim::SimTimeNs now, std::uint32_t value);
    void scheduleNextEvent();
    void cancelTimerEvents() noexcept;
    void handleTimerEvent();
    void processCompare(std::uint32_t channel, sim::SimTimeNs now);
    void processUpdate(bool forced, sim::SimTimeNs now, bool encoder_wrap = false);
    void reloadPreloads();
    void refreshChannelConfig();
    void refreshInterruptLevel();
    void refreshOutputs(sim::SimTimeNs now, std::int32_t compare_channel, bool update_event);
    void forceOutputsIdle(sim::SimTimeNs now);
    void applyDeadTime(std::uint32_t channel, bool desired_main_active, sim::SimTimeNs now);
    void publishOutput(std::uint32_t channel, sim::SimTimeNs now);
    void updateBreakState(sim::SimTimeNs now);
    void emitTrigger(std::uint32_t source, sim::SimTimeNs now);
    void applyControl(std::uint32_t control, sim::SimTimeNs now);
    void applyBdtr(std::uint32_t value, sim::SimTimeNs now);
    void doCapture(std::uint32_t channel, sim::SimTimeNs now);
    [[nodiscard]] bool compareEligible(std::uint32_t channel) const noexcept;
    void applyExternalClockEdge(sim::SimTimeNs now);
    [[nodiscard]] bool encoderMode() const noexcept;
    void resetEncoderState() noexcept;
    void handleEncoderEdge(std::uint32_t channel, bool effective_high, sim::SimTimeNs now);
    void advanceEncoder(std::int32_t delta, sim::SimTimeNs now);
    void setTriggerInputLevel(std::uint32_t source, bool high, sim::SimTimeNs now);
    void handleSelectedTrigger(bool high, bool rising, sim::SimTimeNs now);
    void emitDmaRequest(TimerDmaRequest request, sim::SimTimeNs now);

    std::uint64_t input_clock_hz_{16000000};
    bool advanced_timer_{false};
    bool enabled_{false};
    bool one_pulse_{false};
    bool direction_up_{true};
    bool counting_up_{true};
    bool center_aligned_{false};
    bool arpe_{false};
    bool udis_{false};
    bool urs_{false};

    std::uint32_t psc_{0};
    std::uint32_t arr_{0xffffU};
    std::uint32_t arr_shadow_{0xffffU};
    std::uint32_t rcr_{0};
    std::uint32_t repetition_{0};

    sim::SimTimeNs counter_epoch_ns_{0};
    std::uint32_t counter_epoch_value_{0};
    std::uint64_t counter_epoch_phase_{0};   ///< ns*Hz remainder toward the next tDTS tick.
    std::uint64_t prescaler_remainder_{0};   ///< tDTS ticks toward the next counter tick.
    std::array<TimerChannelState, channel_count> channels_{};

    sim::ScheduledEvent timer_event_;
    std::array<std::unique_ptr<sim::ScheduledEvent>, channel_count> dead_time_events_{};
    bool pending_update_{false};
    std::uint32_t pending_compare_mask_{0};
    bool restart_pending_{false}; ///< CEN stop/restart rephase of the next update.

    bool automatic_output_{false};
    bool moe_{false};
    bool break_enabled_{false};
    bool break_polarity_{false};
    bool break_input_level_{true};
    bool break_state_{false};
    bool ossi_{false};
    bool ossr_{false};
    std::uint32_t dead_time_ticks_{0};
    std::uint32_t mms_{0};

    // SMCR/trigger input path.
    std::uint32_t smcr_{0};
    std::array<bool, 8> trigger_inputs_{};
    bool selected_trigger_level_{false};

    // Quadrature encoder input state.
    bool encoder_initialized_{false};
    bool encoder_ti1_level_{false};
    bool encoder_ti2_level_{false};

    TimerIrqLayout irq_layout_{TimerIrqLayout::Combined};

    InterruptCallback interrupt_callback_;
    UpdateCallback update_callback_;
    CompareCallback compare_callback_;
    CaptureCallback capture_callback_;
    TriggerCallback trigger_callback_;
    OutputCallback output_callback_;
    DmaRequestCallback dma_request_callback_;
    bool retain_updates_{true};
    std::vector<TimerUpdate> updates_;
};

class AdcPeripheral;

/** @brief Shared ADC12/ADC345 common control and clock group. */
class AdcCommonPeripheral final : public RegisterPeripheral {
public:
    explicit AdcCommonPeripheral(std::string name, std::vector<AdcPeripheral*> members,
                                 sim::EventLoop* event_loop = nullptr,
                                 sim::TraceRecorder* trace = nullptr);
    /** Legacy standalone helper: uses the supplied rate for both HCLK and async kernel. */
    void setSystemClockHz(std::uint64_t frequency_hz);
    void setClockInputs(std::uint64_t hclk_hz, std::uint64_t async_kernel_hz,
                        bool clock_enabled = true, bool hclk_div1_allowed = true);
    void setGroupReset(bool asserted);

protected:
    void storeRegister(std::uint32_t word_offset, std::uint32_t previous,
                       std::uint32_t value, std::uint32_t write_mask,
                       const mem::AccessContext& context) override;
    void onReset() override;

private:
    void updateMemberClocks();
    std::vector<AdcPeripheral*> members_;
    std::uint64_t hclk_hz_{16000000U};
    std::uint64_t async_kernel_hz_{16000000U};
    bool clock_enabled_{true};
    bool hclk_div1_allowed_{true};
    bool reset_asserted_{false};
};

struct AdcSample {
    sim::SimTimeNs time_ns{0};
    std::uint32_t channel{0};
    std::uint16_t value{0};
    bool injected{false};
};

/** @brief STM32G4 ADC model with sequenced, clock-derived conversions. */
class AdcPeripheral final : public RegisterPeripheral {
public:
    using ChannelProvider = std::function<std::uint16_t(std::uint32_t channel, sim::SimTimeNs time_ns)>;
    using SampleCallback = std::function<void(const AdcSample& sample)>;
    using InterruptCallback = std::function<void()>;

    explicit AdcPeripheral(
        std::string name = "ADC",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~AdcPeripheral() override;

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(
        std::uint32_t offset,
        mem::AccessSize size,
        const mem::AccessContext& context
    ) override;
    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(
        std::uint32_t offset,
        mem::AccessSize size,
        std::uint64_t value,
        const mem::AccessContext& context
    ) override;

    /** Sets a persistent external channel value that takes precedence over the configured provider. */
    void setChannelValue(std::uint32_t channel, std::uint16_t value);
    void setChannelProvider(ChannelProvider provider);
    void setSampleCallback(SampleCallback callback);
    void setInjectedSampleCallback(SampleCallback callback);
    void setInterruptCallback(InterruptCallback callback);
    /**
     * @brief Feeds one raw hardware trigger input level.
     *
     * `selection` is the raw EXTSEL[4:0] value for regular hardware triggers,
     * or JEXTSEL[4:0] for injected hardware triggers. The model derives edges
     * from level changes using CFGR.EXTEN / JSQR.JEXTEN polarity, so a level
     * held high arms at most once until the next configured edge.
     */
    void notifyTrigger(bool injected, std::uint8_t selection, bool level);
    /** @brief Variant carrying the edge timestamp; earlier-than-now is clamped. */
    void notifyTrigger(bool injected, std::uint8_t selection, bool level,
                       sim::SimTimeNs time_ns);
    /** @brief Deterministic ADEN-to-ADRDY delay; zero preserves immediate readiness. */
    void setEnableDelay(sim::SimTimeNs delay_ns) noexcept { enable_delay_ns_ = delay_ns; }
    /** @brief Deterministic ADCAL duration; zero preserves immediate calibration completion. */
    void setCalibrationDelay(sim::SimTimeNs delay_ns) noexcept { calibration_delay_ns_ = delay_ns; }
    [[nodiscard]] bool calibrating() const noexcept { return calibrating_; }
    /** Overrides register-derived conversion timing, primarily for focused tests. */
    void setConversionDelay(sim::SimTimeNs delay_ns) noexcept { conversion_delay_override_ns_ = delay_ns; }
    /**
     * @brief Keep every Nth continuous scan; skipped scans preserve timing but
     * suppress DR/ISR, DMA, interrupt, history, and trace effects. Single shots
     * are never skipped; factor 1 preserves normal behavior.
     */
    void setDecimation(std::uint32_t factor) noexcept {
        decimation_ = factor == 0U ? 1U : factor;
    }
    [[nodiscard]] std::uint32_t decimation() const noexcept { return decimation_; }
    void setInputClockHz(std::uint64_t frequency_hz);
    void setResetHeld(bool asserted);
    /** @brief Enables timestamped sample history; disabling it permits lazy continuous conversion. */
    void setSampleHistoryEnabled(bool enabled);
    [[nodiscard]] bool sampleHistoryEnabled() const noexcept { return sample_history_enabled_; }
    [[nodiscard]] const std::vector<AdcSample>& samples() const noexcept { return samples_; }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    friend class Stm32G4;
    void setCertifiedChannelProvider(ChannelProvider provider);
    void setCertifiedSampleCallback(SampleCallback callback, std::function<bool()> guard);
    [[nodiscard]] bool ownerLocalTrusted() const;
    [[nodiscard]] std::uint32_t sequenceLength() const noexcept;
    [[nodiscard]] std::uint32_t channelForRank(std::uint32_t rank) const noexcept;
    [[nodiscard]] std::uint32_t injectedSequenceLength() const noexcept;
    [[nodiscard]] std::uint32_t injectedChannelForRank(std::uint32_t rank) const noexcept;
    [[nodiscard]] sim::SimTimeNs conversionDelayForRank(std::uint32_t rank) const noexcept;
    [[nodiscard]] sim::SimTimeNs injectedDelayForRank(std::uint32_t rank) const noexcept;
    [[nodiscard]] sim::SimTimeNs conversionDelayForChannel(
        std::uint32_t channel, std::uint32_t samples
    ) const noexcept;
    [[nodiscard]] bool continuousMode() const noexcept;
    [[nodiscard]] bool conversionObservable() const noexcept;
    [[nodiscard]] bool lazyConversionEligible() const noexcept;
    [[nodiscard]] bool regularBusy() const noexcept;
    [[nodiscard]] bool oversamplingEnabled(bool injected) const noexcept;
    [[nodiscard]] std::uint32_t oversamplingRatio(bool injected) const noexcept;
    [[nodiscard]] std::uint32_t oversamplingShift() const noexcept;
    void beginRegularSequence(sim::SimTimeNs start_time);
    void preemptRegular(sim::SimTimeNs now);
    void resumeRegular(sim::SimTimeNs now);
    void completeConversion();
    static void conversionEventThunk(void* context);
    static void skippedScanEventThunk(void* context);
    /** @brief Landing handler for a jumped gap of count skipped scans. */
    void completeSkippedScans(std::uint32_t skipped);
    /** @brief Arms the next scan after a boundary, jumping skipped scans. */
    void beginNextScan();
    /** @brief Arms an unobservable skipped-scan span, or falls back to per-rank events. */
    void armSkippedScans(std::uint32_t count);
    void materializeConversion(sim::SimTimeNs completion_time, bool observable);
    void synchronizeLazyConversions();
    void refreshConversionScheduling();
    void armNextConversion(sim::SimTimeNs completion_time);
    void scheduleConversionEvent();
    void cancelConversion() noexcept;
    [[nodiscard]] std::uint64_t conversionCycleBudgetForChannel(std::uint32_t channel) const noexcept;

    void startInjectedSequence(sim::SimTimeNs now);
    void armInjected(sim::SimTimeNs completion_time);
    void scheduleInjectedEvent();
    void completeInjectedConversion();
    static void injectedEventThunk(void* context);
    void cancelInjected() noexcept;
    void notifyGroupTrigger(bool injected, std::uint8_t selection, bool level, sim::SimTimeNs time_ns);
    [[nodiscard]] std::uint32_t sampleOversampled(
        std::uint32_t channel, sim::SimTimeNs completion_time, std::uint32_t samples
    );
    [[nodiscard]] std::uint32_t prepareSample(
        std::uint32_t channel, std::uint32_t raw, std::uint32_t samples, bool injected
    ) const noexcept;
    [[nodiscard]] std::uint32_t formatSample(
        std::uint32_t prepared, std::uint32_t samples, bool injected
    ) const noexcept;
    void evaluateWatchdogs(std::uint32_t channel, std::uint32_t value, bool injected);
    void setStatusFlag(std::uint32_t bit);
    void updateInterruptLevel();

    void scheduleReadyEvent(sim::SimTimeNs at);
    void scheduleCalibrationEvent(sim::SimTimeNs at);
    void completeEnable();
    static void readyEventThunk(void* context);
    static void calibrationEventThunk(void* context);

    /** @brief Explicit conversion-engine state; payload fields stay separate. */
    enum class ConversionState : std::uint8_t {
        idle,          ///< No armed conversion or held progress.
        scheduled,     ///< Deadline armed with a completion event.
        lazy,          ///< Deadline armed without an event; observed lazily.
        skipped_gap,   ///< Completion event collapses an unobserved decimation gap.
        lazy_gap,      ///< Gap deadline without an event; observed lazily.
        suspended,     ///< Clock stopped; remaining progress held in the suspended fields.
        suspended_gap, ///< Suspended decimation-gap progress.
    };
    /** @brief Whether the current state owns an armed completion event. */
    [[nodiscard]] bool conversionEventArmed() const noexcept {
        return conversion_state_ == ConversionState::scheduled
            || conversion_state_ == ConversionState::skipped_gap;
    }
    /** @brief Whether the armed progress is a decimation-gap collapse. */
    [[nodiscard]] bool conversionIsGap() const noexcept {
        return conversion_state_ == ConversionState::skipped_gap
            || conversion_state_ == ConversionState::lazy_gap
            || conversion_state_ == ConversionState::suspended_gap;
    }
    /** @brief Explicit injected-group engine state. */
    enum class InjectedState : std::uint8_t {
        idle,
        scheduled,
        suspended,
    };

    std::array<std::uint16_t, 20> channel_values_{};
    std::bitset<20U> channel_overrides_{};
    ChannelProvider channel_provider_;
    SampleCallback sample_callback_;
    SampleCallback injected_sample_callback_;
    InterruptCallback interrupt_callback_;
    bool certified_provider_{false};
    bool certified_sample_callback_{false};
    std::function<bool()> owner_local_guard_;
    std::uint64_t certified_interrupt_generation_{0U};
    std::uint64_t input_clock_hz_{16'000'000U};
    sim::SimTimeNs conversion_delay_override_ns_{0};
    std::uint32_t sequence_rank_{0};
    // Decimation state (see setDecimation): scan_index_ counts completed
    // continuous scans, skip_scan_ suppresses side effects for the rest of
    // the current scan. Both reset on start/reset; the factor persists.
    std::uint32_t decimation_{1};
    std::uint64_t scan_index_{0};
    bool skip_scan_{false};
    sim::ScheduledEvent conversion_event_;
    std::optional<sim::SimTimeNs> next_conversion_ns_;
    std::uint64_t suspended_conversion_cycles_{0U};
    sim::SimTimeNs suspended_override_ns_{0U};
    bool reset_held_{false};
    ConversionState conversion_state_{ConversionState::idle};
    std::uint32_t skipped_scan_count_{0U};
    bool regular_preempted_{false};
    bool regular_preempt_gap_{false};
    sim::SimTimeNs regular_preempt_remaining_ns_{0U};
    std::uint32_t regular_preempt_skipped_scans_{0U};
    bool pending_regular_trigger_{false};
    bool pending_regular_start_{false};
    bool pending_injected_start_{false};

    sim::ScheduledEvent injected_event_;
    std::optional<sim::SimTimeNs> next_injected_ns_;
    InjectedState injected_state_{InjectedState::idle};
    std::uint32_t injected_rank_{0U};
    bool injected_active_{false};
    std::uint64_t suspended_injected_cycles_{0U};
    sim::SimTimeNs suspended_injected_override_ns_{0U};

    sim::ScheduledEvent ready_event_;
    sim::ScheduledEvent calibration_event_;
    sim::SimTimeNs enable_delay_ns_{0U};
    sim::SimTimeNs calibration_delay_ns_{0U};
    bool calibrating_{false};
    bool ready_pending_{false};
    /** Per-group trigger input levels indexed by raw EXTSEL/JEXTSEL selection. */
    std::array<std::uint64_t, 2> trigger_levels_{};

    bool sample_history_enabled_{true};
    std::vector<AdcSample> samples_;
};

struct SpiTransfer {
    sim::SimTimeNs time_ns{0};
    std::vector<std::uint8_t> transmitted;
    std::vector<std::uint8_t> received;
};

/** @brief STM32G4 SPI model with optional SCK/NSS timing and CRC. */
class SpiPeripheral final : public RegisterPeripheral {
public:
    using TransferCallback = std::function<std::vector<std::uint8_t>(
        std::span<const std::uint8_t> transmitted,
        sim::SimTimeNs time_ns
    )>;
    using InterruptCallback = std::function<void()>;
    using DmaRequestCallback = std::function<void(bool transmit)>;
    using NssCallback = std::function<void(bool asserted)>;

    explicit SpiPeripheral(
        std::string name = "SPI",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(
        std::uint32_t offset,
        mem::AccessSize size,
        const mem::AccessContext& context
    ) override;

    void setTransferCallback(TransferCallback callback);
    void setInterruptCallback(InterruptCallback callback);
    void setDmaRequestCallback(DmaRequestCallback callback);
    void setNssCallback(NssCallback callback);
    void setEcho(bool enabled) noexcept { echo_ = enabled; }
    void setDmaSuppress(bool suppress) noexcept { dma_suppress_ = suppress; }
    [[nodiscard]] bool hasRxData() const noexcept { return !receive_bytes_.empty(); }
    void setRetainTransferLog(bool retain) noexcept { retain_transfer_log_ = retain; }
    [[nodiscard]] const std::vector<SpiTransfer>& transferLog() const noexcept { return transfers_; }
    void clearTransferLog() noexcept { transfers_.clear(); }

    /** @brief Sets the PCLK used with CR1.BR for SCK timing. */
    void setInputClockHz(std::uint64_t frequency_hz) noexcept;
    [[nodiscard]] std::uint64_t inputClockHz() const noexcept { return input_clock_hz_; }
    /**
     * @brief Gates the peripheral clock while preserving an in-flight frame.
     *
     * Disabling freezes the next SCK edge deadline; enabling resumes it and
     * starts any queued frame. A zero rate through setInputClockHz() also gates
     * the clock. Legacy SPE-clear transfers remain immediate.
     */
    void setClockEnabled(bool enabled);
    [[nodiscard]] bool clockEnabled() const noexcept { return clock_enabled_; }
    /** @brief Overrides automatic timing (active when SPE is set). */
    void setTimingEnabled(bool enabled) noexcept { timing_override_ = enabled; }
    [[nodiscard]] bool timingEnabled() const noexcept;
    /** @brief SCK divider selected by CR1.BR (2..256), or zero when invalid. */
    [[nodiscard]] std::uint32_t sckDivider() const noexcept;
    [[nodiscard]] sim::SimTimeNs sckPeriodNs() const noexcept;
    /** @brief Configures the per-direction FIFO capacity used for OVR detection. */
    void setFifoDepth(std::uint32_t depth) noexcept { fifo_depth_ = depth == 0U ? 1U : depth; }
    [[nodiscard]] std::uint32_t fifoDepth() const noexcept { return fifo_depth_; }
    /** @brief Drives the external NSS input; true is deasserted (high). */
    void setNss(bool high);
    [[nodiscard]] bool nssAsserted() const noexcept;
    [[nodiscard]] bool clockLevel() const noexcept {
        return shift_active_ ? sck_level_ : (registerValue(0x00U) & (1U << 1U)) != 0U;
    }
    [[nodiscard]] bool busy() const noexcept { return shift_active_; }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    struct QueuedFrame {
        std::vector<std::uint8_t> bytes;
    };

    void transferWord(std::uint32_t value, std::uint32_t write_mask);
    void enqueueTimedWord(std::uint32_t value, std::uint32_t write_mask);
    void startNextFrame(sim::SimTimeNs now);
    void scheduleEdge(std::uint64_t at_ns);
    void edgeEvent(sim::SimTimeNs now);
    void completeFrame(sim::SimTimeNs now);
    void cancelFrame() noexcept;
    void pauseFrameClock(sim::SimTimeNs now);
    void resumeFrameClock(sim::SimTimeNs now);
    void updateStatus();
    void signalRequests();
    void updateNss(bool asserted);
    [[nodiscard]] std::uint8_t crcUpdate(std::uint8_t crc, std::uint8_t byte) const noexcept;
    [[nodiscard]] bool slaveSelected() const noexcept;

    std::deque<std::uint8_t> receive_bytes_;
    std::deque<QueuedFrame> tx_frames_;
    std::vector<std::uint8_t> shift_tx_;
    std::vector<std::uint8_t> shift_rx_;
    std::vector<std::uint8_t> shift_response_;
    TransferCallback transfer_callback_;
    InterruptCallback interrupt_callback_;
    DmaRequestCallback dma_request_callback_;
    NssCallback nss_callback_;
    bool echo_{false};
    bool dma_suppress_{false};
    bool retain_transfer_log_{true};
    std::vector<SpiTransfer> transfers_;

    std::uint64_t input_clock_hz_{16'000'000U};
    bool clock_enabled_{true};
    std::optional<bool> timing_override_;
    std::uint32_t fifo_depth_{4U};
    sim::ScheduledEvent transfer_event_;
    bool shift_active_{false};
    bool nss_asserted_{false};
    bool external_nss_high_{true};
    bool sck_level_{false};
    sim::SimTimeNs frame_start_ns_{0};
    sim::SimTimeNs edge_deadline_ns_{0};
    sim::SimTimeNs edge_remaining_ns_{0};
    sim::SimTimeNs pause_start_ns_{0};
    bool edge_paused_{false};
    std::uint32_t shift_edge_{0};
    std::uint32_t sample_bit_{0};
    std::uint32_t tx_crc_{0};
    std::uint32_t rx_crc_{0};
};

/** @brief One completed I2C master transaction observed by a scripted target. */
struct I2cTransaction {
    sim::SimTimeNs time_ns{0};
    std::uint16_t address{0};
    bool read{false};
    std::vector<std::uint8_t> write_data;
};

/** @brief Scripted target response for address/read/write phases. */
struct I2cTargetResponse {
    bool acknowledge{true};
    std::vector<std::uint8_t> data;
    sim::SimTimeNs stretch_ns{0};
};

/** @brief STM32G4 I2C master/slave model with deterministic SCL timing. */
class I2cPeripheral final : public RegisterPeripheral {
public:
    using InterruptCallback = std::function<void()>;
    using DmaRequestCallback = std::function<void(bool transmit)>;
    using TargetCallback = std::function<I2cTargetResponse(
        std::uint16_t address,
        bool read,
        std::span<const std::uint8_t> write_data,
        sim::SimTimeNs time_ns
    )>;
    using WriteCallback = std::function<void(std::span<const std::uint8_t> data, sim::SimTimeNs time_ns)>;

    explicit I2cPeripheral(
        std::string name = "I2C",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~I2cPeripheral() override;

    void setInputClockHz(std::uint64_t frequency_hz) noexcept;
    [[nodiscard]] std::uint64_t inputClockHz() const noexcept { return input_clock_hz_; }
    /**
     * @brief Gates the peripheral clock while preserving transaction progress.
     *
     * Disabling freezes the next phase deadline; enabling resumes it from the
     * remaining delay. A zero rate through setInputClockHz() also gates the
     * clock, and a later non-zero rate resumes it.
     */
    void setClockEnabled(bool enabled);
    [[nodiscard]] bool clockEnabled() const noexcept { return clock_enabled_; }
    /** @brief Configures the scripted target address; unset accepts any address. */
    void setTargetAddress(std::uint16_t address, bool ten_bit = false) noexcept;
    /** @brief Sets the persistent ACK policy for the scripted target. */
    void setTargetAcknowledge(bool acknowledge) noexcept { target_acknowledge_ = acknowledge; }
    void setTargetReadData(std::span<const std::uint8_t> data);
    void clearTargetReadData() noexcept { target_read_data_.clear(); }
    void setTargetWriteCallback(WriteCallback callback) { target_write_callback_ = std::move(callback); }
    void setTargetCallback(TargetCallback callback) { target_callback_ = std::move(callback); }
    /** @brief Adds a fixed clock stretch to every target byte phase. */
    void setClockStretch(sim::SimTimeNs stretch_ns) noexcept { clock_stretch_ns_ = stretch_ns; }
    void setInterruptCallback(InterruptCallback callback);
    void setDmaRequestCallback(DmaRequestCallback callback);
    void setDmaSuppress(bool suppress) noexcept { dma_suppress_ = suppress; }
    void setRetainTransactions(bool retain) noexcept { retain_transactions_ = retain; }
    [[nodiscard]] const std::vector<I2cTransaction>& transactions() const noexcept { return transactions_; }
    void clearTransactions() noexcept { transactions_.clear(); }
    [[nodiscard]] bool busy() const noexcept;
    /** @brief SCL period derived from TIMINGR.PRESC/SCLL/SCLH and the input clock. */
    [[nodiscard]] sim::SimTimeNs sclPeriodNs() const noexcept;
    /** @brief Duration of one 9-clock address/data byte phase. */
    [[nodiscard]] sim::SimTimeNs byteDurationNs() const noexcept;

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    enum class State : std::uint8_t {
        idle,
        start_phase,
        address_phase,
        address_wait,
        write_phase,
        write_wait,
        read_phase,
        read_wait,
        stop_phase,
        nack_wait,
    };

    void startTransaction(bool read, std::uint16_t address, bool ten_bit, bool autoend, bool reload);
    void scheduleEvent(std::uint64_t at_ns);
    void armEvent(std::uint64_t at_ns);
    void pausePhaseClock(sim::SimTimeNs now);
    void resumePhaseClock(sim::SimTimeNs now);
    void processDeadline(sim::SimTimeNs now);
    void beginAddressPhase(sim::SimTimeNs now);
    void completeAddressPhase(sim::SimTimeNs now);
    void beginWritePhase(sim::SimTimeNs now);
    void completeWritePhase(sim::SimTimeNs now);
    void beginReadPhase(sim::SimTimeNs now);
    void completeReadPhase(sim::SimTimeNs now);
    void scheduleStop(sim::SimTimeNs now);
    void finishTransaction(sim::SimTimeNs now, bool generate_stop);
    void rememberReadData();
    [[nodiscard]] sim::SimTimeNs takeStretch() noexcept;
    [[nodiscard]] sim::SimTimeNs phaseDurationNs() noexcept;
    void signalInterrupts();
    void signalDmaRequests();
    void updateStatus();
    [[nodiscard]] bool targetMatches(std::uint16_t address, bool ten_bit) const noexcept;

    std::uint64_t input_clock_hz_{16'000'000U};
    bool clock_enabled_{true};
    sim::ScheduledEvent event_;
    sim::SimTimeNs event_deadline_ns_{0};
    sim::SimTimeNs event_remaining_ns_{0};
    bool event_paused_{false};
    State state_{State::idle};
    bool configured_target_{false};
    std::uint16_t target_address_{0};
    bool target_ten_bit_{false};
    bool target_acknowledge_{true};
    std::deque<std::uint8_t> target_read_data_;
    std::vector<std::uint8_t> write_buffer_;
    std::deque<std::uint8_t> pending_read_;
    TargetCallback target_callback_;
    WriteCallback target_write_callback_;
    sim::SimTimeNs clock_stretch_ns_{0};
    InterruptCallback interrupt_callback_;
    DmaRequestCallback dma_request_callback_;
    bool dma_suppress_{false};
    bool retain_transactions_{true};
    std::vector<I2cTransaction> transactions_;
    bool current_read_{false};
    std::uint16_t current_address_{0};
    bool current_ten_bit_{false};
    bool autoend_{false};
    bool reload_{false};
    bool stop_pending_{false};
    bool nack_pending_{false};
    bool target_nack_{false};
    sim::SimTimeNs stretch_remaining_ns_{0};
};

struct DmaTransfer {
    sim::SimTimeNs time_ns{0};
    std::uint32_t channel{0};
    std::uint32_t items{0};
    bool memory_to_peripheral{false};
    bool success{false};
};

/**
 * @brief Optional connection of the DMA engine to the simulated bus clock.
 *
 * A zero @ref hclk_hz keeps the legacy immediate, request-to-completion model.
 * Once nonzero, requests become pending beats serviced by the event loop. Each
 * beat costs one AHB cycle plus the MemoryBus access cost of both legs, the
 * configured flash hold cycles and any board-supplied contention penalty.
 */
struct DmaTiming {
    std::uint64_t hclk_hz{0};                 ///< AHB clock; zero selects immediate mode.
    std::uint64_t pclk_hz{0};                 ///< APB clock used for bridge cycles.
    std::uint32_t setup_cycles{1};            ///< One-time latency before each burst.
    std::uint32_t burst_overhead_cycles{0};   ///< Additional one-time burst overhead.
    std::uint32_t flash_hold_cycles{0};       ///< Extra cycles per flash beat.
    std::uint32_t contention_cycles{0};       ///< Board-supplied per-beat arbitration penalty.
};

/** @brief STM32G4 DMA controller with request-driven channel progress. */
class DmaPeripheral final : public RegisterPeripheral {
public:
    [[nodiscard]] DirectWriteWord directWriteWord(std::uint32_t offset) noexcept override {
        return offset == 4U ? DirectWriteWord{&DmaPeripheral::directClearFlags, this} : DirectWriteWord{};
    }
    [[nodiscard]] const std::uint32_t* directReadWord(std::uint32_t offset) const noexcept override {
        return offset == 0U ? registerStorage(0U) : nullptr;
    }
    using InterruptCallback = std::function<void(std::uint32_t channel)>;
    using EnableCallback = std::function<void(std::uint32_t channel)>;
    using BeatCallback = std::function<void(std::uint32_t channel)>;

    explicit DmaPeripheral(
        std::string name = "DMA",
        std::uint32_t channel_count = 7,
        mem::MemoryBus* memory = nullptr,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    void setMemory(mem::MemoryBus* memory) noexcept { memory_ = memory; }
    void setInterruptCallback(InterruptCallback callback);
    /** @brief Observes each accepted beat, after flags and addresses are updated. */
    void setBeatCallback(BeatCallback callback) { beat_callback_ = std::move(callback); }
    /** @brief Certifies this channel's next ADC peripheral-to-RAM halfword transfer. */
    [[nodiscard]] bool ownerLocalAdcTransferSafe(
        std::uint32_t channel, const mem::MemoryBus* expected_bus, std::uint32_t expected_source,
        std::uint64_t trusted_interrupt_generation
    ) const;
    void setEnableCallback(EnableCallback callback) { enable_callback_ = std::move(callback); }
    void setTransferHistoryEnabled(bool enabled) noexcept { transfer_history_enabled_ = enabled; }
    /**
     * @brief Queues one peripheral request for an already-enabled channel.
     *
     * In immediate mode the beat completes before returning. In timed mode the
     * request stays pending until the arbiter grants it, and the return value
     * only reports that the request was accepted.
     */
    [[nodiscard]] bool request(std::uint32_t channel);
    [[nodiscard]] std::uint32_t channelCount() const noexcept { return channel_count_; }
    [[nodiscard]] const std::vector<DmaTransfer>& transferLog() const noexcept { return transfers_; }

    /** @brief Installs bus-clock timing; a zero HCLK restores immediate transfers. */
    void setTiming(DmaTiming timing);
    /** @brief Updates AHB/APB rates and reschedules any pending beat. */
    void setClockHz(std::uint64_t hclk_hz, std::uint64_t pclk_hz);
    /** @brief Pauses or resumes pending requests without changing channel registers. */
    void setClockGateEnabled(bool enabled);
    void setFlashHoldCycles(std::uint32_t cycles) noexcept {
        timing_.flash_hold_cycles = cycles;
        reschedulePendingBeats();
    }
    void setContentionCycles(std::uint32_t cycles) noexcept {
        timing_.contention_cycles = cycles;
        reschedulePendingBeats();
    }
    [[nodiscard]] DmaTiming timing() const noexcept { return timing_; }
    [[nodiscard]] bool timingEnabled() const noexcept { return timing_.hclk_hz != 0U; }
    /** @brief Earliest pending beat timestamp, if timed mode has queued work. */
    [[nodiscard]] std::optional<sim::SimTimeNs> nextDeadline() const noexcept {
        return next_deadline_;
    }
    /** @brief Services every pending beat whose deadline is at or before @p now. */
    void runDue(sim::SimTimeNs now);
    [[nodiscard]] std::uint32_t pendingRequests() const noexcept { return pending_requests_; }
    /** @brief Enables rotating equal-priority arbitration (simulation option). */
    void setRoundRobinArbitration(bool enabled) noexcept { round_robin_ = enabled; }

protected:
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Explicit per-channel transfer lifecycle. */
    enum class ChannelState : std::uint8_t {
        disabled,  ///< EN clear: never started, stopped by software, or flags cleared.
        armed,     ///< EN set with the full reload count remaining.
        active,    ///< EN set and mid-transfer.
        completed, ///< Normal completion stopped the channel; TCIF set.
        failed,    ///< Transfer fault stopped the channel; TEIF set.
    };

    static bool directClearFlags(void* context, std::uint32_t value) noexcept;
    [[nodiscard]] bool channelForOffset(std::uint32_t offset, std::uint32_t& channel) const noexcept;
    void initializeChannel(std::uint32_t channel);
    void runChannelRequest(std::uint32_t channel);
    [[nodiscard]] mem::MemoryResult<std::uint64_t> readMemory(
        std::uint32_t address,
        std::uint32_t width
    );
    [[nodiscard]] mem::MemoryResult<std::uint64_t> writeMemory(
        std::uint32_t address,
        std::uint32_t width,
        std::uint64_t value
    );
    void setChannelFlag(std::uint32_t channel, std::uint32_t flag_bit);
    void updateInterruptLevels();
    /** @brief Clears completed/failed states once their respective flag is gone. */
    void refreshStoppedChannelStates() noexcept;

    /** @brief Arbiter selects one pending channel by priority then index. */
    [[nodiscard]] std::uint32_t selectPendingChannel() const noexcept;
    /** @brief Computes bus cycles for one beat of @p channel. */
    [[nodiscard]] std::uint32_t beatCycles(std::uint32_t channel) const;
    [[nodiscard]] sim::SimTimeNs durationForCycles(std::uint32_t cycles) const noexcept;
    void scheduleNextBeat();
    void serviceArbitratedBeat();
    void cancelPendingBeats() noexcept;
    void reschedulePendingBeats();
    [[nodiscard]] sim::SimTimeNs dmaTime() const noexcept;

    std::uint32_t channel_count_{7};
    mem::MemoryBus* memory_{nullptr};
    InterruptCallback interrupt_callback_;
    EnableCallback enable_callback_;
    BeatCallback beat_callback_;
    std::array<std::uint32_t, 8> reload_counts_{};
    std::array<ChannelState, 8> channel_state_{};
    bool transfer_history_enabled_{true};
    std::vector<DmaTransfer> transfers_;

    DmaTiming timing_;
    sim::ScheduledEvent beat_event_;
    std::optional<sim::SimTimeNs> next_deadline_;
    std::uint32_t pending_requests_{0};
    std::uint16_t setup_pending_{0};
    bool round_robin_{false};
    bool clock_gate_enabled_{true};
    std::uint32_t last_arbitrated_channel_{0};
    std::optional<sim::SimTimeNs> forced_now_;
};

/** @brief Register-backed STM32G4 DMAMUX request selector. */
class DmamuxPeripheral final : public RegisterPeripheral {
public:
    explicit DmamuxPeripheral(
        std::string name = "DMAMUX",
        std::uint32_t channel_count = 16,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    [[nodiscard]] std::uint8_t requestForChannel(std::uint32_t channel) const noexcept;
    [[nodiscard]] std::uint64_t routingGeneration() const noexcept { return routing_generation_; }

    /**
     * @brief Records a request arrival for overrun detection.
     *
     * A second arrival before @ref acknowledgeRequest sets the channel's SOFx
     * bit, matching the DMAMUX overrun flag. Returns false for an unknown
     * channel.
     */
    [[nodiscard]] bool signalRequest(std::uint32_t channel);
    /** @brief Marks the channel's pending request as serviced. */
    void acknowledgeRequest(std::uint32_t channel) noexcept;
    [[nodiscard]] bool requestPending(std::uint32_t channel) const noexcept;
    [[nodiscard]] bool overrun(std::uint32_t channel) const noexcept;
    [[nodiscard]] std::uint32_t overrunFlags() const noexcept { return overrun_flags_; }

protected:
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    std::uint32_t channel_count_{16};
    std::uint64_t routing_generation_{1U};
    std::uint32_t overrun_flags_{0};
    std::array<bool, 16> request_pending_{};
};

/** @brief Independent watchdog with key reload, window and optional reset callback. */
class IwdgPeripheral final : public RegisterPeripheral {
public:
    using ResetCallback = std::function<void()>;

    explicit IwdgPeripheral(
        bool reset_enabled = false,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~IwdgPeripheral() override = default;

    void setResetCallback(ResetCallback callback) { reset_callback_ = std::move(callback); }
    void setResetEnabled(bool enabled);
    [[nodiscard]] bool running() const noexcept { return state_ == State::running; }
    /** @brief Live down-counter value derived from the reload epoch. */
    [[nodiscard]] std::uint32_t counterValue() const noexcept;
    [[nodiscard]] std::uint32_t window() const noexcept {
        return registerValue(0x10U) & 0x0fffU;
    }
    /** @brief Counter latched when the most recent reset request was generated. */
    [[nodiscard]] std::uint32_t lastResetCounter() const noexcept {
        return last_reset_counter_;
    }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Explicit independent-watchdog lifecycle. */
    enum class State : std::uint8_t { stopped, running };
    /** @brief Position in the two-write key-register unlock sequence. */
    enum class UnlockState : std::uint8_t { locked, key1_seen };

    /** @brief Applies one IWDG key write, driving unlock/start/reload transitions. */
    void applyKey(std::uint16_t key);
    /** @brief Transitions stopped to running, then arms the timeout. */
    void enterRunning();
    /** @brief Re-arms the timeout only while running, enforcing WINR. */
    void reloadIfRunning();
    void reload();
    /** @brief Deterministic timeout/window reset bookkeeping and observer notification. */
    void requestReset(const char* reason);
    void cancelTimeout() noexcept { timeout_event_.cancel(); }
    [[nodiscard]] sim::SimTimeNs timeoutDuration() const noexcept;
    [[nodiscard]] std::uint32_t reloadTicks() const noexcept;

    bool reset_enabled_{false};
    State state_{State::stopped};
    UnlockState unlock_{UnlockState::locked};
    sim::ScheduledEvent timeout_event_;
    ResetCallback reset_callback_;
    sim::SimTimeNs reload_epoch_ns_{0U};
    std::uint32_t reload_ticks_{0U};
    std::uint32_t last_reset_counter_{0U};
};

/** @brief Window watchdog with live counter, window, EWI and optional reset callback. */
class WwdgPeripheral final : public RegisterPeripheral {
public:
    using ResetCallback = std::function<void()>;
    using EarlyWakeupCallback = std::function<void(sim::SimTimeNs time_ns)>;

    explicit WwdgPeripheral(
        bool reset_enabled = false,
        std::uint64_t peripheral_clock_hz = 16000000,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );
    ~WwdgPeripheral() override = default;

    void setResetCallback(ResetCallback callback) { reset_callback_ = std::move(callback); }
    void setResetEnabled(bool enabled);
    /** @brief Installs the EWI observer (also reflected on interrupt line 0). */
    void setEarlyWakeupCallback(EarlyWakeupCallback callback) {
        early_wakeup_callback_ = std::move(callback);
    }
    /** @brief Live counter value T[6:0]. */
    [[nodiscard]] std::uint32_t counterValue() const noexcept;
    [[nodiscard]] bool running() const noexcept { return state_ == State::running; }
    [[nodiscard]] std::uint32_t lastResetCounter() const noexcept {
        return last_reset_counter_;
    }

protected:
    [[nodiscard]] std::uint32_t loadRegister(
        std::uint32_t word_offset,
        const mem::AccessContext& context
    ) override;
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Explicit window-watchdog lifecycle; WDGA mirrors this state. */
    enum class State : std::uint8_t { stopped, running };

    /** @brief Applies a CR write: enable starts or reloads, disable stops and cancels. */
    void applyControl(std::uint32_t value);
    /** @brief Re-arms the reset and early-wakeup deadlines from the live counter. */
    void reload();
    /** @brief Schedules EWI/reset deadlines for the current live counter. */
    void armEvents();
    /** @brief Common timeout/window/EWI reset path with deterministic bookkeeping. */
    void requestReset(const char* reason);
    void raiseEarlyWakeup();
    void updateInterruptLevel();
    void cancelTimeout() noexcept;
    [[nodiscard]] sim::SimTimeNs tickPeriod() const noexcept;
    [[nodiscard]] std::uint32_t window() const noexcept {
        return registerValue(0x04U) & 0x7fU;
    }

    bool reset_enabled_{false};
    State state_{State::stopped};
    std::uint64_t peripheral_clock_hz_{16000000};
    sim::ScheduledEvent timeout_event_;
    sim::ScheduledEvent early_event_;
    ResetCallback reset_callback_;
    EarlyWakeupCallback early_wakeup_callback_;
    sim::SimTimeNs reload_epoch_ns_{0U};
    std::uint32_t reload_counter_{0U};
    std::uint32_t last_reset_counter_{0U};
};

/** @brief STM32G4 SYSCFG with EXTI line port routing and explicit system bits. */
class SyscfgPeripheral final : public RegisterPeripheral {
public:
    explicit SyscfgPeripheral(
        std::string name = "SYSCFG",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    /** @brief Returns 0-6 (PA-PG) for an EXTI line, or -1 when unroutable. */
    [[nodiscard]] std::int32_t portForLine(std::uint32_t line) const noexcept;
    /** @brief MEMRMP.MEM_MODE memory-remap selector. */
    [[nodiscard]] std::uint32_t memoryRemap() const noexcept;
    /** @brief MEMRMP.FB_MODE flash-bank swap selection. */
    [[nodiscard]] bool flashBankMode() const noexcept;
    /** @brief CFGR2 lock bits (CLL, SPL, PVDL, ECCL), set-only until reset. */
    [[nodiscard]] std::uint32_t config2Locks() const noexcept;
    /** @brief CCM SRAM write-protection pages from SWPR and SWPR2. */
    [[nodiscard]] std::uint32_t sram2WriteProtection() const noexcept;
    [[nodiscard]] std::uint32_t sram2WriteProtection2() const noexcept;

protected:
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    bool swpr_unlocked_{false};
};

/** @brief STM32G4 EXTI with rising/falling edge triggers and NVIC lines. */
class ExtiPeripheral final : public RegisterPeripheral {
public:
    /** @brief Total modeled EXTI lines: bank-1 lines 0-31 and bank-2 lines 32-39. */
    static constexpr std::uint32_t lineCount = 40U;
    /** @brief First bank-2 line; registers IMR2..PR2 start here. */
    static constexpr std::uint32_t secondBankFirstLine = 32U;
    using EventCallback = std::function<void(std::uint32_t line, sim::SimTimeNs time_ns)>;

    explicit ExtiPeripheral(
        std::string name = "EXTI",
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    /** @brief Selects the SYSCFG used to resolve EXTI line to GPIO port. */
    void setSyscfg(const SyscfgPeripheral* syscfg) noexcept { syscfg_ = syscfg; }
    /** @brief Notifies EXTI of a GPIO pin level (port 0-6 for A-G, pin 0-15). */
    void notifyGpioEdge(std::uint32_t port, std::uint32_t pin, bool high);
    /** @brief Notifies EXTI of an internal line level (bank-1 lines 16-31, bank-2 32-39). */
    void notifyLine(std::uint32_t line, bool high);
    /** @brief True when the line is latched in PR and enabled in the matching IMR. */
    [[nodiscard]] bool linePending(std::uint32_t line) const noexcept;
    /** @brief Event-mode latch: bit N for line N, set only by EMR-enabled edges. */
    [[nodiscard]] std::uint64_t eventLatch() const noexcept { return event_latch_; }
    void clearEventLatch(std::uint64_t mask) noexcept;
    void setEventCallback(EventCallback callback) { event_callback_ = std::move(callback); }

protected:
    void storeRegister(
        std::uint32_t word_offset,
        std::uint32_t previous,
        std::uint32_t value,
        std::uint32_t write_mask,
        const mem::AccessContext& context
    ) override;
    void onReset() override;

private:
    /** @brief Explicit per-line state; the PR/IMR registers mirror it. */
    enum class LineState : std::uint8_t {
        idle,           ///< No latched request; interrupt masked.
        armed,          ///< No latched request; interrupt unmasked.
        pending,        ///< Latched request; interrupt unmasked.
        pending_masked, ///< Latched request; interrupt masked.
    };
    /** @brief External events applied to a line's explicit state. */
    enum class LineEvent : std::uint8_t { request, cleared, mask, unmask };

    /** @brief Applies one event to a line, switching on its current state. */
    void transitionLine(std::uint32_t line, LineEvent event) noexcept;
    /** @brief Re-derives line states from PR/IMR after SWIER's rewritten image. */
    void resyncPendingLines() noexcept;
    void updateInterruptLevels();
    [[nodiscard]] bool linePendingEnabled(std::uint32_t line) const noexcept;
    [[nodiscard]] static std::uint32_t bankRegisterOffset(
        std::uint32_t line,
        std::uint32_t first_bank_offset,
        std::uint32_t second_bank_offset
    ) noexcept;
    [[nodiscard]] static std::uint32_t lineBit(std::uint32_t line) noexcept;
    [[nodiscard]] std::uint32_t pendingRegisterValue(std::uint32_t line) const noexcept;
    [[nodiscard]] std::uint32_t maskRegisterValue(std::uint32_t line) const noexcept;
    void latchEvent(std::uint32_t line);

    const SyscfgPeripheral* syscfg_{nullptr};
    std::array<LineState, lineCount> line_state_{};
    std::uint64_t event_latch_{0U};
    EventCallback event_callback_;
};

using TimPeripheral = TimerPeripheral;

} // namespace fil::stm32g4
