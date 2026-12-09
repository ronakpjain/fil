#pragma once

/** @file hrtim.hpp
 *  @brief Deterministic STM32G4 high-resolution timer model (RM0440 section 28).
 */

#include "fil/stm32g4/scheduled_peripheral.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fil::stm32g4 {

/** @brief Comparator state for one HRTIM compare channel. */
struct HrtimCompare {
    std::uint32_t cmp{0};    ///< Active compare value used by the event engine.
    std::uint32_t shadow{0}; ///< Preload value transferred on an update event.
    bool output{false};      ///< Latched compare event pulse for this update period.
};

/** @brief Register and runtime state of one HRTIM timing unit. */
struct HrtimUnit {
    std::uint32_t cr{0};
    std::uint32_t isr{0};
    std::uint32_t icr{0};
    std::uint32_t dier{0};
    std::uint32_t cnt{0};
    std::uint32_t per{0xffffU};
    std::uint32_t rep{0};
    std::array<HrtimCompare, 4> cmp{};
    std::uint32_t cpt1{0};
    std::uint32_t cpt2{0};
    std::uint32_t dt{0};
    std::uint32_t set1{0};
    std::uint32_t rst1{0};
    std::uint32_t set2{0};
    std::uint32_t rst2{0};
    std::uint32_t eefr{0};
    std::uint32_t fltr{0};
    std::uint32_t adc_trig{0};
    bool output1{false};
    bool output2{false};
};

/** @brief Snapshot of the complete HRTIM master, units and shared block. */
struct HrtimState {
    std::uint32_t mcr{0};
    std::uint32_t misr{0};
    std::uint32_t micr{0};
    std::uint32_t mdier{0};
    std::uint32_t mcnt{0};
    std::uint32_t mper{0xffffU};
    std::uint32_t mrep{0};
    std::array<HrtimCompare, 4> mcmp{};
    std::array<HrtimUnit, 6> units{};
    std::uint32_t dllcr{0};
    std::uint32_t fault_state{0};
    bool burst_mode{false};
};

/** @brief Ordered record of an externally visible HRTIM transition. */
struct HrtimEventRecord {
    enum class Kind : std::uint8_t {
        master_compare,
        master_period,
        compare,
        period,
        repetition,
        update,
        output_set,
        output_reset,
        adc_trigger,
        external_event,
        fault,
        dll_ready,
    };

    sim::SimTimeNs time_ns{0};
    Kind kind{Kind::compare};
    std::uint8_t unit{0};  ///< 0..5 for timers A..F; undefined for shared events.
    std::uint8_t index{0}; ///< Compare index, ADC index, fault index, etc.
};

/**
 * @brief STM32G4 HRTIM1 master plus six timing units.
 *
 * The model implements the master counter, timers A-F, compare/period events,
 * set/reset output crossbars, preload/update, repetition, dead time, fault
 * force-idle, burst-mode compare latching, DLL calibration and the shared ADC
 * trigger matrix. Host time is never observed: all deadlines run through the
 * supplied EventLoop.
 */
class HrtimPeripheral final : public ScheduledPeripheral {
public:
    static constexpr std::uint32_t unitCount = 6U;

    /** Register block size covers the common block through FLTINR4 at 0x40C. */
    static constexpr std::uint32_t registerBlockSize = 0x410U;
    static constexpr std::uint32_t masterBase = 0x000U;
    static constexpr std::uint32_t firstUnitBase = 0x080U;
    static constexpr std::uint32_t unitStride = 0x080U;
    static constexpr std::uint32_t commonBase = 0x380U;

    /** IRQ lines exposed through RegisterPeripheral::setInterruptLevelCallback. */
    static constexpr std::uint32_t masterIrqLine = 0U;
    static constexpr std::uint32_t firstUnitIrqLine = 1U;
    static constexpr std::uint32_t faultIrqLine = 7U;

    using OutputCallback = std::function<void(
        std::uint32_t unit, std::uint32_t output, bool high, sim::SimTimeNs time_ns
    )>;
    using AdcTriggerCallback = std::function<void(
        std::uint32_t adc, sim::SimTimeNs time_ns
    )>;

    /** @brief Returns the register offset of timing unit @p unit (0=A .. 5=F). */
    [[nodiscard]] static constexpr std::uint32_t unitBase(const std::uint32_t unit) noexcept {
        return firstUnitBase + unit * unitStride;
    }

    explicit HrtimPeripheral(
        std::string name = "HRTIM1",
        std::uint64_t input_clock_hz = 144'000'000U,
        sim::EventLoop* event_loop = nullptr,
        sim::TraceRecorder* trace = nullptr
    );

    ~HrtimPeripheral() override = default;

    /** @brief Changes the HRTIM kernel clock and rephases every active counter. */
    void setInputClockHz(std::uint64_t frequency_hz);
    [[nodiscard]] std::uint64_t inputClockHz() const noexcept { return input_clock_hz_; }

    /** @brief Observes a final electrical pin level, including OENR and polarity. */
    void setOutputCallback(OutputCallback callback);
    /** @brief Observes HRTIM ADC trigger line @p adc (1..10) at the event timestamp. */
    void setAdcTriggerCallback(AdcTriggerCallback callback);

    /**
     * @brief Drives a modeled fault input (1..6) to an electrical level.
     *
     * The active level is selected by FLTxP (0 = active low, the reset value).
     * A fault remains latched until software writes OENR again.
     */
    void injectFault(std::uint32_t index, bool level);
    /** @brief Drives an external event input (1..10) for crossbar/ADC/capture use. */
    void injectExternalEvent(std::uint32_t index, bool asserted);
    /** @brief Pulses one hrtim_upd_en[3:1] update-enable input (index 1..3). */
    void injectUpdateEnableInput(std::uint32_t input);

    /** @brief Overrides the deterministic DLL calibration completion delay. */
    void setDllCalibrationDelay(sim::SimTimeNs delay_ns) noexcept {
        dll_calibration_delay_ns_ = delay_ns;
    }

    void setRetainEventHistory(bool retain) noexcept { retain_event_history_ = retain; }
    [[nodiscard]] const std::vector<HrtimEventRecord>& eventHistory() const noexcept {
        return event_history_;
    }
    void clearEventHistory() noexcept { event_history_.clear(); }

    /** @brief Reads the live counter of timer A..F at the current simulated time. */
    [[nodiscard]] std::uint32_t counterValue(std::uint32_t unit) const noexcept;
    [[nodiscard]] std::uint32_t masterCounter() const noexcept;
    /** @brief Returns the active compare value (not the preload shadow). */
    [[nodiscard]] std::uint32_t activeCompare(
        std::uint32_t unit, std::uint32_t index
    ) const noexcept;
    [[nodiscard]] std::uint32_t preloadCompare(
        std::uint32_t unit, std::uint32_t index
    ) const noexcept;
    [[nodiscard]] std::uint32_t burstLatchedCompare(
        std::uint32_t unit, std::uint32_t index
    ) const noexcept;
    [[nodiscard]] bool outputActive(std::uint32_t unit, std::uint32_t output) const noexcept;
    /** @brief Final pin level: output enable, active state and OUTxR polarity. */
    [[nodiscard]] bool pinLevel(std::uint32_t unit, std::uint32_t output) const noexcept;
    [[nodiscard]] bool dllReady() const noexcept;
    [[nodiscard]] bool dllCalibrating() const noexcept { return dll_calibrating_; }
    [[nodiscard]] bool burstActive() const noexcept { return burst_active_; }

    /** @brief Builds a side-effect-free snapshot, resolving live counters now. */
    [[nodiscard]] HrtimState state() const;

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
    void runDue(Clock now) override;
    void onReset() override;

private:
    struct CounterRuntime {
        bool active{false};
        sim::SimTimeNs epoch_ns{0};
        std::uint32_t epoch_value{0};
    };

    /**
     * @brief Counter, preload shadows and repetition state of one timer core.
     *
     * RM0440 gives the master block the same offset layout as a timing unit
     * for CR/ISR/ICR/DIER/CNT/PER/REP/CMP1..CMP4 (only the CMP1C compound
     * register and the dead-time/output registers are unit-only). The helpers
     * below therefore address either core with a register-block base of 0
     * (master) or unitBase(unit) (timer A..F), using the same relative offsets.
     */
    struct TimerCoreState {
        CounterRuntime counter;
        std::uint32_t period_shadow{0xffffU};
        std::array<std::uint32_t, 4> compare_shadow{};
        std::uint32_t repetition_shadow{0};
        std::uint32_t repetition{0};
        bool single_shot_stopped{false};
    };

    struct OutputRuntime {
        bool active{false};      ///< RUN-state logical level (output 1 reference or independent output).
        bool pending{false};
        bool pending_level{true};
        bool last_high{false};
        bool fault{false};       ///< Latched FAULT state selected by OUTxR.FAULTx.
        bool idle{false};        ///< Burst-mode IDLE state applied through OUTxR.IDLEMx.
        sim::SimTimeNs apply_ns{0};
    };

    struct UnitRuntime : TimerCoreState {
        std::uint32_t dt_shadow{0};
        std::uint32_t dt_active{0};
        bool reference{false};   ///< Crossbar output-1 reference state.
        std::array<OutputRuntime, 2> outputs{};
        std::uint32_t update_enable_pending{0}; ///< hrtim_upd_en[3:1] bits awaiting the next update.
    };

    /**
     * @brief Decoded offset inside the timing-unit register window.
     *
     * The unit window is six back-to-back 0x80-byte strides starting at
     * firstUnitBase; every offset in [firstUnitBase, commonBase) maps to
     * exactly one unit, so no bounds check is needed after decoding.
     */
    struct UnitRegisterRef {
        std::uint32_t unit{0};
        std::uint32_t relative{0};
    };

    /**
     * @brief Internal event source selector.
     *
     * Compare kinds are contiguous per core (master_compare1..4 and
     * compare1..4) and external kinds are contiguous external1..10, so event
     * synthesis may use index arithmetic instead of per-index switches. Keep
     * those runs together when editing this enum.
     */
    enum class EventKind : std::uint8_t {
        none,
        master_compare1,
        master_compare2,
        master_compare3,
        master_compare4,
        master_period,
        compare1,
        compare2,
        compare3,
        compare4,
        period,
        reset,
        rollover_reset, ///< Reset or counter roll-over (ADCER sources).
        update,
        repetition,
        master_repetition,
        external1,
        external2,
        external3,
        external4,
        external5,
        external6,
        external7,
        external8,
        external9,
        external10,
    };

    struct EventRef {
        EventKind kind{EventKind::none};
        std::uint8_t unit{0};
    };

    [[nodiscard]] static std::uint64_t counterClockHz(
        std::uint64_t input_clock_hz, std::uint32_t control
    ) noexcept;
    [[nodiscard]] static std::uint32_t counterPosition(
        const CounterRuntime& counter,
        std::uint32_t period,
        std::uint64_t tick_hz,
        sim::SimTimeNs now
    ) noexcept;
    [[nodiscard]] std::uint64_t masterTickHz() const noexcept;
    [[nodiscard]] std::uint64_t unitTickHz(std::uint32_t unit) const noexcept;
    [[nodiscard]] std::uint32_t unitPeriod(std::uint32_t unit) const noexcept;
    [[nodiscard]] std::uint32_t masterPeriod() const noexcept;
    [[nodiscard]] std::uint32_t unitLiveCounter(
        std::uint32_t unit, sim::SimTimeNs now
    ) const noexcept;
    [[nodiscard]] std::uint32_t masterLiveCounter(sim::SimTimeNs now) const noexcept;
    [[nodiscard]] std::optional<sim::SimTimeNs> nextCounterEvent(
        const CounterRuntime& counter,
        std::uint64_t tick_hz,
        std::uint32_t period,
        std::uint32_t base
    ) const;
    [[nodiscard]] std::optional<sim::SimTimeNs> nextUnitEvent(
        std::uint32_t unit
    ) const;
    [[nodiscard]] std::optional<sim::SimTimeNs> nextMasterEvent() const;
    [[nodiscard]] std::optional<sim::SimTimeNs> nextPendingOutput() const;
    [[nodiscard]] std::optional<sim::SimTimeNs> nextDllEvent() const;
    [[nodiscard]] static std::optional<UnitRegisterRef> decodeUnitRegister(
        std::uint32_t word_offset
    ) noexcept;
    [[nodiscard]] static EventRef compareEvent(
        EventKind first, std::uint32_t index, std::uint32_t unit
    ) noexcept;
    [[nodiscard]] sim::SimTimeNs deadTimeNs(
        std::uint32_t unit, bool rising
    ) const noexcept;
    [[nodiscard]] std::uint32_t deadTimeTicks(
        std::uint32_t unit, bool rising
    ) const noexcept;

    void captureCore(TimerCoreState& core, std::uint32_t base, sim::SimTimeNs now) noexcept;
    void captureUnit(std::uint32_t unit, sim::SimTimeNs now) noexcept;
    void captureMaster(sim::SimTimeNs now) noexcept;
    void captureAll(sim::SimTimeNs now) noexcept;
    void rephaseAll(sim::SimTimeNs now) noexcept;
    void applyMasterControl(std::uint32_t previous, std::uint32_t value);
    void applyUnitControl(std::uint32_t unit, std::uint32_t previous, std::uint32_t value);
    void applyCommonControl1(std::uint32_t previous, std::uint32_t value);
    void processMasterAt(sim::SimTimeNs time_ns);
    void processUnitAt(std::uint32_t unit, sim::SimTimeNs time_ns);
    void processDueOutputs(sim::SimTimeNs time_ns);
    void completeDllCalibration(sim::SimTimeNs time_ns);
    void processDllEvent(sim::SimTimeNs time_ns);

    [[nodiscard]] bool loadCorePreloads(TimerCoreState& core, std::uint32_t base);
    void transferCorePreloads(const TimerCoreState& core, std::uint32_t base);
    void loadUnitPreloads(std::uint32_t unit);
    void transferUnitPreloads(std::uint32_t unit);
    void stopCoreAtPeriod(
        TimerCoreState& core,
        std::uint32_t base,
        std::uint32_t period_value
    ) noexcept;
    void resetCoreCounter(
        TimerCoreState& core,
        std::uint32_t base,
        bool enabled,
        sim::SimTimeNs now
    ) noexcept;
    [[nodiscard]] bool storeCoreRegister(
        TimerCoreState& core,
        std::uint32_t base,
        std::uint32_t relative,
        std::uint32_t previous,
        std::uint32_t value,
        sim::SimTimeNs now
    );
    void applyMasterUpdate(sim::SimTimeNs time_ns, std::uint32_t visited);
    void applyUnitUpdate(std::uint32_t unit, sim::SimTimeNs time_ns, std::uint32_t visited);
    void beginDllCalibration(sim::SimTimeNs time_ns);
    void armDllPeriodicCalibration(sim::SimTimeNs time_ns);

    void applyCrossbar(
        std::uint32_t unit,
        const EventRef& event,
        sim::SimTimeNs time_ns
    );
    void emitAdcTriggers(const EventRef& event, sim::SimTimeNs time_ns);
    void applyOutputEvent(
        std::uint32_t unit,
        std::uint32_t output,
        bool set,
        sim::SimTimeNs time_ns
    );
    void emitOutputPin(std::uint32_t unit, std::uint32_t output, sim::SimTimeNs time_ns);
    void applyFaultAll(std::uint32_t fault, sim::SimTimeNs time_ns);
    void updateFaultState(std::uint32_t fault, bool active, sim::SimTimeNs time_ns);
    void applyFaultToUnit(std::uint32_t unit, sim::SimTimeNs time_ns);
    void refreshFaultsForUnit(std::uint32_t unit, sim::SimTimeNs time_ns);
    void finishUnitPeriod(std::uint32_t unit, sim::SimTimeNs time_ns);
    void applyBurstOutputs(sim::SimTimeNs time_ns);
    void maybeBurstTrigger(const EventRef& event, sim::SimTimeNs time_ns);
    void processBurstClock(const EventRef& event, sim::SimTimeNs time_ns);
    void enterBurst(sim::SimTimeNs time_ns);
    void exitBurst(sim::SimTimeNs time_ns);
    [[nodiscard]] std::uint32_t adcPostScaler(std::uint32_t adc) const noexcept;
    [[nodiscard]] bool adcPostScalerDue(std::uint32_t adc) noexcept;
    void recordEvent(
        HrtimEventRecord::Kind kind,
        std::uint32_t unit,
        std::uint32_t index,
        sim::SimTimeNs time_ns
    );

    void setUnitIsrBit(std::uint32_t unit, std::uint32_t bit);
    void setMasterIsrBit(std::uint32_t bit);
    void setCommonIsrBit(std::uint32_t bit);
    void clearUnitFlags(std::uint32_t unit, std::uint32_t mask);
    void clearMasterFlags(std::uint32_t mask);
    void clearCommonFlags(std::uint32_t mask);
    void updateInterruptLevels();
    void reschedule();

    std::uint64_t input_clock_hz_{144'000'000U};
    TimerCoreState master_runtime_{};
    std::array<UnitRuntime, unitCount> unit_runtime_{};
    std::array<std::array<std::uint32_t, 4>, unitCount> burst_latched_{};
    OutputCallback output_callback_;
    AdcTriggerCallback adc_trigger_callback_;
    std::vector<HrtimEventRecord> event_history_;
    bool retain_event_history_{true};
    bool burst_active_{false};
    bool burst_idle_{false};
    std::uint32_t burst_counter_{0};
    std::uint32_t bmcmpr_shadow_{0};
    std::uint32_t bmper_shadow_{0};
    std::uint32_t fault_inputs_{0};
    std::uint32_t fault_active_mask_{0};
    std::array<std::unique_ptr<sim::ScheduledEvent>, 6> fault_filter_events_{};
    std::array<bool, 6> fault_level_valid_{};
    std::array<std::uint64_t, 6> fault_filter_sequence_{};
    std::uint32_t external_inputs_{0};
    std::uint32_t dll_flags_{0};
    bool dll_calibrating_{false};
    sim::SimTimeNs dll_ready_ns_{0};
    sim::SimTimeNs dll_calibration_delay_ns_{32U};
    sim::SimTimeNs dll_next_calibration_ns_{0};
    bool dll_periodic_armed_{false};
    std::array<std::uint8_t, 10> adc_post_count_{};
};

} // namespace fil::stm32g4
