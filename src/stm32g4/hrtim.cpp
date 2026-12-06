#include "fil/stm32g4/hrtim.hpp"

#include <algorithm>
#include <limits>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t regMcr = 0x000U;
constexpr std::uint32_t regMisr = 0x004U;
constexpr std::uint32_t regMicr = 0x008U;
constexpr std::uint32_t regMdie = 0x00CU;
constexpr std::uint32_t regMcnt = 0x010U;
constexpr std::uint32_t regMper = 0x014U;
constexpr std::uint32_t regMrep = 0x018U;
constexpr std::uint32_t regMcmp1 = 0x01CU;
constexpr std::uint32_t regMcmp2 = 0x024U;
constexpr std::uint32_t regMcmp3 = 0x028U;
constexpr std::uint32_t regMcmp4 = 0x02CU;

constexpr std::uint32_t relTimCr = 0x00U;
constexpr std::uint32_t relTimIsr = 0x04U;
constexpr std::uint32_t relTimIcr = 0x08U;
constexpr std::uint32_t relTimDier = 0x0CU;
constexpr std::uint32_t relCnt = 0x10U;
constexpr std::uint32_t relPer = 0x14U;
constexpr std::uint32_t relRep = 0x18U;
constexpr std::uint32_t relCmp1 = 0x1CU;
constexpr std::uint32_t relCmp1c = 0x20U;
constexpr std::uint32_t relCmp2 = 0x24U;
constexpr std::uint32_t relCmp3 = 0x28U;
constexpr std::uint32_t relCmp4 = 0x2CU;
constexpr std::uint32_t relCpt1 = 0x30U;
constexpr std::uint32_t relCpt2 = 0x34U;
constexpr std::uint32_t relDt = 0x38U;
constexpr std::uint32_t relSet1 = 0x3CU;
constexpr std::uint32_t relRst1 = 0x40U;
constexpr std::uint32_t relSet2 = 0x44U;
constexpr std::uint32_t relRst2 = 0x48U;
constexpr std::uint32_t relEef1 = 0x4CU;
constexpr std::uint32_t relEef2 = 0x50U;
constexpr std::uint32_t relCpt1cr = 0x5CU;
constexpr std::uint32_t relCpt2cr = 0x60U;
constexpr std::uint32_t relOut = 0x64U;
constexpr std::uint32_t relFlt = 0x68U;
constexpr std::uint32_t relTimCr2 = 0x6CU;
constexpr std::uint32_t relEef3 = 0x70U;

constexpr std::uint32_t regCr1 = HrtimPeripheral::commonBase + 0x00U;
constexpr std::uint32_t regCr2 = HrtimPeripheral::commonBase + 0x04U;
constexpr std::uint32_t regIsr = HrtimPeripheral::commonBase + 0x08U;
constexpr std::uint32_t regIcr = HrtimPeripheral::commonBase + 0x0CU;
constexpr std::uint32_t regIer = HrtimPeripheral::commonBase + 0x10U;
constexpr std::uint32_t regOenr = HrtimPeripheral::commonBase + 0x14U;
constexpr std::uint32_t regOdisr = HrtimPeripheral::commonBase + 0x18U;
constexpr std::uint32_t regOdsr = HrtimPeripheral::commonBase + 0x1CU;
constexpr std::uint32_t regBmcr = HrtimPeripheral::commonBase + 0x20U;
constexpr std::uint32_t regBmtrgr = HrtimPeripheral::commonBase + 0x24U;
constexpr std::uint32_t regBmcmpr = HrtimPeripheral::commonBase + 0x28U;
constexpr std::uint32_t regBmper = HrtimPeripheral::commonBase + 0x2CU;
constexpr std::uint32_t regEecr1 = HrtimPeripheral::commonBase + 0x30U;
constexpr std::uint32_t regEecr2 = HrtimPeripheral::commonBase + 0x34U;
constexpr std::uint32_t regEecr3 = HrtimPeripheral::commonBase + 0x38U;
constexpr std::uint32_t regAdc1 = HrtimPeripheral::commonBase + 0x3CU;
constexpr std::uint32_t regAdc4 = HrtimPeripheral::commonBase + 0x48U;
constexpr std::uint32_t regDllcr = HrtimPeripheral::commonBase + 0x4CU;
constexpr std::uint32_t regFltinr1 = HrtimPeripheral::commonBase + 0x50U;
constexpr std::uint32_t regFltinr2 = HrtimPeripheral::commonBase + 0x54U;
constexpr std::uint32_t regAdcer = HrtimPeripheral::commonBase + 0x78U;
constexpr std::uint32_t regAdcur = HrtimPeripheral::commonBase + 0x7CU;
constexpr std::uint32_t regAdcps1 = HrtimPeripheral::commonBase + 0x80U;
constexpr std::uint32_t regAdcps2 = HrtimPeripheral::commonBase + 0x84U;
constexpr std::uint32_t regFltinr3 = HrtimPeripheral::commonBase + 0x88U;
constexpr std::uint32_t regFltinr4 = HrtimPeripheral::commonBase + 0x8CU;

constexpr std::uint32_t mcrCkPscMask = 0x7U;
constexpr std::uint32_t mcrCont = 1U << 3U;
constexpr std::uint32_t mcrMcen = 1U << 16U;
constexpr std::uint32_t mcrPren = 1U << 27U;
constexpr std::uint32_t crCkPscMask = 0x7U;
constexpr std::uint32_t crCont = 1U << 3U;
constexpr std::uint32_t crPren = 1U << 27U;

constexpr std::uint32_t isrCmp1 = 1U << 0U;
constexpr std::uint32_t isrRep = 1U << 4U;
constexpr std::uint32_t isrUpd = 1U << 6U;
constexpr std::uint32_t isrCpt1 = 1U << 7U;
constexpr std::uint32_t isrCpt2 = 1U << 8U;
constexpr std::uint32_t isrSet1 = 1U << 9U;
constexpr std::uint32_t isrRst1 = 1U << 10U;
constexpr std::uint32_t isrSet2 = 1U << 11U;
constexpr std::uint32_t isrRst2 = 1U << 12U;
constexpr std::uint32_t isrFlagMask = 0x7FFFU;

constexpr std::uint32_t misrMcmp1 = 1U << 0U;
constexpr std::uint32_t misrMrep = 1U << 4U;
constexpr std::uint32_t misrMupd = 1U << 6U;
constexpr std::uint32_t misrFlagMask = 0x7FU;

constexpr std::uint32_t commonFaultMask = 0x7FU;
constexpr std::uint32_t commonDllReady = 1U << 16U;

constexpr std::uint32_t outPol1 = 1U << 1U;
constexpr std::uint32_t outDten = 1U << 8U;
constexpr std::uint32_t outPol2 = 1U << 17U;
constexpr std::uint32_t dtDtrMask = 0x1FFU;
constexpr std::uint32_t dtPrescalerShift = 10U;
constexpr std::uint32_t dtPrescalerMask = 0x7U;
constexpr std::uint32_t dtDtfShift = 16U;

constexpr std::uint32_t setSoftware = 1U << 0U;
constexpr std::uint32_t setPeriod = 1U << 2U;
constexpr std::uint32_t setCmp1 = 1U << 3U;
constexpr std::uint32_t setCmp2 = 1U << 4U;
constexpr std::uint32_t setCmp3 = 1U << 5U;
constexpr std::uint32_t setCmp4 = 1U << 6U;
constexpr std::uint32_t setMasterPeriod = 1U << 7U;
constexpr std::uint32_t setMasterCmp1 = 1U << 8U;
constexpr std::uint32_t setMasterCmp2 = 1U << 9U;
constexpr std::uint32_t setMasterCmp3 = 1U << 10U;
constexpr std::uint32_t setMasterCmp4 = 1U << 11U;
constexpr std::uint32_t setExternal1 = 1U << 21U;

constexpr std::uint32_t cr2UpdateMask = 0x7FU;
constexpr std::uint32_t cr2ResetBase = 1U << 8U;

constexpr std::uint32_t bmcrBme = 1U << 0U;
constexpr std::uint32_t bmcrBmstat = 1U << 31U;
constexpr std::uint32_t dllcrCal = 1U << 0U;

[[nodiscard]] sim::SimTimeNs saturatingAdd(
    const sim::SimTimeNs left,
    const sim::SimTimeNs right
) noexcept {
    const auto maximum = std::numeric_limits<sim::SimTimeNs>::max();
    if (right > maximum - left) return maximum;
    return left + right;
}

[[nodiscard]] std::uint64_t ticksBetween(
    const sim::SimTimeNs from,
    const sim::SimTimeNs to,
    const std::uint64_t frequency_hz
) noexcept {
    if (to <= from || frequency_hz == 0U) return 0U;
    const unsigned __int128 product =
        static_cast<unsigned __int128>(to - from) * frequency_hz;
    const auto ticks = product / 1'000'000'000ULL;
    if (ticks > std::numeric_limits<std::uint64_t>::max()) {
        return std::numeric_limits<std::uint64_t>::max();
    }
    return static_cast<std::uint64_t>(ticks);
}

[[nodiscard]] sim::SimTimeNs durationForTicks(
    const std::uint64_t ticks,
    const std::uint64_t frequency_hz
) noexcept {
    if (ticks == 0U || frequency_hz == 0U) return 0U;
    unsigned __int128 duration =
        static_cast<unsigned __int128>(ticks) * 1'000'000'000ULL;
    duration = (duration + frequency_hz - 1U) / frequency_hz;
    if (duration > std::numeric_limits<sim::SimTimeNs>::max()) {
        return std::numeric_limits<sim::SimTimeNs>::max();
    }
    return static_cast<sim::SimTimeNs>(duration);
}

[[nodiscard]] constexpr std::uint32_t compareOffset(const std::uint32_t index) noexcept {
    switch (index) {
    case 0U: return relCmp1;
    case 1U: return relCmp2;
    case 2U: return relCmp3;
    default: return relCmp4;
    }
}

[[nodiscard]] constexpr std::uint32_t masterCompareOffset(
    const std::uint32_t index
) noexcept {
    switch (index) {
    case 0U: return regMcmp1;
    case 1U: return regMcmp2;
    case 2U: return regMcmp3;
    default: return regMcmp4;
    }
}

} // namespace

HrtimPeripheral::HrtimPeripheral(
    std::string name,
    const std::uint64_t input_clock_hz,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : ScheduledPeripheral(std::move(name), registerBlockSize, event_loop, trace),
    input_clock_hz_(input_clock_hz) {
    setResetValue(regMper, 0xffffU);
    setResetValue(regMrep, 0U);
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        setResetValue(unitBase(unit) + relPer, 0xffffU);
    }
    reset();
}

void HrtimPeripheral::setInputClockHz(const std::uint64_t frequency_hz) {
    const sim::SimTimeNs now = currentTime();
    captureAll(now);
    input_clock_hz_ = frequency_hz;
    rephaseAll(now);
    reschedule();
}

void HrtimPeripheral::setOutputCallback(OutputCallback callback) {
    output_callback_ = std::move(callback);
}

void HrtimPeripheral::setAdcTriggerCallback(AdcTriggerCallback callback) {
    adc_trigger_callback_ = std::move(callback);
}

std::uint64_t HrtimPeripheral::masterTickHz() const noexcept {
    if (input_clock_hz_ == 0U) return 0U;
    const std::uint32_t divider =
        (registerValue(regMcr) & mcrCkPscMask) + 1U;
    return std::max<std::uint64_t>(1U, input_clock_hz_ / divider);
}

std::uint64_t HrtimPeripheral::unitTickHz(const std::uint32_t unit) const noexcept {
    if (unit >= unitCount || input_clock_hz_ == 0U) return 0U;
    const std::uint32_t global_divider =
        (registerValue(regMcr) & mcrCkPscMask) + 1U;
    const std::uint32_t unit_divider =
        (registerValue(unitBase(unit) + relTimCr) & crCkPscMask) + 1U;
    const std::uint64_t divider =
        static_cast<std::uint64_t>(global_divider) * unit_divider;
    return std::max<std::uint64_t>(1U, input_clock_hz_ / divider);
}

std::uint32_t HrtimPeripheral::unitPeriod(const std::uint32_t unit) const noexcept {
    if (unit >= unitCount) return 1U;
    return (registerValue(unitBase(unit) + relPer) & 0xffffU) + 1U;
}

std::uint32_t HrtimPeripheral::masterPeriod() const noexcept {
    return (registerValue(regMper) & 0xffffU) + 1U;
}

std::uint32_t HrtimPeripheral::unitLiveCounter(
    const std::uint32_t unit,
    const sim::SimTimeNs now
) const noexcept {
    if (unit >= unitCount) return 0U;
    const auto& runtime = unit_runtime_[unit].counter;
    const std::uint32_t period = unitPeriod(unit);
    const std::uint32_t base = runtime.epoch_value % period;
    if (!runtime.active) return base;
    const std::uint64_t tick_hz = unitTickHz(unit);
    if (tick_hz == 0U) return base;
    const auto ticks = ticksBetween(runtime.epoch_ns, now, tick_hz);
    return static_cast<std::uint32_t>((base + ticks % period) % period);
}

std::uint32_t HrtimPeripheral::masterLiveCounter(const sim::SimTimeNs now) const noexcept {
    const auto& runtime = master_runtime_.counter;
    const std::uint32_t period = masterPeriod();
    const std::uint32_t base = runtime.epoch_value % period;
    if (!runtime.active) return base;
    const std::uint64_t tick_hz = masterTickHz();
    if (tick_hz == 0U) return base;
    const auto ticks = ticksBetween(runtime.epoch_ns, now, tick_hz);
    return static_cast<std::uint32_t>((base + ticks % period) % period);
}

std::optional<sim::SimTimeNs> HrtimPeripheral::nextUnitEvent(
    const std::uint32_t unit
) const {
    if (unit >= unitCount) return std::nullopt;
    const auto& runtime = unit_runtime_[unit].counter;
    if (!runtime.active) return std::nullopt;
    const std::uint64_t tick_hz = unitTickHz(unit);
    if (tick_hz == 0U) return std::nullopt;

    const std::uint32_t period = unitPeriod(unit);
    const std::uint32_t base = runtime.epoch_value % period;
    std::uint32_t distance = period;
    const auto consider = [&](const std::uint32_t value) {
        if (value >= period) return;
        std::uint32_t candidate = (value + period - base) % period;
        if (candidate == 0U) candidate = period;
        distance = std::min(distance, candidate);
    };
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        consider(registerValue(unitBase(unit) + compareOffset(index)) & 0xffffU);
    }
    // The period event is generated when the counter reaches PER.
    consider((registerValue(unitBase(unit) + relPer) & 0xffffU));

    return saturatingAdd(
        runtime.epoch_ns,
        durationForTicks(distance, tick_hz)
    );
}

std::optional<sim::SimTimeNs> HrtimPeripheral::nextMasterEvent() const {
    const auto& runtime = master_runtime_.counter;
    if (!runtime.active) return std::nullopt;
    const std::uint64_t tick_hz = masterTickHz();
    if (tick_hz == 0U) return std::nullopt;

    const std::uint32_t period = masterPeriod();
    const std::uint32_t base = runtime.epoch_value % period;
    std::uint32_t distance = period;
    const auto consider = [&](const std::uint32_t value) {
        if (value >= period) return;
        std::uint32_t candidate = (value + period - base) % period;
        if (candidate == 0U) candidate = period;
        distance = std::min(distance, candidate);
    };
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        consider(registerValue(masterCompareOffset(index)) & 0xffffU);
    }
    consider(registerValue(regMper) & 0xffffU);

    return saturatingAdd(
        runtime.epoch_ns,
        durationForTicks(distance, tick_hz)
    );
}

std::optional<sim::SimTimeNs> HrtimPeripheral::nextPendingOutput() const {
    std::optional<sim::SimTimeNs> earliest;
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        for (std::uint32_t output = 0U; output < 2U; ++output) {
            const auto& runtime = unit_runtime_[unit].outputs[output];
            if (!runtime.pending) continue;
            if (!earliest || runtime.apply_ns < *earliest) earliest = runtime.apply_ns;
        }
    }
    return earliest;
}

std::optional<sim::SimTimeNs> HrtimPeripheral::nextDllEvent() const {
    if (!dll_calibrating_) return std::nullopt;
    return dll_ready_ns_;
}

std::uint32_t HrtimPeripheral::deadTimeTicks(
    const std::uint32_t unit,
    const std::uint32_t output
) const noexcept {
    if (unit >= unitCount || output > 1U) return 0U;
    const std::uint32_t dead_time = registerValue(unitBase(unit) + relDt);
    const std::uint32_t raw = output == 0U
        ? (dead_time & dtDtrMask)
        : ((dead_time >> dtDtfShift) & dtDtrMask);
    const std::uint32_t prescaler =
        ((dead_time >> dtPrescalerShift) & dtPrescalerMask) + 1U;
    return raw * prescaler;
}

sim::SimTimeNs HrtimPeripheral::deadTimeNs(
    const std::uint32_t unit,
    const std::uint32_t output
) const noexcept {
    return durationForTicks(deadTimeTicks(unit, output), unitTickHz(unit));
}

void HrtimPeripheral::captureUnit(
    const std::uint32_t unit,
    const sim::SimTimeNs now
) noexcept {
    if (unit >= unitCount) return;
    auto& runtime = unit_runtime_[unit].counter;
    const std::uint32_t value = unitLiveCounter(unit, now);
    runtime.epoch_value = value;
    runtime.epoch_ns = now;
    setRegister(unitBase(unit) + relCnt, value);
}

void HrtimPeripheral::captureMaster(const sim::SimTimeNs now) noexcept {
    auto& runtime = master_runtime_.counter;
    const std::uint32_t value = masterLiveCounter(now);
    runtime.epoch_value = value;
    runtime.epoch_ns = now;
    setRegister(regMcnt, value);
}

void HrtimPeripheral::captureAll(const sim::SimTimeNs now) noexcept {
    captureMaster(now);
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) captureUnit(unit, now);
}

void HrtimPeripheral::rephaseAll(const sim::SimTimeNs now) noexcept {
    master_runtime_.counter.epoch_ns = now;
    for (auto& unit : unit_runtime_) unit.counter.epoch_ns = now;
}

void HrtimPeripheral::applyMasterControl(
    const std::uint32_t previous,
    const std::uint32_t value
) {
    const auto applyEnable = [&](const std::uint32_t bit, CounterRuntime& counter,
                                 bool& stopped) {
        const bool was_enabled = (previous & bit) != 0U;
        const bool enabled = (value & bit) != 0U;
        if (!was_enabled && enabled) {
            stopped = false;
            counter.active = true;
        } else if (was_enabled && !enabled) {
            counter.active = false;
        }
    };
    applyEnable(mcrMcen, master_runtime_.counter, master_runtime_.single_shot_stopped);
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        applyEnable(
            mcrMcen << (unit + 1U),
            unit_runtime_[unit].counter,
            unit_runtime_[unit].single_shot_stopped
        );
    }
}

void HrtimPeripheral::applyUnitControl(
    const std::uint32_t unit,
    const std::uint32_t previous,
    const std::uint32_t value
) {
    static_cast<void>(previous);
    static_cast<void>(value);
    if (unit >= unitCount) return;
    // A CR prescaler change was already handled by capture/rephase in
    // storeRegister. Keep the helper explicit for future control fields.
}

void HrtimPeripheral::applyCommonControl1(
    const std::uint32_t previous,
    const std::uint32_t value
) {
    static_cast<void>(previous);
    static_cast<void>(value);
}

void HrtimPeripheral::processMasterAt(const sim::SimTimeNs time_ns) {
    auto& runtime = master_runtime_.counter;
    const std::uint32_t value = masterLiveCounter(time_ns);
    const std::uint32_t period_value = registerValue(regMper) & 0xffffU;
    runtime.epoch_value = value;
    runtime.epoch_ns = time_ns;

    for (std::uint32_t index = 0U; index < 4U; ++index) {
        const std::uint32_t compare =
            registerValue(masterCompareOffset(index)) & 0xffffU;
        if (compare != value) continue;
        setMasterIsrBit(misrMcmp1 << index);
        recordEvent(
            HrtimEventRecord::Kind::master_compare, 0U, index, time_ns
        );
        EventRef event;
        switch (index) {
        case 0U: event.kind = EventKind::master_compare1; break;
        case 1U: event.kind = EventKind::master_compare2; break;
        case 2U: event.kind = EventKind::master_compare3; break;
        default: event.kind = EventKind::master_compare4; break;
        }
        for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
            applyCrossbar(unit, event, time_ns);
        }
        emitAdcTriggers(event, time_ns);
    }

    if (value != period_value) return;

    recordEvent(HrtimEventRecord::Kind::master_period, 0U, 0U, time_ns);
    if ((registerValue(regCr1) & 1U) == 0U) setMasterIsrBit(misrMupd);

    const bool preload = (registerValue(regMcr) & mcrPren) != 0U;
    if (preload) {
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            setRegister(
                masterCompareOffset(index),
                master_runtime_.compare_shadow[index] & 0xffffU
            );
        }
        setRegister(regMrep, master_runtime_.repetition_shadow & 0xffffU);
    }
    const std::uint32_t repetition = registerValue(regMrep) & 0xffffU;
    if (master_runtime_.repetition < repetition) {
        ++master_runtime_.repetition;
    } else {
        master_runtime_.repetition = 0U;
        setMasterIsrBit(misrMrep);
    }

    EventRef event;
    event.kind = EventKind::master_period;
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        applyCrossbar(unit, event, time_ns);
    }
    emitAdcTriggers(event, time_ns);

    if ((registerValue(regMcr) & mcrCont) == 0U) {
        runtime.active = false;
        runtime.epoch_value = 0U;
        master_runtime_.single_shot_stopped = true;
        setRegister(regMcnt, 0U);
    }
}

void HrtimPeripheral::processUnitAt(
    const std::uint32_t unit,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount) return;
    auto& runtime = unit_runtime_[unit].counter;
    const std::uint32_t value = unitLiveCounter(unit, time_ns);
    const std::uint32_t period_value =
        registerValue(unitBase(unit) + relPer) & 0xffffU;
    runtime.epoch_value = value;
    runtime.epoch_ns = time_ns;

    for (std::uint32_t index = 0U; index < 4U; ++index) {
        const std::uint32_t compare =
            registerValue(unitBase(unit) + compareOffset(index)) & 0xffffU;
        if (compare != value) continue;
        setUnitIsrBit(unit, isrCmp1 << index);
        recordEvent(HrtimEventRecord::Kind::compare, unit, index, time_ns);
        EventRef event;
        event.unit = static_cast<std::uint8_t>(unit);
        switch (index) {
        case 0U: event.kind = EventKind::compare1; break;
        case 1U: event.kind = EventKind::compare2; break;
        case 2U: event.kind = EventKind::compare3; break;
        default: event.kind = EventKind::compare4; break;
        }
        applyCrossbar(unit, event, time_ns);
        emitAdcTriggers(event, time_ns);
    }

    if (value == period_value) {
        recordEvent(HrtimEventRecord::Kind::period, unit, 0U, time_ns);
        EventRef event;
        event.kind = EventKind::period;
        event.unit = static_cast<std::uint8_t>(unit);
        applyCrossbar(unit, event, time_ns);
        emitAdcTriggers(event, time_ns);
        finishUnitPeriod(unit, time_ns);
    }
}

void HrtimPeripheral::finishUnitPeriod(
    const std::uint32_t unit,
    const sim::SimTimeNs time_ns
) {
    auto& runtime = unit_runtime_[unit];
    const std::uint32_t cr = registerValue(unitBase(unit) + relTimCr);
    const bool update_disabled =
        (registerValue(regCr1) & (1U << (unit + 1U))) != 0U;
    if (!update_disabled) {
        setUnitIsrBit(unit, isrUpd);
        recordEvent(HrtimEventRecord::Kind::update, unit, 0U, time_ns);
    }

    const std::uint32_t repetition = registerValue(unitBase(unit) + relRep) & 0xffffU;
    if (runtime.repetition < repetition) {
        ++runtime.repetition;
    } else {
        runtime.repetition = 0U;
        setUnitIsrBit(unit, isrRep);
        recordEvent(HrtimEventRecord::Kind::repetition, unit, 0U, time_ns);
    }
    loadUnitPreloads(unit);

    if ((cr & crCont) == 0U) {
        runtime.counter.active = false;
        runtime.counter.epoch_value = 0U;
        runtime.single_shot_stopped = true;
        setRegister(unitBase(unit) + relCnt, 0U);
    }
}

void HrtimPeripheral::loadUnitPreloads(const std::uint32_t unit) {
    const std::uint32_t base = unitBase(unit);
    auto& runtime = unit_runtime_[unit];
    const bool preload = (registerValue(base + relTimCr) & crPren) != 0U;
    if (preload) {
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            setRegister(
                base + compareOffset(index),
                runtime.compare_shadow[index] & 0xffffU
            );
        }
        setRegister(base + relRep, runtime.repetition_shadow & 0xffffU);
    } else {
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            runtime.compare_shadow[index] =
                registerValue(base + compareOffset(index)) & 0xffffU;
        }
        runtime.repetition_shadow = registerValue(base + relRep) & 0xffffU;
    }
}

void HrtimPeripheral::applyCrossbar(
    const std::uint32_t unit,
    const EventRef& event,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount) return;
    std::uint32_t source = 0U;
    switch (event.kind) {
    case EventKind::master_compare1: source = setMasterCmp1; break;
    case EventKind::master_compare2: source = setMasterCmp2; break;
    case EventKind::master_compare3: source = setMasterCmp3; break;
    case EventKind::master_compare4: source = setMasterCmp4; break;
    case EventKind::master_period: source = setMasterPeriod; break;
    case EventKind::compare1: source = setCmp1; break;
    case EventKind::compare2: source = setCmp2; break;
    case EventKind::compare3: source = setCmp3; break;
    case EventKind::compare4: source = setCmp4; break;
    case EventKind::period: source = setPeriod; break;
    case EventKind::external1: source = setExternal1; break;
    case EventKind::external2: source = setExternal1 << 1U; break;
    case EventKind::external3: source = setExternal1 << 2U; break;
    case EventKind::external4: source = setExternal1 << 3U; break;
    case EventKind::external5: source = setExternal1 << 4U; break;
    case EventKind::external6: source = setExternal1 << 5U; break;
    case EventKind::external7: source = setExternal1 << 6U; break;
    case EventKind::external8: source = setExternal1 << 7U; break;
    case EventKind::external9: source = setExternal1 << 8U; break;
    case EventKind::external10: source = setExternal1 << 9U; break;
    case EventKind::reset: return;
    default: return;
    }

    const std::uint32_t base = unitBase(unit);
    const std::uint32_t set1 = registerValue(base + relSet1);
    const std::uint32_t rst1 = registerValue(base + relRst1);
    const std::uint32_t set2 = registerValue(base + relSet2);
    const std::uint32_t rst2 = registerValue(base + relRst2);

    if ((set1 & source) != 0U) {
        setUnitIsrBit(unit, isrSet1);
        applyOutputEvent(unit, 0U, true, time_ns);
    }
    if ((rst1 & source) != 0U) {
        setUnitIsrBit(unit, isrRst1);
        applyOutputEvent(unit, 0U, false, time_ns);
    }
    if ((set2 & source) != 0U) {
        setUnitIsrBit(unit, isrSet2);
        applyOutputEvent(unit, 1U, true, time_ns);
    }
    if ((rst2 & source) != 0U) {
        setUnitIsrBit(unit, isrRst2);
        applyOutputEvent(unit, 1U, false, time_ns);
    }
}

void HrtimPeripheral::emitAdcTriggers(
    const EventRef& event,
    const sim::SimTimeNs time_ns
) {
    using Kind = EventKind;
    static constexpr EventRef adc13[32] = {
        {Kind::master_compare1, 0U}, {Kind::master_compare2, 0U},
        {Kind::master_compare3, 0U}, {Kind::master_compare4, 0U},
        {Kind::master_period, 0U}, {Kind::external1, 0U},
        {Kind::external2, 0U}, {Kind::external3, 0U},
        {Kind::external4, 0U}, {Kind::external5, 0U},
        {Kind::compare2, 5U}, {Kind::compare3, 0U},
        {Kind::compare4, 0U}, {Kind::period, 0U},
        {Kind::reset, 0U}, {Kind::compare3, 5U},
        {Kind::compare3, 1U}, {Kind::compare4, 1U},
        {Kind::period, 1U}, {Kind::reset, 1U},
        {Kind::compare4, 5U}, {Kind::compare3, 2U},
        {Kind::compare4, 2U}, {Kind::period, 2U},
        {Kind::period, 5U}, {Kind::compare3, 3U},
        {Kind::compare4, 3U}, {Kind::period, 3U},
        {Kind::reset, 5U}, {Kind::compare3, 4U},
        {Kind::compare4, 4U}, {Kind::period, 4U},
    };
    static constexpr EventRef adc24[32] = {
        {Kind::master_compare1, 0U}, {Kind::master_compare2, 0U},
        {Kind::master_compare3, 0U}, {Kind::master_compare4, 0U},
        {Kind::master_period, 0U}, {Kind::external6, 0U},
        {Kind::external7, 0U}, {Kind::external8, 0U},
        {Kind::external9, 0U}, {Kind::external10, 0U},
        {Kind::compare2, 0U}, {Kind::compare2, 5U},
        {Kind::compare4, 0U}, {Kind::period, 0U},
        {Kind::compare2, 1U}, {Kind::compare3, 5U},
        {Kind::compare4, 1U}, {Kind::period, 1U},
        {Kind::compare2, 2U}, {Kind::compare4, 5U},
        {Kind::compare4, 2U}, {Kind::period, 2U},
        {Kind::reset, 2U}, {Kind::compare2, 3U},
        {Kind::period, 5U}, {Kind::compare4, 3U},
        {Kind::period, 3U}, {Kind::reset, 3U},
        {Kind::compare2, 4U}, {Kind::compare3, 4U},
        {Kind::compare4, 4U}, {Kind::reset, 4U},
    };

    const auto unitKind = [](const Kind kind) {
        return kind == Kind::compare1 || kind == Kind::compare2
            || kind == Kind::compare3 || kind == Kind::compare4
            || kind == Kind::period || kind == Kind::reset;
    };

    for (std::uint32_t adc = 0U; adc < 4U; ++adc) {
        const std::uint32_t register_offset = regAdc1 + adc * 4U;
        const std::uint32_t selection = registerValue(register_offset);
        if (selection == 0U) continue;
        const EventRef* mapping = (adc % 2U == 0U) ? adc13 : adc24;
        for (std::uint32_t bit = 0U; bit < 32U; ++bit) {
            if ((selection & (1U << bit)) == 0U) continue;
            const EventRef& source = mapping[bit];
            if (source.kind != event.kind) continue;
            if (unitKind(source.kind) && source.unit != event.unit) continue;
            recordEvent(
                HrtimEventRecord::Kind::adc_trigger,
                0U,
                adc + 1U,
                time_ns
            );
            if (adc_trigger_callback_) {
                adc_trigger_callback_(adc + 1U, time_ns);
            }
            break;
        }
    }
}

void HrtimPeripheral::applyOutputEvent(
    const std::uint32_t unit,
    const std::uint32_t output,
    const bool set,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount || output > 1U) return;
    auto& runtime = unit_runtime_[unit].outputs[output];
    if (set) {
        if (runtime.active || runtime.pending) return;
        const bool dead_time_enabled =
            (registerValue(unitBase(unit) + relOut) & outDten) != 0U;
        const sim::SimTimeNs delay = dead_time_enabled
            ? deadTimeNs(unit, output)
            : 0U;
        if (delay == 0U) {
            runtime.active = true;
            runtime.pending = false;
            recordEvent(
                HrtimEventRecord::Kind::output_set, unit, output, time_ns
            );
            emitOutputPin(unit, output, time_ns);
        } else {
            runtime.pending = true;
            runtime.apply_ns = saturatingAdd(time_ns, delay);
        }
        return;
    }

    const bool changed = runtime.active || runtime.pending;
    runtime.pending = false;
    runtime.active = false;
    if (changed) {
        recordEvent(
            HrtimEventRecord::Kind::output_reset, unit, output, time_ns
        );
        emitOutputPin(unit, output, time_ns);
    }
}

void HrtimPeripheral::processDueOutputs(const sim::SimTimeNs time_ns) {
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        for (std::uint32_t output = 0U; output < 2U; ++output) {
            auto& runtime = unit_runtime_[unit].outputs[output];
            if (!runtime.pending || runtime.apply_ns > time_ns) continue;
            runtime.pending = false;
            runtime.active = true;
            recordEvent(
                HrtimEventRecord::Kind::output_set, unit, output, time_ns
            );
            emitOutputPin(unit, output, time_ns);
        }
    }
}

void HrtimPeripheral::emitOutputPin(
    const std::uint32_t unit,
    const std::uint32_t output,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount || output > 1U) return;
    auto& runtime = unit_runtime_[unit].outputs[output];
    const bool high = pinLevel(unit, output);
    if (high == runtime.last_high) return;
    runtime.last_high = high;
    if (output_callback_) output_callback_(unit, output, high, time_ns);
}

void HrtimPeripheral::applyFaultAll(
    const std::uint32_t fault,
    const sim::SimTimeNs time_ns
) {
    if (fault == 0U || fault > 6U) return;
    const std::uint32_t bit = 1U << (fault - 1U);
    setCommonIsrBit(bit);
    recordEvent(HrtimEventRecord::Kind::fault, 0U, fault, time_ns);

    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        if ((registerValue(unitBase(unit) + relFlt) & bit) == 0U) continue;
        for (std::uint32_t output = 0U; output < 2U; ++output) {
            auto& runtime = unit_runtime_[unit].outputs[output];
            const bool changed = runtime.active || runtime.pending;
            runtime.pending = false;
            runtime.active = false;
            if (changed) {
                recordEvent(
                    HrtimEventRecord::Kind::output_reset, unit, output, time_ns
                );
                emitOutputPin(unit, output, time_ns);
            }
        }
    }
}

void HrtimPeripheral::completeDllCalibration(const sim::SimTimeNs time_ns) {
    if (!dll_calibrating_) return;
    dll_calibrating_ = false;
    dll_flags_ |= commonDllReady;
    setCommonIsrBit(commonDllReady);
    recordEvent(HrtimEventRecord::Kind::dll_ready, 0U, 0U, time_ns);
}

void HrtimPeripheral::injectFault(
    const std::uint32_t index,
    const bool asserted
) {
    if (index == 0U || index > 6U) return;
    const std::uint32_t mask = 1U << (index - 1U);
    const bool was_asserted = (fault_inputs_ & mask) != 0U;
    if (asserted == was_asserted) return;
    if (!asserted) {
        fault_inputs_ &= ~mask;
        return;
    }

    fault_inputs_ |= mask;
    const std::uint32_t fltinr1 = registerValue(regFltinr1);
    const std::uint32_t fltinr2 = registerValue(regFltinr2);
    bool enabled = false;
    if (index <= 4U) {
        enabled = (fltinr1 & (1U << ((index - 1U) * 8U))) != 0U;
    } else {
        enabled = (fltinr2 & (1U << ((index - 5U) * 8U))) != 0U;
    }
    if (!enabled) return;

    applyFaultAll(index, currentTime());
    updateInterruptLevels();
    reschedule();
}

void HrtimPeripheral::injectExternalEvent(
    const std::uint32_t index,
    const bool asserted
) {
    if (index == 0U || index > 10U) return;
    const std::uint32_t mask = 1U << (index - 1U);
    const bool was_asserted = (external_inputs_ & mask) != 0U;
    if (asserted == was_asserted) return;
    if (!asserted) {
        external_inputs_ &= ~mask;
        return;
    }
    external_inputs_ |= mask;

    EventRef event;
    event.kind = static_cast<EventKind>(
        static_cast<std::uint8_t>(EventKind::external1) + (index - 1U)
    );
    event.unit = 0U;
    recordEvent(
        HrtimEventRecord::Kind::external_event, 0U, index, currentTime()
    );
    const sim::SimTimeNs now = currentTime();
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        applyCrossbar(unit, event, now);
        const std::uint32_t cpt1cr = registerValue(unitBase(unit) + relCpt1cr);
        const std::uint32_t cpt2cr = registerValue(unitBase(unit) + relCpt2cr);
        const std::uint32_t capture_bit = 1U << (index + 1U);
        if ((cpt1cr & capture_bit) != 0U) {
            setRegister(unitBase(unit) + relCpt1, unitLiveCounter(unit, now));
            setUnitIsrBit(unit, isrCpt1);
        }
        if ((cpt2cr & capture_bit) != 0U) {
            setRegister(unitBase(unit) + relCpt2, unitLiveCounter(unit, now));
            setUnitIsrBit(unit, isrCpt2);
        }
    }
    emitAdcTriggers(event, now);
    updateInterruptLevels();
    reschedule();
}

void HrtimPeripheral::recordEvent(
    const HrtimEventRecord::Kind kind,
    const std::uint32_t unit,
    const std::uint32_t index,
    const sim::SimTimeNs time_ns
) {
    if (!retain_event_history_) return;
    event_history_.push_back(HrtimEventRecord{
        time_ns,
        kind,
        static_cast<std::uint8_t>(unit),
        static_cast<std::uint8_t>(index),
    });
    if (traceEnabled()) {
        traceEvent("hrtim_event", {
            {"kind", std::to_string(static_cast<unsigned>(kind))},
            {"unit", std::to_string(unit)},
            {"index", std::to_string(index)},
        });
    }
}

void HrtimPeripheral::setUnitIsrBit(
    const std::uint32_t unit,
    const std::uint32_t bit
) {
    if (unit >= unitCount) return;
    setRegister(unitBase(unit) + relTimIsr,
                registerValue(unitBase(unit) + relTimIsr) | bit);
}

void HrtimPeripheral::setMasterIsrBit(const std::uint32_t bit) {
    setRegister(regMisr, registerValue(regMisr) | bit);
}

void HrtimPeripheral::setCommonIsrBit(const std::uint32_t bit) {
    setRegister(regIsr, registerValue(regIsr) | bit);
}

void HrtimPeripheral::clearUnitFlags(
    const std::uint32_t unit,
    const std::uint32_t mask
) {
    if (unit >= unitCount) return;
    setRegister(unitBase(unit) + relTimIsr,
                registerValue(unitBase(unit) + relTimIsr) & ~mask);
}

void HrtimPeripheral::clearMasterFlags(const std::uint32_t mask) {
    setRegister(regMisr, registerValue(regMisr) & ~mask);
}

void HrtimPeripheral::clearCommonFlags(const std::uint32_t mask) {
    setRegister(regIsr, registerValue(regIsr) & ~mask);
}

void HrtimPeripheral::updateInterruptLevels() {
    const std::uint32_t master_flags = registerValue(regMisr) & misrFlagMask;
    const std::uint32_t master_enables = registerValue(regMdie) & misrFlagMask;
    setInterruptLevel(masterIrqLine, (master_flags & master_enables) != 0U);

    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        const std::uint32_t flags =
            registerValue(unitBase(unit) + relTimIsr) & isrFlagMask;
        const std::uint32_t enables =
            registerValue(unitBase(unit) + relTimDier) & isrFlagMask;
        setInterruptLevel(
            firstUnitIrqLine + unit,
            (flags & enables) != 0U
        );
    }

    const std::uint32_t common_flags = registerValue(regIsr);
    const std::uint32_t common_enables = registerValue(regIer);
    setInterruptLevel(
        faultIrqLine,
        (common_flags & common_enables & (commonFaultMask | commonDllReady)) != 0U
    );
}

void HrtimPeripheral::reschedule() {
    std::optional<sim::SimTimeNs> earliest = nextPendingOutput();
    const auto consider = [&](const std::optional<sim::SimTimeNs>& candidate) {
        if (candidate && (!earliest || *candidate < *earliest)) earliest = candidate;
    };
    consider(nextMasterEvent());
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        consider(nextUnitEvent(unit));
    }
    consider(nextDllEvent());

    if (earliest) {
        scheduleAt(*earliest, [](Clock) {});
    } else {
        cancelScheduled();
    }
}

void HrtimPeripheral::runDue(const Clock now) {
    while (true) {
        const auto pending = nextPendingOutput();
        const auto master = nextMasterEvent();
        const auto dll = nextDllEvent();
        std::array<std::optional<sim::SimTimeNs>, unitCount> units{};
        std::optional<sim::SimTimeNs> earliest = pending;
        const auto consider = [&](const std::optional<sim::SimTimeNs>& candidate) {
            if (candidate && (!earliest || *candidate < *earliest)) earliest = candidate;
        };
        consider(master);
        consider(dll);
        for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
            units[unit] = nextUnitEvent(unit);
            consider(units[unit]);
        }
        if (!earliest || *earliest > now) break;

        const sim::SimTimeNs time_ns = *earliest;
        processDueOutputs(time_ns);
        if (master && *master == time_ns) processMasterAt(time_ns);
        for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
            if (units[unit] && *units[unit] == time_ns) {
                processUnitAt(unit, time_ns);
            }
        }
        if (dll && *dll == time_ns) completeDllCalibration(time_ns);
    }
    updateInterruptLevels();
    reschedule();
}

std::uint32_t HrtimPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    const sim::SimTimeNs now = currentTime();

    if (word_offset == regMcnt) {
        const std::uint32_t value = masterLiveCounter(now);
        setRegister(regMcnt, value);
        return value;
    }
    if (word_offset >= firstUnitBase && word_offset < commonBase) {
        const std::uint32_t unit = (word_offset - firstUnitBase) / unitStride;
        const std::uint32_t relative = (word_offset - firstUnitBase) % unitStride;
        if (unit < unitCount && relative == relCnt) {
            const std::uint32_t value = unitLiveCounter(unit, now);
            setRegister(word_offset, value);
            return value;
        }
        if (unit < unitCount && relative == relTimIsr) {
            const auto& runtime = unit_runtime_[unit];
            std::uint32_t value = registerValue(word_offset);
            if (runtime.outputs[0].active) value |= 1U << 18U;
            if (runtime.outputs[1].active) value |= 1U << 19U;
            return value;
        }
        if (unit < unitCount && relative == relCmp1c) {
            return registerValue(unitBase(unit) + relCmp1) & 0xffffU;
        }
    }
    return registerValue(word_offset);
}

void HrtimPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    const sim::SimTimeNs now = currentTime();

    // Master block.
    if (word_offset == regMcr) {
        // Capture under the old prescaler and enable mask, then install the
        // requested control word and rephase at the current counter position.
        setRegister(regMcr, previous);
        captureAll(now);
        setRegister(regMcr, value);
        applyMasterControl(previous, value);
        rephaseAll(now);
        updateInterruptLevels();
        reschedule();
        return;
    }
    if (word_offset == regMisr) {
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset == regMicr) {
        clearMasterFlags(value & write_mask & misrFlagMask);
        setRegister(word_offset, 0U);
        updateInterruptLevels();
        return;
    }
    if (word_offset == regMdie) {
        updateInterruptLevels();
        return;
    }
    if (word_offset == regMcnt) {
        const std::uint32_t counter_value = value & 0xffffU;
        auto& runtime = master_runtime_.counter;
        runtime.epoch_value = counter_value % masterPeriod();
        runtime.epoch_ns = now;
        setRegister(word_offset, runtime.epoch_value);
        reschedule();
        return;
    }
    if (word_offset == regMper) {
        setRegister(word_offset, previous);
        captureMaster(now);
        setRegister(word_offset, value & 0xffffU);
        const auto& runtime = master_runtime_.counter;
        master_runtime_.counter.epoch_value = runtime.epoch_value % masterPeriod();
        master_runtime_.counter.epoch_ns = now;
        reschedule();
        return;
    }
    if (word_offset == regMrep) {
        const bool preload = (registerValue(regMcr) & mcrPren) != 0U;
        if (preload) {
            master_runtime_.repetition_shadow = value & 0xffffU;
            setRegister(word_offset, previous & 0xffffU);
        } else {
            master_runtime_.repetition_shadow = value & 0xffffU;
            setRegister(word_offset, value & 0xffffU);
        }
        return;
    }
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        if (word_offset != masterCompareOffset(index)) continue;
        const bool preload = (registerValue(regMcr) & mcrPren) != 0U;
        master_runtime_.compare_shadow[index] = value & 0xffffU;
        if (preload) setRegister(word_offset, previous & 0xffffU);
        else setRegister(word_offset, value & 0xffffU);
        reschedule();
        return;
    }

    // Timing unit block.
    if (word_offset >= firstUnitBase && word_offset < commonBase) {
        const std::uint32_t unit = (word_offset - firstUnitBase) / unitStride;
        const std::uint32_t relative = (word_offset - firstUnitBase) % unitStride;
        if (unit >= unitCount) {
            setRegister(word_offset, previous);
            return;
        }
        const std::uint32_t base = unitBase(unit);
        if (relative == relTimCr) {
            setRegister(word_offset, previous);
            captureUnit(unit, now);
            setRegister(word_offset, value);
            applyUnitControl(unit, previous, value);
            rephaseAll(now);
            reschedule();
            return;
        }
        if (relative == relTimIsr) {
            setRegister(word_offset, previous);
            return;
        }
        if (relative == relTimIcr) {
            clearUnitFlags(unit, value & write_mask & isrFlagMask);
            setRegister(word_offset, 0U);
            updateInterruptLevels();
            return;
        }
        if (relative == relTimDier) {
            updateInterruptLevels();
            return;
        }
        if (relative == relCnt) {
            const std::uint32_t counter_value = value & 0xffffU;
            auto& runtime = unit_runtime_[unit].counter;
            runtime.epoch_value = counter_value % unitPeriod(unit);
            runtime.epoch_ns = now;
            setRegister(word_offset, runtime.epoch_value);
            reschedule();
            return;
        }
        if (relative == relPer) {
            setRegister(word_offset, previous);
            captureUnit(unit, now);
            setRegister(word_offset, value & 0xffffU);
            auto& runtime = unit_runtime_[unit].counter;
            runtime.epoch_value = runtime.epoch_value % unitPeriod(unit);
            runtime.epoch_ns = now;
            reschedule();
            return;
        }
        if (relative == relRep) {
            const bool preload =
                (registerValue(base + relTimCr) & crPren) != 0U;
            unit_runtime_[unit].repetition_shadow = value & 0xffffU;
            if (preload) setRegister(word_offset, previous & 0xffffU);
            else setRegister(word_offset, value & 0xffffU);
            return;
        }
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            if (relative != compareOffset(index)) continue;
            const bool preload =
                (registerValue(base + relTimCr) & crPren) != 0U;
            unit_runtime_[unit].compare_shadow[index] = value & 0xffffU;
            if (preload) setRegister(word_offset, previous & 0xffffU);
            else setRegister(word_offset, value & 0xffffU);
            reschedule();
            return;
        }
        if (relative == relCmp1c) {
            const bool preload =
                (registerValue(base + relTimCr) & crPren) != 0U;
            unit_runtime_[unit].compare_shadow[0] = value & 0xffffU;
            if (preload) {
                setRegister(word_offset, previous & 0xffffU);
            } else {
                setRegister(base + relCmp1, value & 0xffffU);
                setRegister(word_offset, value & 0xffffU);
            }
            reschedule();
            return;
        }
        if (relative == relCpt1 || relative == relCpt2) {
            setRegister(word_offset, previous & 0xffffU);
            return;
        }
        if (relative == relSet1 || relative == relRst1
            || relative == relSet2 || relative == relRst2) {
            const bool is_set = relative == relSet1 || relative == relSet2;
            const std::uint32_t output =
                (relative == relSet1 || relative == relRst1) ? 0U : 1U;
            setRegister(word_offset, value & ~setSoftware);
            if (((value & write_mask) & setSoftware) != 0U) {
                if (is_set) {
                    setUnitIsrBit(unit, output == 0U ? isrSet1 : isrSet2);
                    applyOutputEvent(unit, output, true, now);
                } else {
                    setUnitIsrBit(unit, output == 0U ? isrRst1 : isrRst2);
                    applyOutputEvent(unit, output, false, now);
                }
            }
            reschedule();
            return;
        }
        if (relative == relCpt1cr || relative == relCpt2cr) {
            setRegister(word_offset, value & ~1U);
            if (((value & write_mask) & 1U) != 0U) {
                const std::uint32_t capture_offset =
                    relative == relCpt1cr ? relCpt1 : relCpt2;
                setRegister(base + capture_offset, unitLiveCounter(unit, now));
                setUnitIsrBit(unit, relative == relCpt1cr ? isrCpt1 : isrCpt2);
                updateInterruptLevels();
            }
            return;
        }
        if (relative == relOut) {
            setRegister(word_offset, value);
            emitOutputPin(unit, 0U, now);
            emitOutputPin(unit, 1U, now);
            return;
        }
        if (relative == relTimCr2 || relative == relEef1
            || relative == relEef2 || relative == relEef3
            || relative == relFlt || relative == relDt) {
            setRegister(word_offset, value);
            if (relative == relDt) reschedule();
            return;
        }
        return;
    }

    // Common block.
    if (word_offset == regCr1) {
        applyCommonControl1(previous, value);
        return;
    }
    if (word_offset == regCr2) {
        const std::uint32_t written = value & write_mask;
        if ((written & cr2UpdateMask) != 0U) {
            if ((written & (1U << 0U)) != 0U) {
                master_runtime_.repetition = 0U;
                setMasterIsrBit(misrMupd);
                if ((registerValue(regMcr) & mcrPren) != 0U) {
                    setRegister(regMrep, master_runtime_.repetition_shadow & 0xffffU);
                }
            }
            for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
                if ((written & (1U << (unit + 1U))) == 0U) continue;
                unit_runtime_[unit].repetition = 0U;
                setUnitIsrBit(unit, isrUpd);
                loadUnitPreloads(unit);
            }
            updateInterruptLevels();
            reschedule();
        }
        for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
            const std::uint32_t reset_bit = cr2ResetBase << (unit + 1U);
            if ((written & reset_bit) == 0U) continue;
            auto& runtime = unit_runtime_[unit].counter;
            runtime.epoch_value = 0U;
            runtime.epoch_ns = now;
            runtime.active = (registerValue(regMcr) & (mcrMcen << (unit + 1U))) != 0U;
            unit_runtime_[unit].single_shot_stopped = false;
            setRegister(unitBase(unit) + relCnt, 0U);
            EventRef event;
            event.kind = EventKind::reset;
            event.unit = static_cast<std::uint8_t>(unit);
            emitAdcTriggers(event, now);
        }
        if ((written & (1U << 8U)) != 0U) {
            master_runtime_.counter.epoch_value = 0U;
            master_runtime_.counter.epoch_ns = now;
            master_runtime_.counter.active =
                (registerValue(regMcr) & mcrMcen) != 0U;
            master_runtime_.single_shot_stopped = false;
            setRegister(regMcnt, 0U);
        }
        setRegister(word_offset, 0U);
        reschedule();
        return;
    }
    if (word_offset == regIsr) {
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset == regIcr) {
        clearCommonFlags(value & write_mask & (commonFaultMask | commonDllReady));
        setRegister(word_offset, 0U);
        updateInterruptLevels();
        return;
    }
    if (word_offset == regIer) {
        updateInterruptLevels();
        return;
    }
    if (word_offset == regOenr) {
        const std::uint32_t enabled = previous | (value & write_mask);
        setRegister(word_offset, enabled);
        setRegister(regOdsr, registerValue(regOdsr) & ~enabled);
        for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
            emitOutputPin(unit, 0U, now);
            emitOutputPin(unit, 1U, now);
        }
        return;
    }
    if (word_offset == regOdisr) {
        const std::uint32_t disabled = value & write_mask;
        setRegister(regOenr, registerValue(regOenr) & ~disabled);
        setRegister(regOdsr, registerValue(regOdsr) | disabled);
        setRegister(word_offset, 0U);
        for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
            emitOutputPin(unit, 0U, now);
            emitOutputPin(unit, 1U, now);
        }
        return;
    }
    if (word_offset == regOdsr) {
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset == regBmcr) {
        const bool was_active = (previous & bmcrBme) != 0U;
        const bool active = (value & bmcrBme) != 0U;
        setRegister(word_offset, value);
        if (!was_active && active) {
            burst_active_ = true;
            for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
                for (std::uint32_t index = 0U; index < 4U; ++index) {
                    burst_latched_[unit][index] =
                        registerValue(unitBase(unit) + compareOffset(index)) & 0xffffU;
                }
            }
            setRegister(word_offset, value | bmcrBmstat);
        } else if (was_active && !active) {
            burst_active_ = false;
            for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
                for (std::uint32_t index = 0U; index < 4U; ++index) {
                    setRegister(
                        unitBase(unit) + compareOffset(index),
                        unit_runtime_[unit].compare_shadow[index] & 0xffffU
                    );
                }
            }
            setRegister(word_offset, value & ~bmcrBmstat);
            reschedule();
        }
        return;
    }
    if (word_offset == regBmtrgr) {
        setRegister(word_offset, 0U);
        return;
    }
    if (word_offset == regDllcr) {
        const sim::SimTimeNs delay = dll_calibration_delay_ns_;
        setRegister(word_offset, value & ~dllcrCal);
        if (((value & write_mask) & dllcrCal) != 0U) {
            clearCommonFlags(commonDllReady);
            dll_calibrating_ = true;
            dll_ready_ns_ = saturatingAdd(now, delay);
            if (delay == 0U) {
                completeDllCalibration(now);
            } else {
                reschedule();
            }
            updateInterruptLevels();
        }
        return;
    }
    if (word_offset == regBmcmpr || word_offset == regBmper
        || word_offset == regEecr1 || word_offset == regEecr2
        || word_offset == regEecr3
        || (word_offset >= regAdc1 && word_offset <= regAdc4)
        || word_offset == regAdcer || word_offset == regAdcur
        || word_offset == regAdcps1 || word_offset == regAdcps2
        || word_offset == regFltinr1 || word_offset == regFltinr2
        || word_offset == regFltinr3 || word_offset == regFltinr4) {
        setRegister(word_offset, value);
        return;
    }
    // Reserved common words retain their reset value.
    setRegister(word_offset, previous);
}

void HrtimPeripheral::onReset() {
    ScheduledPeripheral::onReset();
    const sim::SimTimeNs now = currentTime();
    master_runtime_ = MasterRuntime{};
    master_runtime_.counter.epoch_ns = now;
    master_runtime_.counter.epoch_value = registerValue(regMcnt) & 0xffffU;
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        master_runtime_.compare_shadow[index] =
            registerValue(masterCompareOffset(index)) & 0xffffU;
    }
    master_runtime_.repetition_shadow = registerValue(regMrep) & 0xffffU;

    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        auto& runtime = unit_runtime_[unit];
        runtime = UnitRuntime{};
        runtime.counter.epoch_ns = now;
        runtime.counter.epoch_value =
            registerValue(unitBase(unit) + relCnt) & 0xffffU;
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            runtime.compare_shadow[index] =
                registerValue(unitBase(unit) + compareOffset(index)) & 0xffffU;
            burst_latched_[unit][index] = runtime.compare_shadow[index];
        }
        runtime.repetition_shadow =
            registerValue(unitBase(unit) + relRep) & 0xffffU;
    }
    burst_active_ = false;
    fault_inputs_ = 0U;
    external_inputs_ = 0U;
    dll_flags_ = 0U;
    dll_calibrating_ = false;
    dll_ready_ns_ = 0U;
    updateInterruptLevels();
}

std::uint32_t HrtimPeripheral::counterValue(const std::uint32_t unit) const noexcept {
    return unitLiveCounter(unit, currentTime());
}

std::uint32_t HrtimPeripheral::masterCounter() const noexcept {
    return masterLiveCounter(currentTime());
}

std::uint32_t HrtimPeripheral::activeCompare(
    const std::uint32_t unit,
    const std::uint32_t index
) const noexcept {
    if (unit >= unitCount || index >= 4U) return 0U;
    return registerValue(unitBase(unit) + compareOffset(index)) & 0xffffU;
}

std::uint32_t HrtimPeripheral::preloadCompare(
    const std::uint32_t unit,
    const std::uint32_t index
) const noexcept {
    if (unit >= unitCount || index >= 4U) return 0U;
    return unit_runtime_[unit].compare_shadow[index];
}

std::uint32_t HrtimPeripheral::burstLatchedCompare(
    const std::uint32_t unit,
    const std::uint32_t index
) const noexcept {
    if (unit >= unitCount || index >= 4U) return 0U;
    return burst_latched_[unit][index];
}

bool HrtimPeripheral::outputActive(
    const std::uint32_t unit,
    const std::uint32_t output
) const noexcept {
    if (unit >= unitCount || output > 1U) return false;
    return unit_runtime_[unit].outputs[output].active;
}

bool HrtimPeripheral::pinLevel(
    const std::uint32_t unit,
    const std::uint32_t output
) const noexcept {
    if (unit >= unitCount || output > 1U) return false;
    const std::uint32_t output_bit = unit * 2U + output;
    const bool enabled = (registerValue(regOenr) & (1U << output_bit)) != 0U;
    if (!enabled) return false;
    const std::uint32_t out = registerValue(unitBase(unit) + relOut);
    const bool polarity = output == 0U
        ? (out & outPol1) != 0U
        : (out & outPol2) != 0U;
    return unit_runtime_[unit].outputs[output].active != polarity;
}

bool HrtimPeripheral::dllReady() const noexcept {
    return (registerValue(regIsr) & commonDllReady) != 0U;
}

HrtimState HrtimPeripheral::state() const {
    const sim::SimTimeNs now = currentTime();
    HrtimState snapshot;
    snapshot.mcr = registerValue(regMcr);
    snapshot.misr = registerValue(regMisr);
    snapshot.micr = registerValue(regMicr);
    snapshot.mdier = registerValue(regMdie);
    snapshot.mcnt = masterLiveCounter(now);
    snapshot.mper = registerValue(regMper);
    snapshot.mrep = registerValue(regMrep);
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        snapshot.mcmp[index].cmp =
            registerValue(masterCompareOffset(index)) & 0xffffU;
        snapshot.mcmp[index].shadow = master_runtime_.compare_shadow[index];
    }
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        auto& target = snapshot.units[unit];
        const std::uint32_t base = unitBase(unit);
        target.cr = registerValue(base + relTimCr);
        target.isr = registerValue(base + relTimIsr);
        target.icr = registerValue(base + relTimIcr);
        target.dier = registerValue(base + relTimDier);
        target.cnt = unitLiveCounter(unit, now);
        target.per = registerValue(base + relPer);
        target.rep = registerValue(base + relRep);
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            target.cmp[index].cmp =
                registerValue(base + compareOffset(index)) & 0xffffU;
            target.cmp[index].shadow = unit_runtime_[unit].compare_shadow[index];
        }
        target.cpt1 = registerValue(base + relCpt1);
        target.cpt2 = registerValue(base + relCpt2);
        target.dt = registerValue(base + relDt);
        target.set1 = registerValue(base + relSet1);
        target.rst1 = registerValue(base + relRst1);
        target.set2 = registerValue(base + relSet2);
        target.rst2 = registerValue(base + relRst2);
        target.eefr = registerValue(base + relEef1);
        target.fltr = registerValue(base + relFlt);
        target.output1 = unit_runtime_[unit].outputs[0].active;
        target.output2 = unit_runtime_[unit].outputs[1].active;
    }
    snapshot.dllcr = registerValue(regDllcr);
    snapshot.fault_state = fault_inputs_;
    snapshot.burst_mode = burst_active_;
    return snapshot;
}

} // namespace fil::stm32g4
