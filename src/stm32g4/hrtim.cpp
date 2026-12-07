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
constexpr std::uint32_t commonBmper = 1U << 17U;
constexpr std::uint32_t commonFlagMask =
    commonFaultMask | commonDllReady | commonBmper;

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
constexpr std::uint32_t setUpdate = 1U << 31U;

constexpr std::uint32_t cr2UpdateMask = 0x7FU;
constexpr std::uint32_t cr2ResetBase = 1U << 8U;

constexpr std::uint32_t bmcrBme = 1U << 0U;
constexpr std::uint32_t bmcrBmom = 1U << 1U;
constexpr std::uint32_t bmcrBmpren = 1U << 10U;
constexpr std::uint32_t bmcrBmstat = 1U << 31U;
constexpr std::uint32_t dllcrCal = 1U << 0U;
constexpr std::uint32_t dllcrCalen = 1U << 1U;
constexpr std::uint32_t dllcrCalrteShift = 2U;
constexpr std::uint32_t dllcrCalrteMask = 0x3U;

constexpr std::uint32_t mcrMrepu = 1U << 29U;
constexpr std::uint32_t crTxRepu = 1U << 17U;
constexpr std::uint32_t crTxRstu = 1U << 18U;
constexpr std::uint32_t crTxuShift = 19U;
constexpr std::uint32_t crTfu = 1U << 16U;
constexpr std::uint32_t crMstu = 1U << 24U;
constexpr std::uint32_t crUpdgatShift = 28U;
constexpr std::uint32_t crUpdgatMask = 0xFU;

constexpr std::uint32_t outFault1Shift = 4U;
constexpr std::uint32_t outIdlem1 = 1U << 2U;
constexpr std::uint32_t outIdles1 = 1U << 3U;
constexpr std::uint32_t outFault2Shift = 20U;
constexpr std::uint32_t outIdlem2 = 1U << 18U;
constexpr std::uint32_t outIdles2 = 1U << 19U;

constexpr std::uint32_t dtSdtr = 1U << 9U;
constexpr std::uint32_t dtDtrslk = 1U << 14U;
constexpr std::uint32_t dtDtrlk = 1U << 15U;
constexpr std::uint32_t dtSdtf = 1U << 25U;
constexpr std::uint32_t dtDtfslk = 1U << 30U;
constexpr std::uint32_t dtDtflk = 1U << 31U;

constexpr std::uint32_t fltLck = 1U << 31U;

constexpr std::uint32_t adcPostShift = 6U;
constexpr std::uint32_t adcPostMask = 0x1FU;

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
    // Exact 128-bit(ns*Hz) product: unsigned __int128 is supported by both
    // GCC and Clang (MSVC never compiles this TU); mute -Wpedantic locally
    // so the two compilers stay silent alike under -Werror.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#endif
    const unsigned __int128 product =
        static_cast<unsigned __int128>(to - from) * frequency_hz;
    const auto ticks = product / 1'000'000'000ULL;
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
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
    // See ticksBetween: same exact 128-bit conversion, same local -Wpedantic
    // mute for identical GCC/Clang output.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#endif
    unsigned __int128 duration =
        static_cast<unsigned __int128>(ticks) * 1'000'000'000ULL;
    duration = (duration + frequency_hz - 1U) / frequency_hz;
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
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
    for (auto& event : fault_filter_events_) {
        event = std::make_unique<sim::ScheduledEvent>(event_loop);
    }
    reset();
}

void HrtimPeripheral::setInputClockHz(const std::uint64_t frequency_hz) {
    const sim::SimTimeNs now = currentTime();
    captureAll(now);
    input_clock_hz_ = frequency_hz;
    rephaseAll(now);
    if (dll_periodic_armed_ && input_clock_hz_ != 0U) {
        armDllPeriodicCalibration(now);
    }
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
    const std::uint32_t divider = 1U << (registerValue(regMcr) & mcrCkPscMask);
    // fHRCK = 32 x fHRTIM; the counter is fHRCK / 2^CKPSC.
    const auto maximum = std::numeric_limits<std::uint64_t>::max();
    if (input_clock_hz_ > maximum / 32U) return maximum;
    return std::max<std::uint64_t>(1U, (input_clock_hz_ * 32U) / divider);
}

std::uint64_t HrtimPeripheral::unitTickHz(const std::uint32_t unit) const noexcept {
    if (unit >= unitCount || input_clock_hz_ == 0U) return 0U;
    const std::uint32_t divider =
        1U << (registerValue(unitBase(unit) + relTimCr) & crCkPscMask);
    const auto maximum = std::numeric_limits<std::uint64_t>::max();
    if (input_clock_hz_ > maximum / 32U) return maximum;
    return std::max<std::uint64_t>(1U, (input_clock_hz_ * 32U) / divider);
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
    std::optional<sim::SimTimeNs> earliest;
    if (dll_calibrating_) earliest = dll_ready_ns_;
    if (dll_periodic_armed_) {
        if (!earliest || dll_next_calibration_ns_ < *earliest) {
            earliest = dll_next_calibration_ns_;
        }
    }
    return earliest;
}

std::uint32_t HrtimPeripheral::deadTimeTicks(
    const std::uint32_t unit,
    const bool rising
) const noexcept {
    if (unit >= unitCount) return 0U;
    const std::uint32_t dead_time = unit_runtime_[unit].dt_active;
    const std::uint32_t prescaler =
        1U << ((dead_time >> dtPrescalerShift) & dtPrescalerMask);
    return ((dead_time >> (rising ? 0U : dtDtfShift)) & dtDtrMask) * prescaler;
}

sim::SimTimeNs HrtimPeripheral::deadTimeNs(
    const std::uint32_t unit,
    const bool rising
) const noexcept {
    if (input_clock_hz_ == 0U) return 0U;
    const std::uint32_t dead_time = unit >= unitCount ? 0U
        : unit_runtime_[unit].dt_active;
    const std::uint32_t prescaler =
        1U << ((dead_time >> dtPrescalerShift) & dtPrescalerMask);
    const std::uint32_t magnitude =
        (dead_time >> (rising ? 0U : dtDtfShift)) & dtDtrMask;
    // tDTG = 2^DTPRSC * tHRTIM / 8, so tDT = magnitude * 2^DTPRSC / (8 fHRTIM).
    // Same exact 128-bit conversion rationale as ticksBetween.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#endif
    const unsigned __int128 numerator = static_cast<unsigned __int128>(magnitude)
        * prescaler * 1'000'000'000ULL;
    const unsigned __int128 denominator = static_cast<unsigned __int128>(input_clock_hz_)
        * 8U;
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
    if (denominator == 0U) return 0U;
    const auto duration = static_cast<sim::SimTimeNs>(
        (numerator + denominator - 1U) / denominator
    );
    return duration;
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
    if ((previous & mcrPren) != 0U && (value & mcrPren) == 0U) {
        // PREEN 1->0 transfers the preload registers immediately.
        transferMasterPreloads();
    }
}

void HrtimPeripheral::applyUnitControl(
    const std::uint32_t unit,
    const std::uint32_t previous,
    const std::uint32_t value
) {
    if (unit >= unitCount) return;
    if ((previous & crPren) != 0U && (value & crPren) == 0U) {
        transferUnitPreloads(unit);
    }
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
        maybeBurstTrigger(event, time_ns);
    }

    if (value != period_value) return;

    recordEvent(HrtimEventRecord::Kind::master_period, 0U, 0U, time_ns);
    EventRef event;
    event.kind = EventKind::master_period;
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        applyCrossbar(unit, event, time_ns);
    }
    emitAdcTriggers(event, time_ns);
    maybeBurstTrigger(event, time_ns);

    const std::uint32_t repetition_value = registerValue(regMrep) & 0xffU;
    bool repetition_event = false;
    if (master_runtime_.repetition < repetition_value) {
        ++master_runtime_.repetition;
    } else {
        master_runtime_.repetition = 0U;
        repetition_event = true;
        setMasterIsrBit(misrMrep);
        recordEvent(HrtimEventRecord::Kind::repetition, 0U, 0U, time_ns);
        EventRef repetition_ref;
        repetition_ref.kind = EventKind::master_repetition;
        maybeBurstTrigger(repetition_ref, time_ns);
    }

    const std::uint32_t mcr = registerValue(regMcr);
    const bool update_requested = (mcr & mcrMrepu) != 0U && repetition_event;
    if (update_requested) {
        applyMasterUpdate(time_ns, 0U);
    }
    processBurstClock(event, time_ns);

    if ((mcr & mcrCont) == 0U) {
        runtime.active = false;
        runtime.epoch_value = period_value;
        master_runtime_.single_shot_stopped = true;
        setRegister(regMcnt, period_value);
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
        maybeBurstTrigger(event, time_ns);
    }

    if (value == period_value) {
        recordEvent(HrtimEventRecord::Kind::period, unit, 0U, time_ns);
        EventRef event;
        event.kind = EventKind::period;
        event.unit = static_cast<std::uint8_t>(unit);
        applyCrossbar(unit, event, time_ns);
        emitAdcTriggers(event, time_ns);
        maybeBurstTrigger(event, time_ns);
        finishUnitPeriod(unit, time_ns);
        processBurstClock(event, time_ns);
    }
}

void HrtimPeripheral::finishUnitPeriod(
    const std::uint32_t unit,
    const sim::SimTimeNs time_ns
) {
    auto& runtime = unit_runtime_[unit];
    const std::uint32_t base = unitBase(unit);
    const std::uint32_t cr = registerValue(base + relTimCr);

    const std::uint32_t repetition = registerValue(base + relRep) & 0xffU;
    bool repetition_event = false;
    if (runtime.repetition < repetition) {
        ++runtime.repetition;
    } else {
        runtime.repetition = 0U;
        repetition_event = true;
        setUnitIsrBit(unit, isrRep);
        recordEvent(HrtimEventRecord::Kind::repetition, unit, 0U, time_ns);
        EventRef repetition_ref;
        repetition_ref.kind = EventKind::repetition;
        repetition_ref.unit = static_cast<std::uint8_t>(unit);
        maybeBurstTrigger(repetition_ref, time_ns);
    }

    const std::uint32_t updgat = (cr >> crUpdgatShift) & crUpdgatMask;
    const bool update_enable_pending =
        updgat >= 6U && updgat <= 8U && runtime.update_enable_pending != 0U;
    const bool update_requested =
        ((cr & crTxRepu) != 0U && repetition_event)
        || (cr & crTxRstu) != 0U
        || update_enable_pending;
    if (update_requested) {
        applyUnitUpdate(unit, time_ns, 0U);
    }
    runtime.update_enable_pending = 0U;

    if ((cr & crCont) == 0U) {
        runtime.counter.active = false;
        runtime.counter.epoch_value = registerValue(base + relPer) & 0xffffU;
        runtime.single_shot_stopped = true;
        setRegister(base + relCnt, runtime.counter.epoch_value);
    }
}

void HrtimPeripheral::loadUnitPreloads(const std::uint32_t unit) {
    const std::uint32_t base = unitBase(unit);
    auto& runtime = unit_runtime_[unit];
    const bool preload = (registerValue(base + relTimCr) & crPren) != 0U;
    if (preload) {
        setRegister(base + relPer, runtime.period_shadow & 0xffffU);
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            setRegister(
                base + compareOffset(index),
                runtime.compare_shadow[index] & 0xffffU
            );
        }
        setRegister(base + relRep, runtime.repetition_shadow & 0xffU);
        runtime.dt_active = runtime.dt_shadow;
        setRegister(base + relDt, runtime.dt_shadow);
    } else {
        runtime.period_shadow = registerValue(base + relPer) & 0xffffU;
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            runtime.compare_shadow[index] =
                registerValue(base + compareOffset(index)) & 0xffffU;
        }
        runtime.repetition_shadow = registerValue(base + relRep) & 0xffU;
        runtime.dt_shadow = registerValue(base + relDt);
        runtime.dt_active = runtime.dt_shadow;
    }
}

void HrtimPeripheral::loadMasterPreloads() {
    const bool preload = (registerValue(regMcr) & mcrPren) != 0U;
    if (preload) {
        setRegister(regMper, master_runtime_.period_shadow & 0xffffU);
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            setRegister(
                masterCompareOffset(index),
                master_runtime_.compare_shadow[index] & 0xffffU
            );
        }
        setRegister(regMrep, master_runtime_.repetition_shadow & 0xffU);
    } else {
        master_runtime_.period_shadow = registerValue(regMper) & 0xffffU;
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            master_runtime_.compare_shadow[index] =
                registerValue(masterCompareOffset(index)) & 0xffffU;
        }
        master_runtime_.repetition_shadow = registerValue(regMrep) & 0xffU;
    }
}

void HrtimPeripheral::transferMasterPreloads() {
    setRegister(regMper, master_runtime_.period_shadow & 0xffffU);
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        setRegister(
            masterCompareOffset(index),
            master_runtime_.compare_shadow[index] & 0xffffU
        );
    }
    setRegister(regMrep, master_runtime_.repetition_shadow & 0xffU);
}

void HrtimPeripheral::transferUnitPreloads(const std::uint32_t unit) {
    if (unit >= unitCount) return;
    const std::uint32_t base = unitBase(unit);
    auto& runtime = unit_runtime_[unit];
    setRegister(base + relPer, runtime.period_shadow & 0xffffU);
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        setRegister(
            base + compareOffset(index),
            runtime.compare_shadow[index] & 0xffffU
        );
    }
    setRegister(base + relRep, runtime.repetition_shadow & 0xffU);
    runtime.dt_active = runtime.dt_shadow;
    setRegister(base + relDt, runtime.dt_shadow);
}

void HrtimPeripheral::applyMasterUpdate(
    const sim::SimTimeNs time_ns,
    const std::uint32_t visited
) {
    constexpr std::uint32_t master_bit = 1U << unitCount;
    if ((visited & master_bit) != 0U) return;
    if ((registerValue(regCr1) & 1U) != 0U) return; // MUDIS
    loadMasterPreloads();
    setMasterIsrBit(misrMupd);
    recordEvent(HrtimEventRecord::Kind::update, 0U, 0U, time_ns);
    const std::uint32_t next_visited = visited | master_bit;
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        if ((registerValue(unitBase(unit) + relTimCr) & crMstu) == 0U) continue;
        applyUnitUpdate(unit, time_ns, next_visited);
    }
}

void HrtimPeripheral::applyUnitUpdate(
    const std::uint32_t unit,
    const sim::SimTimeNs time_ns,
    const std::uint32_t visited
) {
    if (unit >= unitCount) return;
    const std::uint32_t bit = 1U << unit;
    if ((visited & bit) != 0U) return;
    if ((registerValue(regCr1) & (1U << (unit + 1U))) != 0U) return; // TxUDIS
    loadUnitPreloads(unit);
    setUnitIsrBit(unit, isrUpd);
    recordEvent(HrtimEventRecord::Kind::update, unit, 0U, time_ns);
    EventRef event;
    event.kind = EventKind::update;
    event.unit = static_cast<std::uint8_t>(unit);
    applyCrossbar(unit, event, time_ns);
    const std::uint32_t next_visited = visited | bit;
    for (std::uint32_t target = 0U; target < unitCount; ++target) {
        if (target == unit) continue;
        const std::uint32_t cr = registerValue(unitBase(target) + relTimCr);
        const std::uint32_t source_bit = unit == 5U
            ? crTfu : (1U << (crTxuShift + unit));
        if ((cr & source_bit) == 0U) continue;
        applyUnitUpdate(target, time_ns, next_visited);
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
    case EventKind::update: source = setUpdate; break;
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

std::uint32_t HrtimPeripheral::adcPostScaler(const std::uint32_t adc) const noexcept {
    if (adc == 0U || adc > 10U) return 0U;
    const std::uint32_t index = adc - 1U;
    const std::uint32_t reg = index < 5U ? regAdcps1 : regAdcps2;
    const std::uint32_t shift = (index % 5U) * adcPostShift;
    return (registerValue(reg) >> shift) & adcPostMask;
}

bool HrtimPeripheral::adcPostScalerDue(const std::uint32_t adc) noexcept {
    if (adc == 0U || adc > 10U) return false;
    const std::uint32_t prescaler = adcPostScaler(adc);
    auto& count = adc_post_count_[adc - 1U];
    ++count;
    if (count > prescaler) {
        count = 0U;
        return true;
    }
    return false;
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
    static constexpr EventRef adc5[32] = {
        {Kind::master_compare1, 0U}, {Kind::master_compare2, 0U},
        {Kind::master_compare3, 0U}, {Kind::master_compare4, 0U},
        {Kind::master_period, 0U}, {Kind::external1, 0U},
        {Kind::external2, 0U}, {Kind::external3, 0U},
        {Kind::external4, 0U}, {Kind::external5, 0U},
        {Kind::compare3, 0U}, {Kind::compare4, 0U},
        {Kind::period, 0U}, {Kind::rollover_reset, 0U},
        {Kind::compare3, 1U}, {Kind::compare4, 1U},
        {Kind::period, 1U}, {Kind::rollover_reset, 1U},
        {Kind::compare3, 2U}, {Kind::compare4, 2U},
        {Kind::period, 2U}, {Kind::compare3, 3U},
        {Kind::compare4, 3U}, {Kind::period, 3U},
        {Kind::compare3, 4U}, {Kind::compare4, 4U},
        {Kind::period, 4U}, {Kind::compare2, 5U},
        {Kind::compare3, 5U}, {Kind::compare4, 5U},
        {Kind::period, 5U}, {Kind::rollover_reset, 5U},
    };
    static constexpr EventRef adc6[32] = {
        {Kind::master_compare1, 0U}, {Kind::master_compare2, 0U},
        {Kind::master_compare3, 0U}, {Kind::master_compare4, 0U},
        {Kind::master_period, 0U}, {Kind::external6, 0U},
        {Kind::external7, 0U}, {Kind::external8, 0U},
        {Kind::external9, 0U}, {Kind::external10, 0U},
        {Kind::compare2, 0U}, {Kind::compare4, 0U},
        {Kind::period, 0U}, {Kind::compare2, 1U},
        {Kind::compare4, 1U}, {Kind::period, 1U},
        {Kind::compare2, 2U}, {Kind::compare4, 2U},
        {Kind::period, 2U}, {Kind::rollover_reset, 2U},
        {Kind::compare2, 3U}, {Kind::compare4, 3U},
        {Kind::period, 3U}, {Kind::rollover_reset, 3U},
        {Kind::compare2, 4U}, {Kind::compare3, 4U},
        {Kind::compare4, 4U}, {Kind::rollover_reset, 4U},
        {Kind::compare2, 5U}, {Kind::compare3, 5U},
        {Kind::compare4, 5U}, {Kind::period, 5U},
    };

    const auto unitKind = [](const Kind kind) {
        return kind == Kind::compare1 || kind == Kind::compare2
            || kind == Kind::compare3 || kind == Kind::compare4
            || kind == Kind::period || kind == Kind::reset
            || kind == Kind::rollover_reset;
    };
    const auto matches = [&](const EventRef& source) {
        if (source.kind == Kind::rollover_reset) {
            if (event.kind != Kind::period && event.kind != Kind::reset) return false;
        } else if (source.kind != event.kind) {
            return false;
        }
        if (unitKind(source.kind) && source.unit != event.unit) return false;
        return true;
    };
    const auto emit = [&](const std::uint32_t adc) {
        if (!adcPostScalerDue(adc)) return;
        recordEvent(HrtimEventRecord::Kind::adc_trigger, 0U, adc, time_ns);
        if (adc_trigger_callback_) adc_trigger_callback_(adc, time_ns);
    };

    for (std::uint32_t adc = 0U; adc < 4U; ++adc) {
        const std::uint32_t selection = registerValue(regAdc1 + adc * 4U);
        if (selection == 0U) continue;
        const EventRef* mapping = (adc % 2U == 0U) ? adc13 : adc24;
        for (std::uint32_t bit = 0U; bit < 32U; ++bit) {
            if ((selection & (1U << bit)) == 0U) continue;
            if (!matches(mapping[bit])) continue;
            emit(adc + 1U);
            break;
        }
    }

    const std::uint32_t adcer = registerValue(regAdcer);
    for (std::uint32_t adc = 5U; adc <= 10U; ++adc) {
        const std::uint32_t shift = (adc - 5U) * 5U;
        const std::uint32_t selection = (adcer >> shift) & 0x1FU;
        const EventRef* mapping = (adc % 2U == 1U) ? adc5 : adc6;
        if (!matches(mapping[selection])) continue;
        emit(adc);
    }
}

void HrtimPeripheral::applyBurstOutputs(const sim::SimTimeNs time_ns) {
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        const std::uint32_t out = registerValue(unitBase(unit) + relOut);
        auto& runtime = unit_runtime_[unit];
        const bool idle1 = burst_active_ && burst_idle_ && (out & outIdlem1) != 0U;
        const bool idle2 = burst_active_ && burst_idle_ && (out & outIdlem2) != 0U;
        if (runtime.outputs[0].idle != idle1) {
            runtime.outputs[0].idle = idle1;
            emitOutputPin(unit, 0U, time_ns);
        }
        if (runtime.outputs[1].idle != idle2) {
            runtime.outputs[1].idle = idle2;
            emitOutputPin(unit, 1U, time_ns);
        }
    }
}

void HrtimPeripheral::enterBurst(const sim::SimTimeNs time_ns) {
    if (burst_active_) return;
    burst_active_ = true;
    burst_idle_ = true;
    burst_counter_ = 0U;
    setRegister(regBmcr, registerValue(regBmcr) | bmcrBmstat);
    const std::uint32_t bmcr = registerValue(regBmcr);
    if ((bmcr & (1U << 16U)) != 0U) {
        master_runtime_.counter.active = false;
        master_runtime_.counter.epoch_value = 0U;
        setRegister(regMcnt, 0U);
    }
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        if ((bmcr & (1U << (17U + unit))) == 0U) continue;
        auto& runtime = unit_runtime_[unit].counter;
        runtime.active = false;
        runtime.epoch_value = 0U;
        setRegister(unitBase(unit) + relCnt, 0U);
    }
    applyBurstOutputs(time_ns);
    recordEvent(HrtimEventRecord::Kind::update, 0U, 0U, time_ns);
}

void HrtimPeripheral::exitBurst(const sim::SimTimeNs time_ns) {
    if (!burst_active_) return;
    burst_active_ = false;
    burst_idle_ = false;
    burst_counter_ = 0U;
    setRegister(regBmcr, registerValue(regBmcr) & ~bmcrBmstat);
    const std::uint32_t bmcr = registerValue(regBmcr);
    const std::uint32_t mcr = registerValue(regMcr);
    if ((bmcr & (1U << 16U)) != 0U && (mcr & mcrMcen) != 0U) {
        master_runtime_.counter.active = true;
        master_runtime_.counter.epoch_ns = time_ns;
        master_runtime_.counter.epoch_value = 0U;
    }
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        if ((bmcr & (1U << (17U + unit))) == 0U) continue;
        if ((mcr & (mcrMcen << (unit + 1U))) == 0U) continue;
        auto& runtime = unit_runtime_[unit].counter;
        runtime.active = true;
        runtime.epoch_ns = time_ns;
        runtime.epoch_value = 0U;
    }
    applyBurstOutputs(time_ns);
}

void HrtimPeripheral::maybeBurstTrigger(
    const EventRef& event,
    const sim::SimTimeNs time_ns
) {
    if (burst_active_) return;
    const std::uint32_t bmcr = registerValue(regBmcr);
    if ((bmcr & bmcrBme) == 0U) return;
    const std::uint32_t triggers = registerValue(regBmtrgr);
    bool hit = false;
    switch (event.kind) {
    case EventKind::master_period: hit = (triggers & (1U << 1U)) != 0U; break;
    case EventKind::master_repetition: hit = (triggers & (1U << 2U)) != 0U; break;
    case EventKind::master_compare1: hit = (triggers & (1U << 3U)) != 0U; break;
    case EventKind::master_compare2: hit = (triggers & (1U << 4U)) != 0U; break;
    case EventKind::master_compare3: hit = (triggers & (1U << 5U)) != 0U; break;
    case EventKind::master_compare4: hit = (triggers & (1U << 6U)) != 0U; break;
    case EventKind::period:
        // TARST/TBRST/TCRST/TDRST/TFRST bits are not contiguous.
        if (event.unit == 0U) hit = (triggers & (1U << 7U)) != 0U;
        else if (event.unit == 1U) hit = (triggers & (1U << 11U)) != 0U;
        else if (event.unit == 2U) hit = (triggers & (1U << 15U)) != 0U;
        else if (event.unit == 3U) hit = (triggers & (1U << 19U)) != 0U;
        else if (event.unit == 5U) hit = (triggers & (1U << 18U)) != 0U;
        break;
    case EventKind::repetition:
        if (event.unit == 0U) hit = (triggers & (1U << 8U)) != 0U;
        else if (event.unit == 1U) hit = (triggers & (1U << 12U)) != 0U;
        else if (event.unit == 2U) hit = (triggers & (1U << 16U)) != 0U;
        else if (event.unit == 3U) hit = (triggers & (1U << 20U)) != 0U;
        else if (event.unit == 4U) hit = (triggers & (1U << 24U)) != 0U;
        else if (event.unit == 5U) hit = (triggers & (1U << 21U)) != 0U;
        break;
    case EventKind::compare1:
        if (event.unit == 0U) hit = (triggers & (1U << 9U)) != 0U;
        else if (event.unit == 1U) hit = (triggers & (1U << 13U)) != 0U;
        else if (event.unit == 2U) hit = (triggers & (1U << 17U)) != 0U;
        else if (event.unit == 4U) hit = (triggers & (1U << 25U)) != 0U;
        else if (event.unit == 5U) hit = (triggers & (1U << 23U)) != 0U;
        break;
    case EventKind::compare2:
        if (event.unit == 0U) hit = (triggers & (1U << 10U)) != 0U;
        else if (event.unit == 1U) hit = (triggers & (1U << 14U)) != 0U;
        else if (event.unit == 3U) hit = (triggers & (1U << 22U)) != 0U;
        else if (event.unit == 4U) hit = (triggers & (1U << 26U)) != 0U;
        break;
    case EventKind::external7: hit = (triggers & (1U << 29U)) != 0U; break;
    case EventKind::external8: hit = (triggers & (1U << 30U)) != 0U; break;
    default:
        break;
    }
    if (hit) enterBurst(time_ns);
}

void HrtimPeripheral::processBurstClock(
    const EventRef& event,
    const sim::SimTimeNs time_ns
) {
    if (!burst_active_) return;
    const std::uint32_t bmclk = (registerValue(regBmcr) >> 2U) & 0xFU;
    const bool clock_event = (bmclk == 0U && event.kind == EventKind::master_period)
        || (bmclk >= 1U && bmclk <= 5U && event.kind == EventKind::period
            && event.unit + 1U == bmclk);
    if (!clock_event) return;

    const std::uint32_t bmcmpr = registerValue(regBmcmpr) & 0xffffU;
    const std::uint32_t bmper = registerValue(regBmper) & 0xffffU;
    ++burst_counter_;
    if (burst_counter_ >= bmper) {
        setCommonIsrBit(commonBmper);
        recordEvent(HrtimEventRecord::Kind::repetition, 0U, 0U, time_ns);
        if ((registerValue(regBmcr) & bmcrBmpren) != 0U) {
            setRegister(regBmcmpr, bmcmpr_shadow_ & 0xffffU);
            setRegister(regBmper, bmper_shadow_ & 0xffffU);
        }
        const bool continuous = (registerValue(regBmcr) & bmcrBmom) != 0U;
        if (!continuous) {
            exitBurst(time_ns);
            return;
        }
        burst_counter_ = 0U;
        burst_idle_ = true;
    } else {
        burst_idle_ = burst_counter_ <= bmcmpr;
    }
    applyBurstOutputs(time_ns);
}

void HrtimPeripheral::applyOutputEvent(
    const std::uint32_t unit,
    const std::uint32_t output,
    const bool set,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount || output > 1U) return;
    auto& unit_state = unit_runtime_[unit];
    const std::uint32_t out = registerValue(unitBase(unit) + relOut);
    const bool dead_time_enabled = (out & outDten) != 0U;
    if (dead_time_enabled && output == 1U) {
        // With DTEN set, output 2 is the complement of the output-1 reference
        // and SETx2R/RSTx2R are not significant.
        return;
    }
    auto& runtime = unit_state.outputs[output];
    if (runtime.fault) return;

    if (!dead_time_enabled) {
        if (output == 0U) unit_state.reference = set;
        if (set) {
            if (runtime.active || (runtime.pending && runtime.pending_level)) return;
            runtime.pending = false;
            runtime.active = true;
            recordEvent(HrtimEventRecord::Kind::output_set, unit, output, time_ns);
            emitOutputPin(unit, output, time_ns);
        } else {
            const bool changed = runtime.active || runtime.pending;
            runtime.pending = false;
            runtime.active = false;
            if (changed) {
                recordEvent(HrtimEventRecord::Kind::output_reset, unit, output, time_ns);
                emitOutputPin(unit, output, time_ns);
            }
        }
        return;
    }

    const std::uint32_t dt = unit_state.dt_active;
    const bool rising = set;
    const bool negative = (dt & (rising ? dtSdtr : dtSdtf)) != 0U;
    const sim::SimTimeNs magnitude = deadTimeNs(unit, rising);
    auto& main = unit_state.outputs[0];
    auto& complementary = unit_state.outputs[1];

    unit_state.reference = set;
    if (set) {
        if (negative) {
            // Negative rising dead time creates overlap: main turns on now and
            // the complementary turn-off is delayed by |DTR|.
            main.pending = false;
            main.active = true;
            recordEvent(HrtimEventRecord::Kind::output_set, unit, 0U, time_ns);
            emitOutputPin(unit, 0U, time_ns);
            if (complementary.active || complementary.pending) {
                complementary.pending = true;
                complementary.pending_level = false;
                complementary.apply_ns = saturatingAdd(time_ns, magnitude);
            }
        } else {
            if (complementary.active || complementary.pending) {
                complementary.pending = false;
                if (complementary.active) {
                    complementary.active = false;
                    emitOutputPin(unit, 1U, time_ns);
                }
            }
            if (main.pending && !main.pending_level) main.pending = false;
            if (magnitude == 0U) {
                main.pending = false;
                main.active = true;
                recordEvent(HrtimEventRecord::Kind::output_set, unit, 0U, time_ns);
                emitOutputPin(unit, 0U, time_ns);
            } else {
                main.pending = true;
                main.pending_level = true;
                main.apply_ns = saturatingAdd(time_ns, magnitude);
            }
        }
    } else {
        if (negative) {
            complementary.pending = false;
            complementary.active = true;
            recordEvent(HrtimEventRecord::Kind::output_set, unit, 1U, time_ns);
            emitOutputPin(unit, 1U, time_ns);
            if (main.active || main.pending) {
                main.pending = true;
                main.pending_level = false;
                main.apply_ns = saturatingAdd(time_ns, magnitude);
            }
        } else {
            if (main.active || main.pending) {
                main.pending = false;
                if (main.active) {
                    main.active = false;
                    emitOutputPin(unit, 0U, time_ns);
                }
            }
            if (complementary.pending && !complementary.pending_level) {
                complementary.pending = false;
            }
            if (magnitude == 0U) {
                complementary.pending = false;
                complementary.active = true;
                recordEvent(HrtimEventRecord::Kind::output_set, unit, 1U, time_ns);
                emitOutputPin(unit, 1U, time_ns);
            } else {
                complementary.pending = true;
                complementary.pending_level = true;
                complementary.apply_ns = saturatingAdd(time_ns, magnitude);
            }
        }
    }
}

void HrtimPeripheral::processDueOutputs(const sim::SimTimeNs time_ns) {
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        for (std::uint32_t output = 0U; output < 2U; ++output) {
            auto& runtime = unit_runtime_[unit].outputs[output];
            if (!runtime.pending || runtime.apply_ns > time_ns) continue;
            runtime.pending = false;
            runtime.active = runtime.pending_level;
            recordEvent(
                runtime.active ? HrtimEventRecord::Kind::output_set
                               : HrtimEventRecord::Kind::output_reset,
                unit, output, time_ns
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
    const std::uint32_t bit = fault == 6U ? (1U << 6U) : (1U << (fault - 1U));
    setCommonIsrBit(bit);
    recordEvent(HrtimEventRecord::Kind::fault, 0U, fault, time_ns);
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        applyFaultToUnit(unit, time_ns);
    }
}

void HrtimPeripheral::applyFaultToUnit(
    const std::uint32_t unit,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount) return;
    const std::uint32_t flt = registerValue(unitBase(unit) + relFlt);
    const std::uint32_t out = registerValue(unitBase(unit) + relOut);
    for (std::uint32_t fault = 1U; fault <= 6U; ++fault) {
        if ((fault_active_mask_ & (1U << (fault - 1U))) == 0U) continue;
        if ((flt & (1U << (fault - 1U))) == 0U) continue;
        for (std::uint32_t output = 0U; output < 2U; ++output) {
            const std::uint32_t fault_state = output == 0U
                ? (out >> outFault1Shift) & 0x3U
                : (out >> outFault2Shift) & 0x3U;
            if (fault_state == 0U) continue;
            auto& runtime = unit_runtime_[unit].outputs[output];
            runtime.pending = false;
            runtime.active = false;
            runtime.fault = true;
            emitOutputPin(unit, output, time_ns);
        }
    }
}

void HrtimPeripheral::refreshFaultsForUnit(
    const std::uint32_t unit,
    const sim::SimTimeNs time_ns
) {
    if (unit >= unitCount) return;
    auto& unit_state = unit_runtime_[unit];
    for (auto& runtime : unit_state.outputs) runtime.fault = false;
    applyFaultToUnit(unit, time_ns);
    if (unit_state.outputs[0].fault || unit_state.outputs[1].fault) return;
    const std::uint32_t out = registerValue(unitBase(unit) + relOut);
    const std::uint32_t oenr = registerValue(regOenr);
    const bool enabled1 = (oenr & (1U << (unit * 2U))) != 0U;
    const bool enabled2 = (oenr & (1U << (unit * 2U + 1U))) != 0U;
    if ((out & outDten) != 0U) {
        unit_state.outputs[0].active = enabled1 && unit_state.reference;
        unit_state.outputs[1].active = enabled1 && !unit_state.reference;
        unit_state.outputs[1].pending = false;
    } else {
        if (enabled1) unit_state.outputs[0].active = unit_state.reference;
        if (enabled2) unit_state.outputs[1].active = false;
    }
    emitOutputPin(unit, 0U, time_ns);
    emitOutputPin(unit, 1U, time_ns);
}

void HrtimPeripheral::updateFaultState(
    const std::uint32_t fault,
    const bool active,
    const sim::SimTimeNs time_ns
) {
    if (fault == 0U || fault > 6U) return;
    const std::uint32_t mask = 1U << (fault - 1U);
    const bool was_active = (fault_active_mask_ & mask) != 0U;
    if (active == was_active) return;
    if (active) {
        fault_active_mask_ |= mask;
        applyFaultAll(fault, time_ns);
    } else {
        fault_active_mask_ &= ~mask;
    }
    updateInterruptLevels();
    reschedule();
}

void HrtimPeripheral::completeDllCalibration(const sim::SimTimeNs time_ns) {
    if (!dll_calibrating_) return;
    dll_calibrating_ = false;
    dll_flags_ |= commonDllReady;
    setCommonIsrBit(commonDllReady);
    recordEvent(HrtimEventRecord::Kind::dll_ready, 0U, 0U, time_ns);
}

void HrtimPeripheral::beginDllCalibration(const sim::SimTimeNs time_ns) {
    clearCommonFlags(commonDllReady);
    dll_calibrating_ = true;
    dll_ready_ns_ = saturatingAdd(time_ns, dll_calibration_delay_ns_);
    if (dll_calibration_delay_ns_ == 0U) {
        completeDllCalibration(time_ns);
    }
    updateInterruptLevels();
}

void HrtimPeripheral::armDllPeriodicCalibration(const sim::SimTimeNs time_ns) {
    const std::uint32_t rte = (registerValue(regDllcr) >> dllcrCalrteShift)
        & dllcrCalrteMask;
    // 1048576, 131072, 16384, 2048 tHRTIM for CALRTE = 00..11.
    const std::uint32_t exponent = 20U - rte * 3U;
    const std::uint64_t ticks = std::uint64_t{1U} << exponent;
    const sim::SimTimeNs period = durationForTicks(ticks, input_clock_hz_);
    dll_next_calibration_ns_ = saturatingAdd(time_ns, period);
    dll_periodic_armed_ = true;
}

void HrtimPeripheral::processDllEvent(const sim::SimTimeNs time_ns) {
    bool again = true;
    while (again) {
        again = false;
        if (dll_calibrating_ && dll_ready_ns_ <= time_ns) {
            completeDllCalibration(dll_ready_ns_);
            again = true;
        }
        if (dll_periodic_armed_ && dll_next_calibration_ns_ <= time_ns) {
            if (dll_calibrating_) {
                // A window elapsed while calibration was still running; skip
                // this calibration but keep the periodic schedule alive.
                armDllPeriodicCalibration(time_ns);
            } else {
                beginDllCalibration(time_ns);
                armDllPeriodicCalibration(time_ns);
            }
            again = true;
        }
    }
    updateInterruptLevels();
}

void HrtimPeripheral::injectFault(
    const std::uint32_t index,
    const bool level
) {
    if (index == 0U || index > 6U) return;
    const std::uint32_t mask = 1U << (index - 1U);
    const bool previous_level = (fault_inputs_ & mask) != 0U;
    const bool first_sample = !fault_level_valid_[index - 1U];
    if (!first_sample && level == previous_level) return;
    fault_level_valid_[index - 1U] = true;
    if (level) fault_inputs_ |= mask;
    else fault_inputs_ &= ~mask;

    const std::uint32_t fltinr = index <= 4U ? registerValue(regFltinr1)
                                             : registerValue(regFltinr2);
    const std::uint32_t shift = ((index - 1U) % 4U) * 8U;
    const std::uint32_t config = (fltinr >> shift) & 0xffU;
    if ((config & 1U) == 0U) return; // FLTxE
    const bool polarity = (config & 2U) != 0U; // FLTxP: 0 = active low
    const bool active = level == polarity;
    const std::uint32_t filter = (config >> 3U) & 0xFU;
    auto& sequence = fault_filter_sequence_[index - 1U];
    const std::uint64_t generation = ++sequence;
    if (fault_filter_events_[index - 1U]) {
        fault_filter_events_[index - 1U]->cancel();
    }
    if (filter == 0U || eventLoop() == nullptr) {
        updateFaultState(index, active, currentTime());
        return;
    }

    static constexpr std::array<std::uint8_t, 16> samples{
        0U, 2U, 4U, 8U, 6U, 8U, 6U, 8U, 6U, 8U, 5U, 6U, 8U, 5U, 6U, 8U,
    };
    const std::uint32_t fltsd = (registerValue(regFltinr2) >> 24U) & 0x3U;
    std::uint32_t exponent = 0U;
    if (filter >= 4U) exponent = 1U + (filter - 4U) / 2U + fltsd;
    const std::uint64_t sample_hz = exponent >= 63U ? 0U
        : std::max<std::uint64_t>(1U, input_clock_hz_ >> exponent);
    const sim::SimTimeNs delay = durationForTicks(samples[filter], sample_hz);
    static_cast<void>(fault_filter_events_[index - 1U]->scheduleAfter(
        delay, [this, index, generation, active]() {
            if (generation != fault_filter_sequence_[index - 1U]) return;
            const std::uint32_t mask = 1U << (index - 1U);
            const bool level = (fault_inputs_ & mask) != 0U;
            const std::uint32_t fltinr = index <= 4U ? registerValue(regFltinr1)
                                                     : registerValue(regFltinr2);
            const std::uint32_t shift = ((index - 1U) % 4U) * 8U;
            const bool polarity = ((fltinr >> shift) & 2U) != 0U;
            if ((level == polarity) != active) return;
            updateFaultState(index, active, currentTime());
        }
    ));
}

void HrtimPeripheral::injectUpdateEnableInput(const std::uint32_t input) {
    if (input == 0U || input > 3U) return;
    const sim::SimTimeNs now = currentTime();
    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        const std::uint32_t cr = registerValue(unitBase(unit) + relTimCr);
        const std::uint32_t updgat = (cr >> crUpdgatShift) & crUpdgatMask;
        if (updgat == 2U + input) {
            applyUnitUpdate(unit, now, 0U);
        } else if (updgat == 5U + input) {
            unit_runtime_[unit].update_enable_pending |= 1U << input;
        }
    }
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
        (common_flags & common_enables & commonFlagMask) != 0U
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
        if (dll && *dll == time_ns) {
            processDllEvent(time_ns);
        }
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
            const std::uint32_t cmp1 = registerValue(unitBase(unit) + relCmp1) & 0xffffU;
            const std::uint32_t rep = registerValue(unitBase(unit) + relRep) & 0xffU;
            return (rep << 16U) | cmp1;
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
        const bool preload = (registerValue(regMcr) & mcrPren) != 0U;
        if (preload) {
            master_runtime_.period_shadow = value & 0xffffU;
            setRegister(word_offset, previous & 0xffffU);
        } else {
            setRegister(word_offset, previous);
            captureMaster(now);
            setRegister(word_offset, value & 0xffffU);
            master_runtime_.counter.epoch_value =
                master_runtime_.counter.epoch_value % masterPeriod();
            master_runtime_.counter.epoch_ns = now;
            master_runtime_.period_shadow = value & 0xffffU;
        }
        reschedule();
        return;
    }
    if (word_offset == regMrep) {
        const bool preload = (registerValue(regMcr) & mcrPren) != 0U;
        master_runtime_.repetition_shadow = value & 0xffU;
        if (preload) setRegister(word_offset, previous & 0xffU);
        else setRegister(word_offset, value & 0xffU);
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
            const bool preload = (registerValue(base + relTimCr) & crPren) != 0U;
            unit_runtime_[unit].period_shadow = value & 0xffffU;
            if (preload) {
                setRegister(word_offset, previous & 0xffffU);
            } else {
                setRegister(word_offset, previous);
                captureUnit(unit, now);
                setRegister(word_offset, value & 0xffffU);
                auto& runtime = unit_runtime_[unit].counter;
                runtime.epoch_value = runtime.epoch_value % unitPeriod(unit);
                runtime.epoch_ns = now;
            }
            reschedule();
            return;
        }
        if (relative == relRep) {
            const bool preload =
                (registerValue(base + relTimCr) & crPren) != 0U;
            unit_runtime_[unit].repetition_shadow = value & 0xffU;
            if (preload) setRegister(word_offset, previous & 0xffU);
            else setRegister(word_offset, value & 0xffU);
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
            unit_runtime_[unit].repetition_shadow = (value >> 16U) & 0xffU;
            if (preload) {
                setRegister(word_offset, previous & 0xffffU);
            } else {
                setRegister(base + relCmp1, value & 0xffffU);
                setRegister(base + relRep, (value >> 16U) & 0xffU);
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
            applyBurstOutputs(now);
            emitOutputPin(unit, 0U, now);
            emitOutputPin(unit, 1U, now);
            return;
        }
        if (relative == relDt) {
            std::uint32_t merged = value;
            if ((previous & dtDtrlk) != 0U) merged = (merged & ~dtDtrMask) | (previous & dtDtrMask);
            if ((previous & dtDtrslk) != 0U) merged = (merged & ~dtSdtr) | (previous & dtSdtr);
            if ((previous & dtDtflk) != 0U) {
                merged = (merged & ~(dtDtrMask << dtDtfShift))
                    | (previous & (dtDtrMask << dtDtfShift));
            }
            if ((previous & dtDtfslk) != 0U) merged = (merged & ~dtSdtf) | (previous & dtSdtf);
            if ((previous & (dtDtrlk | dtDtrslk | dtDtflk | dtDtfslk)) != 0U) {
                merged = (merged & ~(dtPrescalerMask << dtPrescalerShift))
                    | (previous & (dtPrescalerMask << dtPrescalerShift));
            }
            unit_runtime_[unit].dt_shadow = merged;
            if ((registerValue(base + relTimCr) & crPren) != 0U) {
                setRegister(word_offset, previous);
            } else {
                unit_runtime_[unit].dt_active = merged;
                setRegister(word_offset, merged);
            }
            reschedule();
            return;
        }
        if (relative == relTimCr2 || relative == relEef1
            || relative == relEef2 || relative == relEef3
            || relative == relFlt) {
            std::uint32_t merged = value;
            if (relative == relFlt && (previous & fltLck) != 0U) {
                merged = previous;
            }
            setRegister(word_offset, merged);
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
                applyMasterUpdate(now, 0U);
            }
            for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
                if ((written & (1U << (unit + 1U))) == 0U) continue;
                applyUnitUpdate(unit, now, 0U);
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
            if ((registerValue(unitBase(unit) + relTimCr) & crTxRstu) != 0U) {
                applyUnitUpdate(unit, now, 0U);
            }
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
        clearCommonFlags(value & write_mask & commonFlagMask);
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
            const std::uint32_t written_bits = (value & write_mask) & (0x3U << (unit * 2U));
            if (written_bits != 0U) {
                refreshFaultsForUnit(unit, now);
            }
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
        std::uint32_t stored = value & ~bmcrBmstat;
        if (burst_active_) stored |= bmcrBmstat;
        setRegister(word_offset, stored);
        if (!was_active && active) {
            // The controller is armed; a BMTRGR source still has to request
            // entry. BMPREN loads the burst compare/period preloads here.
            if ((value & bmcrBmpren) != 0U) {
                setRegister(regBmcmpr, bmcmpr_shadow_ & 0xffffU);
                setRegister(regBmper, bmper_shadow_ & 0xffffU);
            }
            reschedule();
        } else if (was_active && !active) {
            exitBurst(now);
            setRegister(word_offset, stored & ~bmcrBmstat);
            reschedule();
        }
        return;
    }
    if (word_offset == regBmcmpr || word_offset == regBmper) {
        const bool preload = (registerValue(regBmcr) & bmcrBmpren) != 0U;
        if (word_offset == regBmcmpr) bmcmpr_shadow_ = value & 0xffffU;
        else bmper_shadow_ = value & 0xffffU;
        if (preload) setRegister(word_offset, previous & 0xffffU);
        else setRegister(word_offset, value & 0xffffU);
        return;
    }
    if (word_offset == regBmtrgr) {
        const std::uint32_t triggers = value & write_mask;
        setRegister(word_offset, triggers);
        if (!burst_active_ && (registerValue(regBmcr) & bmcrBme) != 0U
            && (triggers & 1U) != 0U) {
            setRegister(word_offset, triggers & ~1U);
            enterBurst(now);
            reschedule();
        }
        return;
    }
    if (word_offset == regDllcr) {
        const std::uint32_t written = value & write_mask;
        const std::uint32_t stored = value & ~dllcrCal;
        setRegister(word_offset, stored);
        if ((written & dllcrCal) != 0U) {
            beginDllCalibration(now);
            reschedule();
            return;
        }
        if ((stored & dllcrCalen) != 0U) {
            armDllPeriodicCalibration(now);
        } else {
            dll_periodic_armed_ = false;
        }
        reschedule();
        return;
    }
    if (word_offset == regFltinr1 || word_offset == regFltinr2) {
        std::uint32_t merged = value;
        for (std::uint32_t group = 0U; group < 2U; ++group) {
            const std::uint32_t shift = group * 8U;
            if (((previous >> shift) & 0x80U) != 0U) {
                merged = (merged & ~(0xffU << shift)) | (previous & (0xffU << shift));
            }
        }
        setRegister(word_offset, merged);
        return;
    }
    if (word_offset == regEecr1 || word_offset == regEecr2
        || word_offset == regEecr3
        || (word_offset >= regAdc1 && word_offset <= regAdc4)
        || word_offset == regAdcer || word_offset == regAdcur
        || word_offset == regAdcps1 || word_offset == regAdcps2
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
    master_runtime_.period_shadow = registerValue(regMper) & 0xffffU;
    master_runtime_.repetition_shadow = registerValue(regMrep) & 0xffU;

    for (std::uint32_t unit = 0U; unit < unitCount; ++unit) {
        auto& runtime = unit_runtime_[unit];
        runtime = UnitRuntime{};
        runtime.counter.epoch_ns = now;
        runtime.counter.epoch_value =
            registerValue(unitBase(unit) + relCnt) & 0xffffU;
        runtime.period_shadow = registerValue(unitBase(unit) + relPer) & 0xffffU;
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            runtime.compare_shadow[index] =
                registerValue(unitBase(unit) + compareOffset(index)) & 0xffffU;
            burst_latched_[unit][index] = runtime.compare_shadow[index];
        }
        runtime.repetition_shadow =
            registerValue(unitBase(unit) + relRep) & 0xffU;
        runtime.dt_shadow = registerValue(unitBase(unit) + relDt);
        runtime.dt_active = runtime.dt_shadow;
    }
    burst_active_ = false;
    burst_idle_ = false;
    burst_counter_ = 0U;
    bmcmpr_shadow_ = registerValue(regBmcmpr) & 0xffffU;
    bmper_shadow_ = registerValue(regBmper) & 0xffffU;
    fault_inputs_ = 0U;
    fault_active_mask_ = 0U;
    for (auto& event : fault_filter_events_) {
        if (event) event->cancel();
    }
    fault_level_valid_.fill(false);
    fault_filter_sequence_.fill(0U);
    external_inputs_ = 0U;
    dll_flags_ = 0U;
    dll_calibrating_ = false;
    dll_ready_ns_ = 0U;
    dll_next_calibration_ns_ = 0U;
    dll_periodic_armed_ = false;
    adc_post_count_.fill(0U);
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
    const auto& runtime = unit_runtime_[unit].outputs[output];
    return runtime.active && !runtime.fault && !runtime.idle;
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
    const auto& runtime = unit_runtime_[unit].outputs[output];
    if (runtime.fault) {
        const std::uint32_t fault_state = output == 0U
            ? (out >> outFault1Shift) & 0x3U
            : (out >> outFault2Shift) & 0x3U;
        if (fault_state == 3U) return false; // high-Z
        const bool active = fault_state == 1U;
        return active != polarity;
    }
    if (runtime.idle) {
        const bool idle_active = output == 0U ? (out & outIdles1) != 0U
                                              : (out & outIdles2) != 0U;
        return idle_active != polarity;
    }
    return runtime.active != polarity;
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
