#include "fil/stm32g4/peripheral.hpp"
#include "fil/sim/wide_arith.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t cr1 = 0x00, cr2 = 0x04, smcr = 0x08, dier = 0x0c, sr = 0x10, egr = 0x14;
constexpr std::uint32_t ccmr1 = 0x18, ccmr2 = 0x1c, ccer = 0x20, cnt = 0x24, psc = 0x28, arr = 0x2c;
constexpr std::uint32_t rcr = 0x30, ccr1 = 0x34, bdtr = 0x44, ccr5 = 0x48, ccr6 = 0x4c, ccmr3 = 0x50;
constexpr std::uint32_t dtr2 = 0x54, ecr = 0x58, tisel = 0x5c, af1 = 0x60, af2 = 0x64, or1 = 0x68;
constexpr std::uint32_t dcr = 0x3dc, dmar = 0x3e0, register_block_size = 0x3e4;

constexpr std::uint32_t cr1_cen = 1U << 0U, cr1_udis = 1U << 1U, cr1_urs = 1U << 2U;
constexpr std::uint32_t cr1_opm = 1U << 3U, cr1_dir = 1U << 4U, cr1_cms = 3U << 5U, cr1_arpe = 1U << 7U;
constexpr std::uint32_t dier_uie = 1U << 0U, dier_ccie = 1U << 1U, dier_bie = 1U << 7U;
constexpr std::uint32_t dier_ude = 1U << 8U, dier_ccde = 1U << 9U, dier_comde = 1U << 13U, dier_tde = 1U << 14U;
constexpr std::uint32_t sr_uif = 1U << 0U, sr_ccif_mask = 0x1eU, sr_tif = 1U << 6U;
constexpr std::uint32_t sr_bif = 1U << 7U, sr_b2if = 1U << 8U, sr_ccof = 1U << 9U;
constexpr std::uint32_t sr_writable_mask = 0x0003ffffU;
constexpr std::uint32_t sr_advanced_irq_mask = sr_uif | (1U << 5U) | sr_tif | sr_bif | sr_b2if;
constexpr std::uint32_t dier_advanced_irq_mask = dier_uie | (1U << 5U) | dier_bie | (1U << 6U);
constexpr std::uint32_t bdtr_lock_shift = 8U, bdtr_lock_mask = 3U;
constexpr std::uint32_t bdtr_ossi = 1U << 10U, bdtr_ossr = 1U << 11U, bdtr_bke = 1U << 12U;
constexpr std::uint32_t bdtr_bkp = 1U << 13U, bdtr_aoe = 1U << 14U, bdtr_moe = 1U << 15U;
constexpr std::uint32_t bdtr_bkf_shift = 16U, bdtr_bkf_mask = 0xfU;
constexpr std::uint32_t bdtr_bk2e = 1U << 24U, bdtr_bk2p = 1U << 25U;
constexpr std::uint32_t bdtr_bkdsrm = 1U << 26U, bdtr_bk2dsrm = 1U << 27U;
constexpr std::uint32_t bdtr_bkbid = 1U << 28U, bdtr_bk2bid = 1U << 29U;
constexpr std::uint32_t dtr2_dtae = 1U << 16U, dtr2_dtpe = 1U << 17U;

constexpr std::array<std::int8_t, 16> encoder_delta{
    0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0,
};

constexpr std::uint32_t mergeBits(std::uint32_t v, std::uint32_t prev, std::uint32_t mask) noexcept {
    return (v & ~mask) | (prev & mask);
}
constexpr std::uint32_t ccrOffset(std::uint32_t ch) noexcept {
    return ch < 4U ? (ccr1 + ch * 4U) : (ch == 4U ? ccr5 : ccr6);
}
constexpr std::uint32_t compareFlagBit(std::uint32_t ch) noexcept {
    return ch < 4U ? (1U << (ch + 1U)) : (1U << (ch + 12U));
}
constexpr TimerDmaRequest compareDmaRequest(std::uint32_t ch) noexcept {
    return static_cast<TimerDmaRequest>(static_cast<std::uint8_t>(TimerDmaRequest::Compare1) + ch);
}
constexpr std::uint32_t slaveMode(std::uint32_t v) noexcept { return (v & 7U) | (((v >> 16U) & 1U) << 3U); }
constexpr std::uint32_t triggerSource(std::uint32_t v) noexcept { return (v >> 4U) & 7U; }
constexpr std::uint32_t clockDivision(std::uint32_t v) noexcept { return 1U << ((v >> 8U) & 3U); }
constexpr bool breakArmed(std::uint32_t bdtr_val, std::uint32_t bid, std::uint32_t dsrm) noexcept {
    return (bdtr_val & bid) == 0U || (bdtr_val & dsrm) == 0U;
}
constexpr std::uint32_t outputIdleBit(std::uint32_t ch, bool comp) noexcept {
    return ch < 4U ? (1U << (8U + ch * 2U + (comp ? 1U : 0U))) : (ch == 4U ? (1U << 16U) : (1U << 18U));
}

std::optional<std::uint32_t> channelForCcrOffset(const std::uint32_t offset) noexcept {
    if (offset >= ccr1 && offset <= ccr1 + 12U && ((offset - ccr1) & 3U) == 0U) return (offset - ccr1) / 4U;
    if (offset == ccr5) return 4U;
    if (offset == ccr6) return 5U;
    return std::nullopt;
}

TimerChannelMode modeFromCode(const std::uint32_t code) noexcept {
    static constexpr std::array<TimerChannelMode, 8> modes{
        TimerChannelMode::Frozen, TimerChannelMode::ActiveOnMatch, TimerChannelMode::InactiveOnMatch,
        TimerChannelMode::Toggle, TimerChannelMode::ForcedInactive, TimerChannelMode::ForcedActive,
        TimerChannelMode::Pwm1, TimerChannelMode::Pwm2,
    };
    return modes[code & 7U];
}

std::uint32_t filterSamples(const std::uint32_t code) noexcept {
    static constexpr std::array<std::uint8_t, 16> samples{
        0U, 2U, 4U, 8U, 6U, 8U, 6U, 8U, 6U, 8U, 5U, 6U, 8U, 5U, 6U, 8U,
    };
    return samples[code & 0x0fU];
}

bool isAdvancedTimerName(const std::string_view name) noexcept {
    return name == "TIM1" || name == "TIM8" || name == "TIM15"
        || name == "TIM16" || name == "TIM17" || name == "TIM20";
}

std::uint32_t deadTimeTicks(const std::uint32_t dtg) noexcept {
    if (dtg < 0x80U) return dtg;
    if (dtg < 0xc0U) return (64U + (dtg & 0x3fU)) * 2U;
    if (dtg < 0xe0U) return (32U + (dtg & 0x1fU)) * 8U;
    return (32U + (dtg & 0x1fU)) * 16U;
}

sim::SimTimeNs durationForTicks(const std::uint64_t ticks, const std::uint64_t frequency_hz,
                                const std::uint64_t prescaler = 1U) noexcept {
    constexpr auto max_ns = std::numeric_limits<sim::SimTimeNs>::max();
    if (frequency_hz == 0U) return max_ns;
    const std::uint64_t step = std::max<std::uint64_t>(prescaler, 1U);
    if (step > std::numeric_limits<std::uint64_t>::max() / 1'000'000'000U) return max_ns;
    const sim::WideQuotient dur = sim::wideMulDiv(ticks, step * 1'000'000'000U, frequency_hz);
    return std::max<sim::SimTimeNs>(dur.low + (dur.rem != 0U ? 1U : 0U), 1U);
}

struct PhaseAdvance {
    std::uint64_t ticks, epoch_phase, prescaler_rem;
    bool overflow;
};

PhaseAdvance advancePrescalerPhase(const sim::SimTimeNs elapsed_ns, const std::uint64_t clock_hz,
                                   const std::uint64_t epoch_phase, const std::uint64_t prescaler_rem,
                                   const std::uint32_t psc_val) noexcept {
    sim::WideProduct product = sim::wideMultiply(elapsed_ns, clock_hz);
    product.low += epoch_phase;
    product.high += (product.low < epoch_phase) ? 1U : 0U;
    const sim::WideQuotient elapsed = sim::wideDivide(product, 1'000'000'000U);
    const std::uint64_t total_low = prescaler_rem + elapsed.low;
    const sim::WideQuotient ticks = sim::wideDivide(
        {elapsed.high + ((total_low < prescaler_rem) ? 1U : 0U), total_low},
        static_cast<std::uint64_t>(psc_val) + 1U);
    return {ticks.low, elapsed.rem, ticks.rem,
            ticks.high != 0U || ticks.low == std::numeric_limits<std::uint64_t>::max()};
}

std::uint64_t breakFilterClockHz(const std::uint32_t code, const std::uint64_t timer_clock_hz,
                                 const std::uint32_t ckd_divider) noexcept {
    if (timer_clock_hz == 0U || code < 4U) return timer_clock_hz;
    const std::uint64_t div = static_cast<std::uint64_t>(std::max<std::uint32_t>(1U, ckd_divider))
        * (std::uint64_t{1} << (1U + (code - 4U) / 2U));
    return std::max<std::uint64_t>(1U, timer_clock_hz / div);
}

std::uint32_t nextDmarTarget(const std::uint32_t dcr_val, std::uint32_t& dm_index) noexcept {
    const std::uint32_t target = (dcr_val & 0x1fU) * 4U + dm_index * 4U;
    dm_index = (dm_index + 1U) % (((dcr_val >> 8U) & 0x1fU) + 1U);
    return target;
}

struct TimerChannelExtras {
    bool break_dead_time_active{false}, idle_uses_off_state{false}, high_z{false};
};

struct TimerExtras {
    std::array<TimerChannelExtras, 6> channels{};
    std::unique_ptr<sim::ScheduledEvent> break1_event;
    bool break1_level{true}, break2_level{true};
    bool break1_filtered{false}, break2_filtered{false};
    bool break1_previous{false}, break2_previous{false};
    bool bdtr_written{false};
    std::uint32_t dtgf_ticks{0}, dm_index{0};
    std::uint64_t break1_sequence{0};
    explicit TimerExtras(sim::EventLoop* loop)
        : break1_event(std::make_unique<sim::ScheduledEvent>(loop)) {}
};

std::unordered_map<const TimerPeripheral*, TimerExtras> timer_extras;
TimerExtras& extrasFor(const TimerPeripheral* const timer) { return timer_extras.at(timer); }

} // namespace

TimerPeripheral::TimerPeripheral(std::string name, const std::uint64_t input_clock_hz,
                                 sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), register_block_size, event_loop, trace),
      input_clock_hz_(input_clock_hz), timer_event_(event_loop) {
    timer_extras.emplace(this, TimerExtras(event_loop));
    advanced_timer_ = isAdvancedTimerName(this->name());
    for (auto& ev : dead_time_events_) ev = std::make_unique<sim::ScheduledEvent>(event_loop);
    setResetValue(arr, 0xffffU);
    reset();
}

TimerPeripheral::~TimerPeripheral() {
    if (const auto it = timer_extras.find(this); it != timer_extras.end()) {
        if (it->second.break1_event) it->second.break1_event->cancel();
        timer_extras.erase(it);
    }
}

void TimerPeripheral::setInputClockHz(const std::uint64_t frequency_hz) {
    const auto now = currentTime();
    const std::uint32_t current = liveCounterAt(now);
    if (frequency_hz == 0U) {
        rephase(now, current);
        input_clock_hz_ = 0U;
        pending_update_ = false;
        pending_compare_mask_ = 0U;
        cancelTimerEvents();
        return;
    }
    captureCounter();
    input_clock_hz_ = frequency_hz;
    counter_epoch_ns_ = now;
    counter_epoch_value_ = current;
    counter_epoch_phase_ = prescaler_remainder_ = 0U;
    setRegister(cnt, current);
    scheduleNextEvent();
    refreshOutputs(now, -1, false);
}

void TimerPeripheral::setInterruptCallback(InterruptCallback cb) { interrupt_callback_ = std::move(cb); }
void TimerPeripheral::setUpdateCallback(UpdateCallback cb) { update_callback_ = std::move(cb); }
void TimerPeripheral::setCompareCallback(CompareCallback cb) { compare_callback_ = std::move(cb); }
void TimerPeripheral::setCaptureCallback(CaptureCallback cb) { capture_callback_ = std::move(cb); }
void TimerPeripheral::setTriggerCallback(TriggerCallback cb) { trigger_callback_ = std::move(cb); }
void TimerPeripheral::setOutputCallback(OutputCallback cb) { output_callback_ = std::move(cb); }
void TimerPeripheral::setDmaRequestCallback(DmaRequestCallback cb) { dma_request_callback_ = std::move(cb); }
void TimerPeripheral::setIrqLayout(const TimerIrqLayout layout) { irq_layout_ = layout; refreshInterruptLevel(); }
TimerChannelState TimerPeripheral::channelState(const std::uint32_t ch) const noexcept {
    return ch < channel_count ? channels_[ch] : TimerChannelState{};
}
bool TimerPeripheral::channelOutput(const std::uint32_t ch) const noexcept {
    return ch < channel_count && channels_[ch].output_level;
}
bool TimerPeripheral::complementaryOutput(const std::uint32_t ch) const noexcept {
    return ch < channel_count && channels_[ch].complementary_level;
}

std::uint32_t TimerPeripheral::loadRegister(const std::uint32_t word_offset,
                                            const mem::AccessContext& context) {
    if (word_offset == cnt) {
        const std::uint32_t value = liveCounter();
        setRegister(cnt, value);
        return value;
    }
    if (word_offset == dmar) {
        const std::uint32_t target = nextDmarTarget(registerValue(dcr), extrasFor(this).dm_index);
        return (target != dmar && target < 0x80U) ? loadRegister(target, context) : 0U;
    }
    if (const auto ch = channelForCcrOffset(word_offset)) {
        auto& st = channels_[*ch];
        if (st.capture_mode && *ch < 4U) {
            setRegister(sr, registerValue(sr) & ~(1U << (*ch + 1U)));
            st.capture_pending = false;
            refreshInterruptLevel();
        }
        return st.capture_mode ? st.captured : st.ccr;
    }
    return registerValue(word_offset);
}

void TimerPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                    const std::uint32_t value, const std::uint32_t write_mask,
                                    const mem::AccessContext& context) {
    const auto now = currentTime();
    const auto lockLevel = [&] { return (registerValue(bdtr) >> bdtr_lock_shift) & bdtr_lock_mask; };
    auto& extra = extrasFor(this);

    switch (word_offset) {
    case cr1: {
        captureCounter();
        const bool was_enabled = enabled_;
        setRegister(cr1, value);
        applyControl(value, now);
        if (was_enabled && !enabled_) restart_pending_ = true;
        refreshOutputs(now, -1, false);
        scheduleNextEvent();
        return;
    }
    case cr2: {
        const std::uint32_t merged = lockLevel() >= 1U ? mergeBits(value, previous, 0x0007ff00U) : value;
        setRegister(cr2, merged);
        mms_ = (merged >> 4U) & 7U;
        if (mms_ == 1U && enabled_) emitTrigger(1U, now);
        scheduleNextEvent();
        return;
    }
    case smcr: {
        captureCounter();
        setRegister(smcr, value);
        smcr_ = value;
        resetEncoderState();
        selected_trigger_level_ = trigger_inputs_[triggerSource(smcr_)];
        const std::uint32_t sms = slaveMode(smcr_);
        if (sms == 5U || sms == 6U || sms == 8U || sms == 9U) {
            enabled_ = enabled_ && selected_trigger_level_ && (registerValue(cr1) & cr1_cen) != 0U;
        }
        scheduleNextEvent();
        return;
    }
    case dier:
        setRegister(dier, value);
        refreshInterruptLevel();
        return;
    case sr: {
        std::uint32_t kept = previous & (value | ~write_mask);
        if (extra.break1_filtered && break_enabled_) kept |= sr_bif;
        if (extra.break2_filtered && break_enabled_ && (registerValue(bdtr) & bdtr_bk2e) != 0U) kept |= sr_b2if;
        setRegister(sr, kept & sr_writable_mask);
        refreshInterruptLevel();
        return;
    }
    case egr: {
        const std::uint32_t pulses = value & write_mask;
        setRegister(egr, 0U);
        const auto tripBreak = [&] {
            moe_ = false;
            setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe);
            forceOutputsIdle(now);
        };
        if ((pulses & 1U) != 0U) processUpdate(true, now);
        for (std::uint32_t ch = 0U; ch < 4U; ++ch) {
            if ((pulses & (1U << (ch + 1U))) != 0U) processCompare(ch, now);
        }
        if ((pulses & (1U << 5U)) != 0U) {
            extra.dm_index = 0U;
            setRegister(sr, registerValue(sr) | (1U << 5U));
            refreshOutputs(now, -1, false);
            refreshInterruptLevel();
            if ((registerValue(dier) & dier_comde) != 0U) emitDmaRequest(TimerDmaRequest::Commutation, now);
        }
        if ((pulses & (1U << 6U)) != 0U) {
            extra.dm_index = 0U;
            setRegister(sr, registerValue(sr) | sr_tif);
            emitTrigger(mms_, now);
            refreshInterruptLevel();
            if ((registerValue(dier) & dier_tde) != 0U) emitDmaRequest(TimerDmaRequest::Trigger, now);
        }
        if ((pulses & (1U << 7U)) != 0U) {
            setRegister(sr, registerValue(sr) | sr_bif);
            extra.break1_filtered = extra.break1_previous = break_state_ = true;
            if (break_enabled_) tripBreak();
            refreshInterruptLevel();
        }
        if ((pulses & (1U << 8U)) != 0U) {
            setRegister(sr, registerValue(sr) | sr_b2if);
            if ((registerValue(bdtr) & bdtr_bk2e) != 0U) {
                extra.break2_filtered = extra.break2_previous = break_state_ = true;
                tripBreak();
            }
            refreshInterruptLevel();
        }
        scheduleNextEvent();
        return;
    }
    case ccmr1: case ccmr2: case ccmr3: case ccer: {
        const bool is_ccer = word_offset == ccer;
        setRegister(word_offset, lockLevel() >= (is_ccer ? 2U : 3U)
            ? mergeBits(value, previous, is_ccer ? 0x00aaaaaaU : 0x00007878U) : value);
        refreshChannelConfig();
        refreshOutputs(now, -1, false);
        if (!is_ccer) scheduleNextEvent();
        return;
    }
    case cnt: rephase(now, value); scheduleNextEvent(); refreshOutputs(now, -1, false); return;
    case psc:
        captureCounter();
        setRegister(psc, value);
        if (!enabled_) psc_ = value;
        scheduleNextEvent();
        return;
    case arr:
        captureCounter();
        arr_shadow_ = value;
        if (!arpe_) arr_ = value;
        setRegister(arr, value);
        scheduleNextEvent();
        return;
    case rcr: setRegister(rcr, value); rcr_ = repetition_ = value; return;
    case bdtr: {
        std::uint32_t merged = value;
        if (extra.bdtr_written) {
            const std::uint32_t prev_lock = (previous >> bdtr_lock_shift) & bdtr_lock_mask;
            merged = prev_lock != 0U ? previous
                                     : mergeBits(merged, previous, bdtr_lock_mask << bdtr_lock_shift);
        }
        extra.bdtr_written = true;
        setRegister(bdtr, merged);
        applyBdtr(merged, now);
        refreshChannelConfig();
        if (advanced_timer_ && (!moe_ || break_state_)) forceOutputsIdle(now);
        else refreshOutputs(now, -1, false);
        return;
    }
    case dtr2:
        setRegister(dtr2, value);
        if (!((value & dtr2_dtpe) != 0U && enabled_)) {
            dead_time_ticks_ = deadTimeTicks(registerValue(bdtr) & 0xffU);
            extra.dtgf_ticks = deadTimeTicks(value & 0xffU);
        }
        return;
    case dcr: case dmar:
        if (word_offset == dmar) {
            const std::uint32_t target = nextDmarTarget(registerValue(dcr), extra.dm_index);
            if (target != dmar && target < 0x80U) {
                storeRegister(target, registerValue(target), value, write_mask, context);
            }
        }
        setRegister(word_offset, value);
        return;
    case ecr: case tisel: case af1: case af2: case or1: setRegister(word_offset, value); return;
    default:
        if (const auto ch = channelForCcrOffset(word_offset)) {
            auto& st = channels_[*ch];
            setRegister(word_offset, value);
            if (!st.capture_mode) {
                st.ccr_shadow = value;
                if (!st.preload) st.ccr = value;
                scheduleNextEvent();
                refreshOutputs(now, -1, false);
            }
        }
        return;
    }
}

void TimerPeripheral::onReset() {
    auto& extra = extrasFor(this);
    if (extra.break1_event) extra.break1_event->cancel();
    extra = TimerExtras(eventLoop());
    cancelTimerEvents();
    enabled_ = one_pulse_ = center_aligned_ = arpe_ = udis_ = urs_ = false;
    direction_up_ = counting_up_ = break_input_level_ = true;
    psc_ = registerValue(psc);
    arr_ = arr_shadow_ = registerValue(arr);
    rcr_ = repetition_ = registerValue(rcr);
    counter_epoch_ns_ = currentTime();
    counter_epoch_value_ = registerValue(cnt);
    counter_epoch_phase_ = prescaler_remainder_ = 0U;
    pending_update_ = restart_pending_ = break_state_ = false;
    pending_compare_mask_ = 0U;
    smcr_ = registerValue(smcr);
    trigger_inputs_.fill(false);
    selected_trigger_level_ = encoder_initialized_ = encoder_ti1_level_ = encoder_ti2_level_ = false;
    mms_ = (registerValue(cr2) >> 4U) & 7U;
    channels_.fill({});
    refreshChannelConfig();
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        channels_[ch].ccr = channels_[ch].ccr_shadow = channels_[ch].captured = registerValue(ccrOffset(ch));
    }
    applyBdtr(registerValue(bdtr), currentTime());
    forceOutputsIdle(currentTime());
    refreshInterruptLevel();
    scheduleNextEvent();
}

void TimerPeripheral::applyControl(const std::uint32_t control, const sim::SimTimeNs now) {
    const bool was_enabled = enabled_, was_center = center_aligned_;
    enabled_ = (control & cr1_cen) != 0U;
    one_pulse_ = (control & cr1_opm) != 0U;
    urs_ = (control & cr1_urs) != 0U;
    udis_ = (control & cr1_udis) != 0U;
    arpe_ = (control & cr1_arpe) != 0U;
    center_aligned_ = (control & cr1_cms) != 0U;
    if (!center_aligned_ && !encoderMode()) direction_up_ = (control & cr1_dir) == 0U;
    if (!center_aligned_ || !was_enabled || !was_center) counting_up_ = direction_up_;
    if (enabled_) {
        const std::uint32_t sms = slaveMode(smcr_);
        if (sms == 5U || sms == 9U) enabled_ = selected_trigger_level_;
        else if (sms == 6U || sms == 8U) enabled_ = false;
    }
    if (!enabled_) { timer_event_.cancel(); pending_update_ = false; pending_compare_mask_ = 0U; return; }
    if (!was_enabled) {
        for (auto& ch : channels_) ch.compare_armed = true;
        if (mms_ == 1U) emitTrigger(1U, now);
    }
}

void TimerPeripheral::applyBdtr(const std::uint32_t value, const sim::SimTimeNs) {
    auto& extra = extrasFor(this);
    ossi_ = (value & bdtr_ossi) != 0U;
    ossr_ = (value & bdtr_ossr) != 0U;
    break_enabled_ = advanced_timer_ && (value & bdtr_bke) != 0U;
    break_polarity_ = (value & bdtr_bkp) != 0U;
    automatic_output_ = (value & bdtr_aoe) != 0U;
    moe_ = (value & bdtr_moe) != 0U;
    if (!((registerValue(dtr2) & dtr2_dtpe) != 0U && enabled_)) {
        dead_time_ticks_ = deadTimeTicks(value & 0xffU);
        extra.dtgf_ticks = deadTimeTicks(registerValue(dtr2) & 0xffU);
    }
    for (auto& ch : channels_) ch.idle_off_state = ossi_;
    extra.break1_previous = extra.break1_filtered = break_enabled_
        && (extra.break1_level == break_polarity_) && breakArmed(value, bdtr_bkbid, bdtr_bkdsrm);
    extra.break2_previous = extra.break2_filtered = (value & bdtr_bk2e) != 0U
        && (extra.break2_level == ((value & bdtr_bk2p) != 0U))
        && breakArmed(value, bdtr_bk2bid, bdtr_bk2dsrm);
    break_state_ = extra.break1_filtered || extra.break2_filtered;
    if (break_state_) { moe_ = false; setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe); }
}

void TimerPeripheral::refreshChannelConfig() {
    const std::uint32_t ccer_val = registerValue(ccer);
    const std::array<std::uint32_t, 3> words{registerValue(ccmr1), registerValue(ccmr2), registerValue(ccmr3)};
    const auto pol = [&](std::uint32_t bit) {
        return (ccer_val & (1U << bit)) != 0U ? TimerPolarity::ActiveLow : TimerPolarity::ActiveHigh;
    };
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        auto& st = channels_[ch];
        const std::uint32_t cfg = (words[ch / 2U] >> ((ch % 2U) * 8U)) & 0xffU;
        const auto prev_psc = st.input_prescaler, prev_flt = st.input_filter;
        st.capture_mode = ch < 4U && (cfg & 3U) != 0U;
        if (st.capture_mode) {
            st.input_prescaler = static_cast<std::uint8_t>((cfg >> 2U) & 3U);
            st.input_filter = static_cast<std::uint8_t>((cfg >> 4U) & 0x0fU);
            st.mode = TimerChannelMode::Frozen;
            st.preload = st.fast_enable = false;
            if (st.input_prescaler != prev_psc || st.input_filter != prev_flt) {
                st.pending_edge = false;
                st.filter_samples = st.prescaler_phase = 0U;
            }
        } else {
            st.fast_enable = (cfg & (1U << 2U)) != 0U;
            st.preload = (cfg & (1U << 3U)) != 0U;
            st.mode = modeFromCode(cfg >> 4U);
        }
        const std::uint32_t s = ch * 4U;
        st.enabled = (ccer_val & (1U << s)) != 0U;
        st.polarity = pol(s + 1U);
        st.complementary = (ccer_val & (1U << (s + 2U))) != 0U;
        st.complementary_polarity = pol(s + 3U);
        st.idle_off_state = ossi_;
        if (!st.enabled) st.output_active = false;
    }
}

void TimerPeripheral::refreshInterruptLevel() {
    const std::uint32_t status = registerValue(sr), enable = registerValue(dier);
    const bool adv = (((status & sr_advanced_irq_mask) & (enable & dier_advanced_irq_mask)) != 0U)
        || ((status & sr_b2if) != 0U && (enable & dier_bie) != 0U);
    const bool cmp = ((status & sr_ccif_mask) & (enable & sr_ccif_mask)) != 0U;
    const bool combined = irq_layout_ == TimerIrqLayout::Combined;
    setInterruptLevel(0U, combined ? (adv || cmp) : adv);
    setInterruptLevel(1U, combined ? false : cmp);
}

std::uint64_t TimerPeripheral::counterTicksSinceEpoch(const sim::SimTimeNs now) const noexcept {
    if (input_clock_hz_ == 0U) return 0U;
    const auto adv = advancePrescalerPhase(
        now > counter_epoch_ns_ ? now - counter_epoch_ns_ : 0U,
        input_clock_hz_, counter_epoch_phase_, prescaler_remainder_, psc_);
    return adv.overflow ? std::numeric_limits<std::uint64_t>::max() : adv.ticks;
}

std::uint32_t TimerPeripheral::liveCounterAt(const sim::SimTimeNs now) const noexcept {
    if (!enabled_ || input_clock_hz_ == 0U || encoderMode() || slaveMode(smcr_) == 7U) {
        return counter_epoch_value_;
    }
    if (center_aligned_ && arr_ > 0U) {
        const std::uint64_t period2 = static_cast<std::uint64_t>(arr_) * 2U;
        const std::uint64_t phase = counting_up_
            ? static_cast<std::uint64_t>(counter_epoch_value_)
            : (period2 - static_cast<std::uint64_t>(counter_epoch_value_)) % period2;
        const std::uint64_t pos = (phase + counterTicksSinceEpoch(now)) % period2;
        return static_cast<std::uint32_t>(pos <= arr_ ? pos : period2 - pos);
    }
    const std::uint64_t period = static_cast<std::uint64_t>(arr_) + 1U;
    const std::uint64_t ticks = counterTicksSinceEpoch(now) % period;
    return static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(counter_epoch_value_) + (direction_up_ ? ticks : period - ticks)) % period);
}

void TimerPeripheral::rephase(const sim::SimTimeNs now, const std::uint32_t value) {
    const auto adv = advancePrescalerPhase(
        now > counter_epoch_ns_ ? now - counter_epoch_ns_ : 0U,
        input_clock_hz_, counter_epoch_phase_, prescaler_remainder_, psc_);
    counter_epoch_phase_ = adv.epoch_phase;
    prescaler_remainder_ = adv.prescaler_rem;
    counter_epoch_ns_ = now;
    counter_epoch_value_ = value;
    setRegister(cnt, value);
    for (auto& ch : channels_) ch.compare_armed = true;
}

void TimerPeripheral::captureCounter() { const auto now = currentTime(); rephase(now, liveCounterAt(now)); }

void TimerPeripheral::cancelTimerEvents() noexcept {
    timer_event_.cancel();
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        dead_time_events_[ch]->cancel();
        ++channels_[ch].dead_time_generation;
    }
}

void TimerPeripheral::scheduleNextEvent() {
    timer_event_.cancel();
    pending_update_ = false;
    pending_compare_mask_ = 0U;
    if (!enabled_ || eventLoop() == nullptr || input_clock_hz_ == 0U || encoderMode()
        || slaveMode(smcr_) == 7U) return;

    const std::uint64_t period = static_cast<std::uint64_t>(arr_) + 1U;
    const std::uint32_t position = liveCounterAt(currentTime());
    const std::uint64_t pos = position;
    const bool centered = center_aligned_ && arr_ > 0U;

    std::uint64_t update_delta = centered
        ? std::max<std::uint64_t>(counting_up_ ? (arr_ - position) : position, 1U)
        : (direction_up_ ? (period - pos) : (pos + 1U));
    if (!centered && update_delta == 0U) update_delta = period;
    if (restart_pending_ && !centered && direction_up_ && pos > 0U && pos < arr_ && update_delta > 1U) {
        --update_delta;
    }

    std::uint64_t best = update_delta;
    std::uint32_t compare_mask = 0U;
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        const auto& st = channels_[ch];
        if (!st.compare_armed || st.capture_mode || st.ccr > arr_) continue;
        if (!compareEligible(ch) && st.ccr == 0U) continue;
        const std::uint64_t target = st.ccr;
        std::uint64_t delta = 0U;
        if (centered) {
            if (counting_up_ ? (target <= pos) : (target >= pos)) continue;
            delta = counting_up_ ? (target - pos) : (pos - target);
        } else {
            delta = direction_up_ ? (target > pos ? target - pos : period - pos + target)
                                  : (target < pos ? pos - target : pos + period - target);
            if (delta == 0U) delta = period;
        }
        if (delta < best) { best = delta; compare_mask = 1U << ch; }
        else if (delta == best) compare_mask |= 1U << ch;
    }

    pending_update_ = best == update_delta || compare_mask == 0U;
    pending_compare_mask_ = compare_mask;
    if (pending_update_) restart_pending_ = false;
    const sim::SimTimeNs delay =
        durationForTicks(best, input_clock_hz_, static_cast<std::uint64_t>(psc_) + 1U);
    if (delay != std::numeric_limits<sim::SimTimeNs>::max()) {
        static_cast<void>(timer_event_.scheduleAfter(delay, [this] { handleTimerEvent(); }));
    }
}

bool TimerPeripheral::compareEligible(const std::uint32_t ch) const noexcept {
    const auto& st = channels_[ch];
    return !st.capture_mode && (st.mode != TimerChannelMode::Frozen || st.enabled || st.complementary
                                || (ch < 4U && (registerValue(dier) & (dier_ccie << ch)) != 0U));
}

void TimerPeripheral::handleTimerEvent() {
    const auto now = currentTime();
    const std::uint32_t compare_mask = pending_compare_mask_;
    const bool update = pending_update_;
    pending_compare_mask_ = 0U;
    pending_update_ = false;
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        if ((compare_mask & (1U << ch)) != 0U) processCompare(ch, now);
    }
    if (update) processUpdate(false, now);
    else scheduleNextEvent();
}

void TimerPeripheral::processCompare(const std::uint32_t ch, const sim::SimTimeNs now) {
    extrasFor(this).dm_index = 0U;
    auto& st = channels_[ch];
    st.compare_armed = false;
    const std::uint32_t cms = (registerValue(cr1) >> 5U) & 3U;
    if (ch >= 4U || cms == 0U || cms == 3U || (cms == 1U && !counting_up_) || (cms == 2U && counting_up_)) {
        setRegister(sr, registerValue(sr) | compareFlagBit(ch));
    }
    const std::uint32_t counter = liveCounterAt(now);
    const std::uint32_t dier_val = registerValue(dier);
    const bool ccie = ch < 4U && (dier_val & (dier_ccie << ch)) != 0U;
    if (st.enabled || st.complementary || st.mode != TimerChannelMode::Frozen || ccie) {
        if (compare_callback_) compare_callback_(TimerCompareMatch{now, ch, counter, st.ccr});
        traceEvent("timer_compare", {
            {"channel", std::to_string(ch)}, {"counter", std::to_string(counter)},
            {"ccr", std::to_string(st.ccr)},
        });
    }
    refreshOutputs(now, static_cast<std::int32_t>(ch), false);
    refreshInterruptLevel();
    if (ccie && interrupt_callback_) interrupt_callback_();
    if (ch < 4U && (dier_val & (dier_ccde << ch)) != 0U) emitDmaRequest(compareDmaRequest(ch), now);
    if (mms_ == 3U && ch == 0U) emitTrigger(3U, now);
    if (mms_ >= 4U && mms_ <= 7U && ch == mms_ - 4U) emitTrigger(mms_, now);
}

void TimerPeripheral::processUpdate(const bool forced, const sim::SimTimeNs now,
                                    const bool encoder_wrap) {
    extrasFor(this).dm_index = 0U;
    const std::uint32_t before = (forced || center_aligned_) ? liveCounterAt(now) : arr_;
    const bool preload_allowed = !udis_;
    if (preload_allowed) {
        if (registerValue(psc) != psc_) {
            const auto adv = advancePrescalerPhase(
                now > counter_epoch_ns_ ? now - counter_epoch_ns_ : 0U,
                input_clock_hz_, counter_epoch_phase_, prescaler_remainder_, psc_);
            prescaler_remainder_ = adv.prescaler_rem;
            counter_epoch_phase_ = adv.epoch_phase;
        }
        reloadPreloads();
    }

    counter_epoch_ns_ = now;
    if (encoder_wrap) {
        counter_epoch_value_ = liveCounterAt(now);
    } else {
        if (center_aligned_) {
            counting_up_ = direction_up_ = forced || !counting_up_;
            setRegister(cr1, (registerValue(cr1) & ~cr1_dir) | (counting_up_ ? 0U : cr1_dir));
        }
        counter_epoch_value_ = direction_up_ ? 0U : arr_;
    }
    setRegister(cnt, counter_epoch_value_);

    if (!forced) {
        std::uint32_t flags = 0U;
        for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
            if (!channels_[ch].capture_mode && channels_[ch].ccr > arr_) flags |= compareFlagBit(ch);
        }
        if (flags != 0U) setRegister(sr, registerValue(sr) | flags);
    }

    bool update_boundary = true;
    if (forced || rcr_ == 0U || repetition_ == 0U) repetition_ = rcr_;
    else { --repetition_; update_boundary = false; }

    const bool update_transfer = preload_allowed && update_boundary;
    const bool update_event = update_transfer && (!urs_ || !forced);
    if (update_event) setRegister(sr, registerValue(sr) | sr_uif);
    refreshInterruptLevel();
    if (update_event && (registerValue(dier) & dier_ude) != 0U) emitDmaRequest(TimerDmaRequest::Update, now);

    if (advanced_timer_ && automatic_output_) {
        auto& extra = extrasFor(this);
        const bool input_active = (break_enabled_ && extra.break1_filtered)
            || ((registerValue(bdtr) & bdtr_bk2e) != 0U && extra.break2_filtered);
        if (!input_active) {
            break_state_ = extra.break1_previous = extra.break2_previous = false;
            moe_ = true;
            setRegister(bdtr, registerValue(bdtr) | bdtr_moe);
        }
    }

    for (auto& ch : channels_) ch.compare_armed = true;
    refreshOutputs(now, -1, true);
    if (retain_updates_) updates_.push_back(TimerUpdate{now, before});
    traceEvent("timer_update", {{"forced", forced ? "true" : "false"}});
    if (update_event && (registerValue(dier) & dier_uie) != 0U && interrupt_callback_) interrupt_callback_();
    if (update_callback_) update_callback_(now);
    if (update_transfer && (mms_ == 2U || (mms_ == 0U && forced))) emitTrigger(mms_, now);
    if (one_pulse_) {
        enabled_ = false;
        setRegister(cr1, registerValue(cr1) & ~cr1_cen);
        restart_pending_ = true;
    }
    scheduleNextEvent();
}

void TimerPeripheral::reloadPreloads() {
    arr_ = arr_shadow_;
    psc_ = registerValue(psc);
    prescaler_remainder_ = std::min<std::uint64_t>(prescaler_remainder_, static_cast<std::uint64_t>(psc_));
    dead_time_ticks_ = deadTimeTicks(registerValue(bdtr) & 0xffU);
    extrasFor(this).dtgf_ticks = deadTimeTicks(registerValue(dtr2) & 0xffU);
    for (auto& st : channels_) {
        if (st.preload && !st.capture_mode) { st.ccr = st.ccr_shadow; st.ocref = st.ocref_shadow; }
    }
}

void TimerPeripheral::refreshOutputs(const sim::SimTimeNs now, const std::int32_t compare_channel,
                                     const bool) {
    const std::uint32_t counter = liveCounterAt(now);
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        auto& st = channels_[ch];
        if (st.capture_mode) continue;
        const bool matched = compare_channel == static_cast<std::int32_t>(ch);
        bool desired = st.output_active;
        switch (st.mode) {
        case TimerChannelMode::Frozen: break;
        case TimerChannelMode::ActiveOnMatch: if (matched) desired = true; break;
        case TimerChannelMode::InactiveOnMatch: if (matched) desired = false; break;
        case TimerChannelMode::Toggle: if (matched) desired = !st.output_active; break;
        case TimerChannelMode::Pwm1: desired = counter < st.ccr; break;
        case TimerChannelMode::Pwm2: desired = counter >= st.ccr; break;
        case TimerChannelMode::ForcedActive: desired = true; break;
        case TimerChannelMode::ForcedInactive: desired = false; break;
        }
        st.ocref = st.ocref_shadow = desired;
        applyDeadTime(ch, desired, now);
    }
}

void TimerPeripheral::applyDeadTime(const std::uint32_t ch, const bool desired_main_active,
                                    const sim::SimTimeNs now) {
    auto& st = channels_[ch];
    auto& extra = extrasFor(this);
    const auto settle = [&](const bool main, const bool comp) {
        ++st.dead_time_generation;
        dead_time_events_[ch]->cancel();
        st.output_active = main;
        st.complementary_active = comp;
        publishOutput(ch, now);
    };

    if (advanced_timer_ && (!moe_ || break_state_)) { settle(false, false); return; }
    extra.channels[ch].idle_uses_off_state = extra.channels[ch].break_dead_time_active = false;
    const bool want_main = st.enabled && desired_main_active;
    const bool want_comp = st.complementary && (st.enabled ? !desired_main_active : desired_main_active);
    if (!(advanced_timer_ && st.enabled && st.complementary) || dead_time_ticks_ == 0U) {
        settle(want_main, want_comp);
        return;
    }
    if (want_main == st.output_active && want_comp == st.complementary_active) {
        publishOutput(ch, now);
        return;
    }

    ++st.dead_time_generation;
    dead_time_events_[ch]->cancel();
    const std::uint32_t ticks = (want_main || (registerValue(dtr2) & dtr2_dtae) == 0U)
        ? dead_time_ticks_ : extra.dtgf_ticks;
    const sim::SimTimeNs delay = durationForTicks(
        ticks, std::max<std::uint64_t>(1U, input_clock_hz_ / clockDivision(registerValue(cr1))));
    if (want_main && st.complementary_active) { st.complementary_active = false; publishOutput(ch, now); }
    else if (!want_main && st.output_active) { st.output_active = false; publishOutput(ch, now); }

    const std::uint64_t gen = st.dead_time_generation;
    static_cast<void>(dead_time_events_[ch]->scheduleAfter(delay, [this, ch, gen, want_main, want_comp] {
        auto& cur = channels_[ch];
        if (gen != cur.dead_time_generation) return;
        cur.output_active = want_main;
        cur.complementary_active = want_comp;
        publishOutput(ch, currentTime());
    }));
}

void TimerPeripheral::publishOutput(const std::uint32_t ch, const sim::SimTimeNs now) {
    auto& st = channels_[ch];
    auto& ch_extra = extrasFor(this).channels[ch];
    const auto activeLevel = [](bool active, TimerPolarity p) { return active == (p == TimerPolarity::ActiveHigh); };
    const auto offLevel = [](TimerPolarity p) { return p == TimerPolarity::ActiveLow; };

    bool main_high = false, comp_high = false, high_z = false;
    if (advanced_timer_ && (!moe_ || break_state_)) {
        if (ch_extra.break_dead_time_active || ch_extra.idle_uses_off_state) {
            main_high = offLevel(st.polarity);
            comp_high = st.complementary && offLevel(st.complementary_polarity);
        } else if (ossi_) {
            const std::uint32_t cr2_val = registerValue(cr2);
            main_high = (cr2_val & outputIdleBit(ch, false)) != 0U;
            comp_high = st.complementary && (cr2_val & outputIdleBit(ch, true)) != 0U;
        } else {
            high_z = true;
        }
    } else {
        if (st.enabled) main_high = activeLevel(st.output_active, st.polarity);
        else if (advanced_timer_ && ossr_) main_high = offLevel(st.polarity);
        else high_z = true;
        if (st.complementary) comp_high = activeLevel(st.complementary_active, st.complementary_polarity);
        else if (advanced_timer_ && ossr_) comp_high = offLevel(st.complementary_polarity);
    }
    if (main_high && comp_high && st.enabled && st.complementary) comp_high = false;
    ch_extra.high_z = high_z;

    const auto publish = [&](const bool comp, const bool high) {
        bool& published = comp ? st.complementary_level : st.output_level;
        if (high == published) return;
        published = high;
        if (output_callback_) output_callback_(ch, comp, high, now);
        if (tracePasses("timer_output")) {
            traceEvent("timer_output", {
                {"channel", std::to_string(ch)}, {"complementary", comp ? "true" : "false"},
                {"high", high ? "true" : "false"}, {"high_z", high_z ? "true" : "false"},
            });
        }
    };
    publish(false, main_high);
    publish(true, comp_high);
}

void TimerPeripheral::forceOutputsIdle(const sim::SimTimeNs now) {
    auto& extra = extrasFor(this);
    const bool break2_only = extra.break2_filtered && !extra.break1_filtered;
    const std::uint64_t dt_clk = std::max<std::uint64_t>(1U, input_clock_hz_ / clockDivision(registerValue(cr1)));
    for (std::uint32_t ch = 0U; ch < channel_count; ++ch) {
        auto& st = channels_[ch];
        auto& ch_extra = extra.channels[ch];
        st.output_active = st.complementary_active = false;
        ++st.dead_time_generation;
        dead_time_events_[ch]->cancel();
        ch_extra.idle_uses_off_state = break2_only;
        const bool use_dt = advanced_timer_ && ossi_ && dead_time_ticks_ != 0U && st.enabled && st.complementary;
        ch_extra.break_dead_time_active = use_dt;
        ch_extra.high_z = false;
        publishOutput(ch, now);
        if (!use_dt) continue;
        const std::uint64_t gen = st.dead_time_generation;
        static_cast<void>(dead_time_events_[ch]->scheduleAfter(
            durationForTicks(dead_time_ticks_, dt_clk), [this, ch, gen] {
                if (gen != channels_[ch].dead_time_generation) return;
                extrasFor(this).channels[ch].break_dead_time_active = false;
                publishOutput(ch, currentTime());
            }));
    }
    refreshInterruptLevel();
}

void TimerPeripheral::updateBreakState(const sim::SimTimeNs now) {
    auto& extra = extrasFor(this);
    const std::uint32_t bdtr_val = registerValue(bdtr);
    const bool active1 = break_enabled_ && breakArmed(bdtr_val, bdtr_bkbid, bdtr_bkdsrm) && extra.break1_filtered;
    const bool active2 = (bdtr_val & bdtr_bk2e) != 0U
        && breakArmed(bdtr_val, bdtr_bk2bid, bdtr_bk2dsrm) && extra.break2_filtered;
    const bool rising1 = active1 && !extra.break1_previous, rising2 = active2 && !extra.break2_previous;
    extra.break1_previous = active1;
    extra.break2_previous = active2;
    break_state_ = active1 || active2;
    if (!rising1 && !rising2) return;
    setRegister(sr, registerValue(sr) | (rising1 ? sr_bif : 0U) | (rising2 ? sr_b2if : 0U));
    if (advanced_timer_) {
        moe_ = false;
        setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe);
        forceOutputsIdle(now);
        refreshInterruptLevel();
        if ((registerValue(dier) & dier_bie) != 0U && interrupt_callback_) interrupt_callback_();
    }
    traceEvent("timer_break", {{"break1", rising1 ? "true" : "false"}, {"break2", rising2 ? "true" : "false"}});
}

void TimerPeripheral::emitTrigger(const std::uint32_t source, const sim::SimTimeNs now) {
    if (trigger_callback_) trigger_callback_(source, now);
    if (source != 0U && tracePasses("timer_trigger")) traceEvent("timer_trigger", {{"source", std::to_string(source)}});
}

void TimerPeripheral::emitDmaRequest(const TimerDmaRequest request, const sim::SimTimeNs now) {
    if (dma_request_callback_) dma_request_callback_(request, now);
}

void TimerPeripheral::doCapture(const std::uint32_t ch, const sim::SimTimeNs now) {
    if (ch >= 4U) return;
    auto& st = channels_[ch];
    const std::uint32_t captured = liveCounterAt(now);
    const std::uint32_t flag = 1U << (ch + 1U);
    if (st.capture_pending || (registerValue(sr) & flag) != 0U) {
        st.overcapture = true;
        setRegister(sr, registerValue(sr) | (sr_ccof << ch));
    }
    st.ccr = st.ccr_shadow = st.captured = captured;
    st.capture_pending = true;
    setRegister(ccrOffset(ch), captured);
    setRegister(sr, registerValue(sr) | flag);
    refreshInterruptLevel();
    if (capture_callback_) capture_callback_(TimerCaptureEvent{now, ch, captured, st.overcapture});
    traceEvent("timer_capture", {
        {"channel", std::to_string(ch)}, {"captured", std::to_string(captured)},
        {"overcapture", st.overcapture ? "true" : "false"},
    });
    const std::uint32_t dier_val = registerValue(dier);
    if ((dier_val & (dier_ccie << ch)) != 0U && interrupt_callback_) interrupt_callback_();
    if ((dier_val & (dier_ccde << ch)) != 0U) emitDmaRequest(compareDmaRequest(ch), now);
}

void TimerPeripheral::setCaptureInput(const std::uint32_t ch, const bool high) {
    if (ch >= 4U) return;
    auto& st = channels_[ch];
    const auto now = currentTime();
    const bool changed = high != st.input_level;
    st.input_level = high;
    if (ch < 2U) {
        const bool effective = high != (st.polarity == TimerPolarity::ActiveLow);
        setTriggerInputLevel(ch == 0U ? 5U : 6U, effective, now);
        if (ch == 0U && changed && triggerSource(smcr_) == 4U) {
            trigger_inputs_[4] = selected_trigger_level_ = true;
            handleSelectedTrigger(true, true, now);
            trigger_inputs_[4] = selected_trigger_level_ = false;
        }
        if (encoderMode()) { handleEncoderEdge(ch, effective, now); return; }
    }
    if (!st.capture_mode) return;
    const auto commit = [&](const bool rising) {
        st.pending_edge = false;
        st.filter_samples = 0U;
        if (rising != (st.polarity == TimerPolarity::ActiveHigh)) return;
        if (st.input_prescaler > 0U && st.prescaler_phase < st.input_prescaler) { ++st.prescaler_phase; return; }
        st.prescaler_phase = 0U;
        doCapture(ch, now);
    };
    if (!changed) {
        if (!st.pending_edge) return;
        if (st.filter_samples < 0xffU) ++st.filter_samples;
        const std::uint32_t req = filterSamples(st.input_filter);
        if (req == 0U || st.filter_samples + 1U >= req) commit(st.pending_rising);
        return;
    }
    st.pending_edge = true;
    st.pending_rising = high;
    st.filter_samples = 0U;
    if (st.input_filter == 0U || filterSamples(st.input_filter) <= 1U) commit(high);
}

void TimerPeripheral::setBreakInput(const bool high) {
    auto& extra = extrasFor(this);
    const auto now = currentTime();
    extra.break1_level = break_input_level_ = high;
    const std::uint32_t bdtr_val = registerValue(bdtr);
    const std::uint32_t code = (bdtr_val >> bdtr_bkf_shift) & bdtr_bkf_mask;
    const bool desired = break_enabled_ && breakArmed(bdtr_val, bdtr_bkbid, bdtr_bkdsrm)
        && (high == break_polarity_);
    if (extra.break1_event) extra.break1_event->cancel();
    if (code == 0U || !break_enabled_ || eventLoop() == nullptr) {
        extra.break1_filtered = desired;
        updateBreakState(now);
        return;
    }
    const std::uint64_t seq = ++extra.break1_sequence;
    if (desired == extra.break1_filtered) { updateBreakState(now); return; }
    const sim::SimTimeNs delay = durationForTicks(
        filterSamples(code), breakFilterClockHz(code, input_clock_hz_, clockDivision(registerValue(cr1))));
    static_cast<void>(extra.break1_event->scheduleAfter(delay, [this, seq, desired] {
        auto& cur = extrasFor(this);
        if (seq != cur.break1_sequence) return;
        cur.break1_filtered = desired;
        updateBreakState(currentTime());
    }));
}

void TimerPeripheral::setExternalTriggerInput(const bool high) {
    setInternalTriggerInput(7U, high != ((smcr_ & (1U << 15U)) != 0U));
}
void TimerPeripheral::setInternalTriggerInput(const std::uint32_t source, const bool high) {
    setTriggerInputLevel(source, high, currentTime());
}

void TimerPeripheral::applyExternalClockEdge(const sim::SimTimeNs now) {
    const std::uint32_t pos = liveCounterAt(now);
    const std::uint32_t next = direction_up_ ? (pos == arr_ ? 0U : pos + 1U)
                                             : (pos == 0U ? arr_ : pos - 1U);
    rephase(now, next);
    if (next == (direction_up_ ? 0U : arr_)) processUpdate(false, now);
    else scheduleNextEvent();
}

bool TimerPeripheral::encoderMode() const noexcept {
    const std::uint32_t sms = slaveMode(smcr_);
    return sms >= 1U && sms <= 3U;
}

void TimerPeripheral::resetEncoderState() noexcept {
    encoder_ti1_level_ = channels_[0].input_level != (channels_[0].polarity == TimerPolarity::ActiveLow);
    encoder_ti2_level_ = channels_[1].input_level != (channels_[1].polarity == TimerPolarity::ActiveLow);
    encoder_initialized_ = true;
}

void TimerPeripheral::handleEncoderEdge(const std::uint32_t ch, const bool effective_high,
                                        const sim::SimTimeNs now) {
    const std::uint32_t sms = slaveMode(smcr_);
    if (sms < 1U || sms > 3U) return;
    if (!encoder_initialized_) { resetEncoderState(); return; }
    const bool prev1 = encoder_ti1_level_, prev2 = encoder_ti2_level_;
    const bool ti1 = ch == 0U ? effective_high : prev1, ti2 = ch == 1U ? effective_high : prev2;
    const std::uint32_t idx = (static_cast<std::uint32_t>(prev1) << 3U)
        | (static_cast<std::uint32_t>(prev2) << 2U)
        | (static_cast<std::uint32_t>(ti1) << 1U) | static_cast<std::uint32_t>(ti2);
    encoder_ti1_level_ = ti1;
    encoder_ti2_level_ = ti2;
    const bool count_edge = sms == 1U ? (ti1 != prev1) : sms == 2U ? (ti2 != prev2)
                                                                   : (ti1 != prev1 || ti2 != prev2);
    if (enabled_ && count_edge && encoder_delta[idx] != 0) advanceEncoder(encoder_delta[idx], now);
}

void TimerPeripheral::advanceEncoder(const std::int32_t delta, const sim::SimTimeNs now) {
    if (delta == 0) return;
    const std::int64_t period = static_cast<std::int64_t>(arr_) + 1;
    std::int64_t candidate = static_cast<std::int64_t>(liveCounterAt(now)) + delta;
    bool wrapped = false;
    if (candidate < 0) { candidate += period; wrapped = true; }
    else if (candidate >= period) { candidate -= period; wrapped = true; }
    direction_up_ = counting_up_ = delta > 0;
    setRegister(cr1, (registerValue(cr1) & ~cr1_dir) | (direction_up_ ? 0U : cr1_dir));
    rephase(now, static_cast<std::uint32_t>(candidate));
    if (wrapped) processUpdate(false, now, true);
    else scheduleNextEvent();
}

void TimerPeripheral::setTriggerInputLevel(const std::uint32_t source, const bool high,
                                           const sim::SimTimeNs now) {
    if (source >= trigger_inputs_.size()) return;
    trigger_inputs_[source] = high;
    if (triggerSource(smcr_) != source) return;
    const bool previous = selected_trigger_level_;
    selected_trigger_level_ = high;
    if (previous != high) handleSelectedTrigger(high, high && !previous, now);
}

void TimerPeripheral::handleSelectedTrigger(const bool high, const bool rising,
                                            const sim::SimTimeNs now) {
    const std::uint32_t sms = slaveMode(smcr_);
    const bool cen = (registerValue(cr1) & cr1_cen) != 0U;
    const auto setTriggerFlag = [&] {
        setRegister(sr, registerValue(sr) | sr_tif);
        refreshInterruptLevel();
        if ((registerValue(dier) & dier_tde) != 0U) emitDmaRequest(TimerDmaRequest::Trigger, now);
        if ((registerValue(dier) & (1U << 6U)) != 0U && interrupt_callback_) interrupt_callback_();
    };
    const auto startAtCurrent = [&] {
        const std::uint32_t pos = liveCounterAt(now);
        enabled_ = true;
        rephase(now, pos);
        scheduleNextEvent();
    };

    if (sms == 5U || sms == 9U) {
        if (!cen) return;
        if (high) {
            startAtCurrent();
        } else {
            captureCounter();
            pending_update_ = false;
            pending_compare_mask_ = 0U;
            timer_event_.cancel();
            if (sms == 9U) { rephase(now, 0U); enabled_ = false; processUpdate(true, now); }
            else enabled_ = false;
        }
        setTriggerFlag();
        return;
    }
    if (!rising) return;
    if (sms == 4U || sms == 8U) {
        if (sms == 8U) { if (!cen) return; enabled_ = true; }
        rephase(now, 0U);
        processUpdate(true, now);
        setTriggerFlag();
    } else if (sms == 6U) {
        if (!cen) return;
        startAtCurrent();
        setTriggerFlag();
    } else if (sms == 7U) {
        if (!cen || ++prescaler_remainder_ <= static_cast<std::uint64_t>(psc_)) return;
        prescaler_remainder_ = 0U;
        applyExternalClockEdge(now);
    }
}

} // namespace fil::stm32g4
