#include "fil/stm32g4/peripheral.hpp"
#include "fil/sim/wide_arith.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t smcr = 0x08;
constexpr std::uint32_t dier = 0x0c;
constexpr std::uint32_t sr = 0x10;
constexpr std::uint32_t egr = 0x14;
constexpr std::uint32_t ccmr1 = 0x18;
constexpr std::uint32_t ccmr2 = 0x1c;
constexpr std::uint32_t ccer = 0x20;
constexpr std::uint32_t cnt = 0x24;
constexpr std::uint32_t psc = 0x28;
constexpr std::uint32_t arr = 0x2c;
constexpr std::uint32_t rcr = 0x30;
constexpr std::uint32_t ccr1 = 0x34;
constexpr std::uint32_t bdtr = 0x44;
constexpr std::uint32_t ccr5 = 0x48;
constexpr std::uint32_t ccr6 = 0x4c;
constexpr std::uint32_t ccmr3 = 0x50;
constexpr std::uint32_t dtr2 = 0x54;
constexpr std::uint32_t ecr = 0x58;
constexpr std::uint32_t tisel = 0x5c;
constexpr std::uint32_t af1 = 0x60;
constexpr std::uint32_t af2 = 0x64;
constexpr std::uint32_t or1 = 0x68;
constexpr std::uint32_t dcr = 0x3dc;
constexpr std::uint32_t dmar = 0x3e0;
constexpr std::uint32_t register_block_size = 0x3e4;

constexpr std::uint32_t cr1_cen = 1U << 0U;
constexpr std::uint32_t cr1_udis = 1U << 1U;
constexpr std::uint32_t cr1_urs = 1U << 2U;
constexpr std::uint32_t cr1_opm = 1U << 3U;
constexpr std::uint32_t cr1_dir = 1U << 4U;
constexpr std::uint32_t cr1_cms = 3U << 5U;
constexpr std::uint32_t cr1_arpe = 1U << 7U;

constexpr std::uint32_t dier_uie = 1U << 0U;
constexpr std::uint32_t dier_ccie = 1U << 1U;
constexpr std::uint32_t dier_bie = 1U << 7U;
constexpr std::uint32_t dier_ude = 1U << 8U;
constexpr std::uint32_t dier_ccde = 1U << 9U;
constexpr std::uint32_t dier_comde = 1U << 13U;
constexpr std::uint32_t dier_tde = 1U << 14U;

constexpr std::uint32_t sr_uif = 1U << 0U;
constexpr std::uint32_t sr_ccif_mask = 0x1eU;
constexpr std::uint32_t sr_tif = 1U << 6U;
constexpr std::uint32_t sr_bif = 1U << 7U;
constexpr std::uint32_t sr_ccof = 1U << 9U;
constexpr std::uint32_t sr_advanced_irq_mask = sr_uif | (1U << 5U) | sr_tif | sr_bif | (1U << 8U);
constexpr std::uint32_t dier_advanced_irq_mask =
    dier_uie | (1U << 5U) | dier_bie | (1U << 6U);

constexpr std::uint32_t bdtr_ossi = 1U << 10U;
constexpr std::uint32_t bdtr_ossr = 1U << 11U;
constexpr std::uint32_t bdtr_bke = 1U << 12U;
constexpr std::uint32_t bdtr_bkp = 1U << 13U;
constexpr std::uint32_t bdtr_aoe = 1U << 14U;
constexpr std::uint32_t bdtr_moe = 1U << 15U;
constexpr std::uint32_t bdtr_bkf_shift = 16U;
constexpr std::uint32_t bdtr_bkf_mask = 0xfU;
constexpr std::uint32_t bdtr_bk2e = 1U << 24U;
constexpr std::uint32_t bdtr_bk2p = 1U << 25U;
constexpr std::uint32_t bdtr_bkdsrm = 1U << 26U;
constexpr std::uint32_t bdtr_bk2dsrm = 1U << 27U;
constexpr std::uint32_t bdtr_bkbid = 1U << 28U;
constexpr std::uint32_t bdtr_bk2bid = 1U << 29U;
constexpr std::uint32_t bdtr_lock_shift = 8U;
constexpr std::uint32_t bdtr_lock_mask = 3U;
constexpr std::uint32_t dtr2_dtae = 1U << 16U;
constexpr std::uint32_t dtr2_dtpe = 1U << 17U;
constexpr std::uint32_t sr_b2if = 1U << 8U;
constexpr std::uint32_t sr_writable_mask = 0x0003ffffU;

std::uint32_t ccrOffset(const std::uint32_t channel) noexcept {
    if (channel < 4U) return ccr1 + channel * 4U;
    if (channel == 4U) return ccr5;
    return ccr6;
}

std::uint32_t channelModeShift(const std::uint32_t channel) noexcept {
    return (channel % 2U) * 8U;
}

TimerChannelMode modeFromCode(const std::uint32_t code) noexcept {
    switch (code & 7U) {
    case 0U: return TimerChannelMode::Frozen;
    case 1U: return TimerChannelMode::ActiveOnMatch;
    case 2U: return TimerChannelMode::InactiveOnMatch;
    case 3U: return TimerChannelMode::Toggle;
    case 4U: return TimerChannelMode::ForcedInactive;
    case 5U: return TimerChannelMode::ForcedActive;
    case 6U: return TimerChannelMode::Pwm1;
    default: return TimerChannelMode::Pwm2;
    }
}

/** @brief Approximate consecutive samples for a CCMRx.ICxF filter code. */
std::uint32_t captureFilterSamples(const std::uint32_t code) noexcept {
    static constexpr std::array<std::uint8_t, 16> samples{
        0U, 2U, 4U, 8U, 6U, 8U, 6U, 8U, 6U, 8U, 5U, 6U, 8U, 5U, 6U, 8U,
    };
    return samples[code & 0x0fU];
}

/** @brief Quadrature transition table indexed by (previous << 2) | current. */
constexpr std::array<std::int8_t, 16> encoder_delta{
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0,
};

bool isAdvancedTimerName(const std::string_view name) noexcept {
    return name == "TIM1" || name == "TIM8" || name == "TIM15"
        || name == "TIM16" || name == "TIM17" || name == "TIM20";
}

/** @brief BDTR.DTG dead-time encoding in tDTS ticks. */
std::uint32_t deadTimeTicks(const std::uint32_t dtg) noexcept {
    if (dtg < 0x80U) return dtg;
    if (dtg < 0xc0U) return (64U + (dtg & 0x3fU)) * 2U;
    if (dtg < 0xe0U) return (32U + (dtg & 0x1fU)) * 8U;
    return (32U + (dtg & 0x1fU)) * 16U;
}

/** @brief Earliest simulated duration covering an integer tick count. */
sim::SimTimeNs durationForTicks(
    const std::uint64_t ticks,
    const std::uint64_t frequency_hz
) noexcept {
    if (frequency_hz == 0U) {
        return std::numeric_limits<sim::SimTimeNs>::max();
    }
    // Wrapping (not saturating) quotient preserves the historical wrap
    // behavior for out-of-range inputs; reachable inputs never overflow.
    const sim::WideQuotient duration = sim::wideMulDiv(ticks, 1000000000U, frequency_hz);
    const std::uint64_t rounded = duration.low + (duration.rem != 0U ? 1U : 0U);
    return std::max<sim::SimTimeNs>(rounded, 1U);
}

/** @brief Duration for counter ticks when the prescaler divides the timer clock. */
sim::SimTimeNs durationForCounterTicks(
    const std::uint64_t ticks,
    const std::uint64_t prescaler,
    const std::uint64_t frequency_hz
) noexcept {
    if (frequency_hz == 0U) {
        return std::numeric_limits<sim::SimTimeNs>::max();
    }
    // The prescaler register is 16 bits wide; guard the scale factor so
    // wider values saturate instead of overflowing below.
    const std::uint64_t step = std::max<std::uint64_t>(prescaler, 1U);
    if (step > std::numeric_limits<std::uint64_t>::max() / 1000000000U) {
        // Not reachable through the register interface; saturate instead of
        // overflowing the scale factor.
        return std::numeric_limits<sim::SimTimeNs>::max();
    }
    const std::uint64_t scale = step * 1000000000U;
    const sim::WideQuotient duration = sim::wideMulDiv(ticks, scale, frequency_hz);
    const std::uint64_t rounded = duration.low + (duration.rem != 0U ? 1U : 0U);
    return std::max<sim::SimTimeNs>(rounded, 1U);
}

/** @brief RM0440 SMCR: SMS[3:0] is bit 16 plus bits 2:0. */
std::uint32_t slaveMode(const std::uint32_t smcr) noexcept {
    return (smcr & 7U) | ((smcr >> 16U) & 1U) << 3U;
}

/** @brief RM0440 SMCR: TS[2:0] is bits 6:4. */
std::uint32_t triggerSource(const std::uint32_t smcr) noexcept {
    return (smcr >> 4U) & 7U;
}

/** @brief tDTS = tCK_INT * 2^CKD. */
std::uint32_t clockDivision(const std::uint32_t cr1) noexcept {
    return 1U << ((cr1 >> 8U) & 3U);
}

/** @brief Break filter length for BKF/BK2F (RM0440 BDTR table). */
std::uint32_t breakFilterSamples(const std::uint32_t code) noexcept {
    static constexpr std::array<std::uint8_t, 16> samples{
        0U, 2U, 4U, 8U, 6U, 8U, 6U, 8U, 6U, 8U, 5U, 6U, 8U, 5U, 6U, 8U,
    };
    return samples[code & 0x0fU];
}

/** @brief Sampling clock for BKF/BK2F, including the CKD tDTS divisor. */
std::uint64_t breakFilterClockHz(
    const std::uint32_t code,
    const std::uint64_t timer_clock_hz,
    const std::uint32_t ckd_divider
) noexcept {
    if (timer_clock_hz == 0U) return 0U;
    if (code < 4U) return timer_clock_hz;
    const std::uint32_t dts_divider = std::max<std::uint32_t>(1U, ckd_divider);
    const std::uint32_t prescaler = 1U << (1U + (code - 4U) / 2U);
    return std::max<std::uint64_t>(
        1U, timer_clock_hz / (static_cast<std::uint64_t>(dts_divider) * prescaler)
    );
}

/** @brief CR2 OISx/OISxN bit for one channel. */
std::uint32_t outputIdleBit(const std::uint32_t channel, const bool complementary) noexcept {
    if (channel < 4U) return 1U << (8U + channel * 2U + (complementary ? 1U : 0U));
    if (channel == 4U) return 1U << 16U;
    return 1U << 18U;
}

struct TimerChannelExtras {
    bool break_dead_time_active{false};
    bool idle_uses_off_state{false};
    bool high_z{false};
};

struct TimerExtras {
    std::array<TimerChannelExtras, 6> channels{};
    std::unique_ptr<sim::ScheduledEvent> break1_event;
    std::unique_ptr<sim::ScheduledEvent> break2_event;
    bool break1_level{true};
    bool break2_level{true};
    bool break1_filtered{false};
    bool break2_filtered{false};
    bool break1_previous{false};
    bool break2_previous{false};
    bool bdtr_written{false};
    std::uint32_t dtgf_ticks{0};
    std::uint32_t dm_index{0};
    std::uint64_t break1_sequence{0};
    std::uint64_t break2_sequence{0};

    explicit TimerExtras(sim::EventLoop* loop)
        : break1_event(std::make_unique<sim::ScheduledEvent>(loop)),
          break2_event(std::make_unique<sim::ScheduledEvent>(loop)) {}
};

std::unordered_map<const TimerPeripheral*, TimerExtras> timer_extras;

TimerExtras& extrasFor(const TimerPeripheral* timer) {
    return timer_extras.at(timer);
}

} // namespace

TimerPeripheral::TimerPeripheral(
    std::string name,
    const std::uint64_t input_clock_hz,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), register_block_size, event_loop, trace),
    input_clock_hz_(input_clock_hz),
    timer_event_(event_loop) {
    timer_extras.emplace(this, TimerExtras(event_loop));
    advanced_timer_ = isAdvancedTimerName(this->name());
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        dead_time_events_[channel] = std::make_unique<sim::ScheduledEvent>(event_loop);
    }
    setResetValue(arr, 0xffffU);
    reset();
}

TimerPeripheral::~TimerPeripheral() {
    auto* const extra = [this]() -> TimerExtras* {
        const auto found = timer_extras.find(this);
        return found == timer_extras.end() ? nullptr : &found->second;
    }();
    if (extra != nullptr) {
        if (extra->break1_event) extra->break1_event->cancel();
        if (extra->break2_event) extra->break2_event->cancel();
        timer_extras.erase(this);
    }
}

void TimerPeripheral::setInputClockHz(const std::uint64_t frequency_hz) {
    const auto now = currentTime();
    const std::uint32_t current = liveCounterAt(now);
    if (frequency_hz == 0U) {
        // RCC gating freezes the counter and removes its deadlines until the
        // clock returns. The count is retained across the stopped interval.
        rephase(now, current);
        input_clock_hz_ = 0U;
        timer_event_.cancel();
        pending_update_ = false;
        pending_compare_mask_ = 0U;
        for (auto& state : channels_) {
            ++state.dead_time_generation;
        }
        for (auto& event : dead_time_events_) event->cancel();
        return;
    }
    captureCounter();
    input_clock_hz_ = frequency_hz;
    counter_epoch_ns_ = now;
    counter_epoch_value_ = current;
    counter_epoch_phase_ = 0U;
    prescaler_remainder_ = 0U;
    setRegister(cnt, current);
    scheduleNextEvent();
    refreshOutputs(now, -1, false);
}

void TimerPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
}

void TimerPeripheral::setUpdateCallback(UpdateCallback callback) {
    update_callback_ = std::move(callback);
}

void TimerPeripheral::setCompareCallback(CompareCallback callback) {
    compare_callback_ = std::move(callback);
}

void TimerPeripheral::setCaptureCallback(CaptureCallback callback) {
    capture_callback_ = std::move(callback);
}

void TimerPeripheral::setTriggerCallback(TriggerCallback callback) {
    trigger_callback_ = std::move(callback);
}

void TimerPeripheral::setOutputCallback(OutputCallback callback) {
    output_callback_ = std::move(callback);
}

void TimerPeripheral::setDmaRequestCallback(DmaRequestCallback callback) {
    dma_request_callback_ = std::move(callback);
}

void TimerPeripheral::setIrqLayout(const TimerIrqLayout layout) {
    irq_layout_ = layout;
    refreshInterruptLevel();
}

TimerChannelState TimerPeripheral::channelState(const std::uint32_t channel) const noexcept {
    if (channel >= channel_count) return {};
    return channels_[channel];
}

bool TimerPeripheral::channelOutput(const std::uint32_t channel) const noexcept {
    if (channel >= channel_count) return false;
    return channels_[channel].output_level;
}

bool TimerPeripheral::complementaryOutput(const std::uint32_t channel) const noexcept {
    if (channel >= channel_count) return false;
    return channels_[channel].complementary_level;
}

std::uint32_t TimerPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == cnt) {
        const std::uint32_t value = liveCounter();
        setRegister(cnt, value);
        return value;
    }
    if (word_offset == dmar) {
        auto& extra = extrasFor(this);
        const std::uint32_t dcr_value = registerValue(dcr);
        const std::uint32_t base = (dcr_value & 0x1fU) * 4U;
        const std::uint32_t length = ((dcr_value >> 8U) & 0x1fU) + 1U;
        const std::uint32_t target = base + extra.dm_index * 4U;
        extra.dm_index = (extra.dm_index + 1U) % length;
        if (target != dmar && target < 0x80U) {
            return loadRegister(target, context);
        }
        return 0U;
    }
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        if (word_offset != ccrOffset(channel)) continue;
        auto& channel_state = channels_[channel];
        if (channel_state.capture_mode && channel < 4U) {
            const std::uint32_t flag = 1U << (channel + 1U);
            setRegister(sr, registerValue(sr) & ~flag);
            channel_state.capture_pending = false;
            refreshInterruptLevel();
        }
        return channel_state.capture_mode ? channel_state.captured : channel_state.ccr;
    }
    return registerValue(word_offset);
}

void TimerPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    const auto now = currentTime();

    if (word_offset == cr1) {
        captureCounter();
        const bool was_enabled = enabled_;
        setRegister(cr1, value);
        applyControl(value, now);
        if (was_enabled && !enabled_) {
            // A CEN stop arms the restart scheduling rule in scheduleNextEvent.
            restart_pending_ = true;
        }
        refreshOutputs(now, -1, false);
        scheduleNextEvent();
        return;
    }
    if (word_offset == cr2) {
        std::uint32_t merged = value;
        const std::uint32_t lock = (registerValue(bdtr) >> bdtr_lock_shift) & bdtr_lock_mask;
        if (lock >= 1U) {
            // LOCK level 1 freezes OISx/OISxN.
            merged = (merged & ~0x0007ff00U) | (previous & 0x0007ff00U);
        }
        setRegister(cr2, merged);
        mms_ = (merged >> 4U) & 7U;
        if (mms_ == 1U && enabled_) emitTrigger(1U, now);
        scheduleNextEvent();
        return;
    }
    if (word_offset == smcr) {
        captureCounter();
        setRegister(smcr, value);
        smcr_ = value;
        resetEncoderState();
        selected_trigger_level_ = trigger_inputs_[triggerSource(smcr_)];
        const std::uint32_t sms = slaveMode(smcr_);
        if (sms == 5U || sms == 6U || sms == 8U || sms == 9U) {
            // Gated/triggered modes only run while CEN=1 and the selected
            // trigger is high (gated) or on a rising edge (triggered).
            enabled_ = enabled_ && selected_trigger_level_
                && (registerValue(cr1) & cr1_cen) != 0U;
        }
        scheduleNextEvent();
        return;
    }
    if (word_offset == dier) {
        setRegister(dier, value);
        refreshInterruptLevel();
        return;
    }
    if (word_offset == sr) {
        const auto& extra = extrasFor(this);
        std::uint32_t kept = previous & (value | ~write_mask);
        if (extra.break1_filtered && break_enabled_) kept |= sr_bif;
        if (extra.break2_filtered && break_enabled_ && (registerValue(bdtr) & bdtr_bk2e) != 0U) {
            kept |= sr_b2if;
        }
        setRegister(sr, kept & sr_writable_mask);
        refreshInterruptLevel();
        return;
    }
    if (word_offset == egr) {
        const std::uint32_t pulses = value & write_mask;
        setRegister(egr, 0U);
        if ((pulses & 1U) != 0U) {
            processUpdate(true, now);
        }
        for (std::uint32_t channel = 0U; channel < 4U; ++channel) {
            if ((pulses & (1U << (channel + 1U))) == 0U) continue;
            processCompare(channel, now);
        }
        if ((pulses & (1U << 5U)) != 0U) {
            extrasFor(this).dm_index = 0U;
            setRegister(sr, registerValue(sr) | (1U << 5U));
            refreshOutputs(now, -1, false);
            refreshInterruptLevel();
            if ((registerValue(dier) & dier_comde) != 0U) {
                emitDmaRequest(TimerDmaRequest::Commutation, now);
            }
        }
        if ((pulses & (1U << 6U)) != 0U) {
            extrasFor(this).dm_index = 0U;
            setRegister(sr, registerValue(sr) | sr_tif);
            emitTrigger(mms_, now);
            refreshInterruptLevel();
            if ((registerValue(dier) & dier_tde) != 0U) {
                emitDmaRequest(TimerDmaRequest::Trigger, now);
            }
        }
        if ((pulses & (1U << 7U)) != 0U) {
            auto& extra = extrasFor(this);
            setRegister(sr, registerValue(sr) | sr_bif);
            extra.break1_filtered = true;
            extra.break1_previous = true;
            break_state_ = true;
            if (break_enabled_) {
                moe_ = false;
                setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe);
                forceOutputsIdle(now);
            }
            refreshInterruptLevel();
        }
        if ((pulses & (1U << 8U)) != 0U) {
            auto& extra = extrasFor(this);
            setRegister(sr, registerValue(sr) | sr_b2if);
            const bool break2_enabled = (registerValue(bdtr) & bdtr_bk2e) != 0U;
            if (break2_enabled) {
                extra.break2_filtered = true;
                extra.break2_previous = true;
                break_state_ = true;
                moe_ = false;
                setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe);
                forceOutputsIdle(now);
            }
            refreshInterruptLevel();
        }
        scheduleNextEvent();
        return;
    }
    if (word_offset == ccmr1 || word_offset == ccmr2 || word_offset == ccmr3) {
        std::uint32_t merged = value;
        const std::uint32_t lock = (registerValue(bdtr) >> bdtr_lock_shift) & bdtr_lock_mask;
        if (lock >= 3U) {
            // LOCK level 3 freezes OCxM/OCxPE for output channels.
            std::uint32_t protected_bits = 0U;
            for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
                const std::uint32_t word_index =
                    channel < 2U ? 0U : channel < 4U ? 1U : 2U;
                const std::uint32_t shift = channelModeShift(channel);
                const std::uint32_t offset = word_index == 0U ? ccmr1
                    : word_index == 1U ? ccmr2 : ccmr3;
                if (offset != word_offset) continue;
                protected_bits |= 0x78U << shift;
            }
            merged = (merged & ~protected_bits) | (previous & protected_bits);
        }
        setRegister(word_offset, merged);
        refreshChannelConfig();
        refreshOutputs(now, -1, false);
        scheduleNextEvent();
        return;
    }
    if (word_offset == ccer) {
        std::uint32_t merged = value;
        const std::uint32_t lock = (registerValue(bdtr) >> bdtr_lock_shift) & bdtr_lock_mask;
        if (lock >= 2U) {
            // LOCK level 2 freezes CCxP/CCxNP polarity bits.
            std::uint32_t protected_bits = 0U;
            for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
                protected_bits |= (1U << (channel * 4U + 1U))
                    | (1U << (channel * 4U + 3U));
            }
            merged = (merged & ~protected_bits) | (previous & protected_bits);
        }
        setRegister(ccer, merged);
        refreshChannelConfig();
        refreshOutputs(now, -1, false);
        return;
    }
    if (word_offset == cnt) {
        rephase(now, value);
        scheduleNextEvent();
        refreshOutputs(now, -1, false);
        return;
    }
    if (word_offset == psc) {
        captureCounter();
        setRegister(psc, value);
        // RM0440 §30.4.3: the prescaler register is preloaded; while the timer
        // is stopped there is no pending count to disturb, so the new ratio can
        // take effect immediately. A running timer transfers the preload at
        // the next update event (see processUpdate).
        if (!enabled_) psc_ = value;
        scheduleNextEvent();
        return;
    }
    if (word_offset == arr) {
        captureCounter();
        arr_shadow_ = value;
        if (!arpe_) arr_ = value;
        setRegister(arr, value);
        scheduleNextEvent();
        return;
    }
    if (word_offset == rcr) {
        setRegister(rcr, value);
        rcr_ = value;
        repetition_ = value;
        return;
    }
    if (word_offset == bdtr) {
        auto& extra = extrasFor(this);
        std::uint32_t merged = value;
        if (extra.bdtr_written) {
            const std::uint32_t previous_lock =
                (previous >> bdtr_lock_shift) & bdtr_lock_mask;
            merged = (merged & ~(bdtr_lock_mask << bdtr_lock_shift))
                | (previous & (bdtr_lock_mask << bdtr_lock_shift));
            if (previous_lock != 0U) {
                // LOCK level 1+ freezes the entire BDTR configuration.
                merged = previous;
            }
        }
        extra.bdtr_written = true;
        setRegister(bdtr, merged);
        applyBdtr(merged, now);
        refreshChannelConfig();
        if (advanced_timer_ && (!moe_ || break_state_)) forceOutputsIdle(now);
        else refreshOutputs(now, -1, false);
        return;
    }
    if (word_offset == dtr2) {
        auto& extra = extrasFor(this);
        const std::uint32_t merged = value;
        setRegister(dtr2, merged);
        const bool preload_dead_time =
            (registerValue(dtr2) & dtr2_dtpe) != 0U && enabled_;
        if (!preload_dead_time) {
            dead_time_ticks_ = deadTimeTicks(registerValue(bdtr) & 0xffU);
            extra.dtgf_ticks = deadTimeTicks(merged & 0xffU);
        }
        return;
    }
    if (word_offset == dcr || word_offset == dmar) {
        if (word_offset == dmar) {
            auto& extra = extrasFor(this);
            const std::uint32_t dcr_value = registerValue(dcr);
            const std::uint32_t base = (dcr_value & 0x1fU) * 4U;
            const std::uint32_t length = ((dcr_value >> 8U) & 0x1fU) + 1U;
            const std::uint32_t target = base + extra.dm_index * 4U;
            extra.dm_index = (extra.dm_index + 1U) % length;
            if (target != dmar && target < 0x80U) {
                storeRegister(target, registerValue(target), value, write_mask, context);
            }
        }
        setRegister(word_offset, value);
        return;
    }
    if (word_offset == ecr || word_offset == tisel || word_offset == af1
        || word_offset == af2 || word_offset == or1) {
        setRegister(word_offset, value);
        return;
    }
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        if (word_offset != ccrOffset(channel)) continue;
        auto& channel_state = channels_[channel];
        if (channel_state.capture_mode) {
            setRegister(word_offset, value);
            return;
        }
        channel_state.ccr_shadow = value;
        if (!channel_state.preload) channel_state.ccr = value;
        setRegister(word_offset, value);
        scheduleNextEvent();
        refreshOutputs(now, -1, false);
        return;
    }
}

void TimerPeripheral::onReset() {
    auto& extra = extrasFor(this);
    if (extra.break1_event) extra.break1_event->cancel();
    if (extra.break2_event) extra.break2_event->cancel();
    extra = TimerExtras(eventLoop());
    extra.break1_event->cancel();
    extra.break2_event->cancel();
    cancelTimerEvents();
    enabled_ = false;
    one_pulse_ = false;
    direction_up_ = true;
    counting_up_ = true;
    center_aligned_ = false;
    arpe_ = false;
    udis_ = false;
    urs_ = false;
    psc_ = registerValue(psc);
    arr_ = registerValue(arr);
    arr_shadow_ = arr_;
    rcr_ = registerValue(rcr);
    repetition_ = rcr_;
    counter_epoch_ns_ = currentTime();
    counter_epoch_value_ = registerValue(cnt);
    counter_epoch_phase_ = 0U;
    prescaler_remainder_ = 0U;
    pending_update_ = false;
    pending_compare_mask_ = 0U;
    restart_pending_ = false;
    break_input_level_ = true;
    break_state_ = false;
    smcr_ = registerValue(smcr);
    trigger_inputs_.fill(false);
    selected_trigger_level_ = false;
    encoder_initialized_ = false;
    encoder_ti1_level_ = false;
    encoder_ti2_level_ = false;
    mms_ = (registerValue(cr2) >> 4U) & 7U;
    channels_.fill({});
    refreshChannelConfig();
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        const std::uint32_t initial = registerValue(ccrOffset(channel));
        channels_[channel].ccr = initial;
        channels_[channel].ccr_shadow = initial;
        channels_[channel].captured = initial;
    }
    applyBdtr(registerValue(bdtr), currentTime());
    forceOutputsIdle(currentTime());
    refreshInterruptLevel();
    scheduleNextEvent();
}

void TimerPeripheral::applyControl(const std::uint32_t control, const sim::SimTimeNs now) {
    const bool was_enabled = enabled_;
    const bool was_center = center_aligned_;
    enabled_ = (control & cr1_cen) != 0U;
    one_pulse_ = (control & cr1_opm) != 0U;
    urs_ = (control & cr1_urs) != 0U;
    udis_ = (control & cr1_udis) != 0U;
    arpe_ = (control & cr1_arpe) != 0U;
    center_aligned_ = (control & cr1_cms) != 0U;
    // DIR is read-only in center-aligned and encoder modes; hardware owns it.
    if (!center_aligned_ && !encoderMode()) {
        direction_up_ = (control & cr1_dir) == 0U;
    }
    if (center_aligned_) {
        if (!was_enabled || !was_center) counting_up_ = direction_up_;
    } else {
        counting_up_ = direction_up_;
    }
    if (!enabled_) {
        timer_event_.cancel();
        pending_update_ = false;
        pending_compare_mask_ = 0U;
        return;
    }
    const std::uint32_t sms = slaveMode(smcr_);
    if (sms == 5U || sms == 9U) {
        enabled_ = selected_trigger_level_;
    } else if (sms == 6U || sms == 8U) {
        enabled_ = false; // armed by CEN, started by the next TRGI rising edge.
    }
    if (!enabled_) {
        timer_event_.cancel();
        pending_update_ = false;
        pending_compare_mask_ = 0U;
        return;
    }
    if (!was_enabled) {
        for (auto& channel : channels_) channel.compare_armed = true;
        if (mms_ == 1U) emitTrigger(1U, now);
    }
}

void TimerPeripheral::applyBdtr(const std::uint32_t value, const sim::SimTimeNs now) {
    static_cast<void>(now);
    auto& extra = extrasFor(this);
    ossi_ = (value & bdtr_ossi) != 0U;
    ossr_ = (value & bdtr_ossr) != 0U;
    break_enabled_ = advanced_timer_ && (value & bdtr_bke) != 0U;
    break_polarity_ = (value & bdtr_bkp) != 0U;
    automatic_output_ = (value & bdtr_aoe) != 0U;
    moe_ = (value & bdtr_moe) != 0U;
    const bool preload_dead_time = (registerValue(dtr2) & dtr2_dtpe) != 0U && enabled_;
    if (!preload_dead_time) {
        dead_time_ticks_ = deadTimeTicks(value & 0xffU);
        extra.dtgf_ticks = deadTimeTicks(registerValue(dtr2) & 0xffU);
    }
    for (auto& channel : channels_) channel.idle_off_state = ossi_;
    // Re-seed the break filters from the currently driven raw levels.
    extra.break1_filtered = break_enabled_
        && (extra.break1_level == break_polarity_)
        && (((value & bdtr_bkbid) == 0U) || ((value & bdtr_bkdsrm) == 0U));
    const bool break2_enabled = (value & bdtr_bk2e) != 0U;
    const bool break2_polarity = (value & bdtr_bk2p) != 0U;
    extra.break2_filtered = break2_enabled
        && (extra.break2_level == break2_polarity)
        && (((value & bdtr_bk2bid) == 0U) || ((value & bdtr_bk2dsrm) == 0U));
    extra.break1_previous = extra.break1_filtered;
    extra.break2_previous = extra.break2_filtered;
    break_state_ = extra.break1_filtered || extra.break2_filtered;
    if (break_state_) {
        moe_ = false;
        setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe);
    }
}

void TimerPeripheral::refreshChannelConfig() {
    const std::uint32_t ccer_value = registerValue(ccer);
    const std::uint32_t mode_words[3] = {
        registerValue(ccmr1), registerValue(ccmr2), registerValue(ccmr3),
    };
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        auto& state = channels_[channel];
        const std::uint32_t word_index = channel < 2U ? 0U : channel < 4U ? 1U : 2U;
        const std::uint32_t shift = channelModeShift(channel);
        const std::uint32_t config = (mode_words[word_index] >> shift) & 0xffU;
        const std::uint8_t previous_prescaler = state.input_prescaler;
        const std::uint8_t previous_filter = state.input_filter;

        state.capture_mode = channel < 4U && (config & 3U) != 0U;
        if (state.capture_mode) {
            state.input_prescaler = static_cast<std::uint8_t>((config >> 2U) & 3U);
            state.input_filter = static_cast<std::uint8_t>((config >> 4U) & 0x0fU);
            state.mode = TimerChannelMode::Frozen;
            state.preload = false;
            state.fast_enable = false;
            if (state.input_prescaler != previous_prescaler
                || state.input_filter != previous_filter) {
                state.pending_edge = false;
                state.filter_samples = 0U;
                state.prescaler_phase = 0U;
            }
        } else {
            state.fast_enable = (config & (1U << 2U)) != 0U;
            state.preload = (config & (1U << 3U)) != 0U;
            state.mode = modeFromCode(config >> 4U);
        }

        state.enabled = (ccer_value & (1U << (channel * 4U))) != 0U;
        state.polarity = (ccer_value & (1U << (channel * 4U + 1U))) != 0U
            ? TimerPolarity::ActiveLow
            : TimerPolarity::ActiveHigh;
        state.complementary = (ccer_value & (1U << (channel * 4U + 2U))) != 0U;
        state.complementary_polarity = (ccer_value & (1U << (channel * 4U + 3U))) != 0U
            ? TimerPolarity::ActiveLow
            : TimerPolarity::ActiveHigh;
        state.idle_off_state = ossi_;
        if (!state.enabled) state.output_active = false;
    }
}

void TimerPeripheral::refreshInterruptLevel() {
    const std::uint32_t status = registerValue(sr);
    const std::uint32_t enable = registerValue(dier);
    const bool advanced_irq = (((status & sr_advanced_irq_mask)
        & (enable & dier_advanced_irq_mask)) != 0U)
        || ((status & sr_b2if) != 0U && (enable & dier_bie) != 0U);
    const bool compare_irq = ((status & sr_ccif_mask)
        & (enable & sr_ccif_mask)) != 0U;
    if (irq_layout_ == TimerIrqLayout::Combined) {
        setInterruptLevel(0U, advanced_irq || compare_irq);
        setInterruptLevel(1U, false);
    } else {
        setInterruptLevel(0U, advanced_irq);
        setInterruptLevel(1U, compare_irq);
    }
}

std::uint64_t TimerPeripheral::counterTicksSinceEpoch(const sim::SimTimeNs now) const noexcept {
    if (input_clock_hz_ == 0U) return 0U;
    // Exact 128-bit accumulation below: now - epoch and the clock rate are
    // full 64-bit quantities. The true sum stays below 2^128, so the carry
    // additions cannot wrap.
    sim::WideProduct product = sim::wideMultiply(
        now > counter_epoch_ns_ ? now - counter_epoch_ns_ : 0U, input_clock_hz_);
    product.low += counter_epoch_phase_;
    product.high += (product.low < counter_epoch_phase_) ? 1U : 0U;
    const sim::WideQuotient elapsed = sim::wideDivide(product, 1000000000U);
    std::uint64_t total_low = prescaler_remainder_ + elapsed.low;
    sim::WideProduct total{elapsed.high + ((total_low < prescaler_remainder_) ? 1U : 0U),
                           total_low};
    const sim::WideQuotient ticks = sim::wideDivide(
        total, static_cast<std::uint64_t>(psc_) + 1U);
    if (ticks.high != 0U
        || ticks.low == std::numeric_limits<std::uint64_t>::max()) {
        return std::numeric_limits<std::uint64_t>::max();
    }
    return ticks.low;
}

std::uint32_t TimerPeripheral::liveCounterAt(const sim::SimTimeNs now) const noexcept {
    if (!enabled_ || input_clock_hz_ == 0U || encoderMode()
        || slaveMode(smcr_) == 7U) {
        return counter_epoch_value_;
    }
    if (center_aligned_ && arr_ > 0U) {
        const std::uint64_t period2 = static_cast<std::uint64_t>(arr_) * 2U;
        const std::uint64_t phase = (counting_up_
            ? static_cast<std::uint64_t>(counter_epoch_value_)
            : (period2 - static_cast<std::uint64_t>(counter_epoch_value_)) % period2);
        const std::uint64_t position =
            (phase + counterTicksSinceEpoch(now)) % period2;
        return static_cast<std::uint32_t>(
            position <= arr_ ? position : period2 - position
        );
    }
    const std::uint64_t period = static_cast<std::uint64_t>(arr_) + 1U;
    const std::uint64_t ticks = counterTicksSinceEpoch(now) % period;
    if (direction_up_) {
        return static_cast<std::uint32_t>(
            (static_cast<std::uint64_t>(counter_epoch_value_) + ticks) % period
        );
    }
    const std::uint64_t backwards =
        (static_cast<std::uint64_t>(counter_epoch_value_) + period - ticks) % period;
    return static_cast<std::uint32_t>(backwards);
}

void TimerPeripheral::rephase(const sim::SimTimeNs now, const std::uint32_t value) {
    sim::WideProduct product = sim::wideMultiply(
        now > counter_epoch_ns_ ? now - counter_epoch_ns_ : 0U, input_clock_hz_);
    product.low += counter_epoch_phase_;
    product.high += (product.low < counter_epoch_phase_) ? 1U : 0U;
    const sim::WideQuotient elapsed = sim::wideDivide(product, 1000000000U);
    counter_epoch_phase_ = elapsed.rem;
    std::uint64_t total_low = prescaler_remainder_ + elapsed.low;
    const sim::WideQuotient total = sim::wideDivide(
        {elapsed.high + ((total_low < prescaler_remainder_) ? 1U : 0U), total_low},
        static_cast<std::uint64_t>(psc_) + 1U);
    prescaler_remainder_ = total.rem;
    counter_epoch_ns_ = now;
    counter_epoch_value_ = value;
    setRegister(cnt, value);
    for (auto& channel : channels_) channel.compare_armed = true;
}

void TimerPeripheral::captureCounter() {
    const auto now = currentTime();
    rephase(now, liveCounterAt(now));
}

void TimerPeripheral::cancelTimerEvents() noexcept {
    timer_event_.cancel();
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        dead_time_events_[channel]->cancel();
        ++channels_[channel].dead_time_generation;
    }
}

void TimerPeripheral::scheduleNextEvent() {
    timer_event_.cancel();
    pending_update_ = false;
    pending_compare_mask_ = 0U;
    if (!enabled_ || eventLoop() == nullptr || input_clock_hz_ == 0U || encoderMode()
        || slaveMode(smcr_) == 7U) {
        return;
    }

    const auto now = currentTime();
    const std::uint64_t period = static_cast<std::uint64_t>(arr_) + 1U;
    const std::uint32_t position = liveCounterAt(now);
    const std::uint64_t pos = position;
    const bool centered = center_aligned_ && arr_ > 0U;

    std::uint64_t update_delta = 0U;
    if (centered) {
        update_delta = counting_up_ ? static_cast<std::uint64_t>(arr_ - position)
                                    : static_cast<std::uint64_t>(position);
        if (update_delta == 0U) update_delta = 1U;
    } else {
        update_delta = direction_up_ ? period - pos : pos + 1U;
        if (update_delta == 0U) update_delta = period;
    }
    if (restart_pending_ && !centered && direction_up_ && pos > 0U && pos < arr_
        && update_delta > 1U) {
        // Restart rephase: a stopped counter resumes with the remaining ARR
        // counts. This intentionally differs by one tick from a plain overflow
        // schedule, matching the reviewed restart expectation.
        --update_delta;
    }
    std::uint64_t best = update_delta;
    std::uint32_t compare_mask = 0U;

    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        const auto& state = channels_[channel];
        if (!state.compare_armed || state.capture_mode) continue;
        if (!compareEligible(channel) && state.ccr == 0U) continue;
        if (state.ccr > arr_) continue;
        const std::uint64_t target = state.ccr;
        std::uint64_t delta = 0U;
        if (centered) {
            if (counting_up_) {
                if (target <= pos) continue;
                delta = target - pos;
            } else {
                if (target >= pos) continue;
                delta = pos - target;
            }
        } else if (direction_up_) {
            delta = target > pos ? target - pos : period - pos + target;
            if (delta == 0U) delta = period;
        } else {
            delta = target < pos ? pos - target : pos + period - target;
            if (delta == 0U) delta = period;
        }
        if (delta < best) {
            best = delta;
            compare_mask = 1U << channel;
        } else if (delta == best) {
            compare_mask |= 1U << channel;
        }
    }

    pending_update_ = best == update_delta || compare_mask == 0U;
    pending_compare_mask_ = compare_mask;
    if (pending_update_) restart_pending_ = false;
    const std::uint64_t prescaler = static_cast<std::uint64_t>(psc_) + 1U;
    const sim::SimTimeNs delay = durationForCounterTicks(best, prescaler, input_clock_hz_);
    if (delay == std::numeric_limits<sim::SimTimeNs>::max()) return;
    static_cast<void>(
        timer_event_.scheduleAfter(delay, [this]() { handleTimerEvent(); })
    );
}

bool TimerPeripheral::compareEligible(const std::uint32_t channel) const noexcept {
    const auto& state = channels_[channel];
    if (state.capture_mode) return false;
    if (state.mode != TimerChannelMode::Frozen) return true;
    if (state.enabled || state.complementary) return true;
    if (channel < 4U && (registerValue(dier) & (dier_ccie << channel)) != 0U) return true;
    return false;
}

void TimerPeripheral::handleTimerEvent() {
    const auto now = currentTime();
    const std::uint32_t compare_mask = pending_compare_mask_;
    const bool update = pending_update_;
    pending_compare_mask_ = 0U;
    pending_update_ = false;

    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        if ((compare_mask & (1U << channel)) != 0U) processCompare(channel, now);
    }
    if (update) processUpdate(false, now);
    else scheduleNextEvent();
}

void TimerPeripheral::processCompare(const std::uint32_t channel, const sim::SimTimeNs now) {
    extrasFor(this).dm_index = 0U;
    auto& state = channels_[channel];
    state.compare_armed = false;
    if (channel < 4U) {
        const std::uint32_t cms = (registerValue(cr1) >> 5U) & 3U;
        const bool flag_on_slope = cms == 0U || cms == 3U
            || (cms == 1U && !counting_up_) || (cms == 2U && counting_up_);
        if (flag_on_slope) {
            setRegister(sr, registerValue(sr) | (1U << (channel + 1U)));
        }
    } else {
        setRegister(sr, registerValue(sr) | (1U << (channel + 12U)));
    }
    const std::uint32_t counter = liveCounterAt(now);

    const bool signal = state.enabled || state.complementary
        || state.mode != TimerChannelMode::Frozen
        || (channel < 4U
            && (registerValue(dier) & (dier_ccie << channel)) != 0U);
    if (signal && compare_callback_) {
        compare_callback_(TimerCompareMatch{now, channel, counter, state.ccr});
    }
    if (signal) {
        traceEvent("timer_compare", {
            {"channel", std::to_string(channel)},
            {"counter", std::to_string(counter)},
            {"ccr", std::to_string(state.ccr)},
        });
    }
    refreshOutputs(now, static_cast<std::int32_t>(channel), false);
    if (channel < 4U && (registerValue(dier) & (dier_ccie << channel)) != 0U) {
        refreshInterruptLevel();
        if (interrupt_callback_) interrupt_callback_();
    } else {
        refreshInterruptLevel();
    }
    if (channel < 4U && (registerValue(dier) & (dier_ccde << channel)) != 0U) {
        emitDmaRequest(
            static_cast<TimerDmaRequest>(
                static_cast<std::uint8_t>(TimerDmaRequest::Compare1) + channel
            ),
            now
        );
    }
    if (mms_ == 3U && channel == 0U) emitTrigger(3U, now);
    if (mms_ >= 4U && mms_ <= 7U && channel == mms_ - 4U) emitTrigger(mms_, now);
}

void TimerPeripheral::processUpdate(
    const bool forced,
    const sim::SimTimeNs now,
    const bool encoder_wrap
) {
    extrasFor(this).dm_index = 0U;
    const std::uint32_t before = forced ? liveCounterAt(now)
        : center_aligned_ ? liveCounterAt(now) : arr_;
    const bool preload_allowed = !udis_;
    if (preload_allowed) {
        if (registerValue(psc) != psc_) {
            // Fold the elapsed time into the prescaler phase before the ratio
            // changes, so the new divisor continues from the true counter
            // phase instead of a stale remainder.
            sim::WideProduct folded = sim::wideMultiply(
                now > counter_epoch_ns_ ? now - counter_epoch_ns_ : 0U, input_clock_hz_);
            folded.low += counter_epoch_phase_;
            folded.high += (folded.low < counter_epoch_phase_) ? 1U : 0U;
            const sim::WideQuotient folded_elapsed = sim::wideDivide(folded, 1000000000U);
            const std::uint64_t divisor = static_cast<std::uint64_t>(psc_) + 1U;
            std::uint64_t folded_low = prescaler_remainder_ + folded_elapsed.low;
            const sim::WideQuotient folded_total = sim::wideDivide(
                {folded_elapsed.high + ((folded_low < prescaler_remainder_) ? 1U : 0U),
                 folded_low},
                divisor);
            prescaler_remainder_ = folded_total.rem;
            counter_epoch_phase_ = folded_elapsed.rem;
        }
        reloadPreloads();
    }

    counter_epoch_ns_ = now;
    if (encoder_wrap) {
        // advanceEncoder already installed the wrapped count and direction.
        counter_epoch_value_ = liveCounterAt(now);
    } else if (center_aligned_) {
        if (forced) {
            counting_up_ = true;
        } else {
            counting_up_ = !counting_up_;
        }
        direction_up_ = counting_up_;
        counter_epoch_value_ = counting_up_ ? 0U : arr_;
        setRegister(cr1, (registerValue(cr1) & ~cr1_dir)
            | (counting_up_ ? 0U : cr1_dir));
    } else {
        counter_epoch_value_ = direction_up_ ? 0U : arr_;
    }
    setRegister(cnt, counter_epoch_value_);

    // RM0440 §29.6.5 / §30.6.5: a channel whose CCR exceeds ARR never
    // matches, so the compare flag is generated by the overflow/underflow.
    if (!forced) {
        std::uint32_t overflow_flags = 0U;
        for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
            const auto& state = channels_[channel];
            if (state.capture_mode || state.ccr <= arr_) continue;
            overflow_flags |= channel < 4U
                ? (1U << (channel + 1U))
                : (1U << (channel + 12U));
        }
        if (overflow_flags != 0U) {
            setRegister(sr, registerValue(sr) | overflow_flags);
        }
    }

    bool update_boundary = true;
    if (forced) {
        repetition_ = rcr_;
    } else if (rcr_ > 0U) {
        if (repetition_ == 0U) repetition_ = rcr_;
        else {
            --repetition_;
            update_boundary = false;
        }
    }

    // URS only suppresses UIF/DMA for software/slave-forced updates; a normal
    // counter overflow/underflow still generates the update interrupt. UDIS
    // suppresses the whole update event, including preload transfers and UIF.
    const bool update_event = preload_allowed && update_boundary && (!urs_ || !forced);
    const bool update_transfer = preload_allowed && update_boundary;
    if (update_event) setRegister(sr, registerValue(sr) | sr_uif);
    refreshInterruptLevel();
    if (update_event && (registerValue(dier) & dier_ude) != 0U) {
        emitDmaRequest(TimerDmaRequest::Update, now);
    }

    if (advanced_timer_ && automatic_output_) {
        auto& extra = extrasFor(this);
        const bool break2_enabled = (registerValue(bdtr) & bdtr_bk2e) != 0U;
        const bool input_active = (break_enabled_ && extra.break1_filtered)
            || (break2_enabled && extra.break2_filtered);
        if (!input_active) {
            break_state_ = false;
            extra.break1_previous = false;
            extra.break2_previous = false;
            moe_ = true;
            setRegister(bdtr, registerValue(bdtr) | bdtr_moe);
        }
    }

    for (auto& channel : channels_) channel.compare_armed = true;
    refreshOutputs(now, -1, true);

    if (retain_updates_) updates_.push_back(TimerUpdate{now, before});
    traceEvent("timer_update", {{"forced", forced ? "true" : "false"}});
    if (update_event && (registerValue(dier) & dier_uie) != 0U && interrupt_callback_) {
        interrupt_callback_();
    }
    if (update_callback_) update_callback_(now);
    if (update_transfer && (mms_ == 2U || (mms_ == 0U && forced))) {
        emitTrigger(mms_, now);
    }

    if (one_pulse_) {
        enabled_ = false;
        setRegister(cr1, registerValue(cr1) & ~cr1_cen);
        restart_pending_ = true;
    }
    scheduleNextEvent();
}

void TimerPeripheral::reloadPreloads() {
    auto& extra = extrasFor(this);
    arr_ = arr_shadow_;
    // RM0440 §30.4.3: a new prescaler ratio is transferred at the update
    // event. The prescaler counter (prescaler_remainder_) keeps its phase, so
    // carry the accumulated tDTS ticks into the new divisor.
    psc_ = registerValue(psc);
    const std::uint64_t divisor = static_cast<std::uint64_t>(psc_) + 1U;
    prescaler_remainder_ = std::min<std::uint64_t>(prescaler_remainder_, divisor - 1U);
    if ((registerValue(dtr2) & dtr2_dtpe) != 0U) {
        dead_time_ticks_ = deadTimeTicks(registerValue(bdtr) & 0xffU);
        extra.dtgf_ticks = deadTimeTicks(registerValue(dtr2) & 0xffU);
    } else {
        dead_time_ticks_ = deadTimeTicks(registerValue(bdtr) & 0xffU);
        extra.dtgf_ticks = deadTimeTicks(registerValue(dtr2) & 0xffU);
    }
    for (auto& state : channels_) {
        if (state.preload && !state.capture_mode) {
            state.ccr = state.ccr_shadow;
            state.ocref = state.ocref_shadow;
        }
    }
}

void TimerPeripheral::refreshOutputs(
    const sim::SimTimeNs now,
    const std::int32_t compare_channel,
    const bool update_event
) {
    static_cast<void>(update_event);
    const std::uint32_t counter = liveCounterAt(now);
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        auto& state = channels_[channel];
        if (state.capture_mode) continue;

        bool desired = state.output_active;
        switch (state.mode) {
        case TimerChannelMode::Frozen:
            break;
        case TimerChannelMode::ActiveOnMatch:
            if (compare_channel == static_cast<std::int32_t>(channel)) desired = true;
            else desired = state.output_active;
            break;
        case TimerChannelMode::InactiveOnMatch:
            if (compare_channel == static_cast<std::int32_t>(channel)) desired = false;
            else desired = state.output_active;
            break;
        case TimerChannelMode::Toggle:
            if (compare_channel == static_cast<std::int32_t>(channel)) {
                desired = !state.output_active;
            } else {
                desired = state.output_active;
            }
            break;
        case TimerChannelMode::Pwm1:
            desired = counter < state.ccr;
            break;
        case TimerChannelMode::Pwm2:
            desired = counter >= state.ccr;
            break;
        case TimerChannelMode::ForcedActive:
            desired = true;
            break;
        case TimerChannelMode::ForcedInactive:
            desired = false;
            break;
        }
        state.ocref = desired;
        state.ocref_shadow = desired;
        applyDeadTime(channel, desired, now);
    }
}

void TimerPeripheral::applyDeadTime(
    const std::uint32_t channel,
    const bool desired_main_active,
    const sim::SimTimeNs now
) {
    auto& state = channels_[channel];
    auto& extra = extrasFor(this);
    auto& channel_extra = extra.channels[channel];

    if (advanced_timer_ && (!moe_ || break_state_)) {
        ++state.dead_time_generation;
        dead_time_events_[channel]->cancel();
        state.output_active = false;
        state.complementary_active = false;
        publishOutput(channel, now);
        return;
    }

    channel_extra.idle_uses_off_state = false;
    channel_extra.break_dead_time_active = false;

    const bool both_enabled = advanced_timer_ && state.enabled && state.complementary;
    const bool want_main = state.enabled && desired_main_active;
    const bool want_complementary = state.complementary
        && (state.enabled ? !desired_main_active : desired_main_active);

    const auto settle = [&](const bool main, const bool complementary) {
        ++state.dead_time_generation;
        dead_time_events_[channel]->cancel();
        state.output_active = main;
        state.complementary_active = complementary;
        publishOutput(channel, now);
    };

    if (!both_enabled || dead_time_ticks_ == 0U) {
        settle(want_main, want_complementary);
        return;
    }

    if (want_main == state.output_active
        && want_complementary == state.complementary_active) {
        publishOutput(channel, now);
        return;
    }



    // RM0440 §29.3.17 / Figure 339: the output that turns off does so
    // immediately; the other output turns on after DTR (rising reference) or
    // DTF (falling reference). The first rising edge is delayed as well.
    ++state.dead_time_generation;
    dead_time_events_[channel]->cancel();
    const std::uint32_t ckd_divider = clockDivision(registerValue(cr1));
    const std::uint64_t timer_clock =
        std::max<std::uint64_t>(1U, input_clock_hz_ / ckd_divider);
    const bool rising_edge = want_main;
    const std::uint32_t ticks = (rising_edge
        || (registerValue(dtr2) & dtr2_dtae) == 0U)
        ? dead_time_ticks_ : extra.dtgf_ticks;
    const sim::SimTimeNs delay = durationForTicks(ticks, timer_clock);

    const bool target_main = want_main;
    const bool target_complementary = want_complementary;
    if (want_main) {
        if (state.complementary_active) {
            state.complementary_active = false;
            publishOutput(channel, now);
        }
    } else if (state.output_active) {
        state.output_active = false;
        publishOutput(channel, now);
    }

    const std::uint64_t generation = state.dead_time_generation;
    static_cast<void>(dead_time_events_[channel]->scheduleAfter(delay, [this, channel,
        generation, target_main, target_complementary]() {
        auto& current = channels_[channel];
        if (generation != current.dead_time_generation) return;
        current.output_active = target_main;
        current.complementary_active = target_complementary;
        publishOutput(channel, currentTime());
    }));
}

void TimerPeripheral::publishOutput(const std::uint32_t channel, const sim::SimTimeNs now) {
    auto& state = channels_[channel];
    auto& channel_extra = extrasFor(this).channels[channel];
    const auto active_level = [](const bool active, const TimerPolarity polarity) {
        if (active) return polarity == TimerPolarity::ActiveHigh;
        return polarity == TimerPolarity::ActiveLow;
    };
    const auto off_state_level = [](const TimerPolarity polarity) {
        return polarity == TimerPolarity::ActiveLow;
    };
    const auto idle_level = [this, channel](const bool complementary) {
        return (registerValue(cr2) & outputIdleBit(channel, complementary)) != 0U;
    };

    bool main_high = false;
    bool complementary_high = false;
    bool high_z = false;
    const bool forced_idle = advanced_timer_ && (!moe_ || break_state_);
    if (forced_idle) {
        if (channel_extra.break_dead_time_active
            || channel_extra.idle_uses_off_state) {
            main_high = off_state_level(state.polarity);
            complementary_high = state.complementary
                ? off_state_level(state.complementary_polarity) : false;
        } else if (ossi_) {
            main_high = idle_level(false);
            complementary_high = state.complementary ? idle_level(true) : false;
        } else {
            high_z = true;
        }
    } else {
        if (state.enabled) {
            main_high = active_level(state.output_active, state.polarity);
        } else if (advanced_timer_ && ossr_) {
            main_high = off_state_level(state.polarity);
        } else {
            high_z = true;
        }
        if (state.complementary) {
            complementary_high = active_level(
                state.complementary_active, state.complementary_polarity
            );
        } else if (advanced_timer_ && ossr_) {
            complementary_high = off_state_level(state.complementary_polarity);
        }
    }
    if (main_high && complementary_high && state.enabled && state.complementary) {
        // The dead-time generator never drives both switches on together.
        complementary_high = false;
    }
    channel_extra.high_z = high_z;

    const auto publish = [&](const bool complementary, const bool high) {
        bool& published = complementary ? state.complementary_level : state.output_level;
        if (high == published) return;
        published = high;
        if (output_callback_) output_callback_(channel, complementary, high, now);
        if (tracePasses("timer_output")) {
            traceEvent("timer_output", {
                {"channel", std::to_string(channel)},
                {"complementary", complementary ? "true" : "false"},
                {"high", high ? "true" : "false"},
                {"high_z", high_z ? "true" : "false"},
            });
        }
    };
    publish(false, main_high);
    publish(true, complementary_high);
}

void TimerPeripheral::forceOutputsIdle(const sim::SimTimeNs now) {
    auto& extra = extrasFor(this);
    const bool break2_only = extra.break2_filtered && !extra.break1_filtered;
    for (std::uint32_t channel = 0U; channel < channel_count; ++channel) {
        auto& state = channels_[channel];
        auto& channel_extra = extra.channels[channel];
        state.output_active = false;
        state.complementary_active = false;
        ++state.dead_time_generation;
        dead_time_events_[channel]->cancel();
        channel_extra.idle_uses_off_state = break2_only;
        const bool use_dead_time = advanced_timer_ && ossi_ && dead_time_ticks_ != 0U
            && state.enabled && state.complementary;
        channel_extra.break_dead_time_active = use_dead_time;
        channel_extra.high_z = false;
        publishOutput(channel, now);
        if (!use_dead_time) {
            continue;
        }
        // RM0440 §29.3.18: outputs first go to their inactive level, then to
        // the OISx/OISxN idle level after the dead time when OSSI=1.
        const std::uint32_t ckd_divider = clockDivision(registerValue(cr1));
        const std::uint64_t timer_clock =
            std::max<std::uint64_t>(1U, input_clock_hz_ / ckd_divider);
        const sim::SimTimeNs delay = durationForTicks(dead_time_ticks_, timer_clock);
        const std::uint64_t generation = state.dead_time_generation;
        static_cast<void>(dead_time_events_[channel]->scheduleAfter(delay, [this, channel,
            generation]() {
            auto& current = channels_[channel];
            if (generation != current.dead_time_generation) return;
            extrasFor(this).channels[channel].break_dead_time_active = false;
            publishOutput(channel, currentTime());
        }));
    }
    refreshInterruptLevel();
}

void TimerPeripheral::updateBreakState(const sim::SimTimeNs now) {
    auto& extra = extrasFor(this);
    const std::uint32_t bdtr_value = registerValue(bdtr);
    const bool break2_enabled = (bdtr_value & bdtr_bk2e) != 0U;
    const bool break1_armed = (bdtr_value & bdtr_bkbid) == 0U
        || (bdtr_value & bdtr_bkdsrm) == 0U;
    const bool break2_armed = (bdtr_value & bdtr_bk2bid) == 0U
        || (bdtr_value & bdtr_bk2dsrm) == 0U;
    const bool active1 = break_enabled_ && break1_armed && extra.break1_filtered;
    const bool active2 = break2_enabled && break2_armed && extra.break2_filtered;
    const bool rising1 = active1 && !extra.break1_previous;
    const bool rising2 = active2 && !extra.break2_previous;
    extra.break1_previous = active1;
    extra.break2_previous = active2;
    break_state_ = active1 || active2;
    if (!rising1 && !rising2) return;

    if (rising1) setRegister(sr, registerValue(sr) | sr_bif);
    if (rising2) setRegister(sr, registerValue(sr) | sr_b2if);
    if (advanced_timer_) {
        moe_ = false;
        setRegister(bdtr, registerValue(bdtr) & ~bdtr_moe);
        forceOutputsIdle(now);
        refreshInterruptLevel();
        if ((registerValue(dier) & dier_bie) != 0U && interrupt_callback_) {
            interrupt_callback_();
        }
    }
    traceEvent("timer_break", {
        {"break1", rising1 ? "true" : "false"},
        {"break2", rising2 ? "true" : "false"},
    });
}

void TimerPeripheral::emitTrigger(const std::uint32_t source, const sim::SimTimeNs now) {
    if (trigger_callback_) trigger_callback_(source, now);
    // Default reset TRGO (MMS=000) is internal housekeeping unless an actual
    // selected sink consumes it; never emit the legacy trace for source 0.
    if (source != 0U && tracePasses("timer_trigger")) {
        traceEvent("timer_trigger", {{"source", std::to_string(source)}});
    }
}

void TimerPeripheral::emitDmaRequest(const TimerDmaRequest request, const sim::SimTimeNs now) {
    if (dma_request_callback_) dma_request_callback_(request, now);
}

void TimerPeripheral::doCapture(const std::uint32_t channel, const sim::SimTimeNs now) {
    if (channel >= 4U) return;
    auto& state = channels_[channel];
    const std::uint32_t captured = liveCounterAt(now);
    const std::uint32_t capture_flag = 1U << (channel + 1U);
    const bool already_pending = state.capture_pending
        || (registerValue(sr) & capture_flag) != 0U;
    if (already_pending) {
        state.overcapture = true;
        setRegister(sr, registerValue(sr) | (sr_ccof << channel));
    }
    state.ccr = captured;
    state.ccr_shadow = captured;
    state.captured = captured;
    state.capture_pending = true;
    setRegister(ccrOffset(channel), captured);
    setRegister(sr, registerValue(sr) | capture_flag);
    refreshInterruptLevel();
    if (capture_callback_) {
        capture_callback_(TimerCaptureEvent{now, channel, captured, state.overcapture});
    }
    traceEvent("timer_capture", {
        {"channel", std::to_string(channel)},
        {"captured", std::to_string(captured)},
        {"overcapture", state.overcapture ? "true" : "false"},
    });
    if ((registerValue(dier) & (dier_ccie << channel)) != 0U && interrupt_callback_) {
        interrupt_callback_();
    }
    if ((registerValue(dier) & (dier_ccde << channel)) != 0U) {
        emitDmaRequest(
            static_cast<TimerDmaRequest>(
                static_cast<std::uint8_t>(TimerDmaRequest::Compare1) + channel
            ),
            now
        );
    }
}

void TimerPeripheral::setCaptureInput(const std::uint32_t channel, const bool high) {
    if (channel >= 4U) return;
    auto& state = channels_[channel];
    const auto now = currentTime();
    const bool previous_level = state.input_level;
    const bool changed = high != previous_level;
    state.input_level = high;

    if (channel < 2U) {
        const bool effective = high ^ (state.polarity == TimerPolarity::ActiveLow);
        setTriggerInputLevel(channel == 0U ? 5U : 6U, effective, now);
        if (channel == 0U && changed && triggerSource(smcr_) == 4U) {
            // TI1F_ED pulses on every TI1 edge, so both edges can trigger a
            // reset/start event.
            trigger_inputs_[4] = true;
            selected_trigger_level_ = true;
            handleSelectedTrigger(true, true, now);
            trigger_inputs_[4] = false;
            selected_trigger_level_ = false;
        }
        if (encoderMode()) {
            handleEncoderEdge(channel, effective, now);
            return;
        }
    }
    if (!state.capture_mode) return;

    const auto commit_capture = [&](const bool rising) {
        state.pending_edge = false;
        state.filter_samples = 0U;
        if (rising ? state.polarity != TimerPolarity::ActiveHigh
                   : state.polarity != TimerPolarity::ActiveLow) {
            return;
        }
        if (state.input_prescaler > 0U) {
            if (state.prescaler_phase < state.input_prescaler) {
                ++state.prescaler_phase;
                return;
            }
            state.prescaler_phase = 0U;
        }
        doCapture(channel, now);
    };

    if (!changed) {
        if (!state.pending_edge) return;
        if (state.filter_samples < 0xffU) ++state.filter_samples;
        const std::uint32_t required = captureFilterSamples(state.input_filter);
        if (required > 0U && state.filter_samples + 1U < required) return;
        commit_capture(state.pending_rising);
        return;
    }

    state.pending_edge = true;
    state.pending_rising = high;
    state.filter_samples = 0U;
    if (state.input_filter == 0U || captureFilterSamples(state.input_filter) <= 1U) {
        commit_capture(high);
    }
}

void TimerPeripheral::setBreakInput(const bool high) {
    auto& extra = extrasFor(this);
    const auto now = currentTime();
    extra.break1_level = high;
    break_input_level_ = high;
    const std::uint32_t bdtr_value = registerValue(bdtr);
    const std::uint32_t code = (bdtr_value >> bdtr_bkf_shift) & bdtr_bkf_mask;
    const bool armed = (bdtr_value & bdtr_bkbid) == 0U
        || (bdtr_value & bdtr_bkdsrm) == 0U;
    const bool desired = break_enabled_ && armed && (high == break_polarity_);
    if (code == 0U || !break_enabled_ || eventLoop() == nullptr) {
        if (extra.break1_event) extra.break1_event->cancel();
        extra.break1_filtered = desired;
        updateBreakState(now);
        return;
    }
    const std::uint64_t sequence = ++extra.break1_sequence;
    if (extra.break1_event) extra.break1_event->cancel();
    if (desired == extra.break1_filtered) {
        updateBreakState(now);
        return;
    }
    const std::uint32_t ckd_divider = clockDivision(registerValue(cr1));
    const std::uint64_t sample_hz = breakFilterClockHz(
        code, input_clock_hz_, ckd_divider
    );
    const sim::SimTimeNs delay = durationForTicks(
        breakFilterSamples(code), sample_hz
    );
    static_cast<void>(extra.break1_event->scheduleAfter(delay, [this, sequence, desired]() {
        auto& current = extrasFor(this);
        if (sequence != current.break1_sequence) return;
        current.break1_filtered = desired;
        updateBreakState(currentTime());
    }));
}

void TimerPeripheral::setExternalTriggerInput(const bool high) {
    // SMCR.ETP selects the active edge/level of ETR.
    const bool polarity = (smcr_ & (1U << 15U)) != 0U;
    setInternalTriggerInput(7U, high ^ polarity);
}

void TimerPeripheral::setInternalTriggerInput(const std::uint32_t source, const bool high) {
    setTriggerInputLevel(source, high, currentTime());
}

void TimerPeripheral::applyExternalClockEdge(const sim::SimTimeNs now) {
    const std::uint32_t position = liveCounterAt(now);
    std::uint32_t next = position;
    bool wrapped = false;
    if (direction_up_) {
        next = position == arr_ ? 0U : position + 1U;
        wrapped = next == 0U;
    } else {
        next = position == 0U ? arr_ : position - 1U;
        wrapped = next == arr_;
    }
    rephase(now, next);
    if (wrapped) processUpdate(false, now);
    else scheduleNextEvent();
}

bool TimerPeripheral::encoderMode() const noexcept {
    const std::uint32_t sms = slaveMode(smcr_);
    return sms >= 1U && sms <= 3U;
}

void TimerPeripheral::resetEncoderState() noexcept {
    const auto effective_level = [this](const std::uint32_t channel) {
        const auto& state = channels_[channel];
        return state.input_level ^ (state.polarity == TimerPolarity::ActiveLow);
    };
    encoder_ti1_level_ = effective_level(0U);
    encoder_ti2_level_ = effective_level(1U);
    encoder_initialized_ = true;
}

void TimerPeripheral::handleEncoderEdge(
    const std::uint32_t channel,
    const bool effective_high,
    const sim::SimTimeNs now
) {
    const std::uint32_t sms = slaveMode(smcr_);
    if (sms < 1U || sms > 3U) return;

    if (!encoder_initialized_) {
        resetEncoderState();
        return;
    }

    const bool previous_ti1 = encoder_ti1_level_;
    const bool previous_ti2 = encoder_ti2_level_;
    const bool ti1 = channel == 0U ? effective_high : previous_ti1;
    const bool ti2 = channel == 1U ? effective_high : previous_ti2;
    const bool ti1_changed = ti1 != previous_ti1;
    const bool ti2_changed = ti2 != previous_ti2;

    const std::uint32_t previous_state =
        (static_cast<std::uint32_t>(previous_ti1) << 1U)
        | static_cast<std::uint32_t>(previous_ti2);
    const std::uint32_t current_state =
        (static_cast<std::uint32_t>(ti1) << 1U)
        | static_cast<std::uint32_t>(ti2);
    const std::int32_t delta =
        encoder_delta[(previous_state << 2U) | current_state];

    encoder_ti1_level_ = ti1;
    encoder_ti2_level_ = ti2;

    // RM0440 encoder modes: mode 1 counts TI1FP2 edges (direction from
    // TI2FP1), mode 2 counts TI2FP2 edges (direction from TI1FP1), mode 3
    // counts both.
    const bool count_edge = sms == 1U ? ti1_changed
        : sms == 2U ? ti2_changed
        : (ti1_changed || ti2_changed);
    if (enabled_ && count_edge && delta != 0) advanceEncoder(delta, now);
}

void TimerPeripheral::advanceEncoder(const std::int32_t delta, const sim::SimTimeNs now) {
    if (delta == 0) return;
    const std::uint64_t period = static_cast<std::uint64_t>(arr_) + 1U;
    std::int64_t candidate = static_cast<std::int64_t>(liveCounterAt(now)) + delta;
    bool wrapped = false;
    if (candidate < 0) {
        candidate += static_cast<std::int64_t>(period);
        wrapped = true;
    } else if (candidate >= static_cast<std::int64_t>(period)) {
        candidate -= static_cast<std::int64_t>(period);
        wrapped = true;
    }
    direction_up_ = delta > 0;
    counting_up_ = direction_up_;
    setRegister(cr1, (registerValue(cr1) & ~cr1_dir)
        | (direction_up_ ? 0U : cr1_dir));
    rephase(now, static_cast<std::uint32_t>(candidate));
    if (wrapped) processUpdate(false, now, true);
    else scheduleNextEvent();
}

void TimerPeripheral::setTriggerInputLevel(
    const std::uint32_t source,
    const bool high,
    const sim::SimTimeNs now
) {
    if (source >= trigger_inputs_.size()) return;
    trigger_inputs_[source] = high;
    if (triggerSource(smcr_) != source) return;
    const bool previous = selected_trigger_level_;
    selected_trigger_level_ = high;
    if (previous == high) return;
    handleSelectedTrigger(high, high && !previous, now);
}

void TimerPeripheral::handleSelectedTrigger(
    const bool high,
    const bool rising,
    const sim::SimTimeNs now
) {
    const std::uint32_t sms = slaveMode(smcr_);
    const bool cen = (registerValue(cr1) & cr1_cen) != 0U;
    const auto set_trigger_flag = [&]() {
        setRegister(sr, registerValue(sr) | sr_tif);
        refreshInterruptLevel();
        if ((registerValue(dier) & dier_tde) != 0U) {
            emitDmaRequest(TimerDmaRequest::Trigger, now);
        }
        if ((registerValue(dier) & (1U << 6U)) != 0U && interrupt_callback_) {
            interrupt_callback_();
        }
    };

    if (sms == 5U || sms == 9U) { // Gated, and gated + reset.
        if (!cen) return; // CEN must be armed in gated modes.
        if (high) {
            const std::uint32_t position = liveCounterAt(now);
            enabled_ = true;
            rephase(now, position);
            scheduleNextEvent();
        } else {
            captureCounter();
            pending_update_ = false;
            pending_compare_mask_ = 0U;
            timer_event_.cancel();
            if (sms == 9U) {
                rephase(now, 0U);
                enabled_ = false;
                processUpdate(true, now);
            } else {
                enabled_ = false;
            }
        }
        set_trigger_flag();
        return;
    }
    if (!rising) return;

    switch (sms) {
    case 4U: // Reset mode.
        rephase(now, 0U);
        processUpdate(true, now);
        set_trigger_flag();
        break;
    case 6U: // Trigger mode.
        if (!cen) return;
        {
            const std::uint32_t position = liveCounterAt(now);
            enabled_ = true;
            rephase(now, position);
            scheduleNextEvent();
        }
        set_trigger_flag();
        break;
    case 7U: // External clock mode 1: TRGI edges feed the prescaler.
        if (!cen) return;
        if (++prescaler_remainder_ <= static_cast<std::uint64_t>(psc_)) return;
        prescaler_remainder_ = 0U;
        applyExternalClockEdge(now);
        break;
    case 8U: // Combined reset + trigger.
        if (!cen) return;
        rephase(now, 0U);
        enabled_ = true;
        processUpdate(true, now);
        set_trigger_flag();
        break;
    default:
        break;
    }
}

} // namespace fil::stm32g4
// CANARY 1796609798
