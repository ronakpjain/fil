#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t isr = 0x00;
constexpr std::uint32_t ier = 0x04;
constexpr std::uint32_t cr = 0x08;
constexpr std::uint32_t cfgr = 0x0c;
constexpr std::uint32_t cfgr2 = 0x10;
constexpr std::uint32_t smpr1 = 0x14;
constexpr std::uint32_t smpr2 = 0x18;
constexpr std::uint32_t tr1 = 0x20;
constexpr std::uint32_t tr2 = 0x24;
constexpr std::uint32_t tr3 = 0x28;
constexpr std::uint32_t sqr1 = 0x30;
constexpr std::uint32_t sqr2 = 0x34;
constexpr std::uint32_t sqr3 = 0x38;
constexpr std::uint32_t sqr4 = 0x3c;
constexpr std::uint32_t dr = 0x40;
constexpr std::uint32_t jsqr = 0x4c;
constexpr std::uint32_t ofr1 = 0x60;
constexpr std::uint32_t jdr1 = 0x80;
constexpr std::uint32_t awd2cr = 0xa0;
constexpr std::uint32_t awd3cr = 0xa4;

constexpr std::uint32_t adrdy = 1U << 0U;
constexpr std::uint32_t eosmp = 1U << 1U;
constexpr std::uint32_t eoc = 1U << 2U;
constexpr std::uint32_t eos = 1U << 3U;
constexpr std::uint32_t ovr = 1U << 4U;
constexpr std::uint32_t jeoc = 1U << 5U;
constexpr std::uint32_t jeos = 1U << 6U;
constexpr std::uint32_t awd1_flag = 1U << 7U;
constexpr std::uint32_t awd2_flag = 1U << 8U;
constexpr std::uint32_t awd3_flag = 1U << 9U;
constexpr std::uint32_t jqovf = 1U << 10U;
constexpr std::uint32_t interrupt_mask =
    adrdy | eosmp | eoc | eos | ovr | jeoc | jeos | awd1_flag | awd2_flag | awd3_flag | jqovf;

constexpr std::uint32_t aden = 1U << 0U;
constexpr std::uint32_t addis = 1U << 1U;
constexpr std::uint32_t adstart = 1U << 2U;
constexpr std::uint32_t jadstart = 1U << 3U;
constexpr std::uint32_t adstp = 1U << 4U;
constexpr std::uint32_t jadstp = 1U << 5U;
constexpr std::uint32_t adcal = 1U << 31U;
constexpr std::uint32_t continuous = 1U << 13U;
constexpr std::uint32_t dmaen = 1U << 0U;
constexpr std::uint32_t ovrmod = 1U << 12U;
constexpr std::uint32_t jqdis = 1U << 31U;
constexpr std::uint32_t extsel_shift = 5U;
constexpr std::uint32_t extsel_mask = 0x1fU << extsel_shift;
constexpr std::uint32_t exten_shift = 10U;
constexpr std::uint32_t exten_mask = 0x3U << exten_shift;
constexpr std::uint32_t align = 1U << 15U;
constexpr std::uint32_t jm = 1U << 21U;
constexpr std::uint32_t awd1sgl = 1U << 22U;
constexpr std::uint32_t awd1en = 1U << 23U;
constexpr std::uint32_t jawd1en = 1U << 24U;
constexpr std::uint32_t awd1ch_shift = 26U;
constexpr std::uint32_t awd1ch_mask = 0x1fU << awd1ch_shift;

constexpr std::uint32_t jl_mask = 0x3U;
constexpr std::uint32_t jextsel_shift = 2U;
constexpr std::uint32_t jextsel_mask = 0x1fU << jextsel_shift;
constexpr std::uint32_t jexten_shift = 7U;
constexpr std::uint32_t jexten_mask = 0x3U << jexten_shift;
constexpr std::uint32_t jsq_shift = 9U;
constexpr std::uint32_t jsq_stride = 6U;

constexpr std::uint32_t rovse = 1U << 0U;
constexpr std::uint32_t jovse = 1U << 1U;
constexpr std::uint32_t ovsr_shift = 2U;
constexpr std::uint32_t ovsr_mask = 0x7U << ovsr_shift;
constexpr std::uint32_t ovss_shift = 5U;
constexpr std::uint32_t ovss_mask = 0xfU << ovss_shift;
constexpr std::uint32_t trovs = 1U << 9U;

constexpr std::uint32_t offset_enable = 1U << 31U;
constexpr std::uint32_t offset_channel_shift = 26U;
constexpr std::uint32_t offset_channel_mask = 0x1fU << offset_channel_shift;
constexpr std::uint32_t saten = 1U << 25U;
constexpr std::uint32_t offset_positive = 1U << 24U;
constexpr std::uint32_t offset_mask = 0xfffU;

bool triggeredRegularOversampling(const std::uint32_t cfgr2_value) noexcept {
    return (cfgr2_value & (rovse | trovs)) == (rovse | trovs);
}

constexpr std::uint32_t tr_low_mask = 0xfffU;
constexpr std::uint32_t tr_high_shift = 16U;
constexpr std::uint32_t tr2_low_mask = 0xffU;
constexpr std::uint32_t tr2_high_shift = 16U;

bool edgeMatches(const std::uint32_t polarity, const bool level) noexcept {
    return (level && (polarity & 0x1U) != 0U)
        || (!level && (polarity & 0x2U) != 0U);
}

bool isJdrOffset(const std::uint32_t word_offset) noexcept {
    return word_offset >= jdr1 && word_offset < jdr1 + 4U * 4U
        && ((word_offset - jdr1) % 4U) == 0U;
}

/**
 * State that has no storage in the public AdcPeripheral declaration.
 *
 * The injected context queue needs two contexts (active + one pending) and the
 * AWD1 digital filter needs a consecutive-detection counter. Both are kept in a
 * per-instance side table until the class carries native members.
 */
struct AdcModelState {
    bool queue_active_valid{false};
    bool queue_pending_valid{false};
    std::uint32_t queue_pending{0U};
    std::uint32_t awd1_consecutive{0U};
    std::uint32_t awd1_last_channel{std::numeric_limits<std::uint32_t>::max()};
    // CFGR2.TROVS accumulation: one raw conversion per trigger.
    std::uint32_t triggered_oversample_sum{0U};
    std::uint32_t triggered_oversample_count{0U};
    bool triggered_oversample_sequence{false};
    bool result_ready{false};
};

std::unordered_map<const AdcPeripheral*, AdcModelState> adc_model_states;

AdcModelState& modelState(const AdcPeripheral* const adc) {
    return adc_model_states[adc];
}

} // namespace

AdcPeripheral::AdcPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0xC4, event_loop, trace),
    conversion_event_(event_loop),
    injected_event_(event_loop),
    ready_event_(event_loop),
    calibration_event_(event_loop) {
    setResetValue(tr1, 0x0fff0000U);
    setResetValue(tr2, 0x00ff0000U);
    setResetValue(tr3, 0x00ff0000U);
    // RM0440 §21.7.4: ADC_CFGR resets with JQDIS=1 (injected queue disabled).
    setResetValue(cfgr, 0x80000000U);
    reset();
}

AdcPeripheral::~AdcPeripheral() {
    adc_model_states.erase(this);
}

AdcCommonPeripheral::AdcCommonPeripheral(
    std::string name, std::vector<AdcPeripheral*> members,
    sim::EventLoop* const event_loop, sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x100, event_loop, trace), members_(std::move(members)) {
    reset();
}

void AdcCommonPeripheral::setSystemClockHz(const std::uint64_t frequency_hz) {
    // Legacy standalone helper keeps the prior test-facing behavior explicitly.
    setClockInputs(frequency_hz, frequency_hz);
}

void AdcCommonPeripheral::setClockInputs(
    const std::uint64_t hclk_hz, const std::uint64_t async_kernel_hz,
    const bool clock_enabled, const bool hclk_div1_allowed
) {
    hclk_hz_ = hclk_hz;
    async_kernel_hz_ = async_kernel_hz;
    clock_enabled_ = clock_enabled;
    hclk_div1_allowed_ = hclk_div1_allowed;
    updateMemberClocks();
}

void AdcCommonPeripheral::setGroupReset(const bool asserted) {
    if (reset_asserted_ == asserted) return;
    reset_asserted_ = asserted;
    if (asserted) RegisterPeripheral::reset();
    for (AdcPeripheral* member : members_) {
        if (member != nullptr) member->setResetHeld(asserted);
    }
    updateMemberClocks();
}

void AdcCommonPeripheral::storeRegister(
    const std::uint32_t word_offset, const std::uint32_t previous,
    const std::uint32_t value, const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(write_mask);
    static_cast<void>(context);
    if (reset_asserted_) {
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset != 0x08U) return;
    constexpr std::uint32_t clock_fields = (3U << 16U) | (0x0fU << 18U);
    constexpr std::uint32_t active = (1U << 0U) | (1U << 1U) | (1U << 2U)
        | (1U << 3U) | (1U << 4U) | (1U << 31U);
    const bool member_enabled = std::any_of(members_.begin(), members_.end(),
        [](const AdcPeripheral* member) {
            return member != nullptr && (member->peekRegister(0x08U) & active) != 0U;
        });
    if (member_enabled) {
        setRegister(word_offset, (value & ~clock_fields) | (previous & clock_fields));
    }
    updateMemberClocks();
}

void AdcCommonPeripheral::onReset() { updateMemberClocks(); }

void AdcCommonPeripheral::updateMemberClocks() {
    const std::uint32_t ccr = registerValue(0x08U);
    const std::uint32_t mode = (ccr >> 16U) & 0x3U;
    static constexpr std::uint16_t async_dividers[16]{1,2,4,6,8,10,12,16,32,64,128,256,0,0,0,0};
    const std::uint32_t presc = (ccr >> 18U) & 0x0fU;
    const std::uint64_t async_clock = presc < 12U
        ? async_kernel_hz_ / async_dividers[presc] : 0U;
    const std::uint64_t synchronous_clock = mode == 1U
        ? (hclk_div1_allowed_ ? hclk_hz_ : 0U)
        : mode == 2U ? hclk_hz_ / 2U : mode == 3U ? hclk_hz_ / 4U : async_clock;
    const std::uint64_t clock = reset_asserted_ ? 0U : mode == 0U ? async_clock
        : clock_enabled_ ? synchronous_clock : 0U;
    for (AdcPeripheral* member : members_) {
        if (member != nullptr) member->setInputClockHz(clock);
    }
}

mem::MemoryResult<std::uint64_t> AdcPeripheral::read(
    const std::uint32_t offset,
    const mem::AccessSize size,
    const mem::AccessContext& context
) {
    synchronizeLazyConversions();
    return RegisterPeripheral::read(offset, size, context);
}

mem::MemoryResult<std::uint64_t> AdcPeripheral::write(
    const std::uint32_t offset,
    const mem::AccessSize size,
    const std::uint64_t value,
    const mem::AccessContext& context
) {
    synchronizeLazyConversions();
    auto result = RegisterPeripheral::write(offset, size, value, context);
    if (result) refreshConversionScheduling();
    return result;
}

void AdcPeripheral::setChannelValue(const std::uint32_t channel, const std::uint16_t value) {
    synchronizeLazyConversions();
    if (channel < channel_values_.size()) {
        channel_values_[channel] = static_cast<std::uint16_t>(std::min<std::uint16_t>(value, 0x0fffU));
        channel_overrides_[channel] = true;
    }
}

void AdcPeripheral::setChannelProvider(ChannelProvider provider) {
    synchronizeLazyConversions();
    certified_provider_ = false;
    channel_provider_ = std::move(provider);
}

void AdcPeripheral::setCertifiedChannelProvider(ChannelProvider provider) {
    synchronizeLazyConversions();
    channel_provider_ = std::move(provider);
    certified_provider_ = true;
    refreshConversionScheduling();
}

void AdcPeripheral::setSampleCallback(SampleCallback callback) {
    synchronizeLazyConversions();
    sample_callback_ = std::move(callback);
    certified_sample_callback_ = false;
    owner_local_guard_ = {};
    refreshConversionScheduling();
}

void AdcPeripheral::setInjectedSampleCallback(SampleCallback callback) {
    synchronizeLazyConversions();
    injected_sample_callback_ = std::move(callback);
}

void AdcPeripheral::setCertifiedSampleCallback(
    SampleCallback callback, std::function<bool()> guard
) {
    synchronizeLazyConversions();
    sample_callback_ = std::move(callback);
    owner_local_guard_ = std::move(guard);
    certified_sample_callback_ = true;
    certified_interrupt_generation_ = interruptLevelCallbackGeneration();
    refreshConversionScheduling();
}

bool AdcPeripheral::ownerLocalTrusted() const {
    return certified_sample_callback_ && certified_provider_ && !interrupt_callback_
        && !traceObserverActive()
        && certified_interrupt_generation_ == interruptLevelCallbackGeneration()
        && owner_local_guard_ && owner_local_guard_();
}

void AdcPeripheral::setInterruptCallback(InterruptCallback callback) {
    synchronizeLazyConversions();
    interrupt_callback_ = std::move(callback);
    certified_sample_callback_ = false;
    updateInterruptLevel();
    refreshConversionScheduling();
}

void AdcPeripheral::setResetHeld(const bool asserted) {
    if (reset_held_ == asserted) return;
    reset_held_ = asserted;
    if (asserted) RegisterPeripheral::reset();
}

void AdcPeripheral::notifyTrigger(
    const bool injected, const std::uint8_t selection, const bool level
) {
    notifyTrigger(injected, selection, level, currentTime());
}

void AdcPeripheral::notifyTrigger(
    const bool injected, const std::uint8_t selection, const bool level,
    const sim::SimTimeNs time_ns
) {
    synchronizeLazyConversions();
    if (selection >= 32U) return;
    auto& levels = trigger_levels_[injected ? 1U : 0U];
    const std::uint64_t bit = std::uint64_t{1U} << selection;
    const bool previous = (levels & bit) != 0U;
    if (previous == level) return;
    if (level) levels |= bit;
    else levels &= ~bit;
    notifyGroupTrigger(
        injected, selection, level,
        std::max(time_ns, currentTime())
    );
}

void AdcPeripheral::notifyGroupTrigger(
    const bool injected, const std::uint8_t selection, const bool level,
    const sim::SimTimeNs time_ns
) {
    const std::uint32_t control = registerValue(cr);
    if ((control & aden) == 0U || input_clock_hz_ == 0U) return;
    if ((registerValue(isr) & adrdy) == 0U) return;

    if (!injected) {
        const std::uint32_t polarity = (registerValue(cfgr) & exten_mask) >> exten_shift;
        if (polarity == 0U) return;
        if ((((registerValue(cfgr) & extsel_mask) >> extsel_shift)
             & 0x1fU) != selection) return;
        if (!edgeMatches(polarity, level)) return;
        if ((control & adstart) == 0U) return;
        if (injected_active_) {
            // RM0440 §21.4.19 figure 98: a regular trigger during injection is
            // ignored while a preempted regular rank is already saved. When the
            // regular group is idle, defer it until the injected sequence ends.
            if (!regular_preempted_) pending_regular_trigger_ = true;
            return;
        }
        if (regularBusy()) return;
        beginRegularSequence(time_ns);
        return;
    }

    const std::uint32_t sequencer = registerValue(jsqr);
    const std::uint32_t polarity = (sequencer & jexten_mask) >> jexten_shift;
    if (polarity == 0U) return;
    if (((sequencer & jextsel_mask) >> jextsel_shift) != selection) return;
    if (!edgeMatches(polarity, level)) return;
    if ((control & jadstart) == 0U) return;
    const bool queue_disabled = (registerValue(cfgr) & jqdis) != 0U;
    if (!queue_disabled) {
        const auto& state = modelState(this);
        // RM0440 §21.4.21: with JQM=1 an empty context queue disables hardware
        // injected triggers until software writes a new context.
        if (!state.queue_active_valid && (registerValue(cfgr) & jm) != 0U) return;
    }
    if (injected_active_) return;
    startInjectedSequence(time_ns);
}

void AdcPeripheral::setInputClockHz(const std::uint64_t frequency_hz) {
    const std::uint64_t next_hz = frequency_hz;
    if (next_hz == input_clock_hz_) return;

    synchronizeLazyConversions();
    const sim::SimTimeNs now = currentTime();

    if (next_hz == 0U) {
        const bool armed = next_conversion_ns_.has_value();
        const bool gap = conversionIsGap();
        if (armed) {
            const sim::SimTimeNs remaining_ns = *next_conversion_ns_ > now
                ? *next_conversion_ns_ - now : 0U;
            if (conversion_delay_override_ns_ != 0U) {
                suspended_override_ns_ = remaining_ns;
            } else {
                if (remaining_ns > std::numeric_limits<std::uint64_t>::max() / input_clock_hz_) {
                    throw std::overflow_error("ADC suspended-cycle count overflow");
                }
                suspended_conversion_cycles_ = remaining_ns * input_clock_hz_;
            }
        }
        conversion_event_.cancel();
        next_conversion_ns_.reset();
        if (!regular_preempted_) {
            conversion_state_ = armed
                ? (gap ? ConversionState::suspended_gap : ConversionState::suspended)
                : ConversionState::idle;
        }

        if (injected_active_ && next_injected_ns_) {
            const sim::SimTimeNs remaining_ns = *next_injected_ns_ > now
                ? *next_injected_ns_ - now : 0U;
            if (conversion_delay_override_ns_ != 0U) {
                suspended_injected_override_ns_ = remaining_ns;
            } else {
                if (remaining_ns > std::numeric_limits<std::uint64_t>::max() / input_clock_hz_) {
                    throw std::overflow_error("ADC injected suspended-cycle count overflow");
                }
                suspended_injected_cycles_ = remaining_ns * input_clock_hz_;
            }
            injected_event_.cancel();
            next_injected_ns_.reset();
            injected_state_ = InjectedState::suspended;
        }
        input_clock_hz_ = 0U;
        return;
    }

    const std::uint64_t previous_hz = input_clock_hz_;
    const bool gap = conversionIsGap();
    const bool event_pending = conversionEventArmed();
    std::optional<sim::SimTimeNs> rescheduled_time;
    if (suspended_override_ns_ != 0U) {
        if (suspended_override_ns_ > std::numeric_limits<sim::SimTimeNs>::max() - now)
            throw std::overflow_error("ADC conversion time overflow during override resume");
        rescheduled_time = now + suspended_override_ns_;
        suspended_override_ns_ = 0U;
    } else if (suspended_conversion_cycles_ != 0U) {
        sim::SimTimeNs delay = suspended_conversion_cycles_ / next_hz;
        if (suspended_conversion_cycles_ % next_hz != 0U) ++delay;
        delay = std::max<sim::SimTimeNs>(delay, 1U);
        if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now)
            throw std::overflow_error("ADC conversion time overflow during clock resume");
        rescheduled_time = now + delay;
        suspended_conversion_cycles_ = 0U;
    } else if (next_conversion_ns_ && conversion_delay_override_ns_ == 0U) {
        const sim::SimTimeNs remaining_ns = *next_conversion_ns_ > now
            ? *next_conversion_ns_ - now : 0U;
        // Integer checked arithmetic avoids an out-of-range float-to-time cast.
        // Overflow is a deterministic configuration/runtime error; no event or
        // clock state is mutated until the replacement deadline is representable.
        if (remaining_ns > std::numeric_limits<sim::SimTimeNs>::max() / previous_hz) {
            throw std::overflow_error("ADC clock reschedule multiplication overflow");
        }
        const std::uint64_t cycle_time_product = remaining_ns * previous_hz;
        sim::SimTimeNs delay = cycle_time_product / next_hz;
        if (cycle_time_product % next_hz != 0U) {
            if (delay == std::numeric_limits<sim::SimTimeNs>::max()) {
                throw std::overflow_error("ADC clock reschedule rounding overflow");
            }
            ++delay;
        }
        delay = std::max<sim::SimTimeNs>(delay, 1U);
        if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now) {
            throw std::overflow_error("ADC conversion time overflow during clock change");
        }
        rescheduled_time = now + delay;
    }

    std::optional<sim::SimTimeNs> injected_resume_time;
    if (injected_active_ && injected_state_ == InjectedState::suspended) {
        sim::SimTimeNs delay = 1U;
        if (suspended_injected_override_ns_ != 0U) {
            delay = std::max<sim::SimTimeNs>(suspended_injected_override_ns_, 1U);
            suspended_injected_override_ns_ = 0U;
        } else if (suspended_injected_cycles_ != 0U) {
            delay = suspended_injected_cycles_ / next_hz;
            if (suspended_injected_cycles_ % next_hz != 0U) ++delay;
            delay = std::max<sim::SimTimeNs>(delay, 1U);
            suspended_injected_cycles_ = 0U;
        }
        if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now) {
            throw std::overflow_error("ADC injected time overflow during clock resume");
        }
        injected_resume_time = now + delay;
        next_injected_ns_ = *injected_resume_time;
        injected_state_ = InjectedState::scheduled;
    } else if (injected_active_ && injected_state_ == InjectedState::scheduled
               && next_injected_ns_ && conversion_delay_override_ns_ == 0U) {
        const sim::SimTimeNs remaining_ns = *next_injected_ns_ > now
            ? *next_injected_ns_ - now : 0U;
        if (previous_hz != 0U
            && remaining_ns > std::numeric_limits<sim::SimTimeNs>::max() / previous_hz) {
            throw std::overflow_error("ADC injected clock reschedule overflow");
        }
        const std::uint64_t cycle_time_product = remaining_ns * previous_hz;
        sim::SimTimeNs delay = cycle_time_product / next_hz;
        if (cycle_time_product % next_hz != 0U) {
            if (delay == std::numeric_limits<sim::SimTimeNs>::max()) {
                throw std::overflow_error("ADC injected clock rounding overflow");
            }
            ++delay;
        }
        delay = std::max<sim::SimTimeNs>(delay, 1U);
        if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now) {
            throw std::overflow_error("ADC injected time overflow during clock change");
        }
        injected_event_.cancel();
        injected_resume_time = now + delay;
        next_injected_ns_ = *injected_resume_time;
    }

    if (event_pending) conversion_event_.cancel();
    input_clock_hz_ = next_hz;
    if (rescheduled_time) {
        next_conversion_ns_ = *rescheduled_time;
        conversion_state_ = gap ? ConversionState::skipped_gap : ConversionState::scheduled;
    }
    if (!regular_preempted_ && !injected_active_
        && !next_conversion_ns_ && (registerValue(cr) & adstart) != 0U) {
        const sim::SimTimeNs delay = conversionDelayForRank(sequence_rank_);
        if (delay <= std::numeric_limits<sim::SimTimeNs>::max() - now) {
            next_conversion_ns_ = now + delay;
            conversion_state_ = ConversionState::scheduled;
        }
    }
    if (injected_resume_time) scheduleInjectedEvent();
    if (event_pending || rescheduled_time || next_conversion_ns_ || injected_resume_time) {
        refreshConversionScheduling();
    }
}

void AdcPeripheral::setSampleHistoryEnabled(const bool enabled) {
    // Synchronize before changing observability so elapsed unobservable samples
    // update DR/ISR once without being retroactively added to diagnostics.
    synchronizeLazyConversions();
    sample_history_enabled_ = enabled;
    refreshConversionScheduling();
}

std::uint32_t AdcPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    const std::uint32_t value = registerValue(word_offset);
    if (word_offset == dr) {
        // RM0440 §21.4.23: reading ADC_DR clears EOC; EOS is cleared only
        // by writing one to ADC_ISR.EOS (§21.4.24).
        setRegister(isr, registerValue(isr) & ~eoc);
        updateInterruptLevel();
    } else if (isJdrOffset(word_offset)) {
        // RM0440 §21.4.24: reading an injected data register clears JEOC.
        // JEOS remains latched until an explicit ISR write-one-to-clear.
        setRegister(isr, registerValue(isr) & ~jeoc);
        updateInterruptLevel();
    }
    return value;
}

void AdcPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (reset_held_) {
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset == isr) {
        setRegister(isr, previous & ~(value & write_mask));
        updateInterruptLevel();
        return;
    }
    if (word_offset == ier) {
        updateInterruptLevel();
        return;
    }
    if (word_offset == dr || isJdrOffset(word_offset)) {
        setRegister(word_offset, previous);
        return;
    }
    if (word_offset == cfgr) {
        // RM0440 §21.7.4: a set or reset of JQDIS flushes the injected context
        // queue and clears ADC_JSQR.
        const bool queue_was_disabled = (previous & jqdis) != 0U;
        const bool queue_now_disabled = (value & jqdis) != 0U;
        if (queue_was_disabled != queue_now_disabled) {
            setRegister(jsqr, 0U);
            auto& state = modelState(this);
            state.queue_active_valid = false;
            state.queue_pending_valid = false;
        }
        return;
    }
    if (word_offset == jsqr) {
        if ((registerValue(cfgr) & jqdis) != 0U) {
            // Queue disabled: the register is the live injected context.
            return;
        }
        // RM0440 §21.4.21: the first write becomes the active context, the next
        // one is buffered. A third write while the two-entry queue is full is
        // ignored and raises JQOVF.
        auto& state = modelState(this);
        if (!state.queue_active_valid) {
            state.queue_active_valid = true;
            setRegister(jsqr, value);
        } else if (!state.queue_pending_valid) {
            state.queue_pending = value;
            state.queue_pending_valid = true;
            setRegister(jsqr, previous);
        } else {
            setRegister(jsqr, previous);
            setStatusFlag(jqovf);
        }
        return;
    }
    if (word_offset != cr) {
        return;
    }

    std::uint32_t control = value;
    const bool was_enabled = (previous & aden) != 0U;
    const bool was_regular_start = (previous & adstart) != 0U;
    const bool was_injected_start = (previous & jadstart) != 0U;

    if ((control & adcal) != 0U) {
        if (calibration_delay_ns_ == 0U || eventLoop() == nullptr) {
            calibration_event_.cancel();
            control &= ~adcal; // Immediate calibration completion is the legacy fast path.
            calibrating_ = false;
            traceEvent("adc_calibrated");
        } else {
            calibrating_ = true;
            if (calibration_delay_ns_ > std::numeric_limits<sim::SimTimeNs>::max()
                - currentTime()) {
                throw std::overflow_error("ADC calibration completion overflow");
            }
            scheduleCalibrationEvent(currentTime() + calibration_delay_ns_);
        }
    }

    // RM0440 §21.4.21: stopping injected conversions flushes the pending
    // context. JQM=1 also empties the active context; JQM=0 keeps it.
    const auto flush_queue_for_stop = [this]() {
        auto& state = modelState(this);
        state.queue_pending_valid = false;
        if ((registerValue(cfgr) & jm) != 0U) {
            state.queue_active_valid = false;
            setRegister(jsqr, 0U);
        }
    };

    if ((control & addis) != 0U) {
        control &= ~(addis | aden | adstart | jadstart | adstp | jadstp | adcal);
        setRegister(isr, registerValue(isr) & ~adrdy);
        cancelConversion();
        cancelInjected();
        flush_queue_for_stop();
        ready_event_.cancel();
        calibration_event_.cancel();
        calibrating_ = false;
        ready_pending_ = false;
        pending_regular_trigger_ = false;
        pending_regular_start_ = false;
        pending_injected_start_ = false;
    }
    if ((control & adstp) != 0U) {
        control &= ~(adstp | adstart);
        cancelConversion();
        pending_regular_start_ = false;
    }
    if ((control & jadstp) != 0U) {
        control &= ~(jadstp | jadstart);
        cancelInjected();
        flush_queue_for_stop();
        pending_injected_start_ = false;
        if (regular_preempted_) resumeRegular(currentTime());
    }

    setRegister(cr, control);

    const bool now_enabled = (control & aden) != 0U;
    if (now_enabled && !was_enabled) {
        if (calibrating_) {
            // Calibration completion publishes readiness when ADEN is already set.
        } else if (enable_delay_ns_ == 0U || eventLoop() == nullptr) {
            completeEnable();
        } else {
            if (enable_delay_ns_ > std::numeric_limits<sim::SimTimeNs>::max()
                - currentTime()) {
                throw std::overflow_error("ADC enable completion overflow");
            }
            ready_pending_ = true;
            scheduleReadyEvent(currentTime() + enable_delay_ns_);
        }
    } else if (!now_enabled && was_enabled) {
        setRegister(isr, registerValue(isr) & ~adrdy);
        cancelConversion();
        cancelInjected();
        ready_event_.cancel();
        ready_pending_ = false;
        pending_regular_start_ = false;
        pending_injected_start_ = false;
        updateInterruptLevel();
    }

    const bool ready = (registerValue(isr) & adrdy) != 0U;
    if (now_enabled && (control & adstart) != 0U && !was_regular_start) {
        const std::uint32_t polarity = (registerValue(cfgr) & exten_mask) >> exten_shift;
        if (polarity == 0U) {
            if (ready) beginRegularSequence(currentTime());
            else pending_regular_start_ = true;
        }
    }
    if (now_enabled && (control & jadstart) != 0U && !was_injected_start) {
        const std::uint32_t polarity = (registerValue(jsqr) & jexten_mask) >> jexten_shift;
        const bool queue_disabled = (registerValue(cfgr) & jqdis) != 0U;
        // RM0440 Table 165: with JEXTEN=00 software triggers work only when
        // the injected queue is disabled (JQDIS=1).
        if (queue_disabled && polarity == 0U) {
            if (ready) startInjectedSequence(currentTime());
            else pending_injected_start_ = true;
        }
    }
}

void AdcPeripheral::scheduleReadyEvent(const sim::SimTimeNs at) {
    if (eventLoop() == nullptr) {
        completeEnable();
        return;
    }
    static_cast<void>(ready_event_.scheduleOwnerLocalBuiltinAt(
        at, {&AdcPeripheral::readyEventThunk, this},
        [this]() { return ownerLocalTrusted(); }));
}

void AdcPeripheral::scheduleCalibrationEvent(const sim::SimTimeNs at) {
    if (eventLoop() == nullptr) {
        calibrationEventThunk(this);
        return;
    }
    static_cast<void>(calibration_event_.scheduleOwnerLocalBuiltinAt(
        at, {&AdcPeripheral::calibrationEventThunk, this},
        [this]() { return ownerLocalTrusted(); }));
}

void AdcPeripheral::completeEnable() {
    ready_pending_ = false;
    setRegister(isr, registerValue(isr) | adrdy);
    updateInterruptLevel();
    const std::uint32_t control = registerValue(cr);
    if (pending_regular_start_ && (control & adstart) != 0U) {
        pending_regular_start_ = false;
        beginRegularSequence(currentTime());
    }
    if (pending_injected_start_ && (control & jadstart) != 0U) {
        pending_injected_start_ = false;
        startInjectedSequence(currentTime());
    }
}

void AdcPeripheral::readyEventThunk(void* const context) {
    auto* adc = static_cast<AdcPeripheral*>(context);
    adc->ready_event_.retireInvocation();
    adc->completeEnable();
}

void AdcPeripheral::calibrationEventThunk(void* const context) {
    auto* adc = static_cast<AdcPeripheral*>(context);
    adc->calibration_event_.retireInvocation();
    adc->calibrating_ = false;
    adc->setRegister(cr, adc->registerValue(cr) & ~adcal);
    adc->traceEvent("adc_calibrated");
    if ((adc->registerValue(cr) & aden) != 0U) {
        if (adc->enable_delay_ns_ == 0U || adc->eventLoop() == nullptr) {
            adc->completeEnable();
        } else {
            adc->ready_pending_ = true;
            adc->scheduleReadyEvent(adc->currentTime() + adc->enable_delay_ns_);
        }
    }
}

void AdcPeripheral::onReset() {
    cancelConversion();
    cancelInjected();
    ready_event_.cancel();
    calibration_event_.cancel();
    calibrating_ = false;
    ready_pending_ = false;
    pending_regular_trigger_ = false;
    pending_regular_start_ = false;
    pending_injected_start_ = false;
    samples_.clear();
    sequence_rank_ = 0U;
    injected_rank_ = 0U;
    scan_index_ = 0U;
    skip_scan_ = false;
    trigger_levels_.fill(0U);
    adc_model_states.erase(this);
}

std::uint32_t AdcPeripheral::sequenceLength() const noexcept {
    return std::min<std::uint32_t>((registerValue(sqr1) & 0x0fU) + 1U, 16U);
}

std::uint32_t AdcPeripheral::channelForRank(const std::uint32_t rank) const noexcept {
    std::uint32_t sequence_register = sqr1;
    std::uint32_t shift = 6U;
    if (rank >= 14U) {
        sequence_register = sqr4;
        shift = 6U * (rank - 14U);
    } else if (rank >= 9U) {
        sequence_register = sqr3;
        shift = 6U * (rank - 9U);
    } else if (rank >= 4U) {
        sequence_register = sqr2;
        shift = 6U * (rank - 4U);
    } else {
        shift = 6U + 6U * rank;
    }
    const std::uint32_t channel = (registerValue(sequence_register) >> shift) & 0x1fU;
    return channel < channel_values_.size() ? channel : 0U;
}

std::uint32_t AdcPeripheral::injectedSequenceLength() const noexcept {
    return std::min<std::uint32_t>((registerValue(jsqr) & jl_mask) + 1U, 4U);
}

std::uint32_t AdcPeripheral::injectedChannelForRank(const std::uint32_t rank) const noexcept {
    const std::uint32_t shift = jsq_shift + jsq_stride * rank;
    const std::uint32_t channel = (registerValue(jsqr) >> shift) & 0x1fU;
    return channel < channel_values_.size() ? channel : 0U;
}

std::uint64_t AdcPeripheral::conversionCycleBudgetForChannel(
    const std::uint32_t channel
) const noexcept {
    const std::uint32_t sample_register = channel <= 9U ? smpr1 : smpr2;
    const std::uint32_t sample_shift = 3U * (channel <= 9U ? channel : channel - 10U);
    const std::uint32_t sample_selector =
        (registerValue(sample_register) >> sample_shift) & 0x7U;
    static constexpr std::array<std::uint16_t, 8> sample_half_cycles{
        5U, 13U, 25U, 49U, 95U, 185U, 495U, 1281U,
    };
    static constexpr std::array<std::uint8_t, 4> conversion_half_cycles{
        25U, 21U, 17U, 13U,
    };
    const std::uint32_t resolution = (registerValue(cfgr) >> 3U) & 0x3U;
    // RM0440 §21.7.6: the SMPR1 SMPPLUS bit adds one ADC clock to the
    // 2.5-cycle sample time in either SMPR bank (3.5 cycles total); it does
    // not change the other SMPR selector encodings.
    const std::uint32_t sample_plus =
        sample_selector == 0U
            ? ((registerValue(smpr1) >> 31U) & 1U) * 2U
            : 0U;
    const std::uint64_t half_cycles =
        sample_half_cycles[sample_selector] + conversion_half_cycles[resolution] + sample_plus;
    return half_cycles * 500'000'000ULL;
}

sim::SimTimeNs AdcPeripheral::conversionDelayForChannel(
    const std::uint32_t channel, const std::uint32_t samples
) const noexcept {
    const std::uint32_t count = std::max<std::uint32_t>(samples, 1U);
    if (conversion_delay_override_ns_ != 0U) {
        if (conversion_delay_override_ns_
            > std::numeric_limits<sim::SimTimeNs>::max() / count) {
            return std::numeric_limits<sim::SimTimeNs>::max();
        }
        return conversion_delay_override_ns_ * count;
    }
    if (input_clock_hz_ == 0U) return std::numeric_limits<sim::SimTimeNs>::max();
    const std::uint64_t budget = conversionCycleBudgetForChannel(channel);
    constexpr std::uint64_t maximum = std::numeric_limits<sim::SimTimeNs>::max();
    if (budget > maximum / count) return maximum;
    const std::uint64_t total = budget * count;
    return std::max<sim::SimTimeNs>(
        (total + input_clock_hz_ - 1U) / input_clock_hz_, 1U);
}

sim::SimTimeNs AdcPeripheral::conversionDelayForRank(const std::uint32_t rank) const noexcept {
    // CFGR2.TROVS: a trigger starts one raw conversion; the accumulator only
    // completes after OVSR+1 triggers.
    const std::uint32_t samples = triggeredRegularOversampling(registerValue(cfgr2))
        ? 1U : oversamplingRatio(false);
    return conversionDelayForChannel(channelForRank(rank), samples);
}

sim::SimTimeNs AdcPeripheral::injectedDelayForRank(const std::uint32_t rank) const noexcept {
    return conversionDelayForChannel(
        injectedChannelForRank(rank), oversamplingRatio(true));
}

bool AdcPeripheral::continuousMode() const noexcept {
    return (registerValue(cfgr) & continuous) != 0U;
}

bool AdcPeripheral::conversionObservable() const noexcept {
    const bool conversion_interrupt_enabled =
        (registerValue(ier) & (eosmp | eoc | eos | ovr)) != 0U;
    const bool dma_observable = static_cast<bool>(sample_callback_)
        && (!certified_sample_callback_ || (registerValue(cfgr) & dmaen) != 0U);
    return conversion_interrupt_enabled
        || dma_observable
        || traceEnabled()
        || sample_history_enabled_;
}

bool AdcPeripheral::lazyConversionEligible() const noexcept {
    return eventLoop() != nullptr
        && sequenceLength() == 1U
        && continuousMode()
        && (registerValue(cr) & adstart) != 0U
        && !conversionObservable();
}

bool AdcPeripheral::regularBusy() const noexcept {
    return regular_preempted_ || conversion_state_ != ConversionState::idle;
}

bool AdcPeripheral::oversamplingEnabled(const bool injected) const noexcept {
    return (registerValue(cfgr2) & (injected ? jovse : rovse)) != 0U;
}

std::uint32_t AdcPeripheral::oversamplingRatio(const bool injected) const noexcept {
    if (!oversamplingEnabled(injected)) return 1U;
    const std::uint32_t selector = (registerValue(cfgr2) & ovsr_mask) >> ovsr_shift;
    return std::uint32_t{1U} << (selector + 1U);
}

std::uint32_t AdcPeripheral::oversamplingShift() const noexcept {
    return (registerValue(cfgr2) & ovss_mask) >> ovss_shift;
}

void AdcPeripheral::beginRegularSequence(const sim::SimTimeNs start_time) {
    if (injected_active_) {
        pending_regular_trigger_ = true;
        return;
    }
    pending_regular_trigger_ = false;
    cancelConversion();
    auto& state = modelState(this);
    if (triggeredRegularOversampling(registerValue(cfgr2))) {
        // TROVS continues the current rank/sequence on each trigger; only a
        // fresh sequence (after EOS) restarts at rank zero.
        if (!state.triggered_oversample_sequence) {
            sequence_rank_ = 0U;
            scan_index_ = 0U;
            skip_scan_ = false;
            state.triggered_oversample_sequence = true;
            state.triggered_oversample_sum = 0U;
            state.triggered_oversample_count = 0U;
        }
    } else {
        sequence_rank_ = 0U;
        scan_index_ = 0U;
        skip_scan_ = false;
    }
    if (input_clock_hz_ == 0U) {
        if (conversion_delay_override_ns_ != 0U) {
            suspended_override_ns_ = conversion_delay_override_ns_;
        } else {
            suspended_conversion_cycles_ =
                conversionCycleBudgetForChannel(channelForRank(0U))
                * oversamplingRatio(false);
        }
        conversion_state_ = ConversionState::suspended;
        return;
    }
    if (eventLoop() == nullptr) {
        materializeConversion(currentTime(), true);
        if (((registerValue(cfgr) & exten_mask) >> exten_shift) == 0U) {
            setRegister(cr, registerValue(cr) & ~adstart);
        }
        return;
    }
    const sim::SimTimeNs delay = conversionDelayForRank(sequence_rank_);
    if (delay > std::numeric_limits<sim::SimTimeNs>::max() - start_time) {
        throw std::overflow_error("ADC conversion time overflow");
    }
    armNextConversion(start_time + delay);
}

void AdcPeripheral::preemptRegular(const sim::SimTimeNs now) {
    if (!regularBusy()) return;
    regular_preempted_ = true;
    regular_preempt_gap_ = conversionIsGap();
    regular_preempt_remaining_ns_ =
        next_conversion_ns_ && *next_conversion_ns_ > now
            ? *next_conversion_ns_ - now : 0U;
    regular_preempt_skipped_scans_ = skipped_scan_count_;
    conversion_event_.cancel();
    next_conversion_ns_.reset();
}

void AdcPeripheral::resumeRegular(const sim::SimTimeNs now) {
    if (!regular_preempted_) return;
    regular_preempted_ = false;
    const bool gap = regular_preempt_gap_;
    const sim::SimTimeNs remaining = regular_preempt_remaining_ns_;
    const std::uint32_t skipped = regular_preempt_skipped_scans_;
    regular_preempt_gap_ = false;
    regular_preempt_remaining_ns_ = 0U;
    regular_preempt_skipped_scans_ = 0U;

    if ((registerValue(cr) & adstart) == 0U || (registerValue(cr) & aden) == 0U) {
        conversion_state_ = ConversionState::idle;
        return;
    }
    if (input_clock_hz_ == 0U) {
        conversion_state_ = gap
            ? ConversionState::suspended_gap : ConversionState::suspended;
        return;
    }
    if (gap) {
        next_conversion_ns_ = now + std::max<sim::SimTimeNs>(remaining, 1U);
        skipped_scan_count_ = skipped;
        conversion_state_ = ConversionState::skipped_gap;
        refreshConversionScheduling();
        return;
    }
    // RM0440 §21.4.19: the interrupted regular conversion is reset and the
    // group resumes from that same rank once the injected sequence completes.
    const sim::SimTimeNs delay = conversionDelayForRank(sequence_rank_);
    if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now) {
        throw std::overflow_error("ADC regular resume overflow");
    }
    armNextConversion(now + delay);
}

void AdcPeripheral::startInjectedSequence(const sim::SimTimeNs now) {
    if (injected_active_) return;
    if (regularBusy()) preemptRegular(now);
    injected_active_ = true;
    injected_rank_ = 0U;
    if (input_clock_hz_ == 0U) {
        if (conversion_delay_override_ns_ != 0U) {
            suspended_injected_override_ns_ = conversion_delay_override_ns_;
        } else {
            suspended_injected_cycles_ =
                conversionCycleBudgetForChannel(injectedChannelForRank(0U))
                * oversamplingRatio(true);
        }
        injected_state_ = InjectedState::suspended;
        return;
    }
    const sim::SimTimeNs delay = injectedDelayForRank(0U);
    if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now) {
        throw std::overflow_error("ADC injected conversion time overflow");
    }
    armInjected(now + delay);
}

void AdcPeripheral::armInjected(const sim::SimTimeNs completion_time) {
    next_injected_ns_ = completion_time;
    injected_state_ = InjectedState::scheduled;
    if (eventLoop() == nullptr) {
        completeInjectedConversion();
        return;
    }
    scheduleInjectedEvent();
}

void AdcPeripheral::scheduleInjectedEvent() {
    if (eventLoop() == nullptr || !next_injected_ns_) return;
    if (injected_state_ != InjectedState::scheduled) return;
    static_cast<void>(injected_event_.scheduleOwnerLocalBuiltinAt(
        *next_injected_ns_, {&AdcPeripheral::injectedEventThunk, this},
        [this]() { return ownerLocalTrusted(); }));
}

void AdcPeripheral::injectedEventThunk(void* const context) {
    auto* adc = static_cast<AdcPeripheral*>(context);
    adc->injected_event_.retireInvocation();
    adc->next_injected_ns_.reset();
    adc->injected_state_ = InjectedState::idle;
    adc->completeInjectedConversion();
}

void AdcPeripheral::completeInjectedConversion() {
    if (!injected_active_) return;
    const sim::SimTimeNs now = currentTime();
    const std::uint32_t executing_context = registerValue(jsqr);
    const std::uint32_t rank = injected_rank_;
    const std::uint32_t channel = injectedChannelForRank(rank);
    const std::uint32_t samples = oversamplingRatio(true);
    const std::uint32_t raw = sampleOversampled(channel, now, samples);
    const std::uint32_t prepared = prepareSample(channel, raw, samples, true);
    evaluateWatchdogs(channel, prepared, true);
    const auto value = static_cast<std::uint16_t>(formatSample(prepared, samples, true));
    setRegister(jdr1 + 4U * rank, value);
    const bool last = rank + 1U >= injectedSequenceLength();
    setRegister(isr, registerValue(isr) | jeoc | (last ? jeos : 0U));
    updateInterruptLevel();

    const AdcSample sample{now, channel, value, true};
    if (sample_history_enabled_) samples_.push_back(sample);
    if (tracePasses("adc_injected_sample")) {
        traceEvent("adc_injected_sample", {
            {"channel", std::to_string(channel)},
            {"value", std::to_string(value)},
            {"rank", std::to_string(rank)},
        });
    }
    if (injected_sample_callback_) injected_sample_callback_(sample);
    const std::uint32_t enabled = registerValue(ier);
    if (interrupt_callback_
        && ((enabled & jeoc) != 0U || (enabled & jeos) != 0U)) {
        interrupt_callback_();
    }

    if (!last) {
        ++injected_rank_;
        const sim::SimTimeNs delay = injectedDelayForRank(injected_rank_);
        if (delay > std::numeric_limits<sim::SimTimeNs>::max() - now) {
            throw std::overflow_error("ADC injected conversion time overflow");
        }
        armInjected(now + delay);
        return;
    }

    injected_active_ = false;
    injected_state_ = InjectedState::idle;
    next_injected_ns_.reset();
    if (((executing_context & jexten_mask) >> jexten_shift) == 0U) {
        setRegister(cr, registerValue(cr) & ~jadstart);
    }
    // RM0440 §21.4.21: the next queued context becomes active after the
    // injected sequence completes. JQM=0 keeps the last active context when
    // the queue is empty; JQM=1 empties it and disables further triggers.
    if ((registerValue(cfgr) & jqdis) == 0U) {
        auto& state = modelState(this);
        if (state.queue_pending_valid) {
            setRegister(jsqr, state.queue_pending);
            state.queue_pending_valid = false;
            state.queue_active_valid = true;
        } else if ((registerValue(cfgr) & jm) != 0U) {
            setRegister(jsqr, 0U);
            state.queue_active_valid = false;
        }
    }
    if (regular_preempted_) {
        resumeRegular(now);
    } else if (pending_regular_trigger_) {
        pending_regular_trigger_ = false;
        if ((registerValue(cr) & adstart) != 0U) beginRegularSequence(now);
    }
}

void AdcPeripheral::cancelInjected() noexcept {
    injected_event_.cancel();
    next_injected_ns_.reset();
    injected_state_ = InjectedState::idle;
    injected_rank_ = 0U;
    injected_active_ = false;
    suspended_injected_cycles_ = 0U;
    suspended_injected_override_ns_ = 0U;
}

std::uint32_t AdcPeripheral::sampleOversampled(
    const std::uint32_t channel, const sim::SimTimeNs completion_time,
    const std::uint32_t samples
) {
    const std::uint32_t count = std::max<std::uint32_t>(samples, 1U);
    if (count == 1U) {
        return channel_overrides_[channel] || !channel_provider_
            ? channel_values_[channel]
            : channel_provider_(channel, completion_time);
    }
    std::uint32_t accumulated = 0U;
    for (std::uint32_t index = 0U; index < count; ++index) {
        const std::uint16_t value = channel_overrides_[channel] || !channel_provider_
            ? channel_values_[channel]
            : channel_provider_(channel, completion_time);
        accumulated += value;
    }
    return accumulated;
}

std::uint32_t AdcPeripheral::prepareSample(
    const std::uint32_t channel, const std::uint32_t raw,
    const std::uint32_t samples, const bool injected
) const noexcept {
    if (samples > 1U || oversamplingEnabled(injected)) {
        // RM0440 §21.4.29: after the OVSS right shift the result is rounded to
        // the nearest value using the bits shifted out.
        std::uint32_t accumulated = raw;
        const std::uint32_t shift = oversamplingShift();
        if (shift != 0U) {
            accumulated = (accumulated + (std::uint32_t{1U} << (shift - 1U))) >> shift;
        }
        return accumulated & 0xffffU;
    }
    const std::uint32_t resolution = (registerValue(cfgr) >> 3U) & 0x3U;
    const std::uint32_t bits = 12U - 2U * resolution;
    const std::uint32_t quantum = std::uint32_t{1U} << (12U - bits);
    std::int32_t value = static_cast<std::int32_t>(raw & ~(quantum - 1U));
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        const std::uint32_t offset_register = ofr1 + 4U * index;
        const std::uint32_t offset = registerValue(offset_register);
        if ((offset & offset_enable) == 0U) continue;
        if (((offset & offset_channel_mask) >> offset_channel_shift) != channel) continue;
        const std::int32_t level = static_cast<std::int32_t>(offset & offset_mask);
        value += ((offset & offset_positive) != 0U) ? level : -level;
        if ((offset & saten) != 0U) {
            const std::int32_t maximum = (std::int32_t{1} << bits) - 1;
            value = std::clamp(value, std::int32_t{0}, maximum);
        }
        break; // The lowest-numbered enabled offset for a channel wins.
    }
    return static_cast<std::uint32_t>(value);
}

std::uint32_t AdcPeripheral::formatSample(
    const std::uint32_t prepared, const std::uint32_t samples, const bool injected
) const noexcept {
    if (samples > 1U || oversamplingEnabled(injected)) {
        // The oversampled result already occupies the 16-bit data domain and
        // is always right-aligned; ALIGN is ignored in oversampling mode.
        return prepared & 0xffffU;
    }
    const std::uint32_t resolution = (registerValue(cfgr) >> 3U) & 0x3U;
    const std::uint32_t bits = 12U - 2U * resolution;
    // Table 171 inverts the data into the signed N-bit domain before alignment.
    const std::int32_t result = static_cast<std::int32_t>(prepared) >> (12U - bits);
    std::uint32_t data = 0U;
    if ((registerValue(cfgr) & align) != 0U) {
        // RM0440 Figure 117/118: left alignment is half-word based except for
        // the 6-bit resolution, which is byte based (shift 8).
        const std::uint32_t shift = bits == 6U ? 8U : 16U - bits;
        data = static_cast<std::uint32_t>(result) << shift;
    } else if (result < 0) {
        // RM0440 Figure 116: an offset-enabled negative result is signed and
        // carries SEXT through bit 15.
        data = static_cast<std::uint32_t>(result);
    } else {
        data = static_cast<std::uint32_t>(result) & ((std::uint32_t{1U} << bits) - 1U);
    }
    return data & 0xffffU;
}

void AdcPeripheral::evaluateWatchdogs(
    const std::uint32_t channel, const std::uint32_t value, const bool injected
) {
    const std::uint32_t configuration = registerValue(cfgr);
    const bool oversampled = oversamplingEnabled(injected);
    // RM0440 §21.4.29: in oversampling mode the watchdog compares the most
    // significant 12 bits of the 16-bit oversampled result.
    const std::uint32_t compared12 =
        oversampled ? ((value >> 4U) & 0xfffU) : (value & 0xfffU);
    const bool awd1_scope = (configuration & (injected ? jawd1en : awd1en)) != 0U;
    if (awd1_scope) {
        const bool single = (configuration & awd1sgl) != 0U;
        const std::uint32_t selected =
            (configuration & awd1ch_mask) >> awd1ch_shift;
        if (!single || selected == channel) {
            const std::uint32_t threshold = registerValue(tr1);
            const std::uint32_t low = threshold & tr_low_mask;
            const std::uint32_t high = (threshold >> tr_high_shift) & tr_low_mask;
            const bool violation = compared12 < low || compared12 > high;
            // RM0440 §21.7.8 AWDFILT: 000 no filter; 001..111 require 2..8
            // consecutive out-of-window detections before AWD1 is raised.
            const std::uint32_t required =
                ((registerValue(tr1) >> 12U) & 0x7U) + 1U;
            auto& state = modelState(this);
            if (state.awd1_last_channel != channel) {
                state.awd1_last_channel = channel;
                state.awd1_consecutive = 0U;
            }
            if (violation) {
                ++state.awd1_consecutive;
                if (state.awd1_consecutive >= required) {
                    setStatusFlag(awd1_flag);
                    state.awd1_consecutive = 0U;
                }
            } else {
                state.awd1_consecutive = 0U;
            }
        }
    }
    const std::uint32_t compared8 = (value & 0xfffU) >> 4U;
    if (((registerValue(awd2cr) >> channel) & 1U) != 0U) {
        const std::uint32_t threshold = registerValue(tr2);
        const std::uint32_t low = threshold & tr2_low_mask;
        const std::uint32_t high = (threshold >> tr2_high_shift) & tr2_low_mask;
        if (compared8 < low || compared8 > high) setStatusFlag(awd2_flag);
    }
    if (((registerValue(awd3cr) >> channel) & 1U) != 0U) {
        const std::uint32_t threshold = registerValue(tr3);
        const std::uint32_t low = threshold & tr2_low_mask;
        const std::uint32_t high = (threshold >> tr2_high_shift) & tr2_low_mask;
        if (compared8 < low || compared8 > high) setStatusFlag(awd3_flag);
    }
}

void AdcPeripheral::setStatusFlag(const std::uint32_t bit) {
    if ((registerValue(isr) & bit) != 0U) return; // First event stays latched.
    setRegister(isr, registerValue(isr) | bit);
    updateInterruptLevel();
    if (tracePasses("adc_watchdog")) {
        traceEvent("adc_watchdog", {{"flag", std::to_string(bit)}});
    }
}

void AdcPeripheral::updateInterruptLevel() {
    setInterruptLevel(0,
        (registerValue(ier) & registerValue(isr) & interrupt_mask) != 0U);
}

void AdcPeripheral::completeConversion() {
    auto& state = modelState(this);
    const bool sequence_complete = sequence_rank_ + 1U >= sequenceLength();
    // Decimation is evaluated at scan granularity so multi-rank DMA
    // alignment is preserved: a skipped scan advances ranks and time
    // exactly as usual but leaves DR/ISR, DMA, interrupts, and sample
    // history untouched. Single-shot conversions always materialize.
    bool keep = true;
    if (continuousMode() && decimation_ > 1U) {
        if (sequence_rank_ == 0U) skip_scan_ = (scan_index_ % decimation_) != 0U;
        keep = !skip_scan_;
    }
    if (keep) materializeConversion(currentTime(), true);
    const bool result_ready = state.result_ready;
    state.result_ready = false;
    if (keep && !result_ready) {
        // TROVS: the accumulator is waiting for the next trigger.
        conversion_state_ = ConversionState::idle;
        if (((registerValue(cfgr) & exten_mask) >> exten_shift) == 0U) {
            setRegister(cr, registerValue(cr) & ~adstart);
        }
        return;
    }
    sequence_rank_ = sequence_complete ? 0U : sequence_rank_ + 1U;
    if (sequence_complete) {
        ++scan_index_;
        state.triggered_oversample_sequence = false;
        beginNextScan();
        return;
    }
    if (triggeredRegularOversampling(registerValue(cfgr2))) {
        // Each remaining rank/sub-conversion waits for its own trigger.
        conversion_state_ = ConversionState::idle;
        if (((registerValue(cfgr) & exten_mask) >> exten_shift) == 0U) {
            setRegister(cr, registerValue(cr) & ~adstart);
        }
        return;
    }

    if (input_clock_hz_ == 0U) return;
    if ((registerValue(cr) & adstart) != 0U) {
        const sim::SimTimeNs delay = conversionDelayForRank(sequence_rank_);
        if (delay > std::numeric_limits<sim::SimTimeNs>::max() - currentTime()) {
            throw std::overflow_error("ADC conversion time overflow");
        }
        armNextConversion(currentTime() + delay);
    } else {
        setRegister(cr, registerValue(cr) & ~adstart);
        conversion_state_ = ConversionState::idle;
    }
}

void AdcPeripheral::completeSkippedScans(const std::uint32_t skipped) {
    conversion_state_ = ConversionState::idle;
    skipped_scan_count_ = 0U;
    sequence_rank_ = 0U;
    scan_index_ += skipped;
    beginNextScan();
}

void AdcPeripheral::beginNextScan() {
    sequence_rank_ = 0U;
    const bool triggered_oversampling = oversamplingEnabled(false)
        && (registerValue(cfgr2) & trovs) != 0U;
    if ((!continuousMode() && !triggered_oversampling)
        || (registerValue(cr) & adstart) == 0U) {
        // A hardware-triggered single sequence leaves ADSTART armed.
        if (((registerValue(cfgr) & exten_mask) >> exten_shift) == 0U) {
            setRegister(cr, registerValue(cr) & ~adstart);
        }
        conversion_state_ = ConversionState::idle;
        return;
    }
    if (triggered_oversampling) {
        // CFGR2.TROVS: one oversampled result per trigger instead of the
        // continuous mode's automatic sequence relaunch.
        if (((registerValue(cfgr) & exten_mask) >> exten_shift) == 0U) {
            setRegister(cr, registerValue(cr) & ~adstart);
        }
        conversion_state_ = ConversionState::idle;
        return;
    }
    if (input_clock_hz_ == 0U) {
        conversion_state_ = ConversionState::idle;
        return;
    }
    // Jump the whole decimated gap in one event: scans scan_index_ .. the
    // next kept scan are unobservable while skipped, so their internal
    // event granularity collapses. The span repeats the live scan period;
    // timing rewrites during a gap land at the next kept scan at latest.
    if (decimation_ > 1U) {
        const std::uint32_t upcoming = static_cast<std::uint32_t>(
            scan_index_ % decimation_);
        if (upcoming != 0U) {
            skip_scan_ = true;
            armSkippedScans(decimation_ - upcoming);
            return;
        }
    }
    skip_scan_ = false;
    const sim::SimTimeNs delay = conversionDelayForRank(0U);
    if (delay > std::numeric_limits<sim::SimTimeNs>::max() - currentTime()) {
        throw std::overflow_error("ADC conversion time overflow");
    }
    armNextConversion(currentTime() + delay);
}

void AdcPeripheral::armSkippedScans(const std::uint32_t count) {
    const sim::SimTimeNs now = currentTime();
    const std::uint32_t length = sequenceLength();
    sim::SimTimeNs period = 0U;
    bool representable = length > 0U && count > 0U;
    for (std::uint32_t rank = 0U; rank < length && representable; ++rank) {
        const sim::SimTimeNs delay = conversionDelayForRank(rank);
        representable = delay <= std::numeric_limits<sim::SimTimeNs>::max() - period;
        period += delay;
    }
    representable = representable
        && period > 0U
        && count <= std::numeric_limits<sim::SimTimeNs>::max() / period
        && count * period <= std::numeric_limits<sim::SimTimeNs>::max() - now;
    if (!representable || eventLoop() == nullptr) {
        // Degrades to per-rank arming; the rank path already skips the
        // side effects for this scan.
        armNextConversion(now + conversionDelayForRank(0U));
        return;
    }
    next_conversion_ns_ = now + count * period;
    conversion_state_ = ConversionState::skipped_gap;
    skipped_scan_count_ = count;
    refreshConversionScheduling();
}

void AdcPeripheral::materializeConversion(
    const sim::SimTimeNs completion_time,
    const bool observable
) {
    const std::uint32_t channel = channelForRank(sequence_rank_);
    auto& state = modelState(this);
    const bool triggered = triggeredRegularOversampling(registerValue(cfgr2));
    std::uint32_t samples = oversamplingRatio(false);
    std::uint32_t prepared = 0U;
    if (triggered) {
        // One raw conversion per trigger; accumulate until the oversampling
        // ratio is reached, then publish one result.
        const std::uint32_t raw = sampleOversampled(channel, completion_time, 1U);
        state.triggered_oversample_sum += raw;
        ++state.triggered_oversample_count;
        setRegister(isr, registerValue(isr) | eosmp);
        updateInterruptLevel();
        if (state.triggered_oversample_count < samples) {
            state.result_ready = false;
            return;
        }
        prepared = prepareSample(
            channel, state.triggered_oversample_sum,
            state.triggered_oversample_count, false);
        state.triggered_oversample_sum = 0U;
        state.triggered_oversample_count = 0U;
    } else {
        const std::uint32_t raw = sampleOversampled(channel, completion_time, samples);
        prepared = prepareSample(channel, raw, samples, false);
        setRegister(isr, registerValue(isr) | eosmp);
        updateInterruptLevel();
    }
    evaluateWatchdogs(channel, prepared, false);
    const auto value = static_cast<std::uint16_t>(formatSample(prepared, samples, false));
    const AdcSample sample{completion_time, channel, value, false};
    const std::uint32_t configuration = registerValue(cfgr);
    const bool overrun = (registerValue(isr) & eoc) != 0U;
    // RM0440 §21.4.26: OVR is raised when a conversion completes while EOC is
    // still set. OVRMOD=0 discards the new data, OVRMOD=1 overwrites DR.
    if (!overrun || (configuration & ovrmod) != 0U) {
        setRegister(dr, value);
    }
    const bool sequence_complete = sequence_rank_ + 1U >= sequenceLength();
    setRegister(isr, registerValue(isr) | eoc
        | (overrun ? ovr : 0U) | (sequence_complete ? eos : 0U));
    state.result_ready = true;
    updateInterruptLevel();
    if (observable && sample_history_enabled_) samples_.push_back(sample);
    if (observable && traceEnabled() && tracePasses("adc_sample")) {
        traceEvent("adc_sample", {
            {"channel", std::to_string(channel)},
            {"value", std::to_string(value)},
        });
    }
    // CFGR.DMAEN gates the DMA transfer request. Standalone sample observers
    // are not DMA consumers and keep receiving every sample.
    if (observable && sample_callback_
        && (!certified_sample_callback_ || (configuration & dmaen) != 0U)) {
        sample_callback_(sample);
    }
    const std::uint32_t enabled_interrupts = registerValue(ier);
    if (observable && interrupt_callback_
        && ((enabled_interrupts & eoc) != 0U || (enabled_interrupts & eos) != 0U)) {
        interrupt_callback_();
    }
}

void AdcPeripheral::synchronizeLazyConversions() {
    if (regular_preempted_) return;
    switch (conversion_state_) {
    case ConversionState::lazy:
    case ConversionState::lazy_gap:
        break;
    case ConversionState::idle:
    case ConversionState::scheduled:
    case ConversionState::skipped_gap:
    case ConversionState::suspended:
    case ConversionState::suspended_gap:
        return;
    }
    if (!next_conversion_ns_) return;
    const sim::SimTimeNs now = currentTime();
    if (now < *next_conversion_ns_) return;
    if (conversion_state_ == ConversionState::lazy_gap) {
        const std::uint32_t skipped = skipped_scan_count_;
        next_conversion_ns_.reset();
        completeSkippedScans(skipped);
        return;
    }

    const sim::SimTimeNs delay = conversionDelayForRank(0U);
    if (delay == 0U) return;
    const sim::SimTimeNs elapsed = now - *next_conversion_ns_;
    const sim::SimTimeNs whole_periods = elapsed / delay;
    const sim::SimTimeNs latest = *next_conversion_ns_ + whole_periods * delay;
    materializeConversion(latest, false);

    if (latest > std::numeric_limits<sim::SimTimeNs>::max() - delay) {
        next_conversion_ns_.reset();
        conversion_state_ = ConversionState::idle;
    } else {
        next_conversion_ns_ = latest + delay;
    }
}

void AdcPeripheral::refreshConversionScheduling() {
    if (regular_preempted_ || injected_active_) return;
    switch (conversion_state_) {
    case ConversionState::idle:
    case ConversionState::suspended:
    case ConversionState::suspended_gap:
        return;
    case ConversionState::scheduled:
    case ConversionState::skipped_gap:
    case ConversionState::lazy:
    case ConversionState::lazy_gap:
        break;
    }
    if (!next_conversion_ns_) return;
    const bool gap = conversionIsGap();
    if (lazyConversionEligible()) {
        conversion_event_.cancel();
        conversion_state_ = gap ? ConversionState::lazy_gap : ConversionState::lazy;
        return;
    }
    if (eventLoop() == nullptr) {
        // Without a loop no completion event can be armed; observe lazily.
        conversion_state_ = gap ? ConversionState::lazy_gap : ConversionState::lazy;
        return;
    }
    conversion_state_ = gap ? ConversionState::skipped_gap : ConversionState::scheduled;
    if (!conversion_event_.pending()) scheduleConversionEvent();
}

void AdcPeripheral::armNextConversion(const sim::SimTimeNs completion_time) {
    next_conversion_ns_ = completion_time;
    conversion_state_ = ConversionState::scheduled;
    refreshConversionScheduling();
}

void AdcPeripheral::conversionEventThunk(void* const context) {
    auto* adc = static_cast<AdcPeripheral*>(context);
    adc->conversion_event_.retireInvocation();
    adc->next_conversion_ns_.reset();
    adc->conversion_state_ = ConversionState::idle;
    adc->completeConversion();
}

void AdcPeripheral::skippedScanEventThunk(void* const context) {
    auto* adc = static_cast<AdcPeripheral*>(context);
    adc->conversion_event_.retireInvocation();
    const std::uint32_t skipped = adc->skipped_scan_count_;
    adc->next_conversion_ns_.reset();
    adc->conversion_state_ = ConversionState::idle;
    adc->completeSkippedScans(skipped);
}

void AdcPeripheral::scheduleConversionEvent() {
    if (eventLoop() == nullptr || !next_conversion_ns_) return;
    switch (conversion_state_) {
    case ConversionState::skipped_gap:
        static_cast<void>(conversion_event_.scheduleOwnerLocalBuiltinAt(
            *next_conversion_ns_, {&AdcPeripheral::skippedScanEventThunk, this},
            [this]() { return ownerLocalTrusted(); }));
        return;
    case ConversionState::scheduled:
        break;
    case ConversionState::idle:
    case ConversionState::lazy:
    case ConversionState::lazy_gap:
    case ConversionState::suspended:
    case ConversionState::suspended_gap:
        return;
    }
    static_cast<void>(conversion_event_.scheduleOwnerLocalBuiltinAt(
        *next_conversion_ns_, {&AdcPeripheral::conversionEventThunk, this},
        [this]() { return ownerLocalTrusted(); }));
}

void AdcPeripheral::cancelConversion() noexcept {
    conversion_event_.cancel();
    suspended_conversion_cycles_ = 0U;
    suspended_override_ns_ = 0U;
    next_conversion_ns_.reset();
    skipped_scan_count_ = 0U;
    regular_preempted_ = false;
    regular_preempt_gap_ = false;
    regular_preempt_remaining_ns_ = 0U;
    regular_preempt_skipped_scans_ = 0U;
    conversion_state_ = ConversionState::idle;
}

} // namespace fil::stm32g4
