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

enum : std::uint32_t {
    isr = 0x00U, ier = 0x04U, cr = 0x08U, cfgr = 0x0cU, cfgr2 = 0x10U,
    smpr1 = 0x14U, smpr2 = 0x18U, tr1 = 0x20U, tr2 = 0x24U, tr3 = 0x28U,
    sqr1 = 0x30U, dr = 0x40U, jsqr = 0x4cU, ofr1 = 0x60U, jdr1 = 0x80U,
    awd2cr = 0xa0U, awd3cr = 0xa4U,

    adrdy = 1U << 0U, eosmp = 1U << 1U, eoc = 1U << 2U, eos = 1U << 3U, ovr = 1U << 4U,
    jeoc = 1U << 5U, jeos = 1U << 6U, awd1_flag = 1U << 7U, awd2_flag = 1U << 8U,
    awd3_flag = 1U << 9U, jqovf = 1U << 10U,
    interrupt_mask = adrdy | eosmp | eoc | eos | ovr | jeoc | jeos | awd1_flag | awd2_flag | awd3_flag | jqovf,

    aden = 1U << 0U, addis = 1U << 1U, adstart = 1U << 2U, jadstart = 1U << 3U,
    adstp = 1U << 4U, jadstp = 1U << 5U, adcal = 1U << 31U,

    dmaen = 1U << 0U, ovrmod = 1U << 12U, continuous = 1U << 13U, align = 1U << 15U,
    jm = 1U << 21U, awd1sgl = 1U << 22U, awd1en = 1U << 23U, jawd1en = 1U << 24U, jqdis = 1U << 31U,
    exten_mask = 0x3U << 10U, jexten_mask = 0x3U << 7U,

    rovse = 1U << 0U, jovse = 1U << 1U, trovs = 1U << 9U,
    offset_enable = 1U << 31U, saten = 1U << 25U, offset_positive = 1U << 24U,
};

constexpr bool triggeredRegularOversampling(const std::uint32_t cfgr2_val) noexcept {
    return (cfgr2_val & (rovse | trovs)) == (rovse | trovs);
}
constexpr bool edgeMatches(const std::uint32_t polarity, const bool level) noexcept {
    return (level && (polarity & 1U) != 0U) || (!level && (polarity & 2U) != 0U);
}
constexpr bool isJdrOffset(const std::uint32_t off) noexcept {
    return off >= jdr1 && off < jdr1 + 16U && ((off - jdr1) % 4U) == 0U;
}

sim::SimTimeNs checkedAddTime(const sim::SimTimeNs base, const sim::SimTimeNs delta, const char* msg) {
    if (delta > std::numeric_limits<sim::SimTimeNs>::max() - base) throw std::overflow_error(msg);
    return base + delta;
}

sim::SimTimeNs ceilDivMin1(const std::uint64_t num, const std::uint64_t den) noexcept {
    return std::max<sim::SimTimeNs>(num / den + (num % den != 0U ? 1U : 0U), 1U);
}

void suspendDeadline(const sim::SimTimeNs deadline, const sim::SimTimeNs now,
                     const sim::SimTimeNs override_ns, const std::uint64_t clock_hz,
                     sim::SimTimeNs& suspended_override, std::uint64_t& suspended_cycles,
                     const char* overflow_msg) {
    const sim::SimTimeNs rem = deadline > now ? deadline - now : 0U;
    if (override_ns != 0U) {
        suspended_override = rem;
    } else {
        if (rem > std::numeric_limits<std::uint64_t>::max() / clock_hz) throw std::overflow_error(overflow_msg);
        suspended_cycles = rem * clock_hz;
    }
}

sim::SimTimeNs rescaleDeadline(const sim::SimTimeNs deadline, const sim::SimTimeNs now,
                               const std::uint64_t prev_hz, const std::uint64_t next_hz,
                               const char* mul_msg, const char* round_msg, const char* add_msg) {
    const sim::SimTimeNs rem = deadline > now ? deadline - now : 0U;
    if (prev_hz != 0U && rem > std::numeric_limits<sim::SimTimeNs>::max() / prev_hz) {
        throw std::overflow_error(mul_msg);
    }
    const std::uint64_t prod = rem * prev_hz;
    sim::SimTimeNs delay = prod / next_hz;
    if (prod % next_hz != 0U) {
        if (delay == std::numeric_limits<sim::SimTimeNs>::max()) throw std::overflow_error(round_msg);
        ++delay;
    }
    return checkedAddTime(now, std::max<sim::SimTimeNs>(delay, 1U), add_msg);
}

struct AdcModelState {
    bool queue_active_valid{false};
    bool queue_pending_valid{false};
    std::uint32_t queue_pending{0U};
    std::uint32_t awd1_consecutive{0U};
    std::uint32_t awd1_last_channel{std::numeric_limits<std::uint32_t>::max()};
    std::uint32_t triggered_oversample_sum{0U};
    std::uint32_t triggered_oversample_count{0U};
    bool triggered_oversample_sequence{false};
    bool result_ready{false};
};

std::unordered_map<const AdcPeripheral*, AdcModelState> adc_model_states;
AdcModelState& modelState(const AdcPeripheral* const adc) { return adc_model_states[adc]; }

} // namespace

AdcPeripheral::AdcPeripheral(std::string name, sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), 0xC4U, event_loop, trace),
      conversion_event_(event_loop), injected_event_(event_loop),
      ready_event_(event_loop), calibration_event_(event_loop) {
    setResetValue(tr1, 0x0fff0000U);
    setResetValue(tr2, 0x00ff0000U);
    setResetValue(tr3, 0x00ff0000U);
    setResetValue(cfgr, jqdis); // RM0440 §21.7.4: JQDIS resets to 1.
    reset();
}

AdcPeripheral::~AdcPeripheral() { adc_model_states.erase(this); }

AdcCommonPeripheral::AdcCommonPeripheral(std::string name, std::vector<AdcPeripheral*> members,
                                         sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), 0x100U, event_loop, trace), members_(std::move(members)) { reset(); }

void AdcCommonPeripheral::setSystemClockHz(const std::uint64_t hz) { setClockInputs(hz, hz); }

void AdcCommonPeripheral::setClockInputs(const std::uint64_t hclk_hz, const std::uint64_t async_kernel_hz,
                                         const bool clock_enabled, const bool hclk_div1_allowed) {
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
    for (AdcPeripheral* member : members_) if (member != nullptr) member->setResetHeld(asserted);
    updateMemberClocks();
}

void AdcCommonPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                        const std::uint32_t value, const std::uint32_t, const mem::AccessContext&) {
    if (reset_asserted_) { setRegister(word_offset, previous); return; }
    if (word_offset != 0x08U) return;
    constexpr std::uint32_t clock_fields = (3U << 16U) | (0x0fU << 18U);
    constexpr std::uint32_t active = aden | addis | adstart | jadstart | adstp | adcal;
    const bool busy = std::any_of(members_.begin(), members_.end(), [](const AdcPeripheral* m) {
        return m != nullptr && (m->peekRegister(cr) & active) != 0U;
    });
    if (busy) setRegister(word_offset, (value & ~clock_fields) | (previous & clock_fields));
    updateMemberClocks();
}

void AdcCommonPeripheral::onReset() { updateMemberClocks(); }

void AdcCommonPeripheral::updateMemberClocks() {
    const std::uint32_t ccr = registerValue(0x08U);
    const std::uint32_t mode = (ccr >> 16U) & 0x3U;
    static constexpr std::uint16_t async_divs[16]{1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256, 0, 0, 0, 0};
    const std::uint32_t presc = (ccr >> 18U) & 0x0fU;
    const std::uint64_t async_clk = presc < 12U ? async_kernel_hz_ / async_divs[presc] : 0U;
    const std::uint64_t sync_clk = mode == 1U ? (hclk_div1_allowed_ ? hclk_hz_ : 0U)
        : mode == 2U ? hclk_hz_ / 2U : mode == 3U ? hclk_hz_ / 4U : async_clk;
    const std::uint64_t clk = reset_asserted_ ? 0U : mode == 0U ? async_clk : clock_enabled_ ? sync_clk : 0U;
    for (AdcPeripheral* member : members_) if (member != nullptr) member->setInputClockHz(clk);
}

mem::MemoryResult<std::uint64_t> AdcPeripheral::read(const std::uint32_t offset, const mem::AccessSize size,
                                                     const mem::AccessContext& context) {
    synchronizeLazyConversions();
    return RegisterPeripheral::read(offset, size, context);
}

mem::MemoryResult<std::uint64_t> AdcPeripheral::write(const std::uint32_t offset, const mem::AccessSize size,
                                                      const std::uint64_t value, const mem::AccessContext& context) {
    synchronizeLazyConversions();
    auto result = RegisterPeripheral::write(offset, size, value, context);
    if (result) refreshConversionScheduling();
    return result;
}

void AdcPeripheral::setChannelValue(const std::uint32_t channel, const std::uint16_t value) {
    synchronizeLazyConversions();
    if (channel < channel_values_.size()) {
        channel_values_[channel] = std::min<std::uint16_t>(value, 0x0fffU);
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

void AdcPeripheral::setCertifiedSampleCallback(SampleCallback callback, std::function<bool()> guard) {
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

void AdcPeripheral::notifyTrigger(const bool injected, const std::uint8_t selection, const bool level) {
    notifyTrigger(injected, selection, level, currentTime());
}

void AdcPeripheral::notifyTrigger(const bool injected, const std::uint8_t selection,
                                  const bool level, const sim::SimTimeNs time_ns) {
    synchronizeLazyConversions();
    if (selection >= 32U) return;
    auto& levels = trigger_levels_[injected ? 1U : 0U];
    const std::uint64_t bit = std::uint64_t{1U} << selection;
    if (((levels & bit) != 0U) == level) return;
    if (level) levels |= bit; else levels &= ~bit;
    notifyGroupTrigger(injected, selection, level, std::max(time_ns, currentTime()));
}

void AdcPeripheral::notifyGroupTrigger(const bool injected, const std::uint8_t selection,
                                       const bool level, const sim::SimTimeNs time_ns) {
    const std::uint32_t control = registerValue(cr);
    if ((control & aden) == 0U || input_clock_hz_ == 0U || (registerValue(isr) & adrdy) == 0U) return;

    if (!injected) {
        const std::uint32_t cfg = registerValue(cfgr);
        const std::uint32_t pol = (cfg >> 10U) & 0x3U;
        if (pol == 0U || ((cfg >> 5U) & 0x1fU) != selection || !edgeMatches(pol, level)
            || (control & adstart) == 0U) return;
        if (injected_active_) {
            if (!regular_preempted_) pending_regular_trigger_ = true;
            return;
        }
        if (!regularBusy()) beginRegularSequence(time_ns);
        return;
    }

    const std::uint32_t seq = registerValue(jsqr);
    const std::uint32_t pol = (seq >> 7U) & 0x3U;
    if (pol == 0U || ((seq >> 2U) & 0x1fU) != selection || !edgeMatches(pol, level)
        || (control & jadstart) == 0U || injected_active_) return;
    const std::uint32_t cfg = registerValue(cfgr);
    if ((cfg & jqdis) == 0U && !modelState(this).queue_active_valid && (cfg & jm) != 0U) return;
    startInjectedSequence(time_ns);
}

void AdcPeripheral::setInputClockHz(const std::uint64_t next_hz) {
    if (next_hz == input_clock_hz_) return;
    synchronizeLazyConversions();
    const sim::SimTimeNs now = currentTime();

    if (next_hz == 0U) {
        const bool armed = next_conversion_ns_.has_value();
        const bool gap = conversionIsGap();
        if (armed) {
            suspendDeadline(*next_conversion_ns_, now, conversion_delay_override_ns_, input_clock_hz_,
                            suspended_override_ns_, suspended_conversion_cycles_,
                            "ADC suspended-cycle count overflow");
        }
        conversion_event_.cancel();
        next_conversion_ns_.reset();
        if (!regular_preempted_) {
            conversion_state_ = armed
                ? (gap ? ConversionState::suspended_gap : ConversionState::suspended) : ConversionState::idle;
        }
        if (injected_active_ && next_injected_ns_) {
            suspendDeadline(*next_injected_ns_, now, conversion_delay_override_ns_, input_clock_hz_,
                            suspended_injected_override_ns_, suspended_injected_cycles_,
                            "ADC injected suspended-cycle count overflow");
            injected_event_.cancel();
            next_injected_ns_.reset();
            injected_state_ = InjectedState::suspended;
        }
        input_clock_hz_ = 0U;
        return;
    }

    const std::uint64_t prev_hz = input_clock_hz_;
    const bool gap = conversionIsGap();
    const bool event_pending = conversionEventArmed();
    std::optional<sim::SimTimeNs> rescheduled_time;
    if (suspended_override_ns_ != 0U) {
        rescheduled_time = checkedAddTime(now, suspended_override_ns_,
                                          "ADC conversion time overflow during override resume");
        suspended_override_ns_ = 0U;
    } else if (suspended_conversion_cycles_ != 0U) {
        rescheduled_time = checkedAddTime(now, ceilDivMin1(suspended_conversion_cycles_, next_hz),
                                          "ADC conversion time overflow during clock resume");
        suspended_conversion_cycles_ = 0U;
    } else if (next_conversion_ns_ && conversion_delay_override_ns_ == 0U) {
        rescheduled_time = rescaleDeadline(*next_conversion_ns_, now, prev_hz, next_hz,
                                           "ADC clock reschedule multiplication overflow",
                                           "ADC clock reschedule rounding overflow",
                                           "ADC conversion time overflow during clock change");
    }

    std::optional<sim::SimTimeNs> injected_resume_time;
    if (injected_active_ && injected_state_ == InjectedState::suspended) {
        sim::SimTimeNs delay = 1U;
        if (suspended_injected_override_ns_ != 0U) {
            delay = std::max<sim::SimTimeNs>(suspended_injected_override_ns_, 1U);
            suspended_injected_override_ns_ = 0U;
        } else if (suspended_injected_cycles_ != 0U) {
            delay = ceilDivMin1(suspended_injected_cycles_, next_hz);
            suspended_injected_cycles_ = 0U;
        }
        injected_resume_time = checkedAddTime(now, delay, "ADC injected time overflow during clock resume");
        next_injected_ns_ = *injected_resume_time;
        injected_state_ = InjectedState::scheduled;
    } else if (injected_active_ && injected_state_ == InjectedState::scheduled
               && next_injected_ns_ && conversion_delay_override_ns_ == 0U) {
        const sim::SimTimeNs next_t = rescaleDeadline(*next_injected_ns_, now, prev_hz, next_hz,
                                                      "ADC injected clock reschedule overflow",
                                                      "ADC injected clock rounding overflow",
                                                      "ADC injected time overflow during clock change");
        injected_event_.cancel();
        injected_resume_time = next_t;
        next_injected_ns_ = next_t;
    }

    if (event_pending) conversion_event_.cancel();
    input_clock_hz_ = next_hz;
    if (rescheduled_time) {
        next_conversion_ns_ = *rescheduled_time;
        conversion_state_ = gap ? ConversionState::skipped_gap : ConversionState::scheduled;
    }
    if (!regular_preempted_ && !injected_active_ && !next_conversion_ns_ && (registerValue(cr) & adstart) != 0U) {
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
    synchronizeLazyConversions();
    sample_history_enabled_ = enabled;
    refreshConversionScheduling();
}

std::uint32_t AdcPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    const std::uint32_t value = registerValue(word_offset);
    if (word_offset == dr || isJdrOffset(word_offset)) {
        setRegister(isr, registerValue(isr) & ~(word_offset == dr ? eoc : jeoc));
        updateInterruptLevel();
    }
    return value;
}

void AdcPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                  const std::uint32_t value, const std::uint32_t write_mask,
                                  const mem::AccessContext&) {
    if (reset_held_) { setRegister(word_offset, previous); return; }
    switch (word_offset) {
    case isr:
        setRegister(isr, previous & ~(value & write_mask));
        updateInterruptLevel();
        return;
    case ier:
        updateInterruptLevel();
        return;
    case dr:
        setRegister(word_offset, previous);
        return;
    case cfgr:
        if (((previous ^ value) & jqdis) != 0U) {
            setRegister(jsqr, 0U);
            auto& st = modelState(this);
            st.queue_active_valid = st.queue_pending_valid = false;
        }
        return;
    case jsqr:
        if ((registerValue(cfgr) & jqdis) != 0U) return;
        if (auto& st = modelState(this); !st.queue_active_valid) {
            st.queue_active_valid = true;
            setRegister(jsqr, value);
        } else if (!st.queue_pending_valid) {
            st.queue_pending = value;
            st.queue_pending_valid = true;
            setRegister(jsqr, previous);
        } else {
            setRegister(jsqr, previous);
            setStatusFlag(jqovf);
        }
        return;
    case cr:
        break;
    default:
        if (isJdrOffset(word_offset)) setRegister(word_offset, previous);
        return;
    }

    std::uint32_t control = value;
    const bool was_enabled = (previous & aden) != 0U;
    const bool was_reg_start = (previous & adstart) != 0U;
    const bool was_inj_start = (previous & jadstart) != 0U;

    if ((control & adcal) != 0U) {
        if (calibration_delay_ns_ == 0U || eventLoop() == nullptr) {
            calibration_event_.cancel();
            control &= ~adcal;
            calibrating_ = false;
            traceEvent("adc_calibrated");
        } else {
            calibrating_ = true;
            scheduleCalibrationEvent(checkedAddTime(currentTime(), calibration_delay_ns_,
                                                    "ADC calibration completion overflow"));
        }
    }

    const auto flushQueueForStop = [this]() {
        auto& st = modelState(this);
        st.queue_pending_valid = false;
        if ((registerValue(cfgr) & jm) != 0U) { st.queue_active_valid = false; setRegister(jsqr, 0U); }
    };

    if ((control & addis) != 0U) {
        control &= ~(addis | aden | adstart | jadstart | adstp | jadstp | adcal);
        setRegister(isr, registerValue(isr) & ~adrdy);
        cancelConversion();
        cancelInjected();
        flushQueueForStop();
        ready_event_.cancel();
        calibration_event_.cancel();
        calibrating_ = ready_pending_ = false;
        pending_regular_trigger_ = pending_regular_start_ = pending_injected_start_ = false;
    }
    if ((control & adstp) != 0U) {
        control &= ~(adstp | adstart);
        cancelConversion();
        pending_regular_start_ = false;
    }
    if ((control & jadstp) != 0U) {
        control &= ~(jadstp | jadstart);
        cancelInjected();
        flushQueueForStop();
        pending_injected_start_ = false;
        if (regular_preempted_) resumeRegular(currentTime());
    }
    setRegister(cr, control);

    const bool now_enabled = (control & aden) != 0U;
    if (now_enabled && !was_enabled) {
        if (!calibrating_) {
            if (enable_delay_ns_ == 0U || eventLoop() == nullptr) {
                completeEnable();
            } else {
                const auto at = checkedAddTime(currentTime(), enable_delay_ns_, "ADC enable completion overflow");
                ready_pending_ = true;
                scheduleReadyEvent(at);
            }
        }
    } else if (!now_enabled && was_enabled) {
        setRegister(isr, registerValue(isr) & ~adrdy);
        cancelConversion();
        cancelInjected();
        ready_event_.cancel();
        ready_pending_ = pending_regular_start_ = pending_injected_start_ = false;
        updateInterruptLevel();
    }

    const bool ready = (registerValue(isr) & adrdy) != 0U;
    if (now_enabled && (control & adstart) != 0U && !was_reg_start
        && (registerValue(cfgr) & exten_mask) == 0U) {
        if (ready) beginRegularSequence(currentTime()); else pending_regular_start_ = true;
    }
    if (now_enabled && (control & jadstart) != 0U && !was_inj_start
        && (registerValue(cfgr) & jqdis) != 0U && (registerValue(jsqr) & jexten_mask) == 0U) {
        if (ready) startInjectedSequence(currentTime()); else pending_injected_start_ = true;
    }
}

void AdcPeripheral::scheduleReadyEvent(const sim::SimTimeNs at) {
    if (eventLoop() == nullptr) { completeEnable(); return; }
    static_cast<void>(ready_event_.scheduleOwnerLocalBuiltinAt(
        at, {&AdcPeripheral::readyEventThunk, this}, [this]() { return ownerLocalTrusted(); }));
}

void AdcPeripheral::scheduleCalibrationEvent(const sim::SimTimeNs at) {
    if (eventLoop() == nullptr) { calibrationEventThunk(this); return; }
    static_cast<void>(calibration_event_.scheduleOwnerLocalBuiltinAt(
        at, {&AdcPeripheral::calibrationEventThunk, this}, [this]() { return ownerLocalTrusted(); }));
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
    calibrating_ = ready_pending_ = false;
    pending_regular_trigger_ = pending_regular_start_ = pending_injected_start_ = false;
    samples_.clear();
    sequence_rank_ = injected_rank_ = 0U;
    scan_index_ = 0U;
    skip_scan_ = false;
    trigger_levels_.fill(0U);
    adc_model_states.erase(this);
}

std::uint32_t AdcPeripheral::sequenceLength() const noexcept {
    return std::min<std::uint32_t>((registerValue(sqr1) & 0x0fU) + 1U, 16U);
}

std::uint32_t AdcPeripheral::channelForRank(const std::uint32_t rank) const noexcept {
    const std::uint32_t slot = std::min(rank, 15U) + 1U;
    const std::uint32_t ch = (registerValue(sqr1 + 4U * (slot / 5U)) >> (6U * (slot % 5U))) & 0x1fU;
    return ch < channel_values_.size() ? ch : 0U;
}

std::uint32_t AdcPeripheral::injectedSequenceLength() const noexcept {
    return std::min<std::uint32_t>((registerValue(jsqr) & 0x3U) + 1U, 4U);
}

std::uint32_t AdcPeripheral::injectedChannelForRank(const std::uint32_t rank) const noexcept {
    const std::uint32_t ch = (registerValue(jsqr) >> (9U + 6U * rank)) & 0x1fU;
    return ch < channel_values_.size() ? ch : 0U;
}

std::uint64_t AdcPeripheral::conversionCycleBudgetForChannel(const std::uint32_t channel) const noexcept {
    const std::uint32_t reg = channel <= 9U ? smpr1 : smpr2;
    const std::uint32_t sel = (registerValue(reg) >> (3U * (channel <= 9U ? channel : channel - 10U))) & 0x7U;
    static constexpr std::array<std::uint16_t, 8> sample_half{5U, 13U, 25U, 49U, 95U, 185U, 495U, 1281U};
    static constexpr std::array<std::uint8_t, 4> conv_half{25U, 21U, 17U, 13U};
    const std::uint32_t res = (registerValue(cfgr) >> 3U) & 0x3U;
    const std::uint32_t smp_plus = sel == 0U ? ((registerValue(smpr1) >> 31U) & 1U) * 2U : 0U;
    return static_cast<std::uint64_t>(sample_half[sel] + conv_half[res] + smp_plus) * 500'000'000ULL;
}

sim::SimTimeNs AdcPeripheral::conversionDelayForChannel(const std::uint32_t channel,
                                                        const std::uint32_t samples) const noexcept {
    const std::uint32_t count = std::max<std::uint32_t>(samples, 1U);
    constexpr std::uint64_t maximum = std::numeric_limits<sim::SimTimeNs>::max();
    if (conversion_delay_override_ns_ != 0U) {
        return conversion_delay_override_ns_ > maximum / count ? maximum : conversion_delay_override_ns_ * count;
    }
    if (input_clock_hz_ == 0U) return maximum;
    const std::uint64_t budget = conversionCycleBudgetForChannel(channel);
    if (budget > maximum / count) return maximum;
    return std::max<sim::SimTimeNs>((budget * count + input_clock_hz_ - 1U) / input_clock_hz_, 1U);
}

sim::SimTimeNs AdcPeripheral::conversionDelayForRank(const std::uint32_t rank) const noexcept {
    const std::uint32_t samples = triggeredRegularOversampling(registerValue(cfgr2)) ? 1U : oversamplingRatio(false);
    return conversionDelayForChannel(channelForRank(rank), samples);
}

sim::SimTimeNs AdcPeripheral::injectedDelayForRank(const std::uint32_t rank) const noexcept {
    return conversionDelayForChannel(injectedChannelForRank(rank), oversamplingRatio(true));
}

bool AdcPeripheral::continuousMode() const noexcept { return (registerValue(cfgr) & continuous) != 0U; }
bool AdcPeripheral::regularBusy() const noexcept {
    return regular_preempted_ || conversion_state_ != ConversionState::idle;
}
bool AdcPeripheral::oversamplingEnabled(const bool injected) const noexcept {
    return (registerValue(cfgr2) & (injected ? jovse : rovse)) != 0U;
}
std::uint32_t AdcPeripheral::oversamplingRatio(const bool injected) const noexcept {
    return oversamplingEnabled(injected) ? (1U << (((registerValue(cfgr2) >> 2U) & 0x7U) + 1U)) : 1U;
}
std::uint32_t AdcPeripheral::oversamplingShift() const noexcept { return (registerValue(cfgr2) >> 5U) & 0xfU; }

bool AdcPeripheral::conversionObservable() const noexcept {
    const bool irq_en = (registerValue(ier) & (eosmp | eoc | eos | ovr)) != 0U;
    const bool dma_obs = sample_callback_ && (!certified_sample_callback_ || (registerValue(cfgr) & dmaen) != 0U);
    return irq_en || dma_obs || traceEnabled() || sample_history_enabled_;
}

bool AdcPeripheral::lazyConversionEligible() const noexcept {
    return eventLoop() != nullptr && sequenceLength() == 1U && continuousMode()
        && (registerValue(cr) & adstart) != 0U && !conversionObservable();
}

void AdcPeripheral::beginRegularSequence(const sim::SimTimeNs start_time) {
    if (injected_active_) { pending_regular_trigger_ = true; return; }
    pending_regular_trigger_ = false;
    cancelConversion();
    auto& st = modelState(this);
    if (triggeredRegularOversampling(registerValue(cfgr2))) {
        if (!st.triggered_oversample_sequence) {
            sequence_rank_ = 0U;
            scan_index_ = 0U;
            skip_scan_ = false;
            st.triggered_oversample_sequence = true;
            st.triggered_oversample_sum = st.triggered_oversample_count = 0U;
        }
    } else {
        sequence_rank_ = 0U;
        scan_index_ = 0U;
        skip_scan_ = false;
    }
    if (input_clock_hz_ == 0U) {
        if (conversion_delay_override_ns_ != 0U) suspended_override_ns_ = conversion_delay_override_ns_;
        else suspended_conversion_cycles_ = conversionCycleBudgetForChannel(channelForRank(0U)) * oversamplingRatio(false);
        conversion_state_ = ConversionState::suspended;
        return;
    }
    if (eventLoop() == nullptr) {
        materializeConversion(currentTime(), true);
        if ((registerValue(cfgr) & exten_mask) == 0U) setRegister(cr, registerValue(cr) & ~adstart);
        return;
    }
    armNextConversion(checkedAddTime(start_time, conversionDelayForRank(sequence_rank_),
                                     "ADC conversion time overflow"));
}

void AdcPeripheral::preemptRegular(const sim::SimTimeNs now) {
    if (!regularBusy()) return;
    regular_preempted_ = true;
    regular_preempt_gap_ = conversionIsGap();
    regular_preempt_remaining_ns_ = next_conversion_ns_ && *next_conversion_ns_ > now
        ? *next_conversion_ns_ - now : 0U;
    regular_preempt_skipped_scans_ = skipped_scan_count_;
    conversion_event_.cancel();
    next_conversion_ns_.reset();
}

void AdcPeripheral::resumeRegular(const sim::SimTimeNs now) {
    if (!regular_preempted_) return;
    regular_preempted_ = false;
    const bool gap = std::exchange(regular_preempt_gap_, false);
    const sim::SimTimeNs remaining = std::exchange(regular_preempt_remaining_ns_, 0U);
    const std::uint32_t skipped = std::exchange(regular_preempt_skipped_scans_, 0U);

    if ((registerValue(cr) & (adstart | aden)) != (adstart | aden)) {
        conversion_state_ = ConversionState::idle;
        return;
    }
    if (input_clock_hz_ == 0U) {
        conversion_state_ = gap ? ConversionState::suspended_gap : ConversionState::suspended;
        return;
    }
    if (gap) {
        next_conversion_ns_ = now + std::max<sim::SimTimeNs>(remaining, 1U);
        skipped_scan_count_ = skipped;
        conversion_state_ = ConversionState::skipped_gap;
        refreshConversionScheduling();
        return;
    }
    armNextConversion(checkedAddTime(now, conversionDelayForRank(sequence_rank_), "ADC regular resume overflow"));
}

void AdcPeripheral::startInjectedSequence(const sim::SimTimeNs now) {
    if (injected_active_) return;
    if (regularBusy()) preemptRegular(now);
    injected_active_ = true;
    injected_rank_ = 0U;
    if (input_clock_hz_ == 0U) {
        if (conversion_delay_override_ns_ != 0U) suspended_injected_override_ns_ = conversion_delay_override_ns_;
        else suspended_injected_cycles_ = conversionCycleBudgetForChannel(injectedChannelForRank(0U)) * oversamplingRatio(true);
        injected_state_ = InjectedState::suspended;
        return;
    }
    armInjected(checkedAddTime(now, injectedDelayForRank(0U), "ADC injected conversion time overflow"));
}

void AdcPeripheral::armInjected(const sim::SimTimeNs completion_time) {
    next_injected_ns_ = completion_time;
    injected_state_ = InjectedState::scheduled;
    if (eventLoop() == nullptr) { completeInjectedConversion(); return; }
    scheduleInjectedEvent();
}

void AdcPeripheral::scheduleInjectedEvent() {
    if (eventLoop() == nullptr || !next_injected_ns_ || injected_state_ != InjectedState::scheduled) return;
    static_cast<void>(injected_event_.scheduleOwnerLocalBuiltinAt(
        *next_injected_ns_, {&AdcPeripheral::injectedEventThunk, this}, [this]() { return ownerLocalTrusted(); }));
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
    const std::uint32_t executing_ctx = registerValue(jsqr);
    const std::uint32_t rank = injected_rank_;
    const std::uint32_t ch = injectedChannelForRank(rank);
    const std::uint32_t samples = oversamplingRatio(true);
    const std::uint32_t prepared = prepareSample(ch, sampleOversampled(ch, now, samples), samples, true);
    evaluateWatchdogs(ch, prepared, true);
    const auto value = static_cast<std::uint16_t>(formatSample(prepared, samples, true));
    setRegister(jdr1 + 4U * rank, value);
    const bool last = rank + 1U >= injectedSequenceLength();
    setRegister(isr, registerValue(isr) | jeoc | (last ? jeos : 0U));
    updateInterruptLevel();

    const AdcSample sample{now, ch, value, true};
    if (sample_history_enabled_) samples_.push_back(sample);
    if (tracePasses("adc_injected_sample")) {
        traceEvent("adc_injected_sample", {{"channel", std::to_string(ch)},
                                           {"value", std::to_string(value)}, {"rank", std::to_string(rank)}});
    }
    if (injected_sample_callback_) injected_sample_callback_(sample);
    if (interrupt_callback_ && (registerValue(ier) & (jeoc | jeos)) != 0U) interrupt_callback_();

    if (!last) {
        ++injected_rank_;
        armInjected(checkedAddTime(now, injectedDelayForRank(injected_rank_),
                                   "ADC injected conversion time overflow"));
        return;
    }

    injected_active_ = false;
    injected_state_ = InjectedState::idle;
    next_injected_ns_.reset();
    if ((executing_ctx & jexten_mask) == 0U) setRegister(cr, registerValue(cr) & ~jadstart);
    if ((registerValue(cfgr) & jqdis) == 0U) {
        auto& st = modelState(this);
        if (st.queue_pending_valid) {
            setRegister(jsqr, st.queue_pending);
            st.queue_pending_valid = false;
            st.queue_active_valid = true;
        } else if ((registerValue(cfgr) & jm) != 0U) {
            setRegister(jsqr, 0U);
            st.queue_active_valid = false;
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

std::uint32_t AdcPeripheral::sampleOversampled(const std::uint32_t ch, const sim::SimTimeNs time,
                                               const std::uint32_t samples) {
    const std::uint32_t count = std::max<std::uint32_t>(samples, 1U);
    if (channel_overrides_[ch] || !channel_provider_) return static_cast<std::uint32_t>(channel_values_[ch]) * count;
    std::uint32_t sum = 0U;
    for (std::uint32_t i = 0U; i < count; ++i) sum += channel_provider_(ch, time);
    return sum;
}

std::uint32_t AdcPeripheral::prepareSample(const std::uint32_t ch, const std::uint32_t raw,
                                           const std::uint32_t samples, const bool injected) const noexcept {
    if (samples > 1U || oversamplingEnabled(injected)) {
        const std::uint32_t shift = oversamplingShift();
        const std::uint32_t acc = shift != 0U ? ((raw + (1U << (shift - 1U))) >> shift) : raw;
        return acc & 0xffffU;
    }
    const std::uint32_t bits = 12U - 2U * ((registerValue(cfgr) >> 3U) & 0x3U);
    const std::uint32_t quantum = 1U << (12U - bits);
    std::int32_t val = static_cast<std::int32_t>(raw & ~(quantum - 1U));
    for (std::uint32_t i = 0U; i < 4U; ++i) {
        const std::uint32_t off = registerValue(ofr1 + 4U * i);
        if ((off & offset_enable) == 0U || ((off >> 26U) & 0x1fU) != ch) continue;
        const std::int32_t level = static_cast<std::int32_t>(off & 0xfffU);
        val += (off & offset_positive) != 0U ? level : -level;
        if ((off & saten) != 0U) val = std::clamp(val, std::int32_t{0}, (std::int32_t{1} << bits) - 1);
        break;
    }
    return static_cast<std::uint32_t>(val);
}

std::uint32_t AdcPeripheral::formatSample(const std::uint32_t prepared, const std::uint32_t samples,
                                          const bool injected) const noexcept {
    if (samples > 1U || oversamplingEnabled(injected)) return prepared & 0xffffU;
    const std::uint32_t cfg = registerValue(cfgr);
    const std::uint32_t bits = 12U - 2U * ((cfg >> 3U) & 0x3U);
    const std::int32_t res = static_cast<std::int32_t>(prepared) >> (12U - bits);
    std::uint32_t data = 0U;
    if ((cfg & align) != 0U) data = static_cast<std::uint32_t>(res) << (bits == 6U ? 8U : 16U - bits);
    else if (res < 0) data = static_cast<std::uint32_t>(res);
    else data = static_cast<std::uint32_t>(res) & ((1U << bits) - 1U);
    return data & 0xffffU;
}

void AdcPeripheral::evaluateWatchdogs(const std::uint32_t ch, const std::uint32_t value, const bool injected) {
    const std::uint32_t cfg = registerValue(cfgr);
    const std::uint32_t cmp12 = oversamplingEnabled(injected) ? ((value >> 4U) & 0xfffU) : (value & 0xfffU);
    if ((cfg & (injected ? jawd1en : awd1en)) != 0U
        && ((cfg & awd1sgl) == 0U || ((cfg >> 26U) & 0x1fU) == ch)) {
        const std::uint32_t tr = registerValue(tr1);
        const bool violation = cmp12 < (tr & 0xfffU) || cmp12 > ((tr >> 16U) & 0xfffU);
        const std::uint32_t required = ((tr >> 12U) & 0x7U) + 1U;
        auto& st = modelState(this);
        if (st.awd1_last_channel != ch) { st.awd1_last_channel = ch; st.awd1_consecutive = 0U; }
        if (violation) {
            if (++st.awd1_consecutive >= required) { setStatusFlag(awd1_flag); st.awd1_consecutive = 0U; }
        } else {
            st.awd1_consecutive = 0U;
        }
    }
    const std::uint32_t cmp8 = (value & 0xfffU) >> 4U;
    static constexpr std::array<std::array<std::uint32_t, 3>, 2> awd23{{
        {awd2cr, tr2, awd2_flag}, {awd3cr, tr3, awd3_flag},
    }};
    for (const auto [cr_reg, tr_reg, flag] : awd23) {
        if (((registerValue(cr_reg) >> ch) & 1U) == 0U) continue;
        const std::uint32_t tr = registerValue(tr_reg);
        if (cmp8 < (tr & 0xffU) || cmp8 > ((tr >> 16U) & 0xffU)) setStatusFlag(flag);
    }
}

void AdcPeripheral::setStatusFlag(const std::uint32_t bit) {
    if ((registerValue(isr) & bit) != 0U) return;
    setRegister(isr, registerValue(isr) | bit);
    updateInterruptLevel();
    if (tracePasses("adc_watchdog")) traceEvent("adc_watchdog", {{"flag", std::to_string(bit)}});
}

void AdcPeripheral::updateInterruptLevel() {
    setInterruptLevel(0U, (registerValue(ier) & registerValue(isr) & interrupt_mask) != 0U);
}

void AdcPeripheral::completeConversion() {
    auto& st = modelState(this);
    const bool seq_done = sequence_rank_ + 1U >= sequenceLength();
    bool keep = true;
    if (continuousMode() && decimation_ > 1U) {
        if (sequence_rank_ == 0U) skip_scan_ = (scan_index_ % decimation_) != 0U;
        keep = !skip_scan_;
    }
    if (keep) materializeConversion(currentTime(), true);
    const bool result_ready = std::exchange(st.result_ready, false);
    const auto stopForTrigger = [this]() {
        conversion_state_ = ConversionState::idle;
        if ((registerValue(cfgr) & exten_mask) == 0U) setRegister(cr, registerValue(cr) & ~adstart);
    };
    if (keep && !result_ready) { stopForTrigger(); return; }

    sequence_rank_ = seq_done ? 0U : sequence_rank_ + 1U;
    if (seq_done) {
        ++scan_index_;
        st.triggered_oversample_sequence = false;
        beginNextScan();
        return;
    }
    if (triggeredRegularOversampling(registerValue(cfgr2))) { stopForTrigger(); return; }
    if (input_clock_hz_ == 0U) return;
    if ((registerValue(cr) & adstart) != 0U) {
        armNextConversion(checkedAddTime(currentTime(), conversionDelayForRank(sequence_rank_),
                                         "ADC conversion time overflow"));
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
    if (!continuousMode() || triggeredRegularOversampling(registerValue(cfgr2))
        || (registerValue(cr) & adstart) == 0U) {
        if ((registerValue(cfgr) & exten_mask) == 0U) setRegister(cr, registerValue(cr) & ~adstart);
        conversion_state_ = ConversionState::idle;
        return;
    }
    if (input_clock_hz_ == 0U) { conversion_state_ = ConversionState::idle; return; }
    if (decimation_ > 1U) {
        const auto upcoming = static_cast<std::uint32_t>(scan_index_ % decimation_);
        if (upcoming != 0U) {
            skip_scan_ = true;
            armSkippedScans(decimation_ - upcoming);
            return;
        }
    }
    skip_scan_ = false;
    armNextConversion(checkedAddTime(currentTime(), conversionDelayForRank(0U), "ADC conversion time overflow"));
}

void AdcPeripheral::armSkippedScans(const std::uint32_t count) {
    const sim::SimTimeNs now = currentTime();
    const std::uint32_t length = sequenceLength();
    constexpr sim::SimTimeNs max_t = std::numeric_limits<sim::SimTimeNs>::max();
    sim::SimTimeNs period = 0U;
    bool ok = length > 0U && count > 0U;
    for (std::uint32_t rank = 0U; rank < length && ok; ++rank) {
        const sim::SimTimeNs d = conversionDelayForRank(rank);
        ok = d <= max_t - period;
        period += d;
    }
    ok = ok && period > 0U && count <= max_t / period && count * period <= max_t - now;
    if (!ok || eventLoop() == nullptr) {
        armNextConversion(now + conversionDelayForRank(0U));
        return;
    }
    next_conversion_ns_ = now + count * period;
    conversion_state_ = ConversionState::skipped_gap;
    skipped_scan_count_ = count;
    refreshConversionScheduling();
}

void AdcPeripheral::materializeConversion(const sim::SimTimeNs completion_time, const bool observable) {
    const std::uint32_t ch = channelForRank(sequence_rank_);
    auto& st = modelState(this);
    const std::uint32_t samples = oversamplingRatio(false);
    std::uint32_t prepared = 0U;
    if (triggeredRegularOversampling(registerValue(cfgr2))) {
        st.triggered_oversample_sum += sampleOversampled(ch, completion_time, 1U);
        ++st.triggered_oversample_count;
        setRegister(isr, registerValue(isr) | eosmp);
        updateInterruptLevel();
        if (st.triggered_oversample_count < samples) { st.result_ready = false; return; }
        prepared = prepareSample(ch, st.triggered_oversample_sum, st.triggered_oversample_count, false);
        st.triggered_oversample_sum = st.triggered_oversample_count = 0U;
    } else {
        prepared = prepareSample(ch, sampleOversampled(ch, completion_time, samples), samples, false);
        setRegister(isr, registerValue(isr) | eosmp);
        updateInterruptLevel();
    }
    evaluateWatchdogs(ch, prepared, false);
    const auto value = static_cast<std::uint16_t>(formatSample(prepared, samples, false));
    const AdcSample sample{completion_time, ch, value, false};
    const std::uint32_t cfg = registerValue(cfgr);
    const bool overrun = (registerValue(isr) & eoc) != 0U;
    if (!overrun || (cfg & ovrmod) != 0U) setRegister(dr, value);
    const bool seq_done = sequence_rank_ + 1U >= sequenceLength();
    setRegister(isr, registerValue(isr) | eoc | (overrun ? ovr : 0U) | (seq_done ? eos : 0U));
    st.result_ready = true;
    updateInterruptLevel();
    if (!observable) return;
    if (sample_history_enabled_) samples_.push_back(sample);
    if (tracePasses("adc_sample")) {
        traceEvent("adc_sample", {{"channel", std::to_string(ch)}, {"value", std::to_string(value)}});
    }
    if (sample_callback_ && (!certified_sample_callback_ || (cfg & dmaen) != 0U)) sample_callback_(sample);
    if (interrupt_callback_ && (registerValue(ier) & (eoc | eos)) != 0U) interrupt_callback_();
}

void AdcPeripheral::synchronizeLazyConversions() {
    if (regular_preempted_ || !next_conversion_ns_
        || (conversion_state_ != ConversionState::lazy && conversion_state_ != ConversionState::lazy_gap)) return;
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
    const sim::SimTimeNs latest = *next_conversion_ns_ + ((now - *next_conversion_ns_) / delay) * delay;
    materializeConversion(latest, false);
    if (latest > std::numeric_limits<sim::SimTimeNs>::max() - delay) {
        next_conversion_ns_.reset();
        conversion_state_ = ConversionState::idle;
    } else {
        next_conversion_ns_ = latest + delay;
    }
}

void AdcPeripheral::refreshConversionScheduling() {
    if (regular_preempted_ || injected_active_ || !next_conversion_ns_
        || conversion_state_ == ConversionState::idle
        || conversion_state_ == ConversionState::suspended
        || conversion_state_ == ConversionState::suspended_gap) return;
    const bool gap = conversionIsGap();
    if (lazyConversionEligible() || eventLoop() == nullptr) {
        conversion_event_.cancel();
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
    if (conversion_state_ != ConversionState::skipped_gap
        && conversion_state_ != ConversionState::scheduled) return;
    const auto thunk = conversion_state_ == ConversionState::skipped_gap
        ? &AdcPeripheral::skippedScanEventThunk : &AdcPeripheral::conversionEventThunk;
    static_cast<void>(conversion_event_.scheduleOwnerLocalBuiltinAt(
        *next_conversion_ns_, {thunk, this}, [this]() { return ownerLocalTrusted(); }));
}

void AdcPeripheral::cancelConversion() noexcept {
    conversion_event_.cancel();
    suspended_conversion_cycles_ = 0U;
    suspended_override_ns_ = 0U;
    next_conversion_ns_.reset();
    skipped_scan_count_ = 0U;
    regular_preempted_ = regular_preempt_gap_ = false;
    regular_preempt_remaining_ns_ = 0U;
    regular_preempt_skipped_scans_ = 0U;
    conversion_state_ = ConversionState::idle;
}

} // namespace fil::stm32g4
