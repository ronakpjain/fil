#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <utility>

namespace fil::stm32g4 {
namespace {

enum : std::uint32_t {
    dma_isr = 0x00U, dma_ifcr = 0x04U, first_channel = 0x08U, channel_stride = 0x14U,
    ch_en = 1U << 0U, ch_tcie = 1U << 1U, ch_htie = 1U << 2U, ch_teie = 1U << 3U,
    ch_dir = 1U << 4U, ch_circ = 1U << 5U, ch_pinc = 1U << 6U, ch_minc = 1U << 7U,
    ch_mem2mem = 1U << 14U, ch_irq_mask = ch_tcie | ch_htie | ch_teie,
};

constexpr std::uint32_t chBase(const std::uint32_t idx) noexcept { return first_channel + idx * channel_stride; }
constexpr std::uint32_t transferWidth(const std::uint32_t sel) noexcept { return sel <= 2U ? (1U << sel) : 4U; }
constexpr std::uint64_t ceilDiv(const std::uint64_t a, const std::uint64_t b) noexcept {
    return a / b + (a % b != 0U ? 1U : 0U);
}
constexpr std::uint32_t clampU32(const std::uint64_t v) noexcept {
    return static_cast<std::uint32_t>(std::min<std::uint64_t>(v, std::numeric_limits<std::uint32_t>::max()));
}
constexpr mem::AccessSize accessSizeForWidth(const std::uint32_t w) noexcept {
    return w == 1U ? mem::AccessSize::byte : w == 2U ? mem::AccessSize::halfword : mem::AccessSize::word;
}
constexpr const char* boolStr(const bool v) noexcept { return v ? "true" : "false"; }

struct BeatTransfer {
    std::uint32_t src_addr, dst_addr, src_width, dst_width;
    bool mem_to_periph;
};

BeatTransfer resolveBeat(const std::uint32_t ctrl, const std::uint32_t transferred,
                         const std::uint32_t paddr, const std::uint32_t maddr) noexcept {
    const bool m2p = (ctrl & ch_dir) != 0U;
    const std::uint32_t pw = transferWidth((ctrl >> 8U) & 0x3U);
    const std::uint32_t mw = transferWidth((ctrl >> 10U) & 0x3U);
    const std::uint32_t pa = paddr + ((ctrl & ch_pinc) != 0U ? transferred * pw : 0U);
    const std::uint32_t ma = maddr + ((ctrl & ch_minc) != 0U ? transferred * mw : 0U);
    return {m2p ? ma : pa, m2p ? pa : ma, m2p ? mw : pw, m2p ? pw : mw, m2p};
}

mem::BusFault missingMemoryFault(const std::string_view dev, const std::uint32_t addr, const mem::AccessType type) {
    return {mem::BusFaultReason::device_error, addr, mem::AccessSize::byte,
            {type, 0}, std::string{dev}, "DMA has no attached memory bus"};
}

} // namespace

DmaPeripheral::DmaPeripheral(std::string name, const std::uint32_t channel_count, mem::MemoryBus* const memory,
                             sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), first_channel + std::clamp(channel_count, 1U, 8U) * channel_stride,
                         event_loop, trace),
      channel_count_(std::clamp(channel_count, 1U, 8U)), memory_(memory), beat_event_(event_loop) { reset(); }

void DmaPeripheral::setInterruptCallback(InterruptCallback callback) { interrupt_callback_ = std::move(callback); }
sim::SimTimeNs DmaPeripheral::dmaTime() const noexcept { return forced_now_ ? *forced_now_ : currentTime(); }
void DmaPeripheral::cancelPendingBeats() noexcept { beat_event_.cancel(); next_deadline_.reset(); }
void DmaPeripheral::initializeChannel(const std::uint32_t ch) {
    reload_counts_[ch - 1U] = registerValue(chBase(ch - 1U) + 0x04U) & 0xffffU;
}

void DmaPeripheral::setTiming(const DmaTiming timing) {
    const bool was_enabled = timingEnabled();
    timing_ = timing;
    if (timing_.hclk_hz != 0U) {
        if (was_enabled || pending_requests_ != 0U) reschedulePendingBeats();
        return;
    }
    // Immediate mode must not strand requests that were queued while timed.
    cancelPendingBeats();
    for (std::uint32_t ch = selectPendingChannel(); ch != 0U; ch = selectPendingChannel()) {
        pending_requests_ &= ~(1U << (ch - 1U));
        runChannelRequest(ch);
    }
    pending_requests_ = 0U;
    setup_pending_ = 0U;
}

void DmaPeripheral::setClockHz(const std::uint64_t hclk_hz, const std::uint64_t pclk_hz) {
    if (timing_.hclk_hz == hclk_hz && timing_.pclk_hz == pclk_hz) return;
    DmaTiming t = timing_;
    t.hclk_hz = hclk_hz;
    t.pclk_hz = pclk_hz;
    setTiming(t);
}

void DmaPeripheral::setClockGateEnabled(const bool enabled) {
    if (clock_gate_enabled_ == enabled) return;
    clock_gate_enabled_ = enabled;
    if (enabled) scheduleNextBeat();
    else cancelPendingBeats();
}

void DmaPeripheral::runDue(const sim::SimTimeNs now) {
    if (!timingEnabled()) return;
    while (next_deadline_ && *next_deadline_ <= now) {
        const auto deadline = *next_deadline_;
        cancelPendingBeats();
        forced_now_ = deadline;
        serviceArbitratedBeat();
        forced_now_.reset();
    }
}

bool DmaPeripheral::ownerLocalAdcTransferSafe(
    const std::uint32_t channel, const mem::MemoryBus* const expected_bus,
    const std::uint32_t expected_source, const std::uint64_t trusted_interrupt_generation
) const {
    if (channel == 0U || channel > channel_count_ || expected_bus == nullptr
        || memory_ != expected_bus || interrupt_callback_ || traceObserverActive()
        || interruptLevelCallbackGeneration() != trusted_interrupt_generation) return false;
    const std::uint32_t base = chBase(channel - 1U);
    const std::uint32_t ctrl = peekRegister(base);
    const std::uint32_t rem = peekRegister(base + 0x04U) & 0xffffU;
    const std::uint32_t reload = reload_counts_[channel - 1U];
    if ((ctrl & ch_en) == 0U || rem == 0U || reload == 0U || rem > reload
        || (ctrl & (ch_dir | ch_pinc)) != 0U || ((ctrl >> 8U) & 0xfU) != 0x5U
        || peekRegister(base + 0x08U) != expected_source) return false;
    const std::uint64_t next = static_cast<std::uint64_t>(peekRegister(base + 0x0cU))
        + ((ctrl & ch_minc) != 0U ? static_cast<std::uint64_t>(reload - rem) * 2U : 0U);
    return next <= std::numeric_limits<std::uint32_t>::max()
        && expected_bus->containsWritableRamRange(static_cast<std::uint32_t>(next), 2U);
}

bool DmaPeripheral::request(const std::uint32_t channel) {
    if (!clock_gate_enabled_ || channel == 0U || channel > channel_count_) return false;
    const std::uint32_t base = chBase(channel - 1U);
    if ((registerValue(base) & ch_en) == 0U || (registerValue(base + 0x04U) & 0xffffU) == 0U) return false;
    if (!timingEnabled() || eventLoop() == nullptr) { runChannelRequest(channel); return true; }
    const std::uint32_t bit = 1U << (channel - 1U);
    if ((pending_requests_ & bit) != 0U) return false;
    pending_requests_ |= bit;
    scheduleNextBeat();
    return true;
}

void DmaPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                  const std::uint32_t value, const std::uint32_t write_mask,
                                  const mem::AccessContext&) {
    if (word_offset == dma_isr) { setRegister(dma_isr, previous); updateInterruptLevels(); return; }
    if (word_offset == dma_ifcr) {
        std::uint32_t status = registerValue(dma_isr);
        const std::uint32_t clear = value & write_mask;
        for (std::uint32_t ch = 0U; ch < channel_count_; ++ch) {
            const std::uint32_t shift = ch * 4U;
            // CGIF clears every flag in the channel, not just the summary bit.
            const std::uint32_t bits = (clear >> shift) & 0xfU;
            status &= ~(((bits & 1U) != 0U ? 0xfU : (bits & 0xeU)) << shift);
            if ((status & (0xeU << shift)) == 0U) status &= ~(1U << shift);
        }
        setRegister(dma_isr, status);
        setRegister(dma_ifcr, 0U);
        updateInterruptLevels();
        refreshStoppedChannelStates();
        return;
    }
    std::uint32_t channel = 0U;
    if (!channelForOffset(word_offset, channel)) return;
    const std::uint32_t idx = channel - 1U;
    const std::uint32_t bit = 1U << idx;
    const bool was_en = (previous & ch_en) != 0U;
    const bool en = (value & ch_en) != 0U;
    if (!was_en && en) {
        initializeChannel(channel);
        channel_state_[idx] = ChannelState::armed;
        setup_pending_ |= static_cast<std::uint16_t>(bit);
        if ((value & ch_mem2mem) != 0U) {
            if (timingEnabled() && eventLoop() != nullptr) pending_requests_ |= bit;
            else for (std::uint32_t i = 0U; i < reload_counts_[idx] && request(channel); ++i) {}
        }
        if (enable_callback_) enable_callback_(channel);
        scheduleNextBeat();
    } else if (was_en && !en) {
        channel_state_[idx] = ChannelState::disabled;
        pending_requests_ &= ~bit;
        setup_pending_ &= static_cast<std::uint16_t>(~bit);
        if (pending_requests_ == 0U) cancelPendingBeats();
    }
    updateInterruptLevels();
}

bool DmaPeripheral::channelForOffset(const std::uint32_t offset, std::uint32_t& channel) const noexcept {
    if (offset < first_channel || ((offset - first_channel) % channel_stride) != 0U) return false;
    channel = (offset - first_channel) / channel_stride + 1U;
    return channel <= channel_count_;
}

std::uint32_t DmaPeripheral::selectPendingChannel() const noexcept {
    if (pending_requests_ == 0U) return 0U;
    std::uint32_t best = 0U, best_prio = 0U;
    const std::uint32_t start = round_robin_ && last_arbitrated_channel_ < channel_count_
        ? last_arbitrated_channel_ : 0U;
    for (std::uint32_t i = 0U; i < channel_count_; ++i) {
        const std::uint32_t idx = round_robin_ ? (start + i) % channel_count_ : i;
        if ((pending_requests_ & (1U << idx)) == 0U) continue;
        const std::uint32_t base = chBase(idx);
        const std::uint32_t ctrl = registerValue(base);
        if ((ctrl & ch_en) == 0U || (registerValue(base + 0x04U) & 0xffffU) == 0U) continue;
        const std::uint32_t prio = (ctrl >> 12U) & 3U;
        if (best == 0U || prio > best_prio) { best = idx + 1U; best_prio = prio; }
    }
    return best;
}

std::uint32_t DmaPeripheral::beatCycles(const std::uint32_t channel) const {
    const std::uint32_t base = chBase(channel - 1U);
    const std::uint32_t rem = registerValue(base + 0x04U) & 0xffffU;
    const std::uint32_t reload = reload_counts_[channel - 1U];
    const auto beat = resolveBeat(registerValue(base), reload > rem ? reload - rem : 0U,
                                  registerValue(base + 0x08U), registerValue(base + 0x0cU));
    const std::uint64_t bridge = timing_.pclk_hz == 0U
        ? 0U : std::max<std::uint64_t>(1U, clampU32(ceilDiv(timing_.hclk_hz, timing_.pclk_hz)));
    const auto leg = [this, bridge](const std::uint32_t addr, const std::uint32_t w,
                                    const mem::AccessType type) -> std::uint64_t {
        if (memory_ == nullptr) return 1U;
        const auto cost = memory_->accessCost(addr, accessSizeForWidth(w), type, mem::Master::dma);
        return (cost.bridge_cycles == 0U || bridge == 0U)
            ? cost.busCycles() : (1U + cost.wait_states + bridge * cost.bridge_cycles);
    };
    return clampU32(leg(beat.src_addr, beat.src_width, mem::AccessType::data_read)
                    + leg(beat.dst_addr, beat.dst_width, mem::AccessType::data_write)
                    + (beat.src_width != beat.dst_width ? 1U : 0U)
                    + timing_.contention_cycles + timing_.flash_hold_cycles);
}

sim::SimTimeNs DmaPeripheral::durationForCycles(const std::uint32_t cycles) const noexcept {
    return (cycles == 0U || timing_.hclk_hz == 0U)
        ? 0U : ceilDiv(static_cast<std::uint64_t>(cycles) * 1'000'000'000ULL, timing_.hclk_hz);
}

void DmaPeripheral::scheduleNextBeat() {
    if (!clock_gate_enabled_ || !timingEnabled() || eventLoop() == nullptr || pending_requests_ == 0U) {
        if (pending_requests_ == 0U) cancelPendingBeats();
        return;
    }
    if (beat_event_.pending()) return;
    const std::uint32_t ch = selectPendingChannel();
    if (ch == 0U) {
        setup_pending_ &= static_cast<std::uint16_t>(~pending_requests_);
        pending_requests_ = 0U;
        cancelPendingBeats();
        return;
    }
    std::uint64_t cycles = beatCycles(ch);
    if ((setup_pending_ & (1U << (ch - 1U))) != 0U) {
        cycles += static_cast<std::uint64_t>(timing_.setup_cycles) + timing_.burst_overhead_cycles;
    }
    const auto now = dmaTime();
    const auto dur = durationForCycles(clampU32(cycles));
    if (dur > std::numeric_limits<sim::SimTimeNs>::max() - now) return;
    next_deadline_ = now + dur;
    static_cast<void>(beat_event_.scheduleAt(*next_deadline_, [this]() {
        next_deadline_.reset();
        serviceArbitratedBeat();
    }));
}

void DmaPeripheral::serviceArbitratedBeat() {
    if (!clock_gate_enabled_ || !timingEnabled() || eventLoop() == nullptr) return;
    const std::uint32_t ch = selectPendingChannel();
    if (ch == 0U) return;
    const std::uint32_t bit = 1U << (ch - 1U);
    setup_pending_ &= static_cast<std::uint16_t>(~bit);
    pending_requests_ &= ~bit;
    last_arbitrated_channel_ = ch % channel_count_;
    runChannelRequest(ch);
    const std::uint32_t base = chBase(ch - 1U);
    if ((registerValue(base) & (ch_mem2mem | ch_en)) == (ch_mem2mem | ch_en)
        && (registerValue(base + 0x04U) & 0xffffU) != 0U) pending_requests_ |= bit;
    scheduleNextBeat();
}

void DmaPeripheral::reschedulePendingBeats() {
    if (!timingEnabled()) { cancelPendingBeats(); return; }
    if (eventLoop() == nullptr || pending_requests_ == 0U) return;
    if (beat_event_.pending()) cancelPendingBeats();
    scheduleNextBeat();
}

void DmaPeripheral::runChannelRequest(const std::uint32_t channel) {
    const std::uint32_t idx = channel - 1U;
    const std::uint32_t base = chBase(idx);
    const std::uint32_t ctrl = registerValue(base);
    const std::uint32_t rem = registerValue(base + 0x04U) & 0xffffU;
    const std::uint32_t reload = reload_counts_[idx];
    if (rem == 0U || reload == 0U) return;

    const auto beat = resolveBeat(ctrl, reload - rem,
                                  registerValue(base + 0x08U), registerValue(base + 0x0cU));
    const auto read = readMemory(beat.src_addr, beat.src_width);
    const bool ok = read && writeMemory(beat.dst_addr, beat.dst_width, read.value());
    const std::uint32_t next_rem = ok ? rem - 1U : rem;
    setRegister(base + 0x04U, next_rem);

    const bool done = ok && next_rem == 0U;
    const bool half = ok && !done && reload >= 2U && (reload - next_rem) == (reload + 1U) / 2U;
    const std::uint16_t bit = static_cast<std::uint16_t>(1U << idx);
    if (half) setChannelFlag(channel, 2U); // HTIF
    if (done && (ctrl & ch_circ) != 0U) {
        setChannelFlag(channel, 1U); // TCIF
        setRegister(base + 0x04U, reload);
        channel_state_[idx] = ChannelState::armed;
        setup_pending_ |= bit;
    } else if (done || !ok) {
        setChannelFlag(channel, done ? 1U : 3U); // TCIF or TEIF
        setRegister(base, registerValue(base) & ~ch_en);
        channel_state_[idx] = done ? ChannelState::completed : ChannelState::failed;
        setup_pending_ &= static_cast<std::uint16_t>(~bit);
    } else {
        channel_state_[idx] = ChannelState::active;
    }

    if (transfer_history_enabled_) transfers_.push_back({dmaTime(), channel, 1U, beat.mem_to_periph, ok});
    if (tracePasses("dma_transfer")) {
        traceEvent("dma_transfer", {
            {"channel", std::to_string(channel)}, {"items", "1"},
            {"direction", beat.mem_to_periph ? "memory_to_peripheral" : "peripheral_to_memory"},
            {"success", boolStr(ok)},
        });
    }
    if (tracePasses("dma_beat")) {
        traceEvent("dma_beat", {
            {"channel", std::to_string(channel)}, {"cycles", std::to_string(beatCycles(channel))},
            {"remaining", std::to_string(next_rem)}, {"half", boolStr(half)},
            {"complete", boolStr(done)}, {"success", boolStr(ok)},
        });
    }
    const std::uint32_t fired = (half ? ch_htie : 0U) | (done ? ch_tcie : 0U) | (!ok ? ch_teie : 0U);
    if ((ctrl & fired) != 0U && interrupt_callback_) interrupt_callback_(channel);
    if (beat_callback_) beat_callback_(channel);
}

mem::MemoryResult<std::uint64_t> DmaPeripheral::readMemory(const std::uint32_t addr, const std::uint32_t width) {
    if (memory_ == nullptr) return missingMemoryFault(name(), addr, mem::AccessType::data_read);
    const auto lift = [](auto r) -> mem::MemoryResult<std::uint64_t> {
        return r ? mem::MemoryResult<std::uint64_t>{r.value()} : mem::MemoryResult<std::uint64_t>{r.fault()};
    };
    return width == 1U ? lift(memory_->read8(addr))
         : width == 2U ? lift(memory_->read16(addr)) : lift(memory_->read32(addr));
}

mem::MemoryResult<std::uint64_t> DmaPeripheral::writeMemory(const std::uint32_t addr, const std::uint32_t width,
                                                            const std::uint64_t val) {
    if (memory_ == nullptr) return missingMemoryFault(name(), addr, mem::AccessType::data_write);
    return width == 1U ? memory_->write8(addr, static_cast<std::uint8_t>(val))
         : width == 2U ? memory_->write16(addr, static_cast<std::uint16_t>(val))
                       : memory_->write32(addr, static_cast<std::uint32_t>(val));
}

void DmaPeripheral::refreshStoppedChannelStates() noexcept {
    const std::uint32_t status = registerValue(dma_isr);
    for (std::uint32_t ch = 0U; ch < channel_count_; ++ch) {
        const std::uint32_t shift = ch * 4U;
        if ((channel_state_[ch] == ChannelState::completed && (status & (1U << (shift + 1U))) == 0U)
            || (channel_state_[ch] == ChannelState::failed && (status & (1U << (shift + 3U))) == 0U)) {
            channel_state_[ch] = ChannelState::disabled;
        }
    }
}

void DmaPeripheral::onReset() {
    cancelPendingBeats();
    channel_state_.fill(ChannelState::disabled);
    reload_counts_.fill(0U);
    pending_requests_ = 0U;
    setup_pending_ = 0U;
    last_arbitrated_channel_ = 0U;
    forced_now_.reset();
}

void DmaPeripheral::setChannelFlag(const std::uint32_t ch, const std::uint32_t flag_bit) {
    const std::uint32_t shift = (ch - 1U) * 4U;
    setRegister(dma_isr, registerValue(dma_isr) | (1U << shift) | (1U << (shift + flag_bit)));
    updateInterruptLevels();
}

void DmaPeripheral::updateInterruptLevels() {
    const std::uint32_t status = registerValue(dma_isr);
    for (std::uint32_t idx = 0U; idx < channel_count_; ++idx) {
        setInterruptLevel(idx, ((status >> (idx * 4U)) & registerValue(chBase(idx)) & ch_irq_mask) != 0U);
    }
}

DmamuxPeripheral::DmamuxPeripheral(std::string name, const std::uint32_t channel_count,
                                   sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), 0x100U, event_loop, trace),
      channel_count_(std::clamp(channel_count, 1U, 16U)) { reset(); }

std::uint8_t DmamuxPeripheral::requestForChannel(const std::uint32_t ch) const noexcept {
    return ch < channel_count_ ? static_cast<std::uint8_t>(registerValue(ch * 4U) & 0x7fU) : 0U;
}
void DmamuxPeripheral::acknowledgeRequest(const std::uint32_t ch) noexcept {
    if (ch < channel_count_) request_pending_[ch] = false;
}
bool DmamuxPeripheral::requestPending(const std::uint32_t ch) const noexcept {
    return ch < channel_count_ && request_pending_[ch];
}
bool DmamuxPeripheral::overrun(const std::uint32_t ch) const noexcept {
    return ch < channel_count_ && (overrun_flags_ & (1U << ch)) != 0U;
}

bool DmamuxPeripheral::signalRequest(const std::uint32_t ch) {
    if (ch >= channel_count_) return false;
    if (!request_pending_[ch]) { request_pending_[ch] = true; return true; }
    overrun_flags_ |= 1U << ch;
    setRegister(0x80U, overrun_flags_);
    if (tracePasses("dmamux_overrun")) {
        traceEvent("dmamux_overrun", {{"channel", std::to_string(ch)},
                                      {"request", std::to_string(requestForChannel(ch))}});
    }
    return true;
}

void DmamuxPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                     const std::uint32_t value, const std::uint32_t, const mem::AccessContext&) {
    if (word_offset < channel_count_ * 4U) {
        const std::uint32_t ch = word_offset / 4U;
        if ((previous & 0x7fU) != (value & 0x7fU)) { ++routing_generation_; request_pending_[ch] = false; }
        traceEvent("dmamux_request", {{"channel", std::to_string(ch)}, {"request", std::to_string(value & 0x7fU)}});
    } else if (word_offset == 0x80U) {
        setRegister(word_offset, previous);
    } else if (word_offset == 0x84U) {
        overrun_flags_ &= ~value;
        setRegister(0x80U, overrun_flags_);
        setRegister(0x84U, 0U);
        if (value != 0U && tracePasses("dmamux_overrun_clear")) {
            traceEvent("dmamux_overrun_clear", {{"value", std::to_string(value)}});
        }
    }
}

void DmamuxPeripheral::onReset() { overrun_flags_ = 0U; request_pending_.fill(false); setRegister(0x80U, 0U); }

} // namespace fil::stm32g4
