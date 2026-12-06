#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t dma_isr = 0x00;
constexpr std::uint32_t dma_ifcr = 0x04;
constexpr std::uint32_t first_channel = 0x08;
constexpr std::uint32_t channel_stride = 0x14;

constexpr std::uint32_t channel_enable = 1U << 0U;
constexpr std::uint32_t channel_tcie = 1U << 1U;
constexpr std::uint32_t channel_htie = 1U << 2U;
constexpr std::uint32_t channel_teie = 1U << 3U;
constexpr std::uint32_t channel_memory_to_peripheral = 1U << 4U;
constexpr std::uint32_t channel_circular = 1U << 5U;
constexpr std::uint32_t channel_peripheral_increment = 1U << 6U;
constexpr std::uint32_t channel_memory_increment = 1U << 7U;
constexpr std::uint32_t channel_memory_to_memory = 1U << 14U;

std::uint32_t normalizedDmaChannels(const std::uint32_t count) noexcept {
    return std::clamp(count, 1U, 8U);
}

std::uint32_t normalizedMuxChannels(const std::uint32_t count) noexcept {
    return std::clamp(count, 1U, 16U);
}

std::uint32_t transferWidth(const std::uint32_t selector) noexcept {
    return selector <= 2U ? (1U << selector) : 4U;
}

mem::AccessSize accessSizeForWidth(const std::uint32_t width) noexcept {
    return width == 1U ? mem::AccessSize::byte
        : width == 2U ? mem::AccessSize::halfword
        : mem::AccessSize::word;
}

mem::BusFault missingMemoryFault(
    const std::string_view device, const std::uint32_t address, const mem::AccessType access_type
) {
    return {mem::BusFaultReason::device_error, address, mem::AccessSize::byte,
            {access_type, 0}, std::string{device}, "DMA has no attached memory bus"};
}

} // namespace

DmaPeripheral::DmaPeripheral(
    std::string name,
    const std::uint32_t channel_count,
    mem::MemoryBus* const memory,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(
        std::move(name),
        first_channel + normalizedDmaChannels(channel_count) * channel_stride,
        event_loop,
        trace
    ),
    channel_count_(normalizedDmaChannels(channel_count)),
    memory_(memory),
    beat_event_(event_loop) {
    reset();
}

void DmaPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
}

void DmaPeripheral::setTiming(const DmaTiming timing) {
    const bool was_enabled = timingEnabled();
    timing_ = timing;
    if (timing_.hclk_hz == 0U) {
        // Immediate mode must not strand requests that were queued while timed.
        cancelPendingBeats();
        while (pending_requests_ != 0U) {
            const auto channel = selectPendingChannel();
            if (channel == 0U) {
                pending_requests_ = 0U;
                break;
            }
            pending_requests_ &= ~(1U << (channel - 1U));
            runChannelRequest(channel);
        }
        setup_pending_ = 0U;
        return;
    }
    if (was_enabled || pending_requests_ != 0U) {
        reschedulePendingBeats();
    }
}

void DmaPeripheral::setClockHz(const std::uint64_t hclk_hz, const std::uint64_t pclk_hz) {
    if (timing_.hclk_hz == hclk_hz && timing_.pclk_hz == pclk_hz) return;
    auto timing = timing_;
    timing.hclk_hz = hclk_hz;
    timing.pclk_hz = pclk_hz;
    setTiming(timing);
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
        beat_event_.cancel();
        next_deadline_.reset();
        forced_now_ = deadline;
        serviceArbitratedBeat();
        forced_now_.reset();
    }
}

sim::SimTimeNs DmaPeripheral::dmaTime() const noexcept {
    return forced_now_ ? *forced_now_ : currentTime();
}

bool DmaPeripheral::ownerLocalAdcTransferSafe(
    const std::uint32_t channel, const mem::MemoryBus* const expected_bus,
    const std::uint32_t expected_source, const std::uint64_t trusted_interrupt_generation
) const {
    if (channel == 0U || channel > channel_count_ || expected_bus == nullptr
        || memory_ != expected_bus || interrupt_callback_ || traceObserverActive()
        || interruptLevelCallbackGeneration() != trusted_interrupt_generation) return false;
    const std::uint32_t base = first_channel + (channel - 1U) * channel_stride;
    const std::uint32_t control = peekRegister(base);
    const std::uint32_t remaining = peekRegister(base + 0x04U) & 0xffffU;
    const std::uint32_t reload = reload_counts_[channel - 1U];
    if ((control & channel_enable) == 0U || remaining == 0U || reload == 0U || remaining > reload
        || (control & channel_memory_to_peripheral) != 0U
        || ((control >> 8U) & 3U) != 1U || ((control >> 10U) & 3U) != 1U
        || (control & channel_peripheral_increment) != 0U
        || peekRegister(base + 0x08U) != expected_source) return false;

    const std::uint32_t transferred = reload - remaining;
    const std::uint32_t initial_destination = peekRegister(base + 0x0cU);
    const bool destination_increment = (control & channel_memory_increment) != 0U;
    const std::uint64_t next = static_cast<std::uint64_t>(initial_destination)
        + (destination_increment ? static_cast<std::uint64_t>(transferred) * 2U : 0U);
    if (next > std::numeric_limits<std::uint32_t>::max()) return false;
    return expected_bus->containsWritableRamRange(static_cast<std::uint32_t>(next), 2U);
}

bool DmaPeripheral::request(const std::uint32_t channel) {
    if (!clock_gate_enabled_ || channel == 0U || channel > channel_count_) {
        return false;
    }
    const std::uint32_t base = first_channel + (channel - 1U) * channel_stride;
    if ((registerValue(base) & channel_enable) == 0U
        || (registerValue(base + 0x04U) & 0xffffU) == 0U) {
        return false;
    }
    if (!timingEnabled() || eventLoop() == nullptr) {
        runChannelRequest(channel);
        return true;
    }
    const std::uint32_t bit = 1U << (channel - 1U);
    if ((pending_requests_ & bit) != 0U) return false;
    pending_requests_ |= bit;
    scheduleNextBeat();
    return true;
}

bool DmaPeripheral::directClearFlags(void* const context, const std::uint32_t value) noexcept {
    auto& dma = *static_cast<DmaPeripheral*>(context);
    // Each nibble contains GIF plus TCIF/HTIF/TEIF. Expand CGIF to all
    // four bits, then clear GIF only for nibbles whose other flags are empty.
    const auto active = UINT32_MAX >> (32U - dma.channel_count_ * 4U);
    const auto clear = ((value & 0xeeeeeeeeU) | (value & 0x11111111U) * 15U) & active;
    auto status = dma.registerValue(dma_isr) & ~clear;
    const auto occupied = ((status >> 1U) | (status >> 2U) | (status >> 3U)) & 0x11111111U;
    status &= ~(~occupied & 0x11111111U & active);
    std::uint32_t levels = 0U;
    for (std::uint32_t channel = 0U; channel < dma.channel_count_; ++channel) {
        const auto flags = (status >> (channel * 4U)) & 0xeU;
        const auto control = dma.registerValue(first_channel + channel * channel_stride);
        if ((flags & control) != 0U) levels |= 1U << channel;
    }
    const auto previous_levels = dma.interruptLevelMask();
    // Never introduce a pending interrupt into an unpublished native span.
    if ((levels & ~previous_levels) != 0U) return false;
    auto changed = previous_levels ^ levels;
    if (changed != 0U && !dma.deviceLocalInterruptRouting()) return false;
    dma.setRegister(dma_isr, status); dma.setRegister(dma_ifcr, 0U);
    dma.refreshStoppedChannelStates();
    while (changed != 0U) {
        const auto channel = static_cast<std::uint32_t>(std::countr_zero(changed));
        dma.setInterruptLevel(channel, false);
        changed &= changed - 1U;
    }
    return true;
}

void DmaPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == dma_isr) {
        setRegister(dma_isr, previous);
        updateInterruptLevels();
        return;
    }
    if (word_offset == dma_ifcr) {
        std::uint32_t status = registerValue(dma_isr);
        const std::uint32_t clear = value & write_mask;
        for (std::uint32_t channel = 0U; channel < channel_count_; ++channel) {
            const std::uint32_t shift = channel * 4U;
            // CGIF clears every flag in the channel, not just the summary bit.
            const std::uint32_t flags = ((clear >> shift) & 1U) != 0U
                ? 0xfU : ((clear >> shift) & 0xeU);
            status &= ~(flags << shift);
            if ((status & (0xeU << shift)) == 0U) status &= ~(1U << shift);
        }
        setRegister(dma_isr, status);
        setRegister(dma_ifcr, 0);
        updateInterruptLevels();
        refreshStoppedChannelStates();
        return;
    }

    std::uint32_t channel = 0;
    if (channelForOffset(word_offset, channel)) {
        const bool was_enabled = (previous & channel_enable) != 0U;
        const bool enabled = (value & channel_enable) != 0U;
        if (!was_enabled && enabled) {
            initializeChannel(channel);
            channel_state_[channel - 1U] = ChannelState::armed;
            setup_pending_ |= static_cast<std::uint16_t>(1U << (channel - 1U));
            if ((value & channel_memory_to_memory) != 0U) {
                if (timingEnabled() && eventLoop() != nullptr) {
                    pending_requests_ |= 1U << (channel - 1U);
                } else {
                    const std::uint32_t count = reload_counts_[channel - 1U];
                    for (std::uint32_t item = 0; item < count; ++item) {
                        if (!request(channel)) break;
                    }
                }
            }
            if (enable_callback_) {
                enable_callback_(channel);
            }
            scheduleNextBeat();
        } else if (was_enabled && !enabled) {
            channel_state_[channel - 1U] = ChannelState::disabled;
            pending_requests_ &= ~(1U << (channel - 1U));
            setup_pending_ &= static_cast<std::uint16_t>(~(1U << (channel - 1U)));
            if (pending_requests_ == 0U) cancelPendingBeats();
        }
        updateInterruptLevels();
    }
}

bool DmaPeripheral::channelForOffset(
    const std::uint32_t offset,
    std::uint32_t& channel
) const noexcept {
    if (offset < first_channel) {
        return false;
    }
    const std::uint32_t relative = offset - first_channel;
    if ((relative % channel_stride) != 0U) {
        return false;
    }
    channel = relative / channel_stride + 1U;
    return channel <= channel_count_;
}

void DmaPeripheral::initializeChannel(const std::uint32_t channel) {
    const std::uint32_t base = first_channel + (channel - 1U) * channel_stride;
    reload_counts_[channel - 1U] = registerValue(base + 0x04U) & 0xffffU;
}

std::uint32_t DmaPeripheral::selectPendingChannel() const noexcept {
    if (pending_requests_ == 0U) return 0U;
    std::uint32_t best = 0U;
    std::uint32_t best_priority = 0U;
    const auto available = static_cast<std::uint32_t>(channel_count_);
    const std::uint32_t start = round_robin_
        ? (last_arbitrated_channel_ >= available ? 0U : last_arbitrated_channel_)
        : 0U;
    for (std::uint32_t index = 0U; index < available; ++index) {
        const std::uint32_t candidate = round_robin_
            ? (start + index) % available
            : index;
        const std::uint32_t channel = candidate + 1U;
        if ((pending_requests_ & (1U << candidate)) == 0U) continue;
        const std::uint32_t base = first_channel + candidate * channel_stride;
        if ((registerValue(base) & channel_enable) == 0U
            || (registerValue(base + 0x04U) & 0xffffU) == 0U) continue;
        const std::uint32_t priority = (registerValue(base) >> 12U) & 3U;
        if (best == 0U || priority > best_priority) {
            best = channel;
            best_priority = priority;
        }
    }
    return best;
}

std::uint32_t DmaPeripheral::beatCycles(const std::uint32_t channel) const {
    const std::uint32_t base = first_channel + (channel - 1U) * channel_stride;
    const std::uint32_t control = registerValue(base);
    const std::uint32_t remaining = registerValue(base + 0x04U) & 0xffffU;
    const std::uint32_t reload = reload_counts_[channel - 1U];
    const std::uint32_t transferred = reload > remaining ? reload - remaining : 0U;

    std::uint64_t peripheral_address = registerValue(base + 0x08U);
    std::uint64_t memory_address = registerValue(base + 0x0cU);
    const bool memory_to_peripheral = (control & channel_memory_to_peripheral) != 0U;
    const std::uint32_t peripheral_width = transferWidth((control >> 8U) & 0x3U);
    const std::uint32_t memory_width = transferWidth((control >> 10U) & 0x3U);
    if ((control & channel_peripheral_increment) != 0U) {
        peripheral_address += static_cast<std::uint64_t>(transferred) * peripheral_width;
    }
    if ((control & channel_memory_increment) != 0U) {
        memory_address += static_cast<std::uint64_t>(transferred) * memory_width;
    }
    const std::uint32_t source_width = memory_to_peripheral ? memory_width : peripheral_width;
    const std::uint32_t destination_width = memory_to_peripheral ? peripheral_width : memory_width;
    const auto source_address = static_cast<std::uint32_t>(
        memory_to_peripheral ? memory_address : peripheral_address
    );
    const auto destination_address = static_cast<std::uint32_t>(
        memory_to_peripheral ? peripheral_address : memory_address
    );

    const auto legCycles = [this](
        const std::uint32_t address, const std::uint32_t width, const mem::AccessType type
    ) -> std::uint64_t {
        if (memory_ == nullptr) return 1U;
        const auto cost = memory_->accessCost(
            address, accessSizeForWidth(width), type, mem::Master::dma
        );
        if (cost.bridge_cycles == 0U || timing_.pclk_hz == 0U) return cost.busCycles();
        const auto ratio = timing_.hclk_hz / timing_.pclk_hz + (timing_.hclk_hz % timing_.pclk_hz != 0U);
        const auto bridge = std::clamp<std::uint64_t>(ratio, 1U, UINT32_MAX);
        return 1U + cost.wait_states + bridge * cost.bridge_cycles;
    };
    std::uint64_t cycles = legCycles(source_address, source_width, mem::AccessType::data_read)
        + legCycles(destination_address, destination_width, mem::AccessType::data_write);
    if (source_width != destination_width) ++cycles;
    cycles += timing_.contention_cycles;
    // Explicit simulator override. Boards that already charge FLASH latency
    // through MemoryBus::accessCost should leave this at zero.
    cycles += timing_.flash_hold_cycles;
    return static_cast<std::uint32_t>(std::min<std::uint64_t>(
        cycles, std::numeric_limits<std::uint32_t>::max()
    ));
}

sim::SimTimeNs DmaPeripheral::durationForCycles(const std::uint32_t cycles) const noexcept {
    if (cycles == 0U || timing_.hclk_hz == 0U) return 0U;
    const auto numerator = static_cast<std::uint64_t>(cycles) * 1'000'000'000U;
    return numerator / timing_.hclk_hz + (numerator % timing_.hclk_hz != 0U);
}

void DmaPeripheral::scheduleNextBeat() {
    if (!clock_gate_enabled_ || !timingEnabled() || eventLoop() == nullptr || pending_requests_ == 0U) {
        if (pending_requests_ == 0U) cancelPendingBeats();
        return;
    }
    if (beat_event_.pending()) return;
    const std::uint32_t channel = selectPendingChannel();
    if (channel == 0U) {
        // Drop requests whose channel was disabled or reached zero before service.
        for (std::uint32_t index = 0U; index < channel_count_; ++index) {
            if ((pending_requests_ & (1U << index)) == 0U) continue;
            const std::uint32_t base = first_channel + index * channel_stride;
            if ((registerValue(base) & channel_enable) == 0U
                || (registerValue(base + 0x04U) & 0xffffU) == 0U) {
                pending_requests_ &= ~(1U << index);
                setup_pending_ &= static_cast<std::uint16_t>(~(1U << index));
            }
        }
        if (pending_requests_ == 0U) cancelPendingBeats();
        return;
    }
    std::uint64_t cycles = beatCycles(channel);
    const std::uint16_t bit = static_cast<std::uint16_t>(1U << (channel - 1U));
    if ((setup_pending_ & bit) != 0U) {
        cycles += static_cast<std::uint64_t>(timing_.setup_cycles) + timing_.burst_overhead_cycles;
    }
    const auto now = dmaTime();
    const auto duration = durationForCycles(static_cast<std::uint32_t>(
        std::min<std::uint64_t>(cycles, std::numeric_limits<std::uint32_t>::max())));
    if (duration > std::numeric_limits<sim::SimTimeNs>::max() - now) {
        return;
    }
    next_deadline_ = now + duration;
    static_cast<void>(beat_event_.scheduleAt(*next_deadline_, [this]() {
        next_deadline_.reset();
        serviceArbitratedBeat();
    }));
}

void DmaPeripheral::serviceArbitratedBeat() {
    if (!clock_gate_enabled_ || !timingEnabled() || eventLoop() == nullptr) return;
    const std::uint32_t channel = selectPendingChannel();
    if (channel == 0U) return;
    const std::uint16_t bit = static_cast<std::uint16_t>(1U << (channel - 1U));
    setup_pending_ &= static_cast<std::uint16_t>(~bit);
    pending_requests_ &= ~static_cast<std::uint32_t>(bit);
    last_arbitrated_channel_ = channel % channel_count_;
    runChannelRequest(channel);

    const std::uint32_t base = first_channel + (channel - 1U) * channel_stride;
    const std::uint32_t control = registerValue(base);
    if ((control & channel_memory_to_memory) != 0U
        && (control & channel_enable) != 0U
        && (registerValue(base + 0x04U) & 0xffffU) != 0U) {
        // Memory-to-memory mode generates its next request internally.
        pending_requests_ |= 1U << (channel - 1U);
    }
    scheduleNextBeat();
}

void DmaPeripheral::cancelPendingBeats() noexcept {
    beat_event_.cancel();
    next_deadline_.reset();
}

void DmaPeripheral::reschedulePendingBeats() {
    if (!timingEnabled() || eventLoop() == nullptr || pending_requests_ == 0U) {
        if (!timingEnabled()) cancelPendingBeats();
        return;
    }
    if (beat_event_.pending()) {
        beat_event_.cancel();
        next_deadline_.reset();
    }
    scheduleNextBeat();
}

void DmaPeripheral::runChannelRequest(const std::uint32_t channel) {
    const std::uint32_t base = first_channel + (channel - 1U) * channel_stride;
    const std::uint32_t control = registerValue(base);
    const std::uint32_t remaining = registerValue(base + 0x04U) & 0xffffU;
    const std::uint32_t reload_count = reload_counts_[channel - 1U];
    if (remaining == 0U || reload_count == 0U) return;

    const std::uint32_t transferred = reload_count - remaining;
    std::uint32_t peripheral_address = registerValue(base + 0x08U);
    std::uint32_t memory_address = registerValue(base + 0x0cU);
    const bool memory_to_peripheral = (control & channel_memory_to_peripheral) != 0U;
    const bool peripheral_increment = (control & channel_peripheral_increment) != 0U;
    const bool memory_increment = (control & channel_memory_increment) != 0U;
    const std::uint32_t peripheral_width = transferWidth((control >> 8U) & 0x3U);
    const std::uint32_t memory_width = transferWidth((control >> 10U) & 0x3U);
    if (peripheral_increment) peripheral_address += transferred * peripheral_width;
    if (memory_increment) memory_address += transferred * memory_width;

    const std::uint32_t source_address = memory_to_peripheral ? memory_address : peripheral_address;
    const std::uint32_t destination_address = memory_to_peripheral ? peripheral_address : memory_address;
    const std::uint32_t source_width = memory_to_peripheral ? memory_width : peripheral_width;
    const std::uint32_t destination_width = memory_to_peripheral ? peripheral_width : memory_width;
    auto read = readMemory(source_address, source_width);
    const bool success = read && writeMemory(destination_address, destination_width, read.value());
    const std::uint32_t next_remaining = success ? remaining - 1U : remaining;
    setRegister(base + 0x04U, next_remaining);

    const bool complete = success && next_remaining == 0U;
    const std::uint32_t completed_items = reload_count - next_remaining;
    const bool half = success && !complete && reload_count >= 2U
        && completed_items == (reload_count + 1U) / 2U;
    if (half) {
        setChannelFlag(channel, 2U); // HTIF
    }
    if (complete) {
        setChannelFlag(channel, 1U); // TCIF
        if ((control & channel_circular) != 0U) {
            setRegister(base + 0x04U, reload_count);
            channel_state_[channel - 1U] = ChannelState::armed;
            setup_pending_ |= static_cast<std::uint16_t>(1U << (channel - 1U));
        } else {
            setRegister(base, registerValue(base) & ~channel_enable);
            channel_state_[channel - 1U] = ChannelState::completed;
            setup_pending_ &= static_cast<std::uint16_t>(~(1U << (channel - 1U)));
        }
    } else if (!success) {
        setChannelFlag(channel, 3U); // TEIF
        setRegister(base, registerValue(base) & ~channel_enable);
        channel_state_[channel - 1U] = ChannelState::failed;
        setup_pending_ &= static_cast<std::uint16_t>(~(1U << (channel - 1U)));
    } else {
        channel_state_[channel - 1U] = ChannelState::active;
    }

    if (transfer_history_enabled_) {
        transfers_.push_back(DmaTransfer{
            dmaTime(), channel, 1U, memory_to_peripheral, success,
        });
    }
    if (traceEnabled() && tracePasses("dma_transfer")) {
        traceEvent("dma_transfer", {
            {"channel", std::to_string(channel)},
            {"items", "1"},
            {"direction", memory_to_peripheral ? "memory_to_peripheral" : "peripheral_to_memory"},
            {"success", success ? "true" : "false"},
        });
    }
    if (tracePasses("dma_beat")) {
        traceEvent("dma_beat", {
            {"channel", std::to_string(channel)},
            {"cycles", std::to_string(beatCycles(channel))},
            {"remaining", std::to_string(next_remaining)},
            {"half", half ? "true" : "false"},
            {"complete", complete ? "true" : "false"},
            {"success", success ? "true" : "false"},
        });
    }

    const bool interrupt_enabled = (half && (control & channel_htie) != 0U)
        || (complete && (control & channel_tcie) != 0U)
        || (!success && (control & channel_teie) != 0U);
    if (interrupt_enabled && interrupt_callback_) interrupt_callback_(channel);
    if (beat_callback_) beat_callback_(channel);
}

mem::MemoryResult<std::uint64_t> DmaPeripheral::readMemory(
    const std::uint32_t address,
    const std::uint32_t width
) {
    if (memory_ == nullptr) {
        return missingMemoryFault(name(), address, mem::AccessType::data_read);
    }
    if (width == 1U) {
        auto result = memory_->read8(address);
        return result ? mem::MemoryResult<std::uint64_t>{result.value()}
                      : mem::MemoryResult<std::uint64_t>{result.fault()};
    }
    if (width == 2U) {
        auto result = memory_->read16(address);
        return result ? mem::MemoryResult<std::uint64_t>{result.value()}
                      : mem::MemoryResult<std::uint64_t>{result.fault()};
    }
    auto result = memory_->read32(address);
    return result ? mem::MemoryResult<std::uint64_t>{result.value()}
                  : mem::MemoryResult<std::uint64_t>{result.fault()};
}

mem::MemoryResult<std::uint64_t> DmaPeripheral::writeMemory(
    const std::uint32_t address,
    const std::uint32_t width,
    const std::uint64_t value
) {
    if (memory_ == nullptr) {
        return missingMemoryFault(name(), address, mem::AccessType::data_write);
    }
    if (width == 1U) {
        return memory_->write8(address, static_cast<std::uint8_t>(value));
    }
    if (width == 2U) {
        return memory_->write16(address, static_cast<std::uint16_t>(value));
    }
    return memory_->write32(address, static_cast<std::uint32_t>(value));
}

void DmaPeripheral::refreshStoppedChannelStates() noexcept {
    const std::uint32_t status = registerValue(dma_isr);
    for (std::uint32_t channel = 0; channel < channel_count_; ++channel) {
        const std::uint32_t shift = channel * 4U;
        switch (channel_state_[channel]) {
        case ChannelState::completed:
            if ((status & (1U << (shift + 1U))) == 0U) {
                channel_state_[channel] = ChannelState::disabled;
            }
            break;
        case ChannelState::failed:
            if ((status & (1U << (shift + 3U))) == 0U) {
                channel_state_[channel] = ChannelState::disabled;
            }
            break;
        case ChannelState::disabled:
        case ChannelState::armed:
        case ChannelState::active:
            break;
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

void DmaPeripheral::setChannelFlag(
    const std::uint32_t channel,
    const std::uint32_t flag_bit
) {
    const std::uint32_t shift = (channel - 1U) * 4U;
    setRegister(dma_isr, registerValue(dma_isr) | (1U << shift) | (1U << (shift + flag_bit)));
    updateInterruptLevels();
}

void DmaPeripheral::updateInterruptLevels() {
    const std::uint32_t status = registerValue(dma_isr);
    for (std::uint32_t channel = 1U; channel <= channel_count_; ++channel) {
        const std::uint32_t shift = (channel - 1U) * 4U;
        const std::uint32_t control = registerValue(first_channel + (channel - 1U) * channel_stride);
        const bool asserted = ((status & (1U << (shift + 1U))) != 0U
                && (control & channel_tcie) != 0U)
            || ((status & (1U << (shift + 2U))) != 0U
                && (control & channel_htie) != 0U)
            || ((status & (1U << (shift + 3U))) != 0U
                && (control & channel_teie) != 0U);
        setInterruptLevel(channel - 1U, asserted);
    }
}

DmamuxPeripheral::DmamuxPeripheral(
    std::string name,
    const std::uint32_t channel_count,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x100, event_loop, trace),
    channel_count_(normalizedMuxChannels(channel_count)) {
    reset();
}

std::uint8_t DmamuxPeripheral::requestForChannel(const std::uint32_t channel) const noexcept {
    if (channel >= channel_count_) {
        return 0;
    }
    return static_cast<std::uint8_t>(registerValue(channel * 4U) & 0x7fU);
}

bool DmamuxPeripheral::signalRequest(const std::uint32_t channel) {
    if (channel >= channel_count_) return false;
    if (request_pending_[channel]) {
        const std::uint32_t bit = 1U << channel;
        overrun_flags_ |= bit;
        setRegister(0x80U, overrun_flags_);
        if (tracePasses("dmamux_overrun")) {
            traceEvent("dmamux_overrun", {
                {"channel", std::to_string(channel)},
                {"request", std::to_string(requestForChannel(channel))},
            });
        }
    } else {
        request_pending_[channel] = true;
    }
    return true;
}

void DmamuxPeripheral::acknowledgeRequest(const std::uint32_t channel) noexcept {
    if (channel < channel_count_) request_pending_[channel] = false;
}

bool DmamuxPeripheral::requestPending(const std::uint32_t channel) const noexcept {
    return channel < channel_count_ && request_pending_[channel];
}

bool DmamuxPeripheral::overrun(const std::uint32_t channel) const noexcept {
    return channel < channel_count_ && (overrun_flags_ & (1U << channel)) != 0U;
}

void DmamuxPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(write_mask);
    static_cast<void>(context);
    if (word_offset < channel_count_ * 4U) {
        const std::uint32_t channel = word_offset / 4U;
        if ((previous & 0x7fU) != (value & 0x7fU)) {
            ++routing_generation_;
            request_pending_[channel] = false;
        }
        traceEvent("dmamux_request", {
            {"channel", std::to_string(channel)},
            {"request", std::to_string(value & 0x7fU)},
        });
    } else if (word_offset == 0x80U) {
        // CSR is read-only; status is derived from signalRequest().
        setRegister(word_offset, previous);
    } else if (word_offset == 0x84U) {
        overrun_flags_ &= ~value;
        setRegister(0x80U, overrun_flags_);
        setRegister(0x84U, 0);
        if (value != 0U && tracePasses("dmamux_overrun_clear")) {
            traceEvent("dmamux_overrun_clear", {{"value", std::to_string(value)}});
        }
    }
}

void DmamuxPeripheral::onReset() {
    overrun_flags_ = 0U;
    request_pending_.fill(false);
    setRegister(0x80U, 0U);
}

} // namespace fil::stm32g4
