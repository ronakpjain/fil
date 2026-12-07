#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t sr = 0x08;
constexpr std::uint32_t dr = 0x0c;
constexpr std::uint32_t crcpr = 0x10;
constexpr std::uint32_t rxcrcr = 0x14;
constexpr std::uint32_t txcrcr = 0x18;

constexpr std::uint32_t rxne = 1U << 0U;
constexpr std::uint32_t txe = 1U << 1U;
constexpr std::uint32_t udr = 1U << 3U;
constexpr std::uint32_t crcerr = 1U << 4U;
constexpr std::uint32_t modf = 1U << 5U;
constexpr std::uint32_t ovr = 1U << 6U;
constexpr std::uint32_t bsy = 1U << 7U;

constexpr std::uint32_t cpha = 1U << 0U;
constexpr std::uint32_t cpol = 1U << 1U;
constexpr std::uint32_t mstr = 1U << 2U;
constexpr std::uint32_t spe = 1U << 6U;
constexpr std::uint32_t lsb_first = 1U << 7U;
constexpr std::uint32_t ssi = 1U << 8U;
constexpr std::uint32_t ssm = 1U << 9U;
[[maybe_unused]] constexpr std::uint32_t crcl = 1U << 11U; // 8/16-bit CRC select
constexpr std::uint32_t crcnext = 1U << 12U;
constexpr std::uint32_t crcen = 1U << 13U;
constexpr std::uint32_t ssoe = 1U << 2U;
constexpr std::uint32_t err_irq = 1U << 5U;
constexpr std::uint32_t rxneie = 1U << 6U;
constexpr std::uint32_t txeie = 1U << 7U;
constexpr std::uint32_t rx_dma = 1U << 0U;
constexpr std::uint32_t tx_dma = 1U << 1U;

// RM0440 §42.9.2: CR2.DS[3:0] encodes frame length - 1 (4..16 bits).
constexpr std::uint32_t ds_shift = 8U;
constexpr std::uint32_t ds_mask = 0x0fU << ds_shift;
constexpr std::uint32_t cr2_reset = 0x00000700U; // DS=0111: 8-bit frames

// Internal latch stored in the unused high bits of the DR register image:
// RM0440 §42.5.10 clears OVR only after a DR read followed by an SR read.
// DR holds at most 16 data bits, so bit 31 is free for model bookkeeping.
constexpr std::uint32_t ovr_ack_armed = 1U << 31U;

std::uint32_t frameBitCount(const std::uint32_t ds) noexcept {
    // DS values 0..2 are reserved; hardware's smallest frame is 4 bits.
    return ds < 3U ? 4U : (ds + 1U);
}

std::uint32_t frameByteCount(const std::uint32_t ds) noexcept {
    return (frameBitCount(ds) + 7U) / 8U;
}

} // namespace

SpiPeripheral::SpiPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x24, event_loop, trace),
    transfer_event_(event_loop) {
    setResetValue(crcpr, 0x00000007U);
    setResetValue(cr2, cr2_reset);
    setResetValue(sr, txe);
    reset();
}

mem::MemoryResult<std::uint64_t> SpiPeripheral::read(
    const std::uint32_t offset,
    const mem::AccessSize size,
    const mem::AccessContext& context
) {
    if (offset != dr || mem::byteCount(size) > 4U) {
        return RegisterPeripheral::read(offset, size, context);
    }
    const std::uint32_t width = mem::byteCount(size);
    std::uint64_t value = 0;
    for (std::uint32_t index = 0; index < width && !receive_bytes_.empty(); ++index) {
        value |= static_cast<std::uint64_t>(receive_bytes_.front()) << (index * 8U);
        receive_bytes_.pop_front();
    }
    // RM0440 §42.5.10: a DR read only arms the OVR-clear sequence; the
    // following SR read performs the clear. Latch the read in the DR image.
    const bool overrun_pending = (registerValue(sr) & ovr) != 0U;
    setRegister(dr, static_cast<std::uint32_t>(value)
        | (overrun_pending ? ovr_ack_armed : 0U));
    updateStatus();
    signalRequests();
    return value;
}

void SpiPeripheral::setTransferCallback(TransferCallback callback) {
    transfer_callback_ = std::move(callback);
}

void SpiPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
    signalRequests();
}

void SpiPeripheral::setDmaRequestCallback(DmaRequestCallback callback) {
    dma_request_callback_ = std::move(callback);
    signalRequests();
}

void SpiPeripheral::setNssCallback(NssCallback callback) {
    nss_callback_ = std::move(callback);
    if (nss_callback_) nss_callback_(nssAsserted());
}

void SpiPeripheral::setInputClockHz(const std::uint64_t frequency_hz) noexcept {
    if (frequency_hz == 0U) {
        setClockEnabled(false);
        return;
    }
    const bool was_gated = !clock_enabled_;
    input_clock_hz_ = frequency_hz;
    if (was_gated) setClockEnabled(true);
    updateStatus();
    signalRequests();
}

void SpiPeripheral::setClockEnabled(const bool enabled) {
    if (clock_enabled_ == enabled) return;
    clock_enabled_ = enabled;
    const sim::SimTimeNs now = currentTime();
    if (enabled) resumeFrameClock(now);
    else pauseFrameClock(now);
    updateStatus();
    signalRequests();
}

void SpiPeripheral::pauseFrameClock(const sim::SimTimeNs now) {
    if (!transfer_event_.pending()) return;
    edge_remaining_ns_ = edge_deadline_ns_ > now ? edge_deadline_ns_ - now : 0U;
    pause_start_ns_ = now;
    edge_paused_ = true;
    transfer_event_.cancel();
}

void SpiPeripheral::resumeFrameClock(const sim::SimTimeNs now) {
    const sim::SimTimeNs delta = edge_paused_ ? now - pause_start_ns_ : 0U;
    if (edge_paused_) {
        frame_start_ns_ += delta;
        edge_paused_ = false;
        scheduleEdge(now + edge_remaining_ns_);
    }
    if (!shift_active_ && !tx_frames_.empty()) startNextFrame(now);
}

bool SpiPeripheral::timingEnabled() const noexcept {
    if (timing_override_.has_value()) return *timing_override_;
    return (registerValue(cr1) & spe) != 0U;
}

std::uint32_t SpiPeripheral::sckDivider() const noexcept {
    return 2U << ((registerValue(cr1) >> 3U) & 0x7U);
}

sim::SimTimeNs SpiPeripheral::sckPeriodNs() const noexcept {
    const std::uint32_t divider = sckDivider();
    if (divider == 0U || input_clock_hz_ == 0U) return 0U;
    const std::uint64_t numerator = static_cast<std::uint64_t>(1'000'000'000U) * divider;
    return (numerator + input_clock_hz_ - 1U) / input_clock_hz_;
}

void SpiPeripheral::setNss(const bool high) {
    external_nss_high_ = high;
    if (!high && (registerValue(cr1) & mstr) == 0U) {
        startNextFrame(currentTime());
    }
    if (!high && (registerValue(cr1) & mstr) != 0U &&
        (registerValue(cr1) & ssm) == 0U && (registerValue(cr2) & ssoe) == 0U) {
        setRegister(sr, registerValue(sr) | modf);
    }
    updateNss(nssAsserted());
    updateStatus();
    signalRequests();
}

bool SpiPeripheral::nssAsserted() const noexcept {
    const std::uint32_t control = registerValue(cr1);
    if ((control & ssm) != 0U) return (control & ssi) == 0U;
    if ((control & mstr) != 0U) return shift_active_ && (registerValue(cr2) & ssoe) != 0U;
    return !external_nss_high_;
}

bool SpiPeripheral::slaveSelected() const noexcept {
    const std::uint32_t control = registerValue(cr1);
    if ((control & ssm) != 0U) return (control & ssi) == 0U;
    return !external_nss_high_;
}

std::uint8_t SpiPeripheral::crcUpdate(const std::uint8_t crc, const std::uint8_t byte) const noexcept {
    std::uint8_t value = static_cast<std::uint8_t>(registerValue(crcpr) & 0xffU);
    if (value == 0U) value = 0x07U;
    std::uint8_t result = crc;
    for (int bit = 7; bit >= 0; --bit) {
        const bool incoming = ((byte >> bit) & 1U) != 0U;
        const bool top = ((result >> 7) & 1U) != 0U;
        result = static_cast<std::uint8_t>(result << 1U);
        if (incoming != top) result ^= value;
    }
    return result;
}

std::uint32_t SpiPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == sr) {
        // RM0440 §42.5.10: OVR is cleared by a DR read followed by an SR read.
        const bool armed = (registerValue(dr) & ovr_ack_armed) != 0U;
        if (armed && (registerValue(sr) & ovr) != 0U) {
            setRegister(sr, registerValue(sr) & ~ovr);
            setRegister(dr, registerValue(dr) & ~ovr_ack_armed);
        }
    }
    updateStatus();
    return registerValue(word_offset);
}

void SpiPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == dr) {
        if (timingEnabled() && eventLoop() != nullptr) {
            enqueueTimedWord(value, write_mask);
        } else {
            transferWord(value, write_mask);
        }
    } else if (word_offset == sr) {
        std::uint32_t status = previous;
        if ((value & crcerr) == 0U) status &= ~crcerr;
        if ((value & ovr) == 0U) status &= ~ovr;
        if ((value & modf) == 0U) status &= ~modf;
        setRegister(sr, status);
        updateStatus();
        signalRequests();
    } else if (word_offset == cr1) {
        if ((value & spe) == 0U) cancelFrame();
        updateNss(nssAsserted());
        updateStatus();
        signalRequests();
        if (!shift_active_ && !tx_frames_.empty()) startNextFrame(currentTime());
    } else if (word_offset == cr2) {
        updateNss(nssAsserted());
        updateStatus();
        signalRequests();
        if (!shift_active_ && !tx_frames_.empty()) startNextFrame(currentTime());
    } else if (word_offset == rxcrcr || word_offset == txcrcr) {
        setRegister(word_offset, previous);
    }
}

void SpiPeripheral::onReset() {
    cancelFrame();
    receive_bytes_.clear();
    tx_frames_.clear();
    shift_tx_.clear();
    shift_rx_.clear();
    shift_response_.clear();
    tx_crc_ = 0U;
    rx_crc_ = 0U;
    external_nss_high_ = true;
    sck_level_ = false;
    edge_paused_ = false;
    edge_remaining_ns_ = 0U;
    pause_start_ns_ = 0U;
    setRegister(rxcrcr, 0U);
    setRegister(txcrcr, 0U);
    setRegister(dr, 0U);
    setRegister(sr, txe);
    updateNss(false);
}

void SpiPeripheral::transferWord(const std::uint32_t value, const std::uint32_t write_mask) {
    const std::uint32_t ds = (registerValue(cr2) & ds_mask) >> ds_shift;
    const std::uint32_t byte_count = frameByteCount(ds);
    const std::uint32_t bits = frameBitCount(ds);
    std::vector<std::uint8_t> transmitted(byte_count, 0);
    for (std::uint32_t index = 0; index < byte_count; ++index) {
        const std::uint32_t bit_offset = index * 8U;
        const std::uint32_t lane_mask = 0xffU << bit_offset;
        std::uint32_t lane = (write_mask & lane_mask) != 0U
            ? (value >> bit_offset) & 0xffU
            : 0U;
        // RM0440 §42.9.2: DS frames are 4..16 bits; unused high bits are zero.
        if (bit_offset >= bits) lane = 0U;
        else if (bit_offset + 8U > bits) lane &= (1U << (bits - bit_offset)) - 1U;
        transmitted[index] = static_cast<std::uint8_t>(lane);
    }

    setRegister(sr, (registerValue(sr) | bsy) & ~txe);
    std::vector<std::uint8_t> received;
    if (transfer_callback_) {
        received = transfer_callback_(transmitted, currentTime());
    } else if (echo_) {
        received = transmitted;
    }
    // Normalize the response to the transferred width, padding missing bytes.
    while (received.size() < byte_count) {
        received.push_back(0);
    }
    if (received.size() > byte_count) {
        received.erase(received.begin() + static_cast<std::ptrdiff_t>(byte_count), received.end());
    }
    if (receive_bytes_.size() + received.size() > fifo_depth_) {
        setRegister(sr, registerValue(sr) | ovr);
        setRegister(dr, registerValue(dr) & ~ovr_ack_armed);
        const std::size_t room = receive_bytes_.size() < fifo_depth_
            ? fifo_depth_ - receive_bytes_.size()
            : 0U;
        received.resize(room);
    }
    for (const std::uint8_t byte : received) {
        receive_bytes_.push_back(byte);
    }

    if (retain_transfer_log_) transfers_.push_back(SpiTransfer{currentTime(), transmitted, received});
    traceEvent("spi_transfer", {
        {"tx", sim::TraceRecorder::hexBytes(transmitted)},
        {"rx", sim::TraceRecorder::hexBytes(received)},
    });
    setRegister(sr, (registerValue(sr) & ~bsy) | txe);
    updateStatus();
    signalRequests();
}

void SpiPeripheral::enqueueTimedWord(const std::uint32_t value, const std::uint32_t write_mask) {
    if (tx_frames_.size() >= fifo_depth_) {
        setRegister(sr, registerValue(sr) | udr);
        updateStatus();
        signalRequests();
        return;
    }
    const std::uint32_t ds = (registerValue(cr2) & ds_mask) >> ds_shift;
    const std::uint32_t byte_count = frameByteCount(ds);
    const std::uint32_t bits = frameBitCount(ds);
    QueuedFrame frame;
    frame.bytes.resize(byte_count);
    for (std::uint32_t index = 0; index < byte_count; ++index) {
        const std::uint32_t bit_offset = index * 8U;
        const std::uint32_t lane_mask = 0xffU << bit_offset;
        std::uint32_t lane = (write_mask & lane_mask) != 0U
            ? (value >> bit_offset) & 0xffU
            : 0U;
        if (bit_offset >= bits) lane = 0U;
        else if (bit_offset + 8U > bits) lane &= (1U << (bits - bit_offset)) - 1U;
        frame.bytes[index] = static_cast<std::uint8_t>(lane);
    }
    tx_frames_.push_back(std::move(frame));
    updateStatus();
    signalRequests();
    if (!shift_active_) startNextFrame(currentTime());
}

void SpiPeripheral::startNextFrame(const sim::SimTimeNs now) {
    if (!clock_enabled_ || shift_active_ || tx_frames_.empty()) return;
    if ((registerValue(cr1) & mstr) == 0U && !slaveSelected()) return;

    shift_tx_ = std::move(tx_frames_.front().bytes);
    tx_frames_.pop_front();
    shift_rx_.assign(shift_tx_.size(), 0U);
    shift_response_.clear();
    if (transfer_callback_) {
        shift_response_ = transfer_callback_(shift_tx_, now);
    } else if (echo_) {
        shift_response_ = shift_tx_;
    }
    while (shift_response_.size() < shift_tx_.size()) shift_response_.push_back(0U);
    if (shift_response_.size() > shift_tx_.size()) {
        shift_response_.erase(
            shift_response_.begin() + static_cast<std::ptrdiff_t>(shift_tx_.size()),
            shift_response_.end()
        );
    }

    shift_active_ = true;
    shift_edge_ = 0U;
    sample_bit_ = 0U;
    frame_start_ns_ = now;
    sck_level_ = (registerValue(cr1) & cpol) != 0U;
    updateNss(nssAsserted());
    updateStatus();
    signalRequests();
    const sim::SimTimeNs period = sckPeriodNs();
    const sim::SimTimeNs half = period > 1U ? period / 2U : 1U;
    scheduleEdge(now + half);
}

void SpiPeripheral::scheduleEdge(const std::uint64_t at_ns) {
    edge_deadline_ns_ = at_ns;
    if (!clock_enabled_ || eventLoop() == nullptr) {
        const sim::SimTimeNs now = currentTime();
        edge_remaining_ns_ = at_ns > now ? at_ns - now : 0U;
        if (!edge_paused_) pause_start_ns_ = now;
        edge_paused_ = true;
        transfer_event_.cancel();
        return;
    }
    static_cast<void>(transfer_event_.scheduleAt(at_ns, [this]() {
        transfer_event_.retireInvocation();
        edgeEvent(currentTime());
    }));
}

void SpiPeripheral::edgeEvent(const sim::SimTimeNs now) {
    if (!shift_active_) return;
    sck_level_ = !sck_level_;
    const std::uint32_t control = registerValue(cr1);
    const bool leading = (shift_edge_ % 2U) == 0U;
    const bool sample = ((control & cpha) != 0U) ? !leading : leading;
    const std::uint32_t ds = (registerValue(cr2) & ds_mask) >> ds_shift;
    const std::uint32_t total_bits = frameBitCount(ds);
    if (sample && sample_bit_ < total_bits) {
        const std::uint32_t byte_index = sample_bit_ / 8U;
        const std::uint32_t bit_index = sample_bit_ % 8U;
        const bool lsb = (control & lsb_first) != 0U;
        const std::uint8_t incoming = byte_index < shift_response_.size()
            ? shift_response_[byte_index]
            : 0U;
        const std::uint32_t source_bit = lsb ? bit_index : (7U - bit_index);
        if (((incoming >> source_bit) & 1U) != 0U) {
            shift_rx_[byte_index] |= static_cast<std::uint8_t>(1U << source_bit);
        }
        ++sample_bit_;
    }
    ++shift_edge_;
    if (shift_edge_ >= total_bits * 2U) {
        completeFrame(now);
        return;
    }
    const sim::SimTimeNs period = sckPeriodNs();
    if (period == 0U) {
        completeFrame(now);
        return;
    }
    scheduleEdge(frame_start_ns_ + ((static_cast<std::uint64_t>(shift_edge_) + 1U) * period) / 2U);
}

void SpiPeripheral::completeFrame(const sim::SimTimeNs now) {
    if (!shift_active_) return;
    shift_active_ = false;
    updateNss(nssAsserted());

    std::vector<std::uint8_t> received = shift_response_;
    while (received.size() < shift_tx_.size()) received.push_back(0U);
    if (received.size() > shift_tx_.size()) {
        received.erase(
            received.begin() + static_cast<std::ptrdiff_t>(shift_tx_.size()),
            received.end()
        );
    }
    if (receive_bytes_.size() + received.size() > fifo_depth_) {
        setRegister(sr, registerValue(sr) | ovr);
        setRegister(dr, registerValue(dr) & ~ovr_ack_armed);
        const std::size_t room = receive_bytes_.size() < fifo_depth_
            ? fifo_depth_ - receive_bytes_.size()
            : 0U;
        received.resize(room);
    }

    std::uint8_t tx_crc = static_cast<std::uint8_t>(tx_crc_);
    for (const std::uint8_t byte : shift_tx_) tx_crc = crcUpdate(tx_crc, byte);
    tx_crc_ = tx_crc;
    std::uint8_t rx_crc = static_cast<std::uint8_t>(rx_crc_);
    for (const std::uint8_t byte : received) rx_crc = crcUpdate(rx_crc, byte);
    rx_crc_ = rx_crc;
    setRegister(txcrcr, tx_crc_);
    setRegister(rxcrcr, rx_crc_);
    if ((registerValue(cr1) & crcen) != 0U && (registerValue(cr1) & crcnext) != 0U) {
        const std::uint8_t expected = tx_crc;
        if (!received.empty() && received.back() == expected) {
            setRegister(sr, registerValue(sr) & ~crcerr);
        } else {
            setRegister(sr, registerValue(sr) | crcerr);
        }
    }

    for (const std::uint8_t byte : received) receive_bytes_.push_back(byte);
    if (retain_transfer_log_) transfers_.push_back(SpiTransfer{now, shift_tx_, received});
    traceEvent("spi_transfer", {
        {"tx", sim::TraceRecorder::hexBytes(shift_tx_)},
        {"rx", sim::TraceRecorder::hexBytes(received)},
    });

    shift_tx_.clear();
    shift_rx_.clear();
    shift_response_.clear();
    updateStatus();
    signalRequests();
    startNextFrame(now);
}

void SpiPeripheral::cancelFrame() noexcept {
    transfer_event_.cancel();
    edge_paused_ = false;
    edge_remaining_ns_ = 0U;
    shift_active_ = false;
    shift_tx_.clear();
    shift_rx_.clear();
    shift_response_.clear();
    updateNss(false);
}

void SpiPeripheral::updateStatus() {
    std::uint32_t status = registerValue(sr);
    const bool timed = timingEnabled();
    if (!timed || tx_frames_.size() < fifo_depth_) {
        status |= txe;
    } else {
        status &= ~txe;
    }
    if (receive_bytes_.empty()) {
        status &= ~rxne;
    } else {
        status |= rxne;
    }
    status = shift_active_ ? (status | bsy) : (status & ~bsy);
    setRegister(sr, status);
}

void SpiPeripheral::signalRequests() {
    updateStatus();
    const std::uint32_t control = registerValue(cr2);
    const std::uint32_t status = registerValue(sr);
    const bool pending = (((control & rxneie) != 0U) && ((status & rxne) != 0U))
        || (((control & txeie) != 0U) && ((status & txe) != 0U))
        || (((control & err_irq) != 0U) && ((status & (udr | crcerr | modf | ovr)) != 0U));
    setInterruptLevel(0, pending);
    if (interrupt_callback_ && pending) {
        interrupt_callback_();
    }
    if (dma_request_callback_ && !dma_suppress_) {
        if ((control & rx_dma) != 0U && (status & rxne) != 0U) {
            dma_request_callback_(false);
        }
        if ((control & tx_dma) != 0U && (status & txe) != 0U) {
            dma_request_callback_(true);
        }
    }
}

void SpiPeripheral::updateNss(const bool asserted) {
    if (asserted == nss_asserted_) return;
    nss_asserted_ = asserted;
    if (nss_callback_) nss_callback_(asserted);
    traceEvent(asserted ? "spi_nss_assert" : "spi_nss_release");
}

} // namespace fil::stm32g4
