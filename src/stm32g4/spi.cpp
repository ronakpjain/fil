#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace fil::stm32g4 {
namespace {

enum Reg : std::uint32_t {
    cr1 = 0x00U, cr2 = 0x04U, sr = 0x08U, dr = 0x0cU,
    crcpr = 0x10U, rxcrcr = 0x14U, txcrcr = 0x18U,
};

enum SrBit : std::uint32_t {
    rxne = 1U << 0U, txe = 1U << 1U, udr = 1U << 3U, crcerr = 1U << 4U,
    modf = 1U << 5U, ovr = 1U << 6U, bsy = 1U << 7U,
};

enum Cr1Bit : std::uint32_t {
    cpha = 1U << 0U, cpol = 1U << 1U, mstr = 1U << 2U, spe = 1U << 6U,
    lsb_first = 1U << 7U, ssi = 1U << 8U, ssm = 1U << 9U,
    crcnext = 1U << 12U, crcen = 1U << 13U,
};

enum Cr2Bit : std::uint32_t {
    rx_dma = 1U << 0U, tx_dma = 1U << 1U, ssoe = 1U << 2U,
    err_irq = 1U << 5U, rxneie = 1U << 6U, txeie = 1U << 7U,
    ds_shift = 8U, ds_mask = 0x0fU << ds_shift, cr2_reset = 0x00000700U,
};

// Bookkeeping latch in unused DR bit 31 for the RM0440 §42.5.10 DR->SR OVR clear.
constexpr std::uint32_t ovr_ack_armed = 1U << 31U;

std::uint32_t frameBitCount(const std::uint32_t ds) noexcept { return ds < 3U ? 4U : (ds + 1U); }

std::vector<std::uint8_t> encodeFrameBytes(
    const std::uint32_t cr2_val, const std::uint32_t value, const std::uint32_t write_mask
) {
    const std::uint32_t bits = frameBitCount((cr2_val & ds_mask) >> ds_shift);
    const std::uint32_t count = (bits + 7U) / 8U;
    std::vector<std::uint8_t> bytes(count, 0U);
    for (std::uint32_t i = 0U; i < count; ++i) {
        const std::uint32_t off = i * 8U;
        std::uint32_t lane = (write_mask & (0xffU << off)) != 0U ? ((value >> off) & 0xffU) : 0U;
        if (off >= bits) lane = 0U;
        else if (off + 8U > bits) lane &= (1U << (bits - off)) - 1U;
        bytes[i] = static_cast<std::uint8_t>(lane);
    }
    return bytes;
}

std::vector<std::uint8_t> fetchResponse(
    const SpiPeripheral::TransferCallback& cb, const bool echo,
    const std::vector<std::uint8_t>& tx, const sim::SimTimeNs now
) {
    std::vector<std::uint8_t> rx;
    if (cb) rx = cb(tx, now);
    else if (echo) rx = tx;
    rx.resize(tx.size(), 0U);
    return rx;
}

bool clampRxFifo(
    std::vector<std::uint8_t>& rx, const std::size_t current_size, const std::uint32_t depth
) {
    if (current_size + rx.size() <= depth) return false;
    rx.resize(current_size < depth ? depth - current_size : 0U);
    return true;
}

std::uint8_t accumulateCrc(
    std::uint8_t poly, std::uint8_t crc, const std::span<const std::uint8_t> bytes
) noexcept {
    if (poly == 0U) poly = 0x07U;
    for (const std::uint8_t byte : bytes) {
        for (std::uint32_t bit = 8U; bit-- > 0U;) {
            const bool incoming = ((byte >> bit) & 1U) != 0U;
            const bool top = ((crc >> 7U) & 1U) != 0U;
            crc = static_cast<std::uint8_t>(crc << 1U);
            if (incoming != top) crc ^= poly;
        }
    }
    return crc;
}

} // namespace

SpiPeripheral::SpiPeripheral(
    std::string name, sim::EventLoop* const event_loop, sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x24, event_loop, trace),
    transfer_event_(event_loop) {
    setResetValue(crcpr, 0x00000007U);
    setResetValue(cr2, cr2_reset);
    setResetValue(sr, txe);
    reset();
}

mem::MemoryResult<std::uint64_t> SpiPeripheral::read(
    const std::uint32_t offset, const mem::AccessSize size, const mem::AccessContext& context
) {
    if (offset != dr || mem::byteCount(size) > 4U) {
        return RegisterPeripheral::read(offset, size, context);
    }
    const std::uint32_t width = mem::byteCount(size);
    std::uint64_t value = 0U;
    for (std::uint32_t i = 0U; i < width && !receive_bytes_.empty(); ++i) {
        value |= static_cast<std::uint64_t>(receive_bytes_.front()) << (i * 8U);
        receive_bytes_.pop_front();
    }
    const bool ovr_pending = (registerValue(sr) & ovr) != 0U;
    setRegister(dr, static_cast<std::uint32_t>(value) | (ovr_pending ? ovr_ack_armed : 0U));
    signalRequests();
    return value;
}

void SpiPeripheral::setTransferCallback(TransferCallback cb) { transfer_callback_ = std::move(cb); }
void SpiPeripheral::setInterruptCallback(InterruptCallback cb) {
    interrupt_callback_ = std::move(cb);
    signalRequests();
}
void SpiPeripheral::setDmaRequestCallback(DmaRequestCallback cb) {
    dma_request_callback_ = std::move(cb);
    signalRequests();
}
void SpiPeripheral::setNssCallback(NssCallback cb) {
    nss_callback_ = std::move(cb);
    if (nss_callback_) nss_callback_(nssAsserted());
}

void SpiPeripheral::setInputClockHz(const std::uint64_t frequency_hz) noexcept {
    if (frequency_hz == 0U) { setClockEnabled(false); return; }
    const bool was_gated = !clock_enabled_;
    input_clock_hz_ = frequency_hz;
    if (was_gated) setClockEnabled(true);
    signalRequests();
}

void SpiPeripheral::setClockEnabled(const bool enabled) {
    if (clock_enabled_ == enabled) return;
    clock_enabled_ = enabled;
    const sim::SimTimeNs now = currentTime();
    if (enabled) {
        if (edge_paused_) {
            frame_start_ns_ += now - pause_start_ns_;
            edge_paused_ = false;
            scheduleEdge(now + edge_remaining_ns_);
        }
        if (!shift_active_ && !tx_frames_.empty()) startNextFrame(now);
    } else if (transfer_event_.pending()) {
        edge_remaining_ns_ = edge_deadline_ns_ > now ? edge_deadline_ns_ - now : 0U;
        pause_start_ns_ = now;
        edge_paused_ = true;
        transfer_event_.cancel();
    }
    signalRequests();
}

bool SpiPeripheral::timingEnabled() const noexcept {
    return timing_override_.has_value() ? *timing_override_ : (registerValue(cr1) & spe) != 0U;
}

std::uint32_t SpiPeripheral::sckDivider() const noexcept {
    return 2U << ((registerValue(cr1) >> 3U) & 0x7U);
}

sim::SimTimeNs SpiPeripheral::sckPeriodNs() const noexcept {
    const std::uint32_t div = sckDivider();
    if (div == 0U || input_clock_hz_ == 0U) return 0U;
    return (static_cast<std::uint64_t>(1'000'000'000U) * div + input_clock_hz_ - 1U)
        / input_clock_hz_;
}

void SpiPeripheral::setNss(const bool high) {
    external_nss_high_ = high;
    const std::uint32_t c1 = registerValue(cr1);
    if (!high && (c1 & mstr) == 0U) startNextFrame(currentTime());
    if (!high && (c1 & mstr) != 0U && (c1 & ssm) == 0U && (registerValue(cr2) & ssoe) == 0U) {
        setRegister(sr, registerValue(sr) | modf);
    }
    updateNss(nssAsserted());
    signalRequests();
}

bool SpiPeripheral::nssAsserted() const noexcept {
    const std::uint32_t c1 = registerValue(cr1);
    if ((c1 & ssm) != 0U) return (c1 & ssi) == 0U;
    if ((c1 & mstr) != 0U) return shift_active_ && (registerValue(cr2) & ssoe) != 0U;
    return !external_nss_high_;
}

std::uint32_t SpiPeripheral::loadRegister(
    const std::uint32_t word_offset, const mem::AccessContext&
) {
    if (word_offset == sr && (registerValue(dr) & ovr_ack_armed) != 0U
        && (registerValue(sr) & ovr) != 0U) {
        setRegister(sr, registerValue(sr) & ~ovr);
        setRegister(dr, registerValue(dr) & ~ovr_ack_armed);
    }
    updateStatus();
    return registerValue(word_offset);
}

void SpiPeripheral::storeRegister(
    const std::uint32_t word_offset, const std::uint32_t previous,
    const std::uint32_t value, const std::uint32_t write_mask, const mem::AccessContext&
) {
    switch (word_offset) {
    case dr:
        if (timingEnabled() && eventLoop() != nullptr) {
            if (tx_frames_.size() >= fifo_depth_) {
                setRegister(sr, registerValue(sr) | udr);
                signalRequests();
                return;
            }
            tx_frames_.push_back(QueuedFrame{encodeFrameBytes(registerValue(cr2), value, write_mask)});
            signalRequests();
            if (!shift_active_) startNextFrame(currentTime());
        } else {
            transferWord(value, write_mask);
        }
        break;
    case sr: {
        constexpr std::uint32_t clear_on_zero = crcerr | ovr | modf;
        setRegister(sr, previous & (~clear_on_zero | (value & clear_on_zero)));
        signalRequests();
        break;
    }
    case cr1:
        if ((value & spe) == 0U) cancelFrame();
        [[fallthrough]];
    case cr2:
        updateNss(nssAsserted());
        signalRequests();
        if (!shift_active_ && !tx_frames_.empty()) startNextFrame(currentTime());
        break;
    case rxcrcr:
    case txcrcr:
        setRegister(word_offset, previous);
        break;
    default:
        break;
    }
}

void SpiPeripheral::onReset() {
    cancelFrame();
    receive_bytes_.clear();
    tx_frames_.clear();
    tx_crc_ = rx_crc_ = 0U;
    external_nss_high_ = true;
    sck_level_ = false;
    pause_start_ns_ = 0U;
    setRegister(rxcrcr, 0U);
    setRegister(txcrcr, 0U);
    setRegister(dr, 0U);
    setRegister(sr, txe);
}

void SpiPeripheral::transferWord(const std::uint32_t value, const std::uint32_t write_mask) {
    const auto tx = encodeFrameBytes(registerValue(cr2), value, write_mask);
    const sim::SimTimeNs now = currentTime();
    setRegister(sr, (registerValue(sr) | bsy) & ~txe);
    auto rx = fetchResponse(transfer_callback_, echo_, tx, now);
    if (clampRxFifo(rx, receive_bytes_.size(), fifo_depth_)) {
        setRegister(sr, registerValue(sr) | ovr);
        setRegister(dr, registerValue(dr) & ~ovr_ack_armed);
    }
    for (const std::uint8_t b : rx) receive_bytes_.push_back(b);
    if (retain_transfer_log_) transfers_.push_back(SpiTransfer{now, tx, rx});
    traceEvent("spi_transfer", {
        {"tx", sim::TraceRecorder::hexBytes(tx)}, {"rx", sim::TraceRecorder::hexBytes(rx)},
    });
    setRegister(sr, (registerValue(sr) & ~bsy) | txe);
    signalRequests();
}

void SpiPeripheral::startNextFrame(const sim::SimTimeNs now) {
    if (!clock_enabled_ || shift_active_ || tx_frames_.empty()) return;
    const std::uint32_t c1 = registerValue(cr1);
    const bool selected = (c1 & ssm) != 0U ? (c1 & ssi) == 0U : !external_nss_high_;
    if ((c1 & mstr) == 0U && !selected) return;

    shift_tx_ = std::move(tx_frames_.front().bytes);
    tx_frames_.pop_front();
    shift_rx_.assign(shift_tx_.size(), 0U);
    shift_response_ = fetchResponse(transfer_callback_, echo_, shift_tx_, now);

    shift_active_ = true;
    shift_edge_ = sample_bit_ = 0U;
    frame_start_ns_ = now;
    sck_level_ = (c1 & cpol) != 0U;
    updateNss(nssAsserted());
    signalRequests();
    const sim::SimTimeNs period = sckPeriodNs();
    scheduleEdge(now + (period > 1U ? period / 2U : 1U));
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
    const std::uint32_t c1 = registerValue(cr1);
    const bool leading = (shift_edge_ % 2U) == 0U;
    const bool sample = (c1 & cpha) != 0U ? !leading : leading;
    const std::uint32_t total_bits = frameBitCount((registerValue(cr2) & ds_mask) >> ds_shift);
    if (sample && sample_bit_ < total_bits) {
        const std::uint32_t byte_i = sample_bit_ / 8U;
        const std::uint32_t bit_i = sample_bit_ % 8U;
        const std::uint8_t in = byte_i < shift_response_.size() ? shift_response_[byte_i] : 0U;
        const std::uint32_t src_bit = (c1 & lsb_first) != 0U ? bit_i : (7U - bit_i);
        if (((in >> src_bit) & 1U) != 0U) {
            shift_rx_[byte_i] |= static_cast<std::uint8_t>(1U << src_bit);
        }
        ++sample_bit_;
    }
    ++shift_edge_;
    const sim::SimTimeNs period = sckPeriodNs();
    if (shift_edge_ >= total_bits * 2U || period == 0U) { completeFrame(now); return; }
    scheduleEdge(frame_start_ns_ + ((static_cast<std::uint64_t>(shift_edge_) + 1U) * period) / 2U);
}

void SpiPeripheral::completeFrame(const sim::SimTimeNs now) {
    if (!shift_active_) return;
    shift_active_ = false;
    updateNss(nssAsserted());

    std::vector<std::uint8_t> rx = shift_response_;
    rx.resize(shift_tx_.size(), 0U);
    if (clampRxFifo(rx, receive_bytes_.size(), fifo_depth_)) {
        setRegister(sr, registerValue(sr) | ovr);
        setRegister(dr, registerValue(dr) & ~ovr_ack_armed);
    }

    const auto poly = static_cast<std::uint8_t>(registerValue(crcpr) & 0xffU);
    tx_crc_ = accumulateCrc(poly, static_cast<std::uint8_t>(tx_crc_), shift_tx_);
    rx_crc_ = accumulateCrc(poly, static_cast<std::uint8_t>(rx_crc_), rx);
    setRegister(txcrcr, tx_crc_);
    setRegister(rxcrcr, rx_crc_);
    if ((registerValue(cr1) & (crcen | crcnext)) == (crcen | crcnext)) {
        const bool ok = !rx.empty() && rx.back() == static_cast<std::uint8_t>(tx_crc_);
        setRegister(sr, ok ? (registerValue(sr) & ~crcerr) : (registerValue(sr) | crcerr));
    }

    for (const std::uint8_t b : rx) receive_bytes_.push_back(b);
    if (retain_transfer_log_) transfers_.push_back(SpiTransfer{now, shift_tx_, rx});
    traceEvent("spi_transfer", {
        {"tx", sim::TraceRecorder::hexBytes(shift_tx_)}, {"rx", sim::TraceRecorder::hexBytes(rx)},
    });
    shift_tx_.clear();
    shift_rx_.clear();
    shift_response_.clear();
    signalRequests();
    startNextFrame(now);
}

void SpiPeripheral::cancelFrame() noexcept {
    transfer_event_.cancel();
    edge_paused_ = shift_active_ = false;
    edge_remaining_ns_ = 0U;
    shift_tx_.clear();
    shift_rx_.clear();
    shift_response_.clear();
    updateNss(false);
}

void SpiPeripheral::updateStatus() {
    std::uint32_t s = registerValue(sr);
    s = (!timingEnabled() || tx_frames_.size() < fifo_depth_) ? (s | txe) : (s & ~txe);
    s = receive_bytes_.empty() ? (s & ~rxne) : (s | rxne);
    s = shift_active_ ? (s | bsy) : (s & ~bsy);
    setRegister(sr, s);
}

void SpiPeripheral::signalRequests() {
    updateStatus();
    const std::uint32_t c2 = registerValue(cr2);
    const std::uint32_t s = registerValue(sr);
    const bool pending = ((c2 & rxneie) != 0U && (s & rxne) != 0U)
        || ((c2 & txeie) != 0U && (s & txe) != 0U)
        || ((c2 & err_irq) != 0U && (s & (udr | crcerr | modf | ovr)) != 0U);
    setInterruptLevel(0, pending);
    if (interrupt_callback_ && pending) interrupt_callback_();
    if (dma_request_callback_ && !dma_suppress_) {
        if ((c2 & rx_dma) != 0U && (s & rxne) != 0U) dma_request_callback_(false);
        if ((c2 & tx_dma) != 0U && (s & txe) != 0U) dma_request_callback_(true);
    }
}

void SpiPeripheral::updateNss(const bool asserted) {
    if (asserted == nss_asserted_) return;
    nss_asserted_ = asserted;
    if (nss_callback_) nss_callback_(asserted);
    traceEvent(asserted ? "spi_nss_assert" : "spi_nss_release");
}

} // namespace fil::stm32g4
