#include "fil/stm32g4/peripheral.hpp"

#include <array>
#include <cstdint>
#include <utility>

namespace fil::stm32g4 {
namespace {

enum Reg : std::uint32_t {
    cr1 = 0x00U, cr2 = 0x04U, cr3 = 0x08U, brr = 0x0cU,
    rqr = 0x18U, isr = 0x1cU, icr = 0x20U, rdr = 0x24U, tdr = 0x28U,
};

enum IsrBit : std::uint32_t {
    parity_error = 1U << 0U, framing_error = 1U << 1U, noise_error = 1U << 2U,
    overrun_error = 1U << 3U, idle_flag = 1U << 4U, rxne_flag = 1U << 5U,
    tc_flag = 1U << 6U, txe_flag = 1U << 7U, ctsif_flag = 1U << 9U,
    cts_flag = 1U << 10U, busy_flag = 1U << 16U, teack_flag = 1U << 21U,
    reack_flag = 1U << 22U, txfe_flag = 1U << 23U, rxff_flag = 1U << 24U,
    rxft_flag = 1U << 26U, txft_flag = 1U << 27U,
};

enum Cr1Bit : std::uint32_t {
    ue = 1U << 0U, re = 1U << 2U, te = 1U << 3U, idleie = 1U << 4U,
    rxneie = 1U << 5U, tcie = 1U << 6U, txeie = 1U << 7U, peie = 1U << 8U,
    pce = 1U << 10U, m0 = 1U << 12U, over8 = 1U << 15U, m1 = 1U << 28U,
    fifoen = 1U << 29U, txfeie = 1U << 30U, rxffie = 1U << 31U,
};

enum Cr3Bit : std::uint32_t {
    eie = 1U << 0U, dmacr_rx = 1U << 6U, dmacr_tx = 1U << 7U,
    rtse = 1U << 8U, ctse = 1U << 9U, ctsie = 1U << 10U,
    txftie = 1U << 23U, rxftie = 1U << 28U,
};

constexpr std::uint32_t rxtcfg_shift = 25U;
constexpr std::uint32_t txtcfg_shift = 29U;
constexpr std::uint32_t rqr_sbk = 1U << 1U;
constexpr std::uint32_t rqr_rxfrq = 1U << 3U;
constexpr std::uint32_t rqr_txfrq = 1U << 4U;
constexpr std::uint32_t icr_txfe = 1U << 5U;
constexpr std::uint32_t fifo_capacity = 8U;
constexpr std::uint32_t rx_capacity = fifo_capacity + 1U; // RXFIFO plus RDR.

constexpr std::uint32_t setBitIf(
    const std::uint32_t value, const std::uint32_t mask, const bool cond
) noexcept {
    return cond ? (value | mask) : (value & ~mask);
}

std::uint32_t fifoThreshold(const std::uint32_t cr3_val, const std::uint32_t shift) noexcept {
    static constexpr std::array<std::uint32_t, 8> levels{
        1U, 2U, 4U, 6U, 7U, fifo_capacity, fifo_capacity, fifo_capacity,
    };
    return levels[(cr3_val >> shift) & 0x7U];
}

std::uint32_t errorFlag(const UsartRxError error) noexcept {
    static constexpr std::array<std::uint32_t, 4> flags{
        0U, parity_error, framing_error, noise_error,
    };
    return flags[static_cast<std::size_t>(error)];
}

std::uint32_t dataMask(const std::uint32_t count) noexcept {
    return count >= 32U ? UINT32_MAX : (1U << count) - 1U;
}

bool parityBit(
    const std::uint32_t data, const std::uint32_t count, const bool extra, const bool even
) noexcept {
    std::uint32_t ones = extra ? 1U : 0U;
    for (std::uint32_t i = 0U; i < count; ++i) ones += (data >> i) & 1U;
    return even ? ((ones & 1U) != 0U) : ((ones & 1U) == 0U);
}

template <class Fn>
void scheduleGated(
    sim::ScheduledEvent& ev, const sim::SimTimeNs at_ns, const sim::SimTimeNs now,
    const bool clock_enabled, sim::EventLoop* const loop,
    sim::SimTimeNs& deadline, sim::SimTimeNs& remaining, bool& paused, Fn&& fn
) {
    deadline = at_ns;
    if (!clock_enabled || loop == nullptr) {
        remaining = at_ns > now ? at_ns - now : 0U;
        paused = true;
        ev.cancel();
        return;
    }
    static_cast<void>(ev.scheduleAt(at_ns, [&ev, cb = std::forward<Fn>(fn)]() mutable {
        ev.retireInvocation();
        cb();
    }));
}

} // namespace

UsartPeripheral::UsartPeripheral(
    std::string name, sim::EventLoop* const event_loop, sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x30, event_loop, trace),
    idle_event_(event_loop), tx_event_(event_loop), rx_event_(event_loop),
    tx_line_event_(event_loop), rx_line_event_(event_loop) {
    setResetValue(isr, tc_flag | txe_flag);
    reset();
}

UsartPeripheral::~UsartPeripheral() = default;

void UsartPeripheral::injectRx(const std::span<const std::uint8_t> bytes) {
    next_rx_error_ = UsartRxError::none;
    if (baudTimingEnabled() && eventLoop() != nullptr) {
        for (const std::uint8_t b : bytes) enqueueTimedRx(b, 0U, false);
        return;
    }
    for (const std::uint8_t b : bytes) {
        rx_queue_.push_back(b);
        traceEvent("uart_rx", {{"byte", std::to_string(b)}});
    }
    updateStatus();
    scheduleIdle();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::injectRx(const std::uint8_t byte) {
    injectRx(std::array<std::uint8_t, 1>{byte});
}

void UsartPeripheral::injectRxWithError(const std::uint8_t byte, const UsartRxError error) {
    const std::uint32_t flag = errorFlag(error);
    if (baudTimingEnabled() && eventLoop() != nullptr) {
        enqueueTimedRx(byte, flag, false);
        return;
    }
    rx_queue_.push_back(byte);
    setRegister(isr, registerValue(isr) | flag);
    traceEvent("uart_rx", {{"byte", std::to_string(byte)}});
    updateStatus();
    scheduleIdle();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::injectBreak() {
    if (baudTimingEnabled() && eventLoop() != nullptr) {
        enqueueTimedRx(0U, framing_error, true);
        return;
    }
    rx_queue_.push_back(0U);
    setRegister(isr, registerValue(isr) | framing_error);
    traceEvent("uart_break_rx");
    updateStatus();
    scheduleIdle();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::setTxCallback(TxCallback cb) { tx_callback_ = std::move(cb); }
void UsartPeripheral::setRxProvider(RxProvider p) { rx_provider_ = std::move(p); }
void UsartPeripheral::setInterruptCallback(InterruptCallback cb) {
    interrupt_callback_ = std::move(cb);
    signalInterruptIfEnabled();
}
void UsartPeripheral::setDmaRequestCallback(DmaRequestCallback cb) {
    dma_request_callback_ = std::move(cb);
    signalDmaRequests();
}
void UsartPeripheral::setRtsCallback(RtsCallback cb) {
    rts_callback_ = std::move(cb);
    if (rts_callback_) rts_callback_(rts_asserted_);
}

void UsartPeripheral::setInputClockHz(const std::uint64_t frequency_hz) noexcept {
    if (frequency_hz == 0U) {
        setClockEnabled(false);
        return;
    }
    const bool was_gated = !clock_enabled_;
    input_clock_hz_ = frequency_hz;
    if (was_gated) setClockEnabled(true);
    updateStatus();
    signalInterruptIfEnabled();
}

void UsartPeripheral::setClockEnabled(const bool enabled) {
    if (clock_enabled_ == enabled) return;
    clock_enabled_ = enabled;
    const sim::SimTimeNs now = currentTime();
    if (enabled) resumeTimedClock(now);
    else pauseTimedClock(now);
    updateStatus();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::setTxLineCallback(LineCallback callback) {
    tx_line_callback_ = std::move(callback);
    if (tx_line_callback_ && tx_shift_active_ && clock_enabled_) {
        const sim::SimTimeNs now = currentTime();
        tx_line_level_ = txLineAt(now);
        tx_line_callback_(tx_line_level_, now);
        scheduleTxLine(now + bitDurationNs());
    }
}

bool UsartPeripheral::txLineLevel() const noexcept { return txLineAt(currentTime()); }
void UsartPeripheral::setRxLine(const bool high) { setRxLine(high, currentTime()); }

void UsartPeripheral::setRxLine(const bool high, sim::SimTimeNs time_ns) {
    const bool previous = rx_line_high_;
    rx_line_high_ = high;
    if (time_ns < currentTime()) time_ns = currentTime();
    if (!previous && high) return;
    if (previous && !high && !rx_line_active_ && clock_enabled_
        && baudTimingEnabled() && (registerValue(cr1) & re) != 0U && eventLoop() != nullptr) {
        rx_line_active_ = true;
        rx_line_start_ns_ = time_ns;
        rx_line_sample_ = rx_line_data_ = 0U;
        rx_line_parity_bit_ = false;
        scheduleRxLineSample(time_ns + durationForTenths(5U));
    }
}

sim::SimTimeNs UsartPeripheral::bitDurationNs() const noexcept { return durationForTenths(10U); }

void UsartPeripheral::setCts(const bool high) {
    if (cts_high_ == high) return;
    cts_high_ = high;
    std::uint32_t status = setBitIf(registerValue(isr), cts_flag, high);
    if ((registerValue(cr3) & ctse) != 0U) status |= ctsif_flag;
    setRegister(isr, status);
    if (high) startNextTimedTx(currentTime());
    updateStatus();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

bool UsartPeripheral::baudTimingEnabled() const noexcept {
    if (registerValue(brr) == 0U) return false;
    return timing_override_.has_value() ? *timing_override_ : (registerValue(cr1) & ue) != 0U;
}

std::uint32_t UsartPeripheral::baudRate() const noexcept {
    const std::uint32_t raw_brr = registerValue(brr);
    const std::uint32_t divider = (registerValue(cr1) & over8) != 0U
        ? ((raw_brr >> 4U) * 8U) + (raw_brr & 0x7U) : (raw_brr & 0xffffU);
    if (divider == 0U || input_clock_hz_ == 0U) return 0U;
    return static_cast<std::uint32_t>(input_clock_hz_ / divider);
}

std::uint32_t UsartPeripheral::dataBits() const noexcept {
    const std::uint32_t c = registerValue(cr1);
    if ((c & m0) != 0U && (c & m1) == 0U) return 9U;
    if ((c & m0) == 0U && (c & m1) != 0U) return 7U;
    return 8U;
}

std::uint64_t UsartPeripheral::durationForTenths(const std::uint32_t tenths) const noexcept {
    const std::uint32_t baud = baudRate();
    if (baud == 0U || tenths == 0U) return 0U;
    const std::uint64_t num = static_cast<std::uint64_t>(1'000'000'000U) * tenths;
    const std::uint64_t den = static_cast<std::uint64_t>(baud) * 10U;
    return (num + den - 1U) / den;
}

sim::SimTimeNs UsartPeripheral::frameDurationNs() const noexcept {
    static constexpr std::array<std::uint32_t, 4> stop_tenths{10U, 5U, 20U, 15U};
    const std::uint32_t parity = (registerValue(cr1) & pce) != 0U ? 10U : 0U;
    const std::uint32_t stop = stop_tenths[(registerValue(cr2) >> 12U) & 0x3U];
    return durationForTenths(10U + dataBits() * 10U + parity + stop);
}

bool UsartPeripheral::canTransmit() const noexcept {
    return (registerValue(cr3) & ctse) == 0U || cts_high_;
}

std::uint32_t UsartPeripheral::loadRegister(
    const std::uint32_t word_offset, const mem::AccessContext&
) {
    if (word_offset == isr || word_offset == rdr) {
        if (rx_queue_.empty() && rx_scheduled_.empty() && rx_provider_) {
            if (const auto byte = rx_provider_(currentTime()); byte.has_value()) {
                if (baudTimingEnabled() && eventLoop() != nullptr) {
                    enqueueTimedRx(*byte, 0U, false);
                } else {
                    rx_queue_.push_back(*byte);
                    traceEvent("uart_rx", {{"byte", std::to_string(*byte)}});
                    scheduleIdle();
                }
            }
        }
        std::uint32_t value = 0U;
        if (word_offset == rdr) {
            if (!rx_queue_.empty()) {
                value = rx_queue_.front();
                rx_queue_.pop_front();
            }
            setRegister(rdr, value);
        }
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
        if (word_offset == rdr) return value;
    }
    return registerValue(word_offset);
}

void UsartPeripheral::storeRegister(
    const std::uint32_t word_offset, const std::uint32_t previous,
    const std::uint32_t value, const std::uint32_t, const mem::AccessContext&
) {
    const auto flush_tx = [this]() {
        tx_queue_.clear();
        cancelTimedTx();
        tx_break_active_ = break_pending_ = false;
    };

    switch (word_offset) {
    case tdr: {
        const std::uint8_t byte = static_cast<std::uint8_t>(value & 0xffU);
        const bool fifo = (registerValue(cr1) & fifoen) != 0U;
        if (baudTimingEnabled()) {
            const std::uint32_t tx_level = static_cast<std::uint32_t>(tx_queue_.size())
                + (tx_shift_active_ ? 1U : 0U);
            const bool can_accept = fifo
                ? tx_level < fifo_capacity
                : (tx_queue_.empty() || dma_suppress_ || !clock_enabled_);
            if (can_accept) {
                setRegister(isr, registerValue(isr) & ~(tc_flag | txfe_flag));
                if (!tx_shift_active_ && tx_queue_.empty() && canTransmit() && clock_enabled_) {
                    beginTimedTx(byte, currentTime());
                } else {
                    tx_queue_.push_back(byte);
                }
            }
            updateStatus();
            signalInterruptIfEnabled();
            signalDmaRequests();
        } else {
            emitTxByte(byte, currentTime());
            setRegister(isr, registerValue(isr) | tc_flag | (fifo ? txfe_flag : 0U));
            updateStatus();
            signalInterruptIfEnabled();
        }
        break;
    }
    case icr: {
        constexpr std::uint32_t clearable = parity_error | framing_error | noise_error
            | overrun_error | idle_flag | tc_flag | ctsif_flag;
        std::uint32_t status = registerValue(isr) & ~(value & clearable);
        if ((value & icr_txfe) != 0U) status &= ~txfe_flag;
        setRegister(isr, status);
        setRegister(icr, 0U);
        updateStatus();
        signalInterruptIfEnabled();
        break;
    }
    case rqr:
        if ((value & rqr_rxfrq) != 0U) rx_queue_.clear();
        if ((value & rqr_txfrq) != 0U) {
            flush_tx();
            const bool fifo = (registerValue(cr1) & fifoen) != 0U;
            setRegister(isr, registerValue(isr) | txe_flag | (fifo ? txfe_flag : 0U));
        }
        if ((value & rqr_sbk) != 0U) {
            if (baudTimingEnabled() && eventLoop() != nullptr) {
                break_pending_ = true;
                if (clock_enabled_ && !tx_shift_active_) startNextTimedTx(currentTime());
            } else {
                traceEvent("uart_break_tx");
                setRegister(isr, registerValue(isr) | tc_flag);
            }
        }
        setRegister(rqr, 0U);
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
        break;
    case cr1: {
        const bool fifo_before = (previous & fifoen) != 0U;
        const bool fifo_now = (value & fifoen) != 0U;
        if (fifo_now && !fifo_before) setRegister(isr, registerValue(isr) | txfe_flag);
        else if (!fifo_now && fifo_before) {
            setRegister(isr, registerValue(isr) & ~(txfe_flag | rxff_flag | rxft_flag | txft_flag));
        }
        if ((value & ue) == 0U || (value & te) == 0U) flush_tx();
        updateStatus();
        scheduleIdle();
        signalInterruptIfEnabled();
        signalDmaRequests();
        break;
    }
    case cr2:
        updateStatus();
        signalInterruptIfEnabled();
        break;
    case cr3:
    case brr:
        updateStatus();
        signalInterruptIfEnabled();
        if (word_offset == cr3) signalDmaRequests();
        if (canTransmit() && !tx_shift_active_ && !tx_queue_.empty()) {
            startNextTimedTx(currentTime());
        }
        break;
    case rdr:
    case isr:
        setRegister(word_offset, previous);
        break;
    default:
        break;
    }
}

void UsartPeripheral::onReset() {
    cancelIdle();
    cancelTimedTx();
    rx_event_.cancel();
    rx_line_event_.cancel();
    tx_line_event_.cancel();
    rx_queue_.clear();
    rx_scheduled_.clear();
    tx_queue_.clear();
    tx_shift_active_ = tx_break_active_ = break_pending_ = false;
    cts_high_ = tx_line_level_ = true;
    rts_asserted_ = rx_line_active_ = false;
    next_rx_error_ = UsartRxError::none;
    idle_paused_ = tx_paused_ = tx_line_paused_ = rx_paused_ = rx_line_paused_ = false;
    idle_remaining_ns_ = tx_remaining_ns_ = tx_line_remaining_ns_ = 0U;
    rx_line_data_ = rx_line_sample_ = 0U;
    setRegister(isr, tc_flag | txe_flag);
    updateRts();
}

void UsartPeripheral::enqueueTimedRx(
    const std::uint8_t byte, const std::uint32_t error_flags, const bool is_break
) {
    const sim::SimTimeNs base = rx_scheduled_.empty()
        ? currentTime() : rx_scheduled_.back().arrival_ns;
    rx_scheduled_.push_back(TimedRxByte{base + frameDurationNs(), byte, error_flags, is_break});
    scheduleTimedRx();
}

void UsartPeripheral::scheduleTimedRx() {
    if (eventLoop() == nullptr || rx_scheduled_.empty() || rx_event_.pending()) return;
    static_cast<void>(rx_event_.scheduleAt(rx_scheduled_.front().arrival_ns, [this]() {
        rx_event_.retireInvocation();
        deliverDueRx(currentTime());
    }));
}

void UsartPeripheral::deliverDueRx(const sim::SimTimeNs now) {
    const bool fifo = (registerValue(cr1) & fifoen) != 0U;
    const std::size_t capacity = fifo ? rx_capacity : 1U;
    while (!rx_scheduled_.empty() && rx_scheduled_.front().arrival_ns <= now) {
        const TimedRxByte in = rx_scheduled_.front();
        rx_scheduled_.pop_front();
        if (fifo ? rx_queue_.size() < capacity : rx_queue_.empty()) {
            rx_queue_.push_back(in.value);
            setRegister(isr, registerValue(isr) | in.error_flags);
            if (in.is_break) traceEvent("uart_break_rx");
            else traceEvent("uart_rx", {{"byte", std::to_string(in.value)}});
        } else {
            setRegister(isr, registerValue(isr) | overrun_error);
            traceEvent("uart_overrun");
        }
    }
    scheduleTimedRx();
    updateStatus();
    if (!rx_queue_.empty()) scheduleIdle();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::updateStatus() {
    std::uint32_t status = registerValue(isr);
    const std::uint32_t control = registerValue(cr1);
    const bool fifo = (control & fifoen) != 0U;
    const std::uint32_t tx_level = static_cast<std::uint32_t>(tx_queue_.size())
        + (tx_shift_active_ ? 1U : 0U);

    if (baudTimingEnabled()) {
        status = setBitIf(status, txe_flag, fifo ? tx_level < fifo_capacity : tx_queue_.empty());
        if (!fifo) status &= ~txfe_flag;
        status = setBitIf(status, busy_flag, tx_shift_active_);
    } else {
        status = (status | txe_flag) & ~busy_flag;
        if (!fifo) status &= ~(txfe_flag | txft_flag);
    }

    status = setBitIf(status, rxne_flag, !rx_queue_.empty());
    if (fifo) {
        const std::uint32_t c3 = registerValue(cr3);
        const std::uint32_t empty = tx_level >= fifo_capacity ? 0U : fifo_capacity - tx_level;
        status = setBitIf(status, rxff_flag, rx_queue_.size() >= fifo_capacity);
        status = setBitIf(status, rxft_flag, rx_queue_.size() >= fifoThreshold(c3, rxtcfg_shift));
        status = setBitIf(status, txft_flag, empty == fifoThreshold(c3, txtcfg_shift));
    } else {
        status &= ~(rxff_flag | rxft_flag | txft_flag);
    }

    const bool enabled = (control & ue) != 0U;
    status = setBitIf(status, teack_flag, enabled && (control & te) != 0U);
    status = setBitIf(status, reack_flag, enabled && (control & re) != 0U);
    status = setBitIf(status, cts_flag, cts_high_);
    setRegister(isr, status);
    updateRts();
}

void UsartPeripheral::updateRts() {
    const bool fifo = (registerValue(cr1) & fifoen) != 0U;
    const bool full = fifo ? rx_queue_.size() >= fifo_capacity : !rx_queue_.empty();
    const bool should_assert = (registerValue(cr3) & rtse) != 0U && full;
    if (should_assert == rts_asserted_) return;
    rts_asserted_ = should_assert;
    if (rts_callback_) rts_callback_(rts_asserted_);
}

void UsartPeripheral::signalInterruptIfEnabled() {
    const std::uint32_t c1 = registerValue(cr1);
    const std::uint32_t c3 = registerValue(cr3);
    const std::uint32_t s = registerValue(isr);
    const auto active = [](const std::uint32_t reg, const std::uint32_t ie,
                           const std::uint32_t fl, const std::uint32_t mask) {
        return (reg & ie) != 0U && (fl & mask) != 0U;
    };
    const bool pending = ((c1 & s & (idleie | tcie | txeie)) != 0U)
        || active(c1, rxneie, s, rxne_flag | overrun_error)
        || active(c1, peie, s, parity_error)
        || active(c3, eie, s, framing_error | overrun_error | noise_error)
        || active(c3, ctsie, s, ctsif_flag) || active(c1, txfeie, s, txfe_flag)
        || active(c1, rxffie, s, rxff_flag) || active(c3, txftie, s, txft_flag)
        || active(c3, rxftie, s, rxft_flag);
    setInterruptLevel(0, pending);
    if (pending && interrupt_callback_) interrupt_callback_();
}

void UsartPeripheral::signalDmaRequests() {
    if (dma_suppress_ || !dma_request_callback_) return;
    const std::uint32_t control = registerValue(cr3);
    const std::uint32_t status = registerValue(isr);
    if ((control & dmacr_tx) != 0U && (status & txe_flag) != 0U) dma_request_callback_(true);
    if ((control & dmacr_rx) != 0U && (status & rxne_flag) != 0U) dma_request_callback_(false);
}

void UsartPeripheral::scheduleIdle() {
    cancelIdle();
    if (!clock_enabled_ || eventLoop() == nullptr || rx_queue_.empty()) return;
    armIdle(currentTime() + idle_gap_ns_);
}

void UsartPeripheral::armIdle(const sim::SimTimeNs deadline_ns) {
    idle_deadline_ns_ = deadline_ns;
    const sim::EventId id = idle_event_.scheduleAt(deadline_ns, [this]() {
        idle_event_.retireInvocation();
        idle_state_ = IdleLineState::disarmed;
        setRegister(isr, registerValue(isr) | idle_flag);
        traceEvent("uart_idle");
        signalInterruptIfEnabled();
    });
    idle_state_ = id != 0U ? IdleLineState::armed : IdleLineState::disarmed;
}

void UsartPeripheral::cancelIdle() noexcept {
    if (idle_state_ != IdleLineState::armed) return;
    idle_event_.cancel();
    idle_state_ = IdleLineState::disarmed;
}

void UsartPeripheral::beginTimedTx(const std::uint8_t byte, const sim::SimTimeNs now) {
    tx_shift_active_ = true;
    tx_break_active_ = false;
    tx_shift_byte_ = byte;
    tx_frame_start_ns_ = now;
    tx_frame_duration_ns_ = frameDurationNs();
    tx_line_boundary_ = 1U;
    scheduleTx(now + tx_frame_duration_ns_);
    if (tx_line_callback_ && clock_enabled_) {
        publishTxLine(now);
        if (bitDurationNs() < tx_frame_duration_ns_) scheduleTxLine(now + bitDurationNs());
    }
    updateStatus();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::beginTimedBreak(const sim::SimTimeNs now) {
    tx_shift_active_ = tx_break_active_ = true;
    tx_shift_byte_ = 0U;
    tx_frame_start_ns_ = now;
    tx_frame_duration_ns_ = frameDurationNs();
    tx_line_boundary_ = 1U;
    scheduleTx(now + tx_frame_duration_ns_);
    if (tx_line_callback_ && clock_enabled_) {
        publishTxLine(now);
        if (bitDurationNs() < tx_frame_duration_ns_) scheduleTxLine(now + bitDurationNs());
    }
    updateStatus();
    signalInterruptIfEnabled();
}

void UsartPeripheral::scheduleTx(const std::uint64_t at_ns) {
    scheduleGated(tx_event_, at_ns, currentTime(), clock_enabled_, eventLoop(),
        tx_deadline_ns_, tx_remaining_ns_, tx_paused_,
        [this]() { completeTimedTx(currentTime()); });
}

void UsartPeripheral::completeTimedTx(const sim::SimTimeNs now) {
    if (!tx_shift_active_) return;
    if (tx_break_active_) traceEvent("uart_break_tx");
    else emitTxByte(tx_shift_byte_, now);
    tx_shift_active_ = tx_break_active_ = false;
    tx_line_event_.cancel();
    tx_line_level_ = true;
    if (tx_line_callback_) tx_line_callback_(true, now);
    if (break_pending_) {
        break_pending_ = false;
        beginTimedBreak(now);
        return;
    }
    startNextTimedTx(now);
}

void UsartPeripheral::startNextTimedTx(const sim::SimTimeNs now) {
    if (tx_shift_active_) return;
    if (!clock_enabled_) {
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
        return;
    }
    if (break_pending_) {
        break_pending_ = false;
        beginTimedBreak(now);
        return;
    }
    if (!canTransmit() || tx_queue_.empty()) {
        if (tx_queue_.empty()) {
            const bool fifo = (registerValue(cr1) & fifoen) != 0U;
            setRegister(isr, registerValue(isr) | tc_flag | (fifo ? txfe_flag : 0U));
        }
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
        return;
    }
    const std::uint8_t byte = tx_queue_.front();
    tx_queue_.pop_front();
    beginTimedTx(byte, now);
}

void UsartPeripheral::cancelTimedTx() noexcept {
    tx_event_.cancel();
    tx_line_event_.cancel();
    tx_paused_ = tx_line_paused_ = tx_shift_active_ = false;
}

void UsartPeripheral::pauseTimedClock(const sim::SimTimeNs now) {
    const auto pause_rem = [now](sim::ScheduledEvent& ev, const sim::SimTimeNs dl,
                                 sim::SimTimeNs& rem, bool& paused) {
        if (!ev.pending()) return;
        rem = dl > now ? dl - now : 0U;
        ev.cancel();
        paused = true;
    };
    const auto pause_at = [now](sim::ScheduledEvent& ev, sim::SimTimeNs& start, bool& paused) {
        if (!ev.pending()) return;
        start = now;
        ev.cancel();
        paused = true;
    };
    pause_rem(tx_event_, tx_deadline_ns_, tx_remaining_ns_, tx_paused_);
    pause_rem(tx_line_event_, tx_line_deadline_ns_, tx_line_remaining_ns_, tx_line_paused_);
    pause_at(rx_event_, rx_pause_start_ns_, rx_paused_);
    pause_at(rx_line_event_, rx_line_pause_start_ns_, rx_line_paused_);
    if (idle_state_ == IdleLineState::armed) {
        idle_remaining_ns_ = idle_deadline_ns_ > now ? idle_deadline_ns_ - now : 0U;
        idle_event_.cancel();
        idle_state_ = IdleLineState::disarmed;
        idle_paused_ = true;
    }
}

void UsartPeripheral::resumeTimedClock(const sim::SimTimeNs now) {
    if (tx_paused_) { tx_paused_ = false; scheduleTx(now + tx_remaining_ns_); }
    if (tx_line_paused_) { tx_line_paused_ = false; scheduleTxLine(now + tx_line_remaining_ns_); }
    if (rx_paused_) {
        const sim::SimTimeNs delta = now - rx_pause_start_ns_;
        for (TimedRxByte& b : rx_scheduled_) b.arrival_ns += delta;
        rx_paused_ = false;
        scheduleTimedRx();
    }
    if (rx_line_paused_) {
        rx_line_start_ns_ += now - rx_line_pause_start_ns_;
        rx_line_paused_ = false;
        if (rx_line_active_) {
            scheduleRxLineSample(rx_line_start_ns_
                + ((static_cast<std::uint64_t>(rx_line_sample_) * 2U + 1U) * bitDurationNs()) / 2U);
        }
    }
    if (idle_paused_) { idle_paused_ = false; armIdle(now + idle_remaining_ns_); }
    if (!tx_shift_active_ && !tx_queue_.empty()) startNextTimedTx(now);
}

bool UsartPeripheral::txLineAt(const sim::SimTimeNs time_ns) const noexcept {
    if (!tx_shift_active_ || time_ns < tx_frame_start_ns_) return true;
    if (tx_break_active_) return false;
    const sim::SimTimeNs elapsed = time_ns - tx_frame_start_ns_;
    const sim::SimTimeNs bit = bitDurationNs();
    if (tx_frame_duration_ns_ == 0U || elapsed >= tx_frame_duration_ns_ || bit == 0U) return true;
    const std::uint32_t index = static_cast<std::uint32_t>(elapsed / bit);
    if (index == 0U) return false;
    const std::uint32_t count = dataBits();
    const std::uint32_t data = static_cast<std::uint32_t>(tx_shift_byte_) & dataMask(count);
    if (index <= count) {
        const bool msb = (registerValue(cr2) & (1U << 19U)) != 0U;
        return ((data >> (msb ? count - index : index - 1U)) & 1U) != 0U;
    }
    if ((registerValue(cr1) & pce) != 0U && index == count + 1U) {
        return parityBit(data, count, false, (registerValue(cr1) & (1U << 9U)) == 0U);
    }
    return true;
}

void UsartPeripheral::publishTxLine(const sim::SimTimeNs now) {
    const bool level = txLineAt(now);
    if (level == tx_line_level_) return;
    tx_line_level_ = level;
    if (tx_line_callback_) tx_line_callback_(level, now);
}

void UsartPeripheral::scheduleTxLine(const std::uint64_t at_ns) {
    scheduleGated(tx_line_event_, at_ns, currentTime(), clock_enabled_, eventLoop(),
        tx_line_deadline_ns_, tx_line_remaining_ns_, tx_line_paused_,
        [this]() { txLineEvent(currentTime()); });
}

void UsartPeripheral::txLineEvent(const sim::SimTimeNs now) {
    if (!tx_shift_active_ || !clock_enabled_) return;
    publishTxLine(now);
    ++tx_line_boundary_;
    const sim::SimTimeNs bit = bitDurationNs();
    if (bit == 0U) return;
    const std::uint64_t next = tx_frame_start_ns_
        + static_cast<std::uint64_t>(tx_line_boundary_) * bit;
    if (next < tx_frame_duration_ns_) scheduleTxLine(next);
}

void UsartPeripheral::scheduleRxLineSample(const std::uint64_t at_ns) {
    rx_line_deadline_ns_ = at_ns;
    if (!clock_enabled_ || eventLoop() == nullptr) {
        rx_line_paused_ = true;
        return;
    }
    static_cast<void>(rx_line_event_.scheduleAt(at_ns, [this]() {
        rx_line_event_.retireInvocation();
        rxLineEvent(currentTime());
    }));
}

void UsartPeripheral::rxLineEvent(const sim::SimTimeNs) {
    if (!rx_line_active_ || !clock_enabled_) return;
    const sim::SimTimeNs bit = bitDurationNs();
    if (bit == 0U) { rx_line_active_ = false; return; }
    const std::uint32_t count = dataBits();
    const bool parity_en = (registerValue(cr1) & pce) != 0U;

    if (rx_line_sample_ == 0U) {
        if (rx_line_high_) { rx_line_active_ = false; return; }
        ++rx_line_sample_;
    } else if (rx_line_sample_ <= count) {
        if (rx_line_high_) rx_line_data_ |= 1U << (rx_line_sample_ - 1U);
        ++rx_line_sample_;
    } else if (parity_en && rx_line_sample_ == count + 1U) {
        rx_line_parity_bit_ = rx_line_high_;
        ++rx_line_sample_;
    } else {
        std::uint32_t errors = rx_line_high_ ? 0U : framing_error;
        if (parity_en && parityBit(
                rx_line_data_, count, rx_line_parity_bit_,
                (registerValue(cr1) & (1U << 9U)) == 0U)) {
            errors |= parity_error;
        }
        rx_line_active_ = false;
        const std::uint32_t data = rx_line_data_ & dataMask(count);
        const bool fifo = (registerValue(cr1) & fifoen) != 0U;
        if (fifo ? rx_queue_.size() < rx_capacity : rx_queue_.empty()) {
            rx_queue_.push_back(static_cast<std::uint8_t>(data & 0xffU));
            setRegister(isr, registerValue(isr) | errors);
            traceEvent("uart_rx", {{"byte", std::to_string(data & 0xffU)}});
        } else {
            setRegister(isr, registerValue(isr) | overrun_error);
            traceEvent("uart_overrun");
        }
        updateStatus();
        if (!rx_queue_.empty()) scheduleIdle();
        signalInterruptIfEnabled();
        signalDmaRequests();
        return;
    }
    scheduleRxLineSample(rx_line_start_ns_
        + ((static_cast<std::uint64_t>(rx_line_sample_) * 2U + 1U) * bit) / 2U);
}

void UsartPeripheral::emitTxByte(const std::uint8_t byte, const sim::SimTimeNs time_ns) {
    if (retain_tx_log_) tx_log_.push_back(UsartTxByte{time_ns, byte});
    traceEvent("uart_tx", {{"byte", std::to_string(byte)}});
    if (tx_callback_) tx_callback_(byte, time_ns);
}

} // namespace fil::stm32g4
