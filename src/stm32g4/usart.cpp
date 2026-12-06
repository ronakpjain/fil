#include "fil/stm32g4/peripheral.hpp"

#include <array>
#include <cstdint>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t cr3 = 0x08;
constexpr std::uint32_t brr = 0x0c;
constexpr std::uint32_t rqr = 0x18;
constexpr std::uint32_t isr = 0x1c;
constexpr std::uint32_t icr = 0x20;
constexpr std::uint32_t rdr = 0x24;
constexpr std::uint32_t tdr = 0x28;

constexpr std::uint32_t parity_error = 1U << 0U;
constexpr std::uint32_t framing_error = 1U << 1U;
constexpr std::uint32_t noise_error = 1U << 2U;
constexpr std::uint32_t overrun_error = 1U << 3U;
constexpr std::uint32_t idle_flag = 1U << 4U;
constexpr std::uint32_t rxne_flag = 1U << 5U;
constexpr std::uint32_t tc_flag = 1U << 6U;
constexpr std::uint32_t txe_flag = 1U << 7U;
constexpr std::uint32_t ctsif_flag = 1U << 9U;
constexpr std::uint32_t cts_flag = 1U << 10U;
constexpr std::uint32_t busy_flag = 1U << 16U;
constexpr std::uint32_t teack_flag = 1U << 21U;
constexpr std::uint32_t reack_flag = 1U << 22U;
constexpr std::uint32_t txfe_flag = 1U << 23U;
constexpr std::uint32_t rxfe_flag = 1U << 24U;

constexpr std::uint32_t ue = 1U << 0U;
constexpr std::uint32_t re = 1U << 2U;
constexpr std::uint32_t te = 1U << 3U;
constexpr std::uint32_t idleie = 1U << 4U;
constexpr std::uint32_t rxneie = 1U << 5U;
constexpr std::uint32_t tcie = 1U << 6U;
constexpr std::uint32_t txeie = 1U << 7U;
constexpr std::uint32_t peie = 1U << 8U;
constexpr std::uint32_t pce = 1U << 10U;
constexpr std::uint32_t m0 = 1U << 12U;
constexpr std::uint32_t over8 = 1U << 15U;
constexpr std::uint32_t m1 = 1U << 28U;

constexpr std::uint32_t ctsie = 1U << 10U;
constexpr std::uint32_t dmacr_rx = 1U << 6U;
constexpr std::uint32_t dmacr_tx = 1U << 7U;
constexpr std::uint32_t rtse = 1U << 8U;
constexpr std::uint32_t ctse = 1U << 9U;
constexpr std::uint32_t eie = 1U << 0U;

constexpr std::uint32_t rqr_sbk = 1U << 1U;
constexpr std::uint32_t rqr_rxfrq = 1U << 3U;
constexpr std::uint32_t rqr_txfrq = 1U << 4U;

std::uint32_t errorFlag(const UsartRxError error) noexcept {
    switch (error) {
    case UsartRxError::parity: return parity_error;
    case UsartRxError::framing: return framing_error;
    case UsartRxError::noise: return noise_error;
    case UsartRxError::none: return 0U;
    }
    return 0U;
}

} // namespace

UsartPeripheral::UsartPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x30, event_loop, trace),
    idle_event_(event_loop),
    tx_event_(event_loop),
    rx_event_(event_loop),
    tx_line_event_(event_loop),
    rx_line_event_(event_loop) {
    setResetValue(isr, tc_flag | txe_flag | txfe_flag);
    reset();
}

UsartPeripheral::~UsartPeripheral() = default;

void UsartPeripheral::injectRx(const std::span<const std::uint8_t> bytes) {
    if (baudTimingEnabled() && eventLoop() != nullptr) {
        for (const std::uint8_t byte : bytes) enqueueTimedRx(byte, 0U, false);
        next_rx_error_ = UsartRxError::none;
        return;
    }
    for (const std::uint8_t byte : bytes) {
        rx_queue_.push_back(byte);
        traceEvent("uart_rx", {{"byte", std::to_string(byte)}});
    }
    next_rx_error_ = UsartRxError::none;
    updateStatus();
    scheduleIdle();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::injectRx(const std::uint8_t byte) {
    const std::array<std::uint8_t, 1> bytes{byte};
    injectRx(bytes);
}

void UsartPeripheral::injectRxWithError(const std::uint8_t byte, const UsartRxError error) {
    if (baudTimingEnabled() && eventLoop() != nullptr) {
        enqueueTimedRx(byte, errorFlag(error), false);
        return;
    }
    rx_queue_.push_back(byte);
    setRegister(isr, registerValue(isr) | errorFlag(error));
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

void UsartPeripheral::setTxCallback(TxCallback callback) {
    tx_callback_ = std::move(callback);
}

void UsartPeripheral::setRxProvider(RxProvider provider) {
    rx_provider_ = std::move(provider);
}

void UsartPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
    signalInterruptIfEnabled();
}

void UsartPeripheral::setDmaRequestCallback(DmaRequestCallback callback) {
    dma_request_callback_ = std::move(callback);
    signalDmaRequests();
}

void UsartPeripheral::setRtsCallback(RtsCallback callback) {
    rts_callback_ = std::move(callback);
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
        tx_line_level_ = txLineAt(currentTime());
        tx_line_callback_(tx_line_level_, currentTime());
        scheduleTxLine(currentTime() + bitDurationNs());
    }
}

bool UsartPeripheral::txLineLevel() const noexcept {
    return txLineAt(currentTime());
}

void UsartPeripheral::setRxLine(const bool high) {
    setRxLine(high, currentTime());
}

void UsartPeripheral::setRxLine(const bool high, sim::SimTimeNs time_ns) {
    const bool previous = rx_line_high_;
    rx_line_high_ = high;
    if (time_ns < currentTime()) time_ns = currentTime();
    if (!previous && high) {
        // A rising edge only ends a start glitch; sampling is deadline driven.
        return;
    }
    if (previous && !high && !rx_line_active_ && clock_enabled_ &&
        baudTimingEnabled() && (registerValue(cr1) & re) != 0U &&
        eventLoop() != nullptr) {
        rx_line_active_ = true;
        rx_line_start_ns_ = time_ns;
        rx_line_sample_ = 0U;
        rx_line_data_ = 0U;
        rx_line_parity_bit_ = false;
        scheduleRxLineSample(time_ns + durationForTenths(5U));
    }
}

sim::SimTimeNs UsartPeripheral::bitDurationNs() const noexcept {
    return durationForTenths(10U);
}

void UsartPeripheral::setCts(const bool high) {
    if (cts_high_ == high) return;
    cts_high_ = high;
    setRegister(isr, high ? (registerValue(isr) | cts_flag)
                          : (registerValue(isr) & ~cts_flag));
    if (high) startNextTimedTx(currentTime());
    updateStatus();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

bool UsartPeripheral::baudTimingEnabled() const noexcept {
    const std::uint32_t divider = registerValue(brr);
    if (divider == 0U) return false;
    if (timing_override_.has_value()) return *timing_override_;
    return (registerValue(cr1) & ue) != 0U;
}

std::uint32_t UsartPeripheral::baudRate() const noexcept {
    const std::uint32_t divider = (registerValue(cr1) & over8) != 0U
        ? ((registerValue(brr) >> 4U) * 8U) + (registerValue(brr) & 0x7U)
        : (registerValue(brr) & 0xffffU);
    if (divider == 0U || input_clock_hz_ == 0U) return 0U;
    return static_cast<std::uint32_t>(input_clock_hz_ / divider);
}

std::uint32_t UsartPeripheral::dataBits() const noexcept {
    const std::uint32_t control = registerValue(cr1);
    const bool word0 = (control & m0) != 0U;
    const bool word1 = (control & m1) != 0U;
    if (word0 && !word1) return 9U;
    if (!word0 && word1) return 7U;
    return 8U;
}

std::uint32_t UsartPeripheral::stopTenths() const noexcept {
    switch ((registerValue(cr2) >> 12U) & 0x3U) {
    case 0U: return 10U;
    case 1U: return 5U;
    case 2U: return 20U;
    default: return 15U;
    }
}

std::uint32_t UsartPeripheral::frameTenths() const noexcept {
    const std::uint32_t parity = (registerValue(cr1) & pce) != 0U ? 10U : 0U;
    return 10U + dataBits() * 10U + parity + stopTenths();
}

std::uint64_t UsartPeripheral::durationForTenths(const std::uint32_t tenths) const noexcept {
    const std::uint32_t baud = baudRate();
    if (baud == 0U || tenths == 0U) return 0U;
    const std::uint64_t numerator = static_cast<std::uint64_t>(1'000'000'000U) * tenths;
    const std::uint64_t denominator = static_cast<std::uint64_t>(baud) * 10U;
    return (numerator + denominator - 1U) / denominator;
}

sim::SimTimeNs UsartPeripheral::frameDurationNs() const noexcept {
    return durationForTenths(frameTenths());
}

bool UsartPeripheral::canTransmit() const noexcept {
    return (registerValue(cr3) & ctse) == 0U || cts_high_;
}

std::uint32_t UsartPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == isr) {
        refillRx();
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
    } else if (word_offset == rdr) {
        refillRx();
        std::uint32_t value = 0;
        if (!rx_queue_.empty()) {
            value = rx_queue_.front();
            rx_queue_.pop_front();
        }
        setRegister(rdr, value);
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
        return value;
    }
    return registerValue(word_offset);
}

void UsartPeripheral::storeRegister(
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(previous);
    static_cast<void>(write_mask);
    static_cast<void>(context);
    if (word_offset == tdr) {
        const std::uint8_t byte = static_cast<std::uint8_t>(value & 0xffU);
        if (baudTimingEnabled()) {
            const bool can_accept = tx_queue_.empty() || dma_suppress_ || !clock_enabled_;
            if (can_accept) {
                setRegister(isr, registerValue(isr) & ~tc_flag);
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
            const UsartTxByte output{currentTime(), byte};
            emitTxByte(byte, output.time_ns);
            setRegister(isr, registerValue(isr) | tc_flag); // Instantaneous TX completion.
            updateStatus();
            signalInterruptIfEnabled();
        }
    } else if (word_offset == icr) {
        constexpr std::uint32_t clearable =
            parity_error | framing_error | noise_error | overrun_error | idle_flag |
            rxne_flag | tc_flag | ctsif_flag;
        setRegister(isr, registerValue(isr) & ~(value & clearable));
        setRegister(icr, 0);
        updateStatus();
        signalInterruptIfEnabled();
    } else if (word_offset == rqr) {
        if ((value & rqr_rxfrq) != 0U) {
            rx_queue_.clear();
        }
        if ((value & rqr_txfrq) != 0U) {
            tx_queue_.clear();
            cancelTimedTx();
            tx_break_active_ = false;
            break_pending_ = false;
            setRegister(isr, registerValue(isr) | txe_flag);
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
        setRegister(rqr, 0);
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
    } else if (word_offset == cr1) {
        if ((value & ue) == 0U || (value & te) == 0U) {
            tx_queue_.clear();
            cancelTimedTx();
            tx_break_active_ = false;
            break_pending_ = false;
        }
        updateStatus();
        scheduleIdle();
        signalInterruptIfEnabled();
        signalDmaRequests();
    } else if (word_offset == cr2) {
        updateStatus();
        signalInterruptIfEnabled();
    } else if (word_offset == cr3) {
        updateStatus();
        signalInterruptIfEnabled();
        signalDmaRequests();
        if (canTransmit() && !tx_shift_active_ && !tx_queue_.empty()) {
            startNextTimedTx(currentTime());
        }
    } else if (word_offset == brr) {
        updateStatus();
        signalInterruptIfEnabled();
        if (canTransmit() && !tx_shift_active_ && !tx_queue_.empty()) {
            startNextTimedTx(currentTime());
        }
    } else if (word_offset == rdr || word_offset == isr) {
        setRegister(word_offset, previous);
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
    tx_shift_active_ = false;
    tx_break_active_ = false;
    break_pending_ = false;
    cts_high_ = true;
    rts_asserted_ = false;
    next_rx_error_ = UsartRxError::none;
    idle_paused_ = false;
    idle_remaining_ns_ = 0U;
    tx_paused_ = false;
    tx_remaining_ns_ = 0U;
    tx_line_paused_ = false;
    tx_line_remaining_ns_ = 0U;
    rx_paused_ = false;
    rx_line_paused_ = false;
    rx_line_active_ = false;
    rx_line_data_ = 0U;
    rx_line_sample_ = 0U;
    tx_line_level_ = true;
    setRegister(isr, tc_flag | txe_flag | txfe_flag);
    updateRts();
}

void UsartPeripheral::refillRx() {
    if (!rx_queue_.empty() || !rx_scheduled_.empty() || !rx_provider_) {
        return;
    }
    const std::optional<std::uint8_t> byte = rx_provider_(currentTime());
    if (!byte.has_value()) return;
    if (baudTimingEnabled() && eventLoop() != nullptr) {
        enqueueTimedRx(*byte, 0U, false);
        return;
    }
    rx_queue_.push_back(*byte);
    traceEvent("uart_rx", {{"byte", std::to_string(*byte)}});
    scheduleIdle();
}

void UsartPeripheral::enqueueTimedRx(
    const std::uint8_t byte,
    const std::uint32_t error_flags,
    const bool is_break
) {
    const sim::SimTimeNs frame_ns = frameDurationNs();
    const sim::SimTimeNs base = rx_scheduled_.empty()
        ? currentTime()
        : rx_scheduled_.back().arrival_ns;
    rx_scheduled_.push_back(TimedRxByte{base + frame_ns, byte, error_flags, is_break});
    scheduleTimedRx();
}

void UsartPeripheral::scheduleTimedRx() {
    if (eventLoop() == nullptr || rx_scheduled_.empty() || rx_event_.pending()) return;
    const sim::SimTimeNs arrival = rx_scheduled_.front().arrival_ns;
    static_cast<void>(rx_event_.scheduleAt(arrival, [this]() {
        rx_event_.retireInvocation();
        deliverDueRx(currentTime());
    }));
}

void UsartPeripheral::deliverDueRx(const sim::SimTimeNs now) {
    while (!rx_scheduled_.empty() && rx_scheduled_.front().arrival_ns <= now) {
        const TimedRxByte incoming = rx_scheduled_.front();
        rx_scheduled_.pop_front();
        if (rx_queue_.empty()) {
            rx_queue_.push_back(incoming.value);
            setRegister(isr, registerValue(isr) | incoming.error_flags);
            if (incoming.is_break) traceEvent("uart_break_rx");
            else traceEvent("uart_rx", {{"byte", std::to_string(incoming.value)}});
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
    const bool timed = baudTimingEnabled();
    if (timed) {
        const bool transmitter_empty = tx_queue_.empty();
        status = transmitter_empty ? (status | txe_flag | txfe_flag)
                                   : (status & ~(txe_flag | txfe_flag));
        status = tx_shift_active_ ? (status | busy_flag) : (status & ~busy_flag);
    } else {
        status |= txe_flag | txfe_flag;
        status &= ~busy_flag;
    }
    if (rx_queue_.empty()) {
        status = (status | rxfe_flag) & ~rxne_flag;
    } else {
        status = (status & ~rxfe_flag) | rxne_flag;
    }
    const std::uint32_t control = registerValue(cr1);
    const bool enabled = (control & ue) != 0U;
    status = (enabled && (control & te) != 0U) ? (status | teack_flag) : (status & ~teack_flag);
    status = (enabled && (control & re) != 0U) ? (status | reack_flag) : (status & ~reack_flag);
    status = cts_high_ ? (status | cts_flag) : (status & ~cts_flag);
    setRegister(isr, status);
    updateRts();
}

void UsartPeripheral::updateRts() {
    const bool should_assert = (registerValue(cr3) & rtse) != 0U &&
        (!rx_queue_.empty() || !rx_scheduled_.empty());
    if (should_assert == rts_asserted_) return;
    rts_asserted_ = should_assert;
    if (rts_callback_) rts_callback_(rts_asserted_);
}

void UsartPeripheral::signalInterruptIfEnabled() {
    const std::uint32_t control = registerValue(cr1);
    const std::uint32_t control3 = registerValue(cr3);
    const std::uint32_t status = registerValue(isr);
    const std::uint32_t receiver_errors = status & (parity_error | framing_error | noise_error);
    const bool pending = (((control & idleie) != 0U) && ((status & idle_flag) != 0U))
        || (((control & rxneie) != 0U) && ((status & rxne_flag) != 0U))
        || (((control & tcie) != 0U) && ((status & tc_flag) != 0U))
        || (((control & txeie) != 0U) && ((status & txe_flag) != 0U))
        || (((control & peie) != 0U) && receiver_errors != 0U)
        || (((control3 & eie) != 0U) && ((receiver_errors | (status & overrun_error)) != 0U))
        || (((control3 & ctsie) != 0U) && ((status & ctsif_flag) != 0U));
    setInterruptLevel(0, pending);
    if (pending && interrupt_callback_) {
        interrupt_callback_();
    }
}

void UsartPeripheral::signalDmaRequests() {
    if (dma_suppress_ || !dma_request_callback_) return;
    const std::uint32_t control = registerValue(cr3);
    const std::uint32_t status = registerValue(isr);
    // TX: DMAT (CR3.7) requests whenever TDR/FIFO has room. RX: DMAR (CR3.6)
    // requests while RXNE is set.
    if ((control & dmacr_tx) != 0U && (status & txe_flag) != 0U) {
        dma_request_callback_(true);
    }
    if ((control & dmacr_rx) != 0U && (status & rxne_flag) != 0U) {
        dma_request_callback_(false);
    }
}

void UsartPeripheral::scheduleIdle() {
    cancelIdle();
    if (!clock_enabled_ || eventLoop() == nullptr || rx_queue_.empty()) {
        return;
    }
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
    switch (idle_state_) {
    case IdleLineState::armed:
        idle_event_.cancel();
        idle_state_ = IdleLineState::disarmed;
        return;
    case IdleLineState::disarmed:
        return;
    }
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
    tx_shift_active_ = true;
    tx_break_active_ = true;
    tx_shift_byte_ = 0;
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
    tx_deadline_ns_ = at_ns;
    if (!clock_enabled_ || eventLoop() == nullptr) {
        const sim::SimTimeNs now = currentTime();
        tx_remaining_ns_ = at_ns > now ? at_ns - now : 0U;
        tx_paused_ = true;
        tx_event_.cancel();
        return;
    }
    static_cast<void>(tx_event_.scheduleAt(at_ns, [this]() {
        tx_event_.retireInvocation();
        completeTimedTx(currentTime());
    }));
}

void UsartPeripheral::completeTimedTx(const sim::SimTimeNs now) {
    if (!tx_shift_active_) return;
    if (tx_break_active_) traceEvent("uart_break_tx");
    else emitTxByte(tx_shift_byte_, now);
    tx_shift_active_ = false;
    tx_break_active_ = false;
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
            setRegister(isr, registerValue(isr) | tc_flag);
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
    tx_paused_ = false;
    tx_line_paused_ = false;
    tx_shift_active_ = false;
}

void UsartPeripheral::pauseTimedClock(const sim::SimTimeNs now) {
    if (tx_event_.pending()) {
        tx_remaining_ns_ = tx_deadline_ns_ > now ? tx_deadline_ns_ - now : 0U;
        tx_event_.cancel();
        tx_paused_ = true;
    }
    if (tx_line_event_.pending()) {
        tx_line_remaining_ns_ = tx_line_deadline_ns_ > now ? tx_line_deadline_ns_ - now : 0U;
        tx_line_event_.cancel();
        tx_line_paused_ = true;
    }
    if (rx_event_.pending()) {
        rx_pause_start_ns_ = now;
        rx_event_.cancel();
        rx_paused_ = true;
    }
    if (rx_line_event_.pending()) {
        rx_line_pause_start_ns_ = now;
        rx_line_event_.cancel();
        rx_line_paused_ = true;
    }
    if (idle_state_ == IdleLineState::armed) {
        idle_remaining_ns_ = idle_deadline_ns_ > now ? idle_deadline_ns_ - now : 0U;
        idle_event_.cancel();
        idle_state_ = IdleLineState::disarmed;
        idle_paused_ = true;
    }
}

void UsartPeripheral::resumeTimedClock(const sim::SimTimeNs now) {
    if (tx_paused_) {
        tx_paused_ = false;
        scheduleTx(now + tx_remaining_ns_);
    }
    if (tx_line_paused_) {
        tx_line_paused_ = false;
        scheduleTxLine(now + tx_line_remaining_ns_);
    }
    if (rx_paused_) {
        const sim::SimTimeNs delta = now - rx_pause_start_ns_;
        for (TimedRxByte& byte : rx_scheduled_) byte.arrival_ns += delta;
        rx_paused_ = false;
        scheduleTimedRx();
    }
    if (rx_line_paused_) {
        const sim::SimTimeNs delta = now - rx_line_pause_start_ns_;
        rx_line_start_ns_ += delta;
        rx_line_paused_ = false;
        if (rx_line_active_) {
            scheduleRxLineSample(
                rx_line_start_ns_ +
                ((static_cast<std::uint64_t>(rx_line_sample_) * 2U + 1U) * bitDurationNs()) / 2U
            );
        }
    }
    if (idle_paused_) {
        idle_paused_ = false;
        armIdle(now + idle_remaining_ns_);
    }
    if (!tx_shift_active_ && !tx_queue_.empty()) startNextTimedTx(now);
}

bool UsartPeripheral::txLineAt(const sim::SimTimeNs time_ns) const noexcept {
    if (!tx_shift_active_ || time_ns < tx_frame_start_ns_) return true;
    if (tx_break_active_) return false;
    const sim::SimTimeNs elapsed = time_ns - tx_frame_start_ns_;
    if (tx_frame_duration_ns_ == 0U || elapsed >= tx_frame_duration_ns_) return true;
    const sim::SimTimeNs bit = bitDurationNs();
    if (bit == 0U) return true;
    const std::uint32_t index = static_cast<std::uint32_t>(elapsed / bit);
    if (index == 0U) return false; // start bit
    const std::uint32_t count = dataBits();
    const std::uint32_t mask = (count >= 32U ? UINT32_MAX : (1U << count) - 1U);
    const std::uint32_t data = static_cast<std::uint32_t>(tx_shift_byte_) & mask;
    if (index <= count) {
        const bool msb_first = (registerValue(cr2) & (1U << 19U)) != 0U;
        const std::uint32_t shift = msb_first ? count - index : index - 1U;
        return ((data >> shift) & 1U) != 0U;
    }
    if ((registerValue(cr1) & pce) != 0U && index == count + 1U) {
        std::uint32_t ones = 0U;
        for (std::uint32_t bit_index = 0U; bit_index < count; ++bit_index) {
            ones += (data >> bit_index) & 1U;
        }
        const bool even_parity = (registerValue(cr1) & (1U << 9U)) == 0U;
        return even_parity ? (ones & 1U) != 0U : (ones & 1U) == 0U;
    }
    return true; // stop bit or idle
}

void UsartPeripheral::publishTxLine(const sim::SimTimeNs now) {
    const bool level = txLineAt(now);
    if (level == tx_line_level_) return;
    tx_line_level_ = level;
    if (tx_line_callback_) tx_line_callback_(level, now);
}

void UsartPeripheral::scheduleTxLine(const std::uint64_t at_ns) {
    tx_line_deadline_ns_ = at_ns;
    if (!clock_enabled_ || eventLoop() == nullptr) {
        const sim::SimTimeNs now = currentTime();
        tx_line_remaining_ns_ = at_ns > now ? at_ns - now : 0U;
        tx_line_paused_ = true;
        tx_line_event_.cancel();
        return;
    }
    static_cast<void>(tx_line_event_.scheduleAt(at_ns, [this]() {
        tx_line_event_.retireInvocation();
        txLineEvent(currentTime());
    }));
}

void UsartPeripheral::txLineEvent(const sim::SimTimeNs now) {
    if (!tx_shift_active_ || !clock_enabled_) return;
    publishTxLine(now);
    ++tx_line_boundary_;
    const sim::SimTimeNs bit = bitDurationNs();
    if (bit == 0U) return;
    const std::uint64_t next = tx_frame_start_ns_ +
        static_cast<std::uint64_t>(tx_line_boundary_) * bit;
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

void UsartPeripheral::rxLineEvent(const sim::SimTimeNs now) {
    static_cast<void>(now);
    if (!rx_line_active_ || !clock_enabled_) return;
    const sim::SimTimeNs bit = bitDurationNs();
    if (bit == 0U) {
        rx_line_active_ = false;
        return;
    }
    const std::uint32_t count = dataBits();
    const bool parity_enabled = (registerValue(cr1) & pce) != 0U;

    if (rx_line_sample_ == 0U) {
        if (rx_line_high_) { // false start
            rx_line_active_ = false;
            return;
        }
        ++rx_line_sample_;
    } else if (rx_line_sample_ <= count) {
        if (rx_line_high_) {
            rx_line_data_ |= 1U << (rx_line_sample_ - 1U);
        }
        ++rx_line_sample_;
    } else if (parity_enabled && rx_line_sample_ == count + 1U) {
        rx_line_parity_bit_ = rx_line_high_;
        ++rx_line_sample_;
    } else {
        std::uint32_t errors = 0U;
        if (!rx_line_high_) errors |= framing_error;
        if (parity_enabled) {
            std::uint32_t ones = 0U;
            for (std::uint32_t index = 0U; index < count; ++index) {
                ones += (rx_line_data_ >> index) & 1U;
            }
            if (rx_line_parity_bit_) ++ones;
            const bool even_parity = (registerValue(cr1) & (1U << 9U)) == 0U;
            if (even_parity ? (ones & 1U) != 0U : (ones & 1U) == 0U) {
                errors |= parity_error;
            }
        }
        const std::uint32_t mask = (count >= 32U ? UINT32_MAX : (1U << count) - 1U);
        rx_line_active_ = false;
        deliverLineRx(rx_line_data_ & mask, errors);
        return;
    }

    scheduleRxLineSample(
        rx_line_start_ns_ +
        ((static_cast<std::uint64_t>(rx_line_sample_) * 2U + 1U) * bit) / 2U
    );
}

void UsartPeripheral::deliverLineRx(const std::uint32_t data, const std::uint32_t error_flags) {
    if (rx_queue_.empty()) {
        rx_queue_.push_back(static_cast<std::uint8_t>(data & 0xffU));
        setRegister(isr, registerValue(isr) | error_flags);
        traceEvent("uart_rx", {{"byte", std::to_string(data & 0xffU)}});
    } else {
        setRegister(isr, registerValue(isr) | overrun_error);
        traceEvent("uart_overrun");
    }
    updateStatus();
    if (!rx_queue_.empty()) scheduleIdle();
    signalInterruptIfEnabled();
    signalDmaRequests();
}

void UsartPeripheral::emitTxByte(const std::uint8_t byte, const sim::SimTimeNs time_ns) {
    const UsartTxByte output{time_ns, byte};
    if (retain_tx_log_) tx_log_.push_back(output);
    traceEvent("uart_tx", {{"byte", std::to_string(byte)}});
    if (tx_callback_) tx_callback_(byte, output.time_ns);
}

} // namespace fil::stm32g4
