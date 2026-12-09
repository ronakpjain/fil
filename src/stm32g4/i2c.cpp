#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <utility>

namespace fil::stm32g4 {
namespace {

enum Reg : std::uint32_t {
    cr1 = 0x00U, cr2 = 0x04U, timingr = 0x10U,
    isr = 0x18U, icr = 0x1cU, rxdr = 0x24U, txdr = 0x28U,
};

enum IsrBit : std::uint32_t {
    txe = 1U << 0U, txis = 1U << 1U, rxne = 1U << 2U, addr = 1U << 3U,
    nackf = 1U << 4U, stopf = 1U << 5U, tc = 1U << 6U, tcr = 1U << 7U,
    berr = 1U << 8U, arlo = 1U << 9U, ovr = 1U << 10U, pecerr = 1U << 11U,
    timeout = 1U << 12U, busy_flag = 1U << 15U, dir = 1U << 16U,
    error_flags = berr | arlo | ovr | pecerr | timeout,
    // CR1 TXIE..TCIE (bits 1..6) align bit-for-bit with ISR TXIS..TC.
    event_irq_mask = txis | rxne | addr | nackf | stopf | tc,
};

enum CrBit : std::uint32_t {
    pe = 1U << 0U, errie = 1U << 7U, tx_dma = 1U << 14U, rx_dma = 1U << 15U,
    rd_wrn = 1U << 10U, add10 = 1U << 11U, start_bit = 1U << 13U,
    stop_bit = 1U << 14U, nack_bit = 1U << 15U,
    nbytes_shift = 16U, nbytes_mask = 0xffU << nbytes_shift,
    reload_bit = 1U << 24U, autoend_bit = 1U << 25U,
};

void flushWriteBuffer(
    const I2cPeripheral::TargetCallback& target_cb,
    const I2cPeripheral::WriteCallback& write_cb,
    std::vector<I2cTransaction>& log, const bool retain,
    const std::uint16_t address, std::vector<std::uint8_t>& buf, const sim::SimTimeNs now
) {
    if (buf.empty()) return;
    if (target_cb) static_cast<void>(target_cb(address, false, buf, now));
    if (write_cb) write_cb(buf, now);
    if (retain) log.push_back(I2cTransaction{now, address, false, buf});
    buf.clear();
}

} // namespace

I2cPeripheral::I2cPeripheral(
    std::string name, sim::EventLoop* const event_loop, sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x2c, event_loop, trace),
    event_(event_loop) {
    setResetValue(isr, txe);
    reset();
}

I2cPeripheral::~I2cPeripheral() = default;

void I2cPeripheral::setInputClockHz(const std::uint64_t frequency_hz) noexcept {
    if (frequency_hz == 0U) { setClockEnabled(false); return; }
    const bool was_gated = !clock_enabled_;
    input_clock_hz_ = frequency_hz;
    if (was_gated) setClockEnabled(true);
}

void I2cPeripheral::setClockEnabled(const bool enabled) {
    if (clock_enabled_ == enabled) return;
    clock_enabled_ = enabled;
    const sim::SimTimeNs now = currentTime();
    if (enabled) {
        if (event_paused_) {
            event_paused_ = false;
            armEvent(now + event_remaining_ns_);
        }
    } else if (event_.pending()) {
        event_remaining_ns_ = event_deadline_ns_ > now ? event_deadline_ns_ - now : 0U;
        event_paused_ = true;
        event_.cancel();
    }
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::setTargetAddress(const std::uint16_t address, const bool ten_bit) noexcept {
    configured_target_ = true;
    target_address_ = address;
    target_ten_bit_ = ten_bit;
}

void I2cPeripheral::setTargetReadData(const std::span<const std::uint8_t> data) {
    target_read_data_.assign(data.begin(), data.end());
}

void I2cPeripheral::setInterruptCallback(InterruptCallback cb) {
    interrupt_callback_ = std::move(cb);
    signalInterrupts();
}

void I2cPeripheral::setDmaRequestCallback(DmaRequestCallback cb) {
    dma_request_callback_ = std::move(cb);
    signalDmaRequests();
}

bool I2cPeripheral::busy() const noexcept {
    return state_ != State::idle || (registerValue(isr) & busy_flag) != 0U;
}

sim::SimTimeNs I2cPeripheral::sclPeriodNs() const noexcept {
    if (input_clock_hz_ == 0U) return 0U;
    const std::uint32_t t = registerValue(timingr);
    const std::uint64_t ticks = static_cast<std::uint64_t>(((t & 0xffU) + 1U)
        + (((t >> 8U) & 0xffU) + 1U)) * (((t >> 28U) & 0x0fU) + 1U);
    return (static_cast<std::uint64_t>(1'000'000'000U) * ticks + input_clock_hz_ - 1U)
        / input_clock_hz_;
}

sim::SimTimeNs I2cPeripheral::byteDurationNs() const noexcept { return sclPeriodNs() * 9U; }

sim::SimTimeNs I2cPeripheral::phaseDurationNs() noexcept {
    const sim::SimTimeNs stretch = clock_stretch_ns_ + stretch_remaining_ns_;
    stretch_remaining_ns_ = 0U;
    return byteDurationNs() + stretch;
}

std::uint32_t I2cPeripheral::loadRegister(
    const std::uint32_t word_offset, const mem::AccessContext&
) {
    if (word_offset == rxdr) {
        const std::uint32_t value = registerValue(rxdr);
        setRegister(isr, registerValue(isr) & ~rxne);
        if (state_ == State::read_wait) {
            state_ = State::read_phase;
            scheduleEvent(currentTime() + phaseDurationNs());
        }
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
        return value;
    }
    if (word_offset == isr) {
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
    }
    return registerValue(word_offset);
}

void I2cPeripheral::storeRegister(
    const std::uint32_t word_offset, const std::uint32_t previous,
    const std::uint32_t value, const std::uint32_t, const mem::AccessContext&
) {
    switch (word_offset) {
    case cr1:
        if ((value & pe) == 0U) onReset(); // RM0440 §39.4.6: PE=0 releases bus & resets flags.
        break;
    case cr2: {
        const bool req_start = (value & start_bit) != 0U;
        const bool req_stop = (value & stop_bit) != 0U;
        if ((value & nack_bit) != 0U) nack_pending_ = true;
        if (req_start && (registerValue(cr1) & pe) != 0U) {
            if (state_ != State::idle) {
                if (!current_read_) {
                    flushWriteBuffer(target_callback_, target_write_callback_, transactions_,
                        retain_transactions_, current_address_, write_buffer_, currentTime());
                }
                traceEvent("i2c_repeated_start", {{"address", std::to_string(current_address_)}});
                event_.cancel();
                event_paused_ = false;
                pending_read_.clear();
                stop_pending_ = nack_pending_ = target_nack_ = false;
                stretch_remaining_ns_ = 0U;
                setRegister(isr, registerValue(isr) & ~(tc | tcr));
            }
            const bool ten_bit = (value & add10) != 0U;
            const std::uint16_t address = ten_bit
                ? static_cast<std::uint16_t>(value & 0x03ffU)
                : static_cast<std::uint16_t>((value >> 1U) & 0x007fU);
            startTransaction((value & rd_wrn) != 0U, address, ten_bit,
                (value & autoend_bit) != 0U, (value & reload_bit) != 0U);
        }
        if (req_stop) {
            stop_pending_ = true;
            if (state_ == State::address_wait || state_ == State::write_wait
                || state_ == State::read_wait || state_ == State::nack_wait) {
                scheduleStop(currentTime());
            }
        }
        if ((registerValue(isr) & tcr) != 0U && state_ == State::nack_wait && !req_stop) {
            setRegister(isr, registerValue(isr) & ~tcr);
            autoend_ = (value & autoend_bit) != 0U;
            reload_ = (value & reload_bit) != 0U;
            nack_pending_ = target_nack_ = false;
            if (current_read_) {
                state_ = State::read_phase;
                scheduleEvent(currentTime() + phaseDurationNs());
            } else {
                state_ = State::write_wait;
                setRegister(isr, registerValue(isr) | txe | txis);
            }
        }
        setRegister(cr2, value & ~(start_bit | stop_bit | nack_bit));
        break;
    }
    case txdr: {
        const std::uint32_t nbytes = (registerValue(cr2) & nbytes_mask) >> nbytes_shift;
        if (nbytes != 0U && write_buffer_.size() < nbytes && !current_read_
            && (state_ == State::write_wait || state_ == State::address_wait)) {
            write_buffer_.push_back(static_cast<std::uint8_t>(value & 0xffU));
            setRegister(isr, registerValue(isr) & ~(txe | txis));
            state_ = State::write_phase;
            scheduleEvent(currentTime() + phaseDurationNs());
        }
        break;
    }
    case icr:
        setRegister(isr, registerValue(isr) & ~(value & (addr | nackf | stopf | error_flags)));
        setRegister(icr, 0U);
        break;
    case rxdr:
    case isr:
        setRegister(word_offset, previous);
        return;
    default:
        return;
    }
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::onReset() {
    event_.cancel();
    event_paused_ = false;
    event_remaining_ns_ = stretch_remaining_ns_ = 0U;
    state_ = State::idle;
    current_read_ = current_ten_bit_ = autoend_ = reload_ = false;
    stop_pending_ = nack_pending_ = target_nack_ = false;
    current_address_ = 0U;
    write_buffer_.clear();
    pending_read_.clear();
    setRegister(cr2, 0U);
    setRegister(isr, txe);
    updateStatus();
}

void I2cPeripheral::startTransaction(
    const bool read, const std::uint16_t address, const bool ten_bit,
    const bool autoend, const bool reload
) {
    current_read_ = read;
    current_address_ = address;
    current_ten_bit_ = ten_bit;
    autoend_ = autoend;
    reload_ = reload;
    stop_pending_ = nack_pending_ = target_nack_ = false;
    write_buffer_.clear();
    pending_read_.clear();
    state_ = State::start_phase;
    setRegister(isr, (registerValue(isr) | busy_flag) & ~(tc | tcr | dir));
    traceEvent("i2c_start", {{"address", std::to_string(address)}, {"read", read ? "1" : "0"}});
    scheduleEvent(currentTime() + sclPeriodNs());
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::scheduleEvent(const std::uint64_t at_ns) {
    event_deadline_ns_ = at_ns;
    if (!clock_enabled_ || eventLoop() == nullptr) {
        const sim::SimTimeNs now = currentTime();
        event_remaining_ns_ = at_ns > now ? at_ns - now : 0U;
        event_paused_ = true;
        event_.cancel();
        return;
    }
    armEvent(at_ns);
}

void I2cPeripheral::armEvent(const std::uint64_t at_ns) {
    event_deadline_ns_ = at_ns;
    if (eventLoop() == nullptr) return;
    static_cast<void>(event_.scheduleAt(at_ns, [this]() {
        event_.retireInvocation();
        processDeadline(currentTime());
    }));
}

void I2cPeripheral::processDeadline(const sim::SimTimeNs now) {
    const auto notify = [this]() {
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
    };
    const auto nack_and_stop = [this, now, &notify]() {
        // RM0440 §39.4.4: a received NACK terminates with an automatic STOP.
        target_nack_ = true;
        setRegister(isr, registerValue(isr) | nackf);
        traceEvent("i2c_nack", {{"address", std::to_string(current_address_)}});
        state_ = State::nack_wait;
        scheduleStop(now);
        notify();
    };

    switch (state_) {
    case State::start_phase:
        state_ = State::address_phase;
        scheduleEvent(now + phaseDurationNs());
        updateStatus();
        return;
    case State::address_phase: {
        const std::uint16_t mask = current_ten_bit_ ? 0x03ffU : 0x007fU;
        const bool match = !configured_target_ || (current_ten_bit_ == target_ten_bit_
            && (current_address_ & mask) == (target_address_ & mask));
        bool ack = match && target_acknowledge_;
        if (ack && current_read_) {
            if (target_callback_) {
                const I2cTargetResponse resp = target_callback_(current_address_, true, {}, now);
                ack = resp.acknowledge;
                stretch_remaining_ns_ += resp.stretch_ns;
                pending_read_.assign(resp.data.begin(), resp.data.end());
            }
            if (ack && pending_read_.empty()) {
                pending_read_.assign(target_read_data_.begin(), target_read_data_.end());
            }
        }
        if (!ack) { nack_and_stop(); return; }
        traceEvent("i2c_address", {
            {"address", std::to_string(current_address_)},
            {"read", current_read_ ? "1" : "0"},
        });
        if (current_read_) {
            const std::uint32_t nbytes = (registerValue(cr2) & nbytes_mask) >> nbytes_shift;
            if (!reload_ && nbytes != 0U) {
                if (pending_read_.size() > nbytes) pending_read_.resize(nbytes);
                while (pending_read_.size() < nbytes) pending_read_.push_back(0xffU);
            }
            state_ = State::read_phase;
            scheduleEvent(now + phaseDurationNs());
            updateStatus();
            return;
        }
        state_ = State::address_wait;
        setRegister(isr, registerValue(isr) | txe | txis);
        notify();
        return;
    }
    case State::write_phase: {
        if (!target_acknowledge_ || target_nack_) { nack_and_stop(); return; }
        const std::uint8_t byte = write_buffer_.empty() ? 0U : write_buffer_.back();
        traceEvent("i2c_write", {{"byte", std::to_string(byte)}});
        const std::uint32_t nbytes = (registerValue(cr2) & nbytes_mask) >> nbytes_shift;
        const bool done = nbytes != 0U && write_buffer_.size() >= nbytes;
        if (stop_pending_ || (done && autoend_ && !reload_)) { scheduleStop(now); return; }
        if (done) {
            if (reload_) {
                flushWriteBuffer(target_callback_, target_write_callback_, transactions_,
                    retain_transactions_, current_address_, write_buffer_, now);
            }
            setRegister(isr, (registerValue(isr) & ~(txe | txis)) | (reload_ ? tcr : tc));
            state_ = State::nack_wait;
        } else {
            state_ = State::write_wait;
            setRegister(isr, registerValue(isr) | txe | txis);
        }
        notify();
        return;
    }
    case State::read_phase: {
        if (target_nack_ || !target_acknowledge_) { nack_and_stop(); return; }
        const std::uint8_t byte = pending_read_.empty() ? 0xffU : pending_read_.front();
        if (!pending_read_.empty()) pending_read_.pop_front();
        setRegister(rxdr, byte);
        setRegister(isr, registerValue(isr) | rxne);
        traceEvent("i2c_read", {{"byte", std::to_string(byte)}});
        const bool final_nack = nack_pending_;
        nack_pending_ = false;
        if (final_nack || pending_read_.empty()) {
            if (autoend_ && !reload_) { scheduleStop(now); return; }
            setRegister(isr, registerValue(isr) | (reload_ ? tcr : tc));
            state_ = State::nack_wait;
        } else {
            state_ = State::read_wait;
        }
        notify();
        return;
    }
    case State::stop_phase:
        finishTransaction(now, true);
        return;
    default:
        return;
    }
}

void I2cPeripheral::scheduleStop(const sim::SimTimeNs now) {
    if (state_ == State::stop_phase) return;
    state_ = State::stop_phase;
    const sim::SimTimeNs stretch = clock_stretch_ns_ + stretch_remaining_ns_;
    stretch_remaining_ns_ = 0U;
    scheduleEvent(now + sclPeriodNs() + stretch);
    updateStatus();
}

void I2cPeripheral::finishTransaction(const sim::SimTimeNs now, const bool generate_stop) {
    if (!current_read_ && !write_buffer_.empty()) {
        if (target_callback_) {
            static_cast<void>(target_callback_(current_address_, false, write_buffer_, now));
        }
        if (target_write_callback_) target_write_callback_(write_buffer_, now);
    }
    if (retain_transactions_ && (current_read_ || !write_buffer_.empty())) {
        transactions_.push_back(I2cTransaction{now, current_address_, current_read_, write_buffer_});
    }
    if (generate_stop) {
        setRegister(isr, (registerValue(isr) & ~(tc | tcr)) | stopf);
        traceEvent("i2c_stop", {{"address", std::to_string(current_address_)}});
    }
    state_ = State::idle;
    current_read_ = autoend_ = reload_ = stop_pending_ = nack_pending_ = target_nack_ = false;
    stretch_remaining_ns_ = 0U;
    write_buffer_.clear();
    pending_read_.clear();
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::updateStatus() {
    std::uint32_t status = registerValue(isr) & ~dir;
    status = state_ != State::idle ? (status | busy_flag) : (status & ~busy_flag);
    setRegister(isr, status);
}

void I2cPeripheral::signalInterrupts() {
    const std::uint32_t control = registerValue(cr1);
    const std::uint32_t status = registerValue(isr);
    const bool event_pending = (control & status & event_irq_mask) != 0U;
    const bool error_pending = (control & errie) != 0U && (status & error_flags) != 0U;
    setInterruptLevel(0, event_pending);
    setInterruptLevel(1, error_pending);
    if ((event_pending || error_pending) && interrupt_callback_) interrupt_callback_();
}

void I2cPeripheral::signalDmaRequests() {
    if (dma_suppress_ || !dma_request_callback_) return;
    const std::uint32_t control = registerValue(cr1);
    const std::uint32_t status = registerValue(isr);
    if ((control & tx_dma) != 0U && (status & txis) != 0U) dma_request_callback_(true);
    if ((control & rx_dma) != 0U && (status & rxne) != 0U) dma_request_callback_(false);
}

} // namespace fil::stm32g4
