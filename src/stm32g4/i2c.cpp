#include "fil/stm32g4/peripheral.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t timingr = 0x10;
constexpr std::uint32_t isr = 0x18;
constexpr std::uint32_t icr = 0x1c;
constexpr std::uint32_t rxdr = 0x24;
constexpr std::uint32_t txdr = 0x28;

constexpr std::uint32_t txe = 1U << 0U;
constexpr std::uint32_t txis = 1U << 1U;
constexpr std::uint32_t rxne = 1U << 2U;
constexpr std::uint32_t addr = 1U << 3U;
constexpr std::uint32_t nackf = 1U << 4U;
constexpr std::uint32_t stopf = 1U << 5U;
constexpr std::uint32_t tc = 1U << 6U;
constexpr std::uint32_t tcr = 1U << 7U;
constexpr std::uint32_t berr = 1U << 8U;
constexpr std::uint32_t arlo = 1U << 9U;
constexpr std::uint32_t ovr = 1U << 10U;
constexpr std::uint32_t pecerr = 1U << 11U;
constexpr std::uint32_t timeout = 1U << 12U;
constexpr std::uint32_t busy_flag = 1U << 15U;
constexpr std::uint32_t dir = 1U << 16U;

constexpr std::uint32_t pe = 1U << 0U;
constexpr std::uint32_t txie = 1U << 1U;
constexpr std::uint32_t rxie = 1U << 2U;
constexpr std::uint32_t addrie = 1U << 3U;
constexpr std::uint32_t nackie = 1U << 4U;
constexpr std::uint32_t stopie = 1U << 5U;
constexpr std::uint32_t tcie = 1U << 6U;
constexpr std::uint32_t errie = 1U << 7U;
constexpr std::uint32_t tx_dma = 1U << 14U;
constexpr std::uint32_t rx_dma = 1U << 15U;

constexpr std::uint32_t rd_wrn = 1U << 10U;
constexpr std::uint32_t add10 = 1U << 11U;
constexpr std::uint32_t start_bit = 1U << 13U;
constexpr std::uint32_t stop_bit = 1U << 14U;
constexpr std::uint32_t nack_bit = 1U << 15U;
// RM0440 §41.7.2: NBYTES is bits 23:16, RELOAD is bit 24 and AUTOEND bit 25.
constexpr std::uint32_t nbytes_shift = 16U;
constexpr std::uint32_t nbytes_mask = 0xffU << nbytes_shift;
constexpr std::uint32_t reload_bit = 1U << 24U;
constexpr std::uint32_t autoend_bit = 1U << 25U;

constexpr std::uint32_t error_flags = berr | arlo | ovr | pecerr | timeout;

} // namespace

I2cPeripheral::I2cPeripheral(
    std::string name,
    sim::EventLoop* const event_loop,
    sim::TraceRecorder* const trace
) : RegisterPeripheral(std::move(name), 0x2c, event_loop, trace),
    event_(event_loop) {
    setResetValue(isr, txe);
    reset();
}

I2cPeripheral::~I2cPeripheral() = default;

void I2cPeripheral::setInputClockHz(const std::uint64_t frequency_hz) noexcept {
    if (frequency_hz == 0U) {
        setClockEnabled(false);
        return;
    }
    const bool was_gated = !clock_enabled_;
    input_clock_hz_ = frequency_hz;
    if (was_gated) setClockEnabled(true);
}

void I2cPeripheral::setClockEnabled(const bool enabled) {
    if (clock_enabled_ == enabled) return;
    clock_enabled_ = enabled;
    const sim::SimTimeNs now = currentTime();
    if (enabled) resumePhaseClock(now);
    else pausePhaseClock(now);
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::pausePhaseClock(const sim::SimTimeNs now) {
    if (!event_.pending()) return;
    event_remaining_ns_ = event_deadline_ns_ > now ? event_deadline_ns_ - now : 0U;
    event_paused_ = true;
    event_.cancel();
}

void I2cPeripheral::resumePhaseClock(const sim::SimTimeNs now) {
    if (!event_paused_) return;
    event_paused_ = false;
    armEvent(now + event_remaining_ns_);
}

void I2cPeripheral::setTargetAddress(const std::uint16_t address, const bool ten_bit) noexcept {
    configured_target_ = true;
    target_address_ = address;
    target_ten_bit_ = ten_bit;
}

void I2cPeripheral::setTargetReadData(const std::span<const std::uint8_t> data) {
    target_read_data_.assign(data.begin(), data.end());
}

void I2cPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
    signalInterrupts();
}

void I2cPeripheral::setDmaRequestCallback(DmaRequestCallback callback) {
    dma_request_callback_ = std::move(callback);
    signalDmaRequests();
}

bool I2cPeripheral::busy() const noexcept {
    return state_ != State::idle || (registerValue(isr) & busy_flag) != 0U;
}

sim::SimTimeNs I2cPeripheral::sclPeriodNs() const noexcept {
    const std::uint32_t timing = registerValue(timingr);
    const std::uint32_t presc = ((timing >> 28U) & 0x0fU) + 1U;
    const std::uint32_t scll = ((timing >> 0U) & 0xffU) + 1U;
    const std::uint32_t sclh = ((timing >> 8U) & 0xffU) + 1U;
    const std::uint32_t ticks = (scll + sclh) * presc;
    if (input_clock_hz_ == 0U) return 0U;
    const std::uint64_t numerator = static_cast<std::uint64_t>(1'000'000'000U) * ticks;
    return (numerator + input_clock_hz_ - 1U) / input_clock_hz_;
}

sim::SimTimeNs I2cPeripheral::byteDurationNs() const noexcept {
    return sclPeriodNs() * 9U;
}

sim::SimTimeNs I2cPeripheral::takeStretch() noexcept {
    const sim::SimTimeNs stretch = clock_stretch_ns_ + stretch_remaining_ns_;
    stretch_remaining_ns_ = 0U;
    return stretch;
}

sim::SimTimeNs I2cPeripheral::phaseDurationNs() noexcept {
    return byteDurationNs() + takeStretch();
}

std::uint32_t I2cPeripheral::loadRegister(
    const std::uint32_t word_offset,
    const mem::AccessContext& context
) {
    static_cast<void>(context);
    if (word_offset == rxdr) {
        const std::uint32_t value = registerValue(rxdr);
        setRegister(isr, registerValue(isr) & ~rxne);
        if (state_ == State::read_wait) {
            // Another byte remains in this NBYTES segment.
            beginReadPhase(currentTime());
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
    const std::uint32_t word_offset,
    const std::uint32_t previous,
    const std::uint32_t value,
    const std::uint32_t write_mask,
    const mem::AccessContext& context
) {
    static_cast<void>(previous);
    static_cast<void>(write_mask);
    static_cast<void>(context);
    if (word_offset == cr1) {
        if ((value & pe) == 0U) {
            // RM0440 §39.4.6: PE=0 releases the bus and resets every status
            // flag plus CR2 START/STOP/NACK/PECBYTE.
            event_.cancel();
            event_paused_ = false;
            event_remaining_ns_ = 0U;
            state_ = State::idle;
            write_buffer_.clear();
            pending_read_.clear();
            current_read_ = false;
            autoend_ = false;
            reload_ = false;
            stop_pending_ = false;
            nack_pending_ = false;
            target_nack_ = false;
            stretch_remaining_ns_ = 0U;
            setRegister(cr2, 0U);
            setRegister(isr, txe);
        }
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
    } else if (word_offset == cr2) {
        const bool requested_start = (value & start_bit) != 0U;
        const bool requested_stop = (value & stop_bit) != 0U;
        const bool requested_nack = (value & nack_bit) != 0U;
        if (requested_nack) nack_pending_ = true;
        if (requested_start && (registerValue(cr1) & pe) != 0U) {
            // RM0440 §39.4.4: a repeated START is legal while the bus is
            // active. Finish the current address/data segment without a STOP,
            // keep BUSY asserted, and begin the new address phase.
            if (state_ != State::idle) {
                if (!current_read_ && !write_buffer_.empty()) {
                    if (target_callback_) {
                        static_cast<void>(target_callback_(
                            current_address_, false, write_buffer_, currentTime()
                        ));
                    }
                    if (target_write_callback_) target_write_callback_(write_buffer_, currentTime());
                    if (retain_transactions_) {
                        transactions_.push_back(I2cTransaction{
                            currentTime(), current_address_, false, write_buffer_
                        });
                    }
                    write_buffer_.clear();
                }
                traceEvent("i2c_repeated_start", {
                    {"address", std::to_string(current_address_)},
                });
                event_.cancel();
                event_paused_ = false;
                pending_read_.clear();
                stop_pending_ = false;
                nack_pending_ = false;
                target_nack_ = false;
                stretch_remaining_ns_ = 0U;
                setRegister(isr, registerValue(isr) & ~(tc | tcr));
            }
            const std::uint32_t raw_address = value & 0x03ffU;
            const bool read = (value & rd_wrn) != 0U;
            const bool ten_bit = (value & add10) != 0U;
            // RM0440 §39.9.2: in 7-bit mode SADD[7:1] holds the address and
            // SADD[0] is the R/W bit, so HAL-style values are addr << 1.
            const std::uint16_t address = ten_bit
                ? static_cast<std::uint16_t>(raw_address)
                : static_cast<std::uint16_t>((raw_address >> 1U) & 0x007fU);
            startTransaction(read, address, ten_bit,
                (value & autoend_bit) != 0U, (value & reload_bit) != 0U);
        }
        if (requested_stop) {
            stop_pending_ = true;
            if (state_ == State::address_wait || state_ == State::write_wait ||
                state_ == State::read_wait || state_ == State::nack_wait) {
                scheduleStop(currentTime());
            }
        }
        // RELOAD segment boundary: NBYTES rewritten while TCR is set releases
        // the stretched bus and starts the next segment.
        if ((registerValue(isr) & tcr) != 0U &&
            (state_ == State::nack_wait) && !requested_stop) {
            setRegister(isr, registerValue(isr) & ~tcr);
            autoend_ = (value & autoend_bit) != 0U;
            reload_ = (value & reload_bit) != 0U;
            nack_pending_ = false;
            target_nack_ = false;
            if (current_read_) {
                beginReadPhase(currentTime());
            } else {
                state_ = State::write_wait;
                setRegister(isr, registerValue(isr) | txe | txis);
            }
        }
        setRegister(cr2, value & ~(start_bit | stop_bit | nack_bit));
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
    } else if (word_offset == txdr) {
        const std::uint32_t nbytes = (registerValue(cr2) & nbytes_mask) >> nbytes_shift;
        const bool transfer_room = nbytes != 0U && write_buffer_.size() < nbytes;
        if (transfer_room &&
            (state_ == State::write_wait || state_ == State::address_wait) &&
            !current_read_) {
            write_buffer_.push_back(static_cast<std::uint8_t>(value & 0xffU));
            setRegister(isr, registerValue(isr) & ~(txe | txis));
            if (state_ == State::address_wait) state_ = State::write_wait;
            beginWritePhase(currentTime());
        }
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
    } else if (word_offset == icr) {
        constexpr std::uint32_t clearable =
            addr | nackf | stopf | berr | arlo | ovr | pecerr | timeout;
        setRegister(isr, registerValue(isr) & ~(value & clearable));
        setRegister(icr, 0U);
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
    } else if (word_offset == rxdr || word_offset == isr) {
        setRegister(word_offset, previous);
    }
}

void I2cPeripheral::onReset() {
    event_.cancel();
    event_paused_ = false;
    event_remaining_ns_ = 0U;
    state_ = State::idle;
    current_read_ = false;
    current_address_ = 0U;
    current_ten_bit_ = false;
    autoend_ = false;
    reload_ = false;
    stop_pending_ = false;
    nack_pending_ = false;
    target_nack_ = false;
    write_buffer_.clear();
    pending_read_.clear();
    stretch_remaining_ns_ = 0U;
    setRegister(cr2, 0U);
    setRegister(isr, txe);
    updateStatus();
}

void I2cPeripheral::startTransaction(
    const bool read,
    const std::uint16_t address,
    const bool ten_bit,
    const bool autoend,
    const bool reload
) {
    current_read_ = read;
    current_address_ = address;
    current_ten_bit_ = ten_bit;
    autoend_ = autoend;
    reload_ = reload;
    stop_pending_ = false;
    nack_pending_ = false;
    target_nack_ = false;
    write_buffer_.clear();
    pending_read_.clear();
    state_ = State::start_phase;
    // RM0440 §39.4.4: BUSY covers START through STOP. ADDR/DIR are target-mode
    // flags and are not raised by controller transactions.
    setRegister(isr, (registerValue(isr) | busy_flag) & ~(tc | tcr | dir));
    traceEvent("i2c_start", {
        {"address", std::to_string(address)},
        {"read", read ? "1" : "0"},
    });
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
    switch (state_) {
    case State::start_phase: beginAddressPhase(now); break;
    case State::address_phase: completeAddressPhase(now); break;
    case State::write_phase: completeWritePhase(now); break;
    case State::read_phase: completeReadPhase(now); break;
    case State::stop_phase: finishTransaction(now, true); break;
    default: break;
    }
}

bool I2cPeripheral::targetMatches(const std::uint16_t address, const bool ten_bit) const noexcept {
    if (!configured_target_) return true;
    if (ten_bit != target_ten_bit_) return false;
    const std::uint16_t mask = ten_bit ? 0x03ffU : 0x007fU;
    return (address & mask) == (target_address_ & mask);
}

void I2cPeripheral::rememberReadData() {
    if (!pending_read_.empty()) return;
    pending_read_.assign(target_read_data_.begin(), target_read_data_.end());
}

void I2cPeripheral::beginAddressPhase(const sim::SimTimeNs now) {
    state_ = State::address_phase;
    scheduleEvent(now + phaseDurationNs());
    updateStatus();
}

void I2cPeripheral::completeAddressPhase(const sim::SimTimeNs now) {
    bool acknowledged = targetMatches(current_address_, current_ten_bit_) && target_acknowledge_;
    if (!acknowledged) {
        target_nack_ = true;
        setRegister(isr, registerValue(isr) | nackf);
        traceEvent("i2c_nack", {{"address", std::to_string(current_address_)}});
        // RM0440 §39.4.4: a received NACK terminates the transfer with an
        // automatic STOP even when AUTOEND is clear.
        state_ = State::nack_wait;
        scheduleStop(now);
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
        return;
    }

    if (current_read_) {
        if (target_callback_) {
            const I2cTargetResponse response =
                target_callback_(current_address_, true, {}, now);
            acknowledged = response.acknowledge;
            stretch_remaining_ns_ += response.stretch_ns;
            pending_read_.assign(response.data.begin(), response.data.end());
        }
        if (acknowledged) rememberReadData();
        if (!acknowledged) {
            target_nack_ = true;
            setRegister(isr, registerValue(isr) | nackf);
            traceEvent("i2c_nack", {{"address", std::to_string(current_address_)}});
            state_ = State::nack_wait;
            scheduleStop(now);
            updateStatus();
            signalInterrupts();
            signalDmaRequests();
            return;
        }
        // RM0440 §39.7.2: NBYTES bounds the number of received bytes. RELOAD
        // segments re-program NBYTES, so only the non-reload case is bounded
        // here.
        const std::uint32_t nbytes = (registerValue(cr2) & nbytes_mask) >> nbytes_shift;
        if (!reload_ && nbytes != 0U) {
            if (pending_read_.size() > nbytes) pending_read_.resize(nbytes);
            // An unacknowledged/absent target leaves the SDA line high.
            while (pending_read_.size() < nbytes) pending_read_.push_back(0xffU);
        }
        traceEvent("i2c_address", {
            {"address", std::to_string(current_address_)},
            {"read", "1"},
        });
        // A controller receiver begins clocking data as soon as the address is
        // acknowledged; there is no ADDR flag to clear in master mode.
        beginReadPhase(now);
        return;
    }

    state_ = State::address_wait;
    traceEvent("i2c_address", {
        {"address", std::to_string(current_address_)},
        {"read", "0"},
    });
    setRegister(isr, registerValue(isr) | txe | txis);
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::beginWritePhase(const sim::SimTimeNs now) {
    state_ = State::write_phase;
    scheduleEvent(now + phaseDurationNs());
    updateStatus();
}

void I2cPeripheral::completeWritePhase(const sim::SimTimeNs now) {
    const bool acknowledged = target_acknowledge_ && !target_nack_;
    if (!acknowledged) {
        target_nack_ = true;
        setRegister(isr, registerValue(isr) | nackf);
        traceEvent("i2c_nack", {{"address", std::to_string(current_address_)}});
        state_ = State::nack_wait;
        scheduleStop(now); // a received NACK always terminates with STOP
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
        return;
    }

    const std::uint8_t byte = write_buffer_.empty() ? 0U : write_buffer_.back();
    traceEvent("i2c_write", {{"byte", std::to_string(byte)}});
    // RM0440 §39.4.4/§39.7.2: NBYTES counts the bytes of the current segment.
    const std::uint32_t nbytes = (registerValue(cr2) & nbytes_mask) >> nbytes_shift;
    const bool nbytes_complete = nbytes != 0U && write_buffer_.size() >= nbytes;
    if (stop_pending_) {
        scheduleStop(now);
        return;
    }
    if (nbytes_complete) {
        if (autoend_ && !reload_) {
            // AUTOEND generates STOP at NBYTES; STOPF is raised, TC is not.
            scheduleStop(now);
            return;
        }
        if (reload_) {
            // Segment complete with RELOAD=1: stretch the bus and raise TCR.
            // The programmed target receives each segment as it completes.
            if (target_callback_) {
                static_cast<void>(target_callback_(
                    current_address_, false, write_buffer_, now
                ));
            }
            if (target_write_callback_) target_write_callback_(write_buffer_, now);
            if (retain_transactions_) {
                transactions_.push_back(I2cTransaction{
                    now, current_address_, false, write_buffer_
                });
            }
            write_buffer_.clear();
            setRegister(isr, (registerValue(isr) & ~(txe | txis)) | tcr);
            state_ = State::nack_wait;
            updateStatus();
            signalInterrupts();
            signalDmaRequests();
            return;
        }
        // Software-end transfer: TC is set when NBYTES have been transferred.
        setRegister(isr, (registerValue(isr) & ~(txe | txis)) | tc);
        state_ = State::nack_wait;
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
        return;
    }
    state_ = State::write_wait;
    setRegister(isr, registerValue(isr) | txe | txis);
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::beginReadPhase(const sim::SimTimeNs now) {
    state_ = State::read_phase;
    scheduleEvent(now + phaseDurationNs());
    updateStatus();
}

void I2cPeripheral::completeReadPhase(const sim::SimTimeNs now) {
    if (target_nack_ || !target_acknowledge_) {
        setRegister(isr, registerValue(isr) | nackf);
        traceEvent("i2c_nack", {{"address", std::to_string(current_address_)}});
        state_ = State::nack_wait;
        scheduleStop(now);
        updateStatus();
        signalInterrupts();
        signalDmaRequests();
        return;
    }

    // The simulated bus floats high when the scripted target supplies no data.
    const std::uint8_t byte = pending_read_.empty() ? 0xffU : pending_read_.front();
    if (!pending_read_.empty()) pending_read_.pop_front();
    setRegister(rxdr, byte);
    setRegister(isr, registerValue(isr) | rxne);
    traceEvent("i2c_read", {{"byte", std::to_string(byte)}});

    const bool final_nack = nack_pending_;
    nack_pending_ = false;
    const bool segment_complete = final_nack || pending_read_.empty();
    if (segment_complete) {
        if (autoend_ && !reload_) {
            // The controller NACKs its final byte; NACKF tracks a NACK received
            // from the target, not the controller's own NACK.
            scheduleStop(now);
            return;
        }
        if (reload_) {
            setRegister(isr, registerValue(isr) | tcr);
        } else {
            // Software-end transfer: TC denotes NBYTES transferred.
            setRegister(isr, registerValue(isr) | tc);
        }
        state_ = State::nack_wait;
    } else {
        state_ = State::read_wait;
    }
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::scheduleStop(const sim::SimTimeNs now) {
    if (state_ == State::stop_phase) return;
    state_ = State::stop_phase;
    scheduleEvent(now + sclPeriodNs() + takeStretch());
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
        // RM0440 §39.7.2: STOPF marks the STOP; TC/TCR are cleared by STOP.
        setRegister(isr, (registerValue(isr) & ~(tc | tcr)) | stopf);
        traceEvent("i2c_stop", {{"address", std::to_string(current_address_)}});
    }
    state_ = State::idle;
    current_read_ = false;
    autoend_ = false;
    reload_ = false;
    stop_pending_ = false;
    nack_pending_ = false;
    target_nack_ = false;
    write_buffer_.clear();
    pending_read_.clear();
    stretch_remaining_ns_ = 0U;
    updateStatus();
    signalInterrupts();
    signalDmaRequests();
}

void I2cPeripheral::updateStatus() {
    std::uint32_t status = registerValue(isr);
    // BUSY spans START through STOP, including a NACK wait.
    status = state_ != State::idle ? (status | busy_flag) : (status & ~busy_flag);
    // DIR is a target-mode flag only.
    status &= ~dir;
    setRegister(isr, status);
}

void I2cPeripheral::signalInterrupts() {
    const std::uint32_t control = registerValue(cr1);
    const std::uint32_t status = registerValue(isr);
    const bool event_pending = (((control & txie) != 0U) && ((status & txis) != 0U))
        || (((control & rxie) != 0U) && ((status & rxne) != 0U))
        || (((control & addrie) != 0U) && ((status & addr) != 0U))
        || (((control & nackie) != 0U) && ((status & nackf) != 0U))
        || (((control & stopie) != 0U) && ((status & stopf) != 0U))
        || (((control & tcie) != 0U) && ((status & tc) != 0U));
    const bool error_pending = ((control & errie) != 0U) && ((status & error_flags) != 0U);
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
