#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

// Spec-backed checks for the STM32G4 I2C controller.
// Source: RM0440 Rev 9 chapter 41. Register offsets: CR1 0x00, CR2 0x04,
// TIMINGR 0x10, ISR 0x18, ICR 0x1C, RXDR 0x24, TXDR 0x28. CR2.AUTOEND is
// bit25, NBYTES bits 23:16, RELOAD bit24. In 7-bit mode SADD[7:1] carries the
// address, so software writes `addr << 1`. ADDR/DIR are target-mode flags and
// are not raised by controller transactions.
// Conflicts are recorded in CONFLICTS.md.

namespace {

constexpr auto byte = fil::mem::AccessSize::byte;
constexpr auto word = fil::mem::AccessSize::word;
constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t timingr = 0x10;
constexpr std::uint32_t isr = 0x18;
constexpr std::uint32_t rxdr = 0x24;
constexpr std::uint32_t txdr = 0x28;

constexpr std::uint32_t pe_enable = 1U << 0U;
constexpr std::uint32_t txis = 1U << 1U;
constexpr std::uint32_t addr_flag = 1U << 3U;
constexpr std::uint32_t nackie = 1U << 4U;
constexpr std::uint32_t nackf = 1U << 4U;
constexpr std::uint32_t stopf = 1U << 5U;
constexpr std::uint32_t tc = 1U << 6U;
constexpr std::uint32_t tcr = 1U << 7U;
constexpr std::uint32_t arlo = 1U << 9U;
constexpr std::uint32_t busy_flag = 1U << 15U;
constexpr std::uint32_t dir_flag = 1U << 16U;

constexpr std::uint32_t rd_wrn = 1U << 10U;
constexpr std::uint32_t start_bit = 1U << 13U;
constexpr std::uint32_t stop_bit = 1U << 14U;
constexpr std::uint32_t reload = 1U << 24U;
constexpr std::uint32_t autoend = 1U << 25U;

std::uint32_t addressWrite(const std::uint16_t address, const std::uint32_t nbytes) {
    return (static_cast<std::uint32_t>(address) << 1U) | (nbytes << 16U);
}

void configure(fil::stm32g4::I2cPeripheral& i2c) {
    i2c.setInputClockHz(16'000'000U);
    // PRESC=0, SCLL=10, SCLH=10 -> 20 input clocks per SCL period.
    ASSERT_TRUE(i2c.write(timingr, word, 0x0909U, write_context));
    ASSERT_TRUE(i2c.write(cr1, word, pe_enable, write_context));
    ASSERT_EQ(i2c.sclPeriodNs(), 1'250U);
    ASSERT_EQ(i2c.byteDurationNs(), 11'250U);
}

// Spec: RM0440 §41.4.4/§41.7.2-3: TIMINGR SCLL/SCLH/PRESC set SCL timing;
// CR2 programs SADD[7:1], NBYTES and START. A controller transmitter waits for
// TXIS rather than ADDR, TC is set when NBYTES is transferred with AUTOEND=0,
// and STOP clears TC and raises STOPF. Nine SCL periods per byte (8 data + ACK).
TEST(I2cTest, WriteTransactionUsesSclTimingAndStopsCleanly) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x42U);
    std::vector<std::uint8_t> written;
    i2c.setTargetWriteCallback([&](std::span<const std::uint8_t> data, std::uint64_t) {
        written.assign(data.begin(), data.end());
    });
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word, addressWrite(0x42U, 1U) | start_bit, write_context));
    EXPECT_TRUE(i2c.busy());
    EXPECT_NE(i2c.peekRegister(isr) & busy_flag, 0U);

    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & txis, 0U) << "controller TXIS requests the first byte";
    EXPECT_EQ(i2c.peekRegister(isr) & addr_flag, 0U) << "ADDR is a target-mode flag";
    EXPECT_EQ(i2c.peekRegister(isr) & dir_flag, 0U) << "DIR is a target-mode flag";

    ASSERT_TRUE(i2c.write(txdr, byte, 0x5aU, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & tc, 0U) << "TC sets when NBYTES is transferred";
    EXPECT_TRUE(i2c.busy()) << "BUSY remains until STOP";

    ASSERT_TRUE(i2c.write(cr2, word, stop_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    EXPECT_EQ(i2c.peekRegister(isr) & tc, 0U) << "STOP clears TC";
    EXPECT_FALSE(i2c.busy());
    ASSERT_EQ(written, (std::vector<std::uint8_t>{0x5aU}));
    ASSERT_EQ(i2c.transactions().size(), 1U);
    EXPECT_EQ(i2c.transactions().front().address, 0x42U);
    EXPECT_FALSE(i2c.transactions().front().read);
}

// Spec: RM0440 §41.4.4/§41.7.2/§41.7.4: RD_WRN bit10, NBYTES bits 23:16,
// AUTOEND bit25. In automatic-end read mode the controller NACKs its last byte
// and generates STOP: STOPF sets, TC does not, and NACKF stays clear because
// NACKF reports a NACK received from the target. Clock stretching is
// target-driven.
TEST(I2cTest, ReadTransactionHonorsClockStretchAndNacksTheLastByte) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x33U);
    const std::array<std::uint8_t, 2> target_data{0x11U, 0x22U};
    i2c.setTargetReadData(target_data);
    i2c.setClockStretch(500U);
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word,
        addressWrite(0x33U, 2U) | rd_wrn | autoend | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time + 500U).events_executed, 1U);
    EXPECT_EQ(i2c.peekRegister(isr) & addr_flag, 0U) << "ADDR is not used in controller mode";
    EXPECT_EQ(i2c.peekRegister(isr) & dir_flag, 0U) << "DIR is not used in controller mode";

    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time + 500U).events_executed, 1U);
    const auto first = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.value(), 0x11U);

    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time + 500U).events_executed, 1U);
    const auto second = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.value(), 0x22U);
    EXPECT_EQ(i2c.peekRegister(isr) & nackf, 0U)
        << "the controller's own final-byte NACK is not NACKF";

    ASSERT_EQ(loop.runDueEvents(loop.now() + period + 500U).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    EXPECT_EQ(i2c.peekRegister(isr) & tc, 0U) << "AUTOEND does not set TC";
    EXPECT_FALSE(i2c.busy());
    ASSERT_EQ(i2c.transactions().size(), 1U);
    EXPECT_TRUE(i2c.transactions().front().read);
    EXPECT_EQ(i2c.transactions().front().address, 0x33U);
}

// Spec: RM0440 §41.7.2/§41.7.4: a NACK on the address byte sets NACKF (ISR
// bit4), is gated by NACKIE, and is always followed by an automatic STOP even
// when AUTOEND is clear.
TEST(I2cTest, AddressNackRaisesNackAndAutomaticStop) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop, &trace);
    i2c.setTargetAddress(0x51U);
    i2c.setTargetAcknowledge(false);
    configure(i2c);
    std::int32_t interrupts = 0;
    ASSERT_TRUE(i2c.write(cr1, word, pe_enable | nackie, write_context));
    i2c.setInterruptCallback([&]() { ++interrupts; });
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word, addressWrite(0x51U, 1U) | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & nackf, 0U);
    EXPECT_TRUE(interrupts > 0) << "NACKIE gates the NACK status onto the interrupt line";
    EXPECT_TRUE(i2c.busy()) << "BUSY stays set until the automatic STOP completes";

    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    EXPECT_FALSE(i2c.busy());
}

// Spec: RM0440 §39.9.2: in 7-bit mode SADD[7:1] is the address and SADD[0] is
// the R/W bit. Writing the raw 7-bit address therefore selects address/2 and
// must not match a target configured for that raw value.
TEST(I2cTest, SevenBitAddressIsDecodedFromSaddBits1To7) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x42U);
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word, 0x42U | (1U << 16U) | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & nackf, 0U)
        << "0x42 is decoded as address 0x21, not 0x42";
    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    EXPECT_FALSE(i2c.busy());
}

// Spec: RM0440 §39.4.4: repeated START is legal and is the normal way to read
// a register pointer. A controller must not report ARLO for it, must keep BUSY
// asserted, and must complete the new address/data segment.
TEST(I2cTest, RepeatedStartIsLegalAndPreservesBusBusy) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x20U);
    const std::array<std::uint8_t, 1> response{0x99U};
    i2c.setTargetReadData(response);
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word, addressWrite(0x20U, 1U) | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    ASSERT_TRUE(i2c.write(txdr, byte, 0x40U, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & tc, 0U);

    ASSERT_TRUE(i2c.write(cr2, word,
        addressWrite(0x20U, 1U) | rd_wrn | autoend | start_bit, write_context));
    EXPECT_EQ(i2c.peekRegister(isr) & arlo, 0U) << "repeated START is not arbitration loss";
    EXPECT_EQ(i2c.peekRegister(isr) & nackf, 0U);
    EXPECT_TRUE(i2c.busy()) << "BUSY stays asserted across the repeated START";

    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(loop.now() + period + byte_time).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time - period).events_executed, 1U);
    const auto received = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(received);
    EXPECT_EQ(received.value(), 0x99U);

    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    ASSERT_EQ(i2c.transactions().size(), 2U);
    EXPECT_EQ(i2c.transactions().front().write_data, (std::vector<std::uint8_t>{0x40U}));
    EXPECT_TRUE(i2c.transactions().back().read);
}

// Spec: RM0440 §39.7.2: with RELOAD=1, completing NBYTES sets TCR and stretches
// the bus; programming NBYTES again releases it for the next segment.
TEST(I2cTest, ReloadSegmentRaisesTcrUntilNbytesIsReprogrammed) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x42U);
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word,
        addressWrite(0x42U, 1U) | reload | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    ASSERT_TRUE(i2c.write(txdr, byte, 0x01U, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & tcr, 0U) << "RELOAD raises TCR at NBYTES";
    EXPECT_EQ(i2c.peekRegister(isr) & tc, 0U);
    EXPECT_TRUE(i2c.busy());

    ASSERT_TRUE(i2c.write(cr2, word, addressWrite(0x42U, 1U) | reload, write_context));
    EXPECT_EQ(i2c.peekRegister(isr) & tcr, 0U) << "new NBYTES releases the segment";
    EXPECT_NE(i2c.peekRegister(isr) & txis, 0U);
}

// MODEL CONTRACT (spec-undefined): gating the I2C kernel clock mid-transfer
// freezes the phase deadline and resumes it. RM0440 §41.4.4 defines the baud
// generator but not a software-visible mid-transfer freeze.
TEST(I2cTest, ClockGatePausesAndResumesPhaseDeadline) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x42U);
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word, addressWrite(0x42U, 1U) | start_bit, write_context));
    ASSERT_TRUE(i2c.busy());
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U); // start phase
    i2c.setClockEnabled(false);
    EXPECT_FALSE(i2c.clockEnabled());
    EXPECT_TRUE(i2c.busy()) << "gating preserves the active transaction";
    ASSERT_EQ(loop.runDueEvents(loop.now() + period * 4U).events_executed, 0U);
    EXPECT_EQ(i2c.peekRegister(isr) & txis, 0U);

    const fil::sim::SimTimeNs resume = loop.now();
    i2c.setClockEnabled(true);
    EXPECT_TRUE(i2c.clockEnabled());
    ASSERT_EQ(loop.runDueEvents(resume + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & txis, 0U);

    i2c.setInputClockHz(0U);
    EXPECT_FALSE(i2c.clockEnabled());
    i2c.setInputClockHz(16'000'000U);
    EXPECT_TRUE(i2c.clockEnabled());
}

// Spec: RM0440 §41.7.2/§41.7.4: read controller with RD_WRN and NBYTES,
// AUTOEND, RXDR reads; a scripted target response is simulator plumbing.
TEST(I2cTest, ScriptedReadCallbackSuppliesResponseData) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x08U);
    i2c.setTargetCallback([](std::uint16_t address, bool read,
                             std::span<const std::uint8_t>, std::uint64_t) {
        fil::stm32g4::I2cTargetResponse response;
        response.acknowledge = address == 0x08U;
        if (read) response.data = {0xdeU, 0xadU};
        return response;
    });
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word,
        addressWrite(0x08U, 2U) | rd_wrn | autoend | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time).events_executed, 1U);
    const auto first = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.value(), 0xdeU);
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time).events_executed, 1U);
    const auto second = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.value(), 0xadU);
}

} // namespace
