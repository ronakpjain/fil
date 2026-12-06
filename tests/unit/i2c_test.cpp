#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace {

constexpr auto byte = fil::mem::AccessSize::byte;
constexpr auto word = fil::mem::AccessSize::word;
constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t timingr = 0x10;
constexpr std::uint32_t isr = 0x18;
constexpr std::uint32_t icr = 0x1c;
constexpr std::uint32_t rxdr = 0x24;
constexpr std::uint32_t txdr = 0x28;

constexpr std::uint32_t pe_enable = 1U << 0U;
constexpr std::uint32_t nackie = 1U << 4U;
constexpr std::uint32_t rxne = 1U << 2U;
constexpr std::uint32_t addr_flag = 1U << 3U;
constexpr std::uint32_t nackf = 1U << 4U;
constexpr std::uint32_t stopf = 1U << 5U;
constexpr std::uint32_t tc = 1U << 6U;
constexpr std::uint32_t arlo = 1U << 9U;
constexpr std::uint32_t busy_flag = 1U << 15U;
constexpr std::uint32_t dir_flag = 1U << 16U;

constexpr std::uint32_t rd_wrn = 1U << 10U;
constexpr std::uint32_t start_bit = 1U << 13U;
constexpr std::uint32_t stop_bit = 1U << 14U;
constexpr std::uint32_t autoend = 1U << 17U;

void configure(fil::stm32g4::I2cPeripheral& i2c) {
    i2c.setInputClockHz(16'000'000U);
    // PRESC=0, SCLL=10, SCLH=10 -> 20 input clocks per SCL period.
    ASSERT_TRUE(i2c.write(timingr, word, 0x0909U, write_context));
    ASSERT_TRUE(i2c.write(cr1, word, pe_enable, write_context));
    ASSERT_EQ(i2c.sclPeriodNs(), 1'250U);
    ASSERT_EQ(i2c.byteDurationNs(), 11'250U);
}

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

    ASSERT_TRUE(i2c.write(cr2, word, 0x42U | start_bit, write_context));
    EXPECT_TRUE(i2c.busy());
    EXPECT_NE(i2c.peekRegister(isr) & busy_flag, 0U);

    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & addr_flag, 0U) << "the target acknowledged its address";
    EXPECT_EQ(i2c.peekRegister(isr) & dir_flag, 0U);

    ASSERT_TRUE(i2c.write(icr, word, addr_flag, write_context));
    ASSERT_TRUE(i2c.write(txdr, byte, 0x5aU, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time).events_executed, 1U);

    ASSERT_TRUE(i2c.write(cr2, word, stop_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    EXPECT_NE(i2c.peekRegister(isr) & tc, 0U);
    EXPECT_FALSE(i2c.busy());
    ASSERT_EQ(written, (std::vector<std::uint8_t>{0x5aU}));
    ASSERT_EQ(i2c.transactions().size(), 1U);
    EXPECT_EQ(i2c.transactions().front().address, 0x42U);
    EXPECT_FALSE(i2c.transactions().front().read);
}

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

    ASSERT_TRUE(i2c.write(cr2, word, 0x33U | rd_wrn | autoend | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time + 500U).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & addr_flag, 0U);
    EXPECT_NE(i2c.peekRegister(isr) & dir_flag, 0U);

    ASSERT_TRUE(i2c.write(icr, word, addr_flag, write_context));
    EXPECT_EQ(i2c.peekRegister(isr) & rxne, 0U) << "clock stretching delays the first data byte";
    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time + 500U).events_executed, 1U);
    const auto first = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.value(), 0x11U);

    ASSERT_EQ(loop.runDueEvents(loop.now() + byte_time + 500U).events_executed, 1U);
    const auto second = i2c.read(rxdr, byte, read_context);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.value(), 0x22U);
    EXPECT_NE(i2c.peekRegister(isr) & nackf, 0U) << "the master NACKs the final read byte";

    ASSERT_EQ(loop.runDueEvents(loop.now() + period + 500U).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    EXPECT_NE(i2c.peekRegister(isr) & tc, 0U);
    ASSERT_EQ(i2c.transactions().size(), 1U);
    EXPECT_TRUE(i2c.transactions().front().read);
}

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

    ASSERT_TRUE(i2c.write(cr2, word, 0x51U | autoend | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & nackf, 0U);
    EXPECT_TRUE(interrupts > 0) << "NACKIE gates the NACK status onto the interrupt line";

    ASSERT_EQ(loop.runDueEvents(loop.now() + period).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & stopf, 0U);
    EXPECT_FALSE(i2c.busy());
}

TEST(I2cTest, RepeatedStartDuringAnActivePhaseReportsArbitrationLoss) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x20U);
    configure(i2c);
    constexpr std::uint32_t errie = 1U << 7U;
    ASSERT_TRUE(i2c.write(cr1, word, pe_enable | errie, write_context));
    std::vector<std::pair<std::uint32_t, bool>> levels;
    i2c.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });

    ASSERT_TRUE(i2c.write(cr2, word, 0x20U | start_bit, write_context));
    ASSERT_TRUE(i2c.busy());
    ASSERT_TRUE(i2c.write(cr2, word, 0x21U | start_bit, write_context));
    EXPECT_NE(i2c.peekRegister(isr) & arlo, 0U);
    EXPECT_EQ(i2c.peekRegister(cr2) & start_bit, 0U) << "START is self-clearing";
    EXPECT_NE(std::find(levels.begin(), levels.end(),
                        std::make_pair(1U, true)), levels.end())
        << "I2C errors drive the secondary error interrupt line";
}

TEST(I2cTest, ClockGatePausesAndResumesPhaseDeadline) {
    fil::sim::EventLoop loop;
    fil::stm32g4::I2cPeripheral i2c("I2C1", &loop);
    i2c.setTargetAddress(0x42U);
    configure(i2c);
    const fil::sim::SimTimeNs period = i2c.sclPeriodNs();
    const fil::sim::SimTimeNs byte_time = i2c.byteDurationNs();

    ASSERT_TRUE(i2c.write(cr2, word, 0x42U | start_bit, write_context));
    ASSERT_TRUE(i2c.busy());
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U); // start phase
    i2c.setClockEnabled(false);
    EXPECT_FALSE(i2c.clockEnabled());
    EXPECT_TRUE(i2c.busy()) << "gating preserves the active transaction";
    ASSERT_EQ(loop.runDueEvents(loop.now() + period * 4U).events_executed, 0U);
    EXPECT_EQ(i2c.peekRegister(isr) & addr_flag, 0U);

    const fil::sim::SimTimeNs resume = loop.now();
    i2c.setClockEnabled(true);
    EXPECT_TRUE(i2c.clockEnabled());
    ASSERT_EQ(loop.runDueEvents(resume + byte_time).events_executed, 1U);
    EXPECT_NE(i2c.peekRegister(isr) & addr_flag, 0U);

    i2c.setInputClockHz(0U);
    EXPECT_FALSE(i2c.clockEnabled());
    i2c.setInputClockHz(16'000'000U);
    EXPECT_TRUE(i2c.clockEnabled());
}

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

    ASSERT_TRUE(i2c.write(cr2, word, 0x08U | rd_wrn | autoend | start_bit, write_context));
    ASSERT_EQ(loop.runDueEvents(period).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(period + byte_time).events_executed, 1U);
    ASSERT_TRUE(i2c.write(icr, word, addr_flag, write_context));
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
