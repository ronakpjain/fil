#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace {

constexpr auto byte = fil::mem::AccessSize::byte;
constexpr auto word = fil::mem::AccessSize::word;
constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t brr = 0x0c;
constexpr std::uint32_t rqr = 0x18;
constexpr std::uint32_t isr = 0x1c;
constexpr std::uint32_t icr = 0x20;
constexpr std::uint32_t rdr = 0x24;
constexpr std::uint32_t tdr = 0x28;

constexpr std::uint32_t ue = 1U << 0U;
constexpr std::uint32_t re = 1U << 2U;
constexpr std::uint32_t te = 1U << 3U;
constexpr std::uint32_t rts_enable = 1U << 8U;
constexpr std::uint32_t cts_enable = 1U << 9U;
constexpr std::uint32_t pe_flag = 1U << 0U;
constexpr std::uint32_t fe_flag = 1U << 1U;
constexpr std::uint32_t ne_flag = 1U << 2U;
constexpr std::uint32_t ore_flag = 1U << 3U;
constexpr std::uint32_t rxne_flag = 1U << 5U;
constexpr std::uint32_t tc_flag = 1U << 6U;
constexpr std::uint32_t txe_flag = 1U << 7U;
constexpr std::uint32_t busy_flag = 1U << 16U;

void configure115200(fil::stm32g4::UsartPeripheral& uart) {
    // 1.8432 MHz / 16 = 115200 baud. BRR is written after UE so the model
    // switches from the legacy instantaneous path to baud-derived timing.
    uart.setInputClockHz(1'843'200U);
    ASSERT_TRUE(uart.write(cr1, word, ue | te | re, write_context));
    ASSERT_TRUE(uart.write(brr, word, 16U, write_context));
}

TEST(UsartTimingTest, BaudFrameTimingDrivesTxeAndTc) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    ASSERT_EQ(uart.baudRate(), 115200U);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();
    ASSERT_EQ(frame, 86'806U); // ceil(10 bits / 115200 baud)

    ASSERT_TRUE(uart.write(tdr, byte, 'A', write_context));
    EXPECT_NE(uart.peekRegister(isr) & txe_flag, 0U) << "TDR is free while the shift register runs";
    EXPECT_NE(uart.peekRegister(isr) & busy_flag, 0U) << "transmitter is busy during the frame";
    EXPECT_EQ(uart.peekRegister(isr) & tc_flag, 0U) << "TC clears when a new frame starts";

    EXPECT_EQ(loop.runDueEvents(frame - 1U).events_executed, 0U);
    EXPECT_TRUE(uart.txLog().empty());
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 1U);

    EXPECT_EQ(uart.txLog().size(), 1U);
    EXPECT_EQ(uart.txLog().front().time_ns, frame);
    EXPECT_EQ(uart.txLog().front().value, 'A');
    EXPECT_NE(uart.peekRegister(isr) & tc_flag, 0U) << "TC sets exactly when the stop bit completes";
    EXPECT_EQ(uart.peekRegister(isr) & busy_flag, 0U);
}

TEST(UsartTimingTest, QueuesBackToBackBytesWithoutLosingTxFrames) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();

    ASSERT_TRUE(uart.write(tdr, byte, 'A', write_context));
    ASSERT_TRUE(uart.write(tdr, byte, 'B', write_context));
    EXPECT_EQ(uart.peekRegister(isr) & tc_flag, 0U);
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 1U);
    EXPECT_EQ(uart.txLog().size(), 1U);
    EXPECT_EQ(uart.txLog().front().value, 'A');
    EXPECT_EQ(uart.peekRegister(isr) & tc_flag, 0U) << "TC waits for the queued frame";
    ASSERT_EQ(loop.runDueEvents(frame * 2U).events_executed, 1U);
    ASSERT_EQ(uart.txLog().size(), 2U);
    EXPECT_EQ(uart.txLog().back().value, 'B');
    EXPECT_NE(uart.peekRegister(isr) & tc_flag, 0U);
}

TEST(UsartTimingTest, InjectsParityFramingNoiseAndOverrunErrors) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();

    uart.injectRxWithError(0x55U, fil::stm32g4::UsartRxError::parity);
    EXPECT_EQ(uart.peekRegister(isr) & rxne_flag, 0U) << "RXNE waits for the complete frame";
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 1U);
    EXPECT_NE(uart.peekRegister(isr) & rxne_flag, 0U);
    EXPECT_NE(uart.peekRegister(isr) & pe_flag, 0U);
    ASSERT_TRUE(uart.write(icr, word, pe_flag, write_context));
    const auto parity_byte = uart.read(rdr, byte, read_context);
    ASSERT_TRUE(parity_byte);
    EXPECT_EQ(parity_byte.value(), 0x55U);

    uart.injectRxWithError(0x11U, fil::stm32g4::UsartRxError::framing);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    EXPECT_NE(uart.peekRegister(isr) & fe_flag, 0U);
    ASSERT_TRUE(uart.write(icr, word, fe_flag, write_context));
    static_cast<void>(uart.read(rdr, byte, read_context));

    uart.injectRxWithError(0x22U, fil::stm32g4::UsartRxError::noise);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    EXPECT_NE(uart.peekRegister(isr) & ne_flag, 0U);
    ASSERT_TRUE(uart.write(icr, word, ne_flag, write_context));
    static_cast<void>(uart.read(rdr, byte, read_context));

    const std::array<std::uint8_t, 2> bytes{0xaaU, 0xbbU};
    uart.injectRx(bytes);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    EXPECT_NE(uart.peekRegister(isr) & ore_flag, 0U)
        << "a second completed frame while RDR is full raises ORE";
    const auto first = uart.read(rdr, byte, read_context);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.value(), 0xaaU);
}

TEST(UsartTimingTest, SendsAndDetectsBreakFrames) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop, &trace);
    configure115200(uart);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();

    ASSERT_TRUE(uart.write(rqr, word, 1U << 1U, write_context)); // SBKRQ
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 1U);
    EXPECT_TRUE(uart.txLog().empty()) << "a break is not a data byte";
    EXPECT_NE(uart.peekRegister(isr) & tc_flag, 0U);

    uart.injectBreak();
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    EXPECT_NE(uart.peekRegister(isr) & fe_flag, 0U);
    const auto broken = uart.read(rdr, byte, read_context);
    ASSERT_TRUE(broken);
    EXPECT_EQ(broken.value(), 0U);

    bool saw_tx_break = false;
    bool saw_rx_break = false;
    for (const auto& record : trace.records()) {
        saw_tx_break = saw_tx_break || record.type == "uart_break_tx";
        saw_rx_break = saw_rx_break || record.type == "uart_break_rx";
    }
    EXPECT_TRUE(saw_tx_break);
    EXPECT_TRUE(saw_rx_break);
}

TEST(UsartTimingTest, CtsGatesTransmissionAndRtsMirrorsReceiverState) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    ASSERT_TRUE(uart.write(0x08U, word, rts_enable | cts_enable, write_context));
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();

    std::vector<bool> rts_levels;
    uart.setRtsCallback([&](const bool asserted) { rts_levels.push_back(asserted); });

    uart.setCts(false);
    ASSERT_TRUE(uart.write(tdr, byte, 'C', write_context));
    EXPECT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 0U)
        << "CTS deasserted holds the transmitter";
    EXPECT_TRUE(uart.txLog().empty());

    uart.setCts(true);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    ASSERT_EQ(uart.txLog().size(), 1U);
    EXPECT_EQ(uart.txLog().front().value, 'C');

    uart.injectRx(0x42U);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 1U);
    EXPECT_TRUE(uart.rtsAsserted()) << "RTS asserts while an unread byte is pending";
    static_cast<void>(uart.read(rdr, byte, read_context));
    EXPECT_FALSE(uart.rtsAsserted());
    ASSERT_FALSE(rts_levels.empty());
}

TEST(UsartTimingTest, ClockGatePausesAndResumesTxRxAndIdle) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();
    const fil::sim::SimTimeNs half = frame / 2U;

    ASSERT_TRUE(uart.write(tdr, byte, 'A', write_context));
    ASSERT_EQ(loop.runDueEvents(half).events_executed, 0U);
    uart.setClockEnabled(false);
    EXPECT_FALSE(uart.clockEnabled());
    ASSERT_EQ(loop.runDueEvents(half + frame * 2U).events_executed, 0U);
    EXPECT_TRUE(uart.txLog().empty()) << "gated clock freezes the transmitter";
    const fil::sim::SimTimeNs resume = loop.now();
    uart.setClockEnabled(true);
    EXPECT_TRUE(uart.clockEnabled());
    const fil::sim::SimTimeNs remaining = frame - half;
    EXPECT_EQ(loop.runDueEvents(resume + remaining - 1U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(resume + remaining).events_executed, 1U);
    ASSERT_EQ(uart.txLog().size(), 1U);
    EXPECT_EQ(uart.txLog().front().time_ns, resume + remaining)
        << "completion preserves the remaining frame delay";

    uart.injectRx(0x42U);
    ASSERT_EQ(loop.runDueEvents(loop.now() + half).events_executed, 0U);
    uart.setClockEnabled(false);
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 0U);
    const fil::sim::SimTimeNs rx_resume = loop.now();
    uart.setClockEnabled(true);
    EXPECT_EQ(uart.peekRegister(isr) & rxne_flag, 0U);
    ASSERT_EQ(loop.runDueEvents(rx_resume + remaining).events_executed, 1U);
    EXPECT_NE(uart.peekRegister(isr) & rxne_flag, 0U);

    uart.setInputClockHz(0U);
    EXPECT_FALSE(uart.clockEnabled());
    EXPECT_EQ(uart.baudRate(), 115200U) << "gating retains the configured rate";
    uart.setInputClockHz(1'843'200U);
    EXPECT_TRUE(uart.clockEnabled());
}

TEST(UsartTimingTest, TxLineCallbackPublishesStartDataAndStopLevels) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    const fil::sim::SimTimeNs bit = uart.bitDurationNs();
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();
    std::vector<std::pair<fil::sim::SimTimeNs, bool>> edges;
    uart.setTxLineCallback([&](const bool high, const fil::sim::SimTimeNs time_ns) {
        edges.push_back({time_ns, high});
    });

    ASSERT_TRUE(uart.write(tdr, byte, 0x55U, write_context));
    EXPECT_FALSE(uart.txLineLevel()) << "the start bit drives TX low immediately";
    ASSERT_GE(loop.runDueEvents(bit).events_executed, 1U);
    EXPECT_TRUE(uart.txLineLevel()) << "LSB data bit zero is high";
    ASSERT_GE(loop.runDueEvents(loop.now() + bit).events_executed, 1U);
    EXPECT_FALSE(uart.txLineLevel()) << "LSB data bit one is low";
    ASSERT_GE(loop.runDueEvents(frame).events_executed, 1U);
    EXPECT_TRUE(uart.txLineLevel());
    ASSERT_FALSE(edges.empty());
    EXPECT_EQ(edges.front().first, 0U);
    EXPECT_FALSE(edges.front().second);
    EXPECT_EQ(edges.back().first, frame);
    EXPECT_TRUE(edges.back().second);
}

TEST(UsartTimingTest, RxLineSamplingAssemblesGpioDrivenFrames) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configure115200(uart);
    const fil::sim::SimTimeNs bit = uart.bitDurationNs();
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();

    const auto drive = [&](const fil::sim::SimTimeNs time_ns, const bool high) {
        static_cast<void>(loop.scheduleAt(time_ns, [&uart, time_ns, high]() {
            uart.setRxLine(high, time_ns);
        }));
    };
    drive(0U, false); // start bit
    constexpr std::uint8_t value = 0x55U;
    for (std::uint32_t index = 0U; index < 8U; ++index) {
        drive(bit * (index + 1U), ((value >> index) & 1U) != 0U);
    }
    drive(bit * 9U, true); // stop bit

    ASSERT_EQ(loop.runDueEvents(frame).events_executed >= 9U, true);
    EXPECT_NE(uart.peekRegister(isr) & rxne_flag, 0U);
    EXPECT_TRUE(uart.rxLineLevel());
    const auto received = uart.read(rdr, byte, read_context);
    ASSERT_TRUE(received);
    EXPECT_EQ(received.value(), value);
}

TEST(UsartTimingTest, ZeroBrrPreservesInstantaneousLegacyPath) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    uart.setInputClockHz(16'000'000U);
    ASSERT_TRUE(uart.write(cr1, word, ue | te, write_context));
    ASSERT_FALSE(uart.baudTimingEnabled());
    ASSERT_TRUE(uart.write(tdr, byte, 0x7eU, write_context));
    EXPECT_EQ(uart.txLog().size(), 1U);
    EXPECT_NE(uart.peekRegister(isr) & tc_flag, 0U);
}

} // namespace
