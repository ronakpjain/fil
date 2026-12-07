#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

// Spec-backed checks for USART frame timing and flow control.
// Source: RM0440 Rev 9 chapter 40 (§40.5 asynchronous communication, §40.7
// interrupts, §40.8 registers). BRR is writable only with UE=0 (§40.8.5).
// Conflicts are recorded in CONFLICTS.md.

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
constexpr std::uint32_t ctsif_flag = 1U << 9U;
constexpr std::uint32_t busy_flag = 1U << 16U;
constexpr std::uint32_t txfe_flag = 1U << 23U;
constexpr std::uint32_t rxff_flag = 1U << 24U;
constexpr std::uint32_t rxft_flag = 1U << 26U;
constexpr std::uint32_t txft_flag = 1U << 27U;

constexpr std::uint32_t fifo_enable = 1U << 29U;
constexpr std::uint32_t pe_interrupt = 1U << 8U;
constexpr std::uint32_t eie_enable = 1U << 0U;
constexpr std::uint32_t ctsie_enable = 1U << 10U;
constexpr std::uint32_t txftie = 1U << 23U;
constexpr std::uint32_t rxftie = 1U << 28U;
constexpr std::uint32_t icr_txfe = 1U << 5U;
constexpr std::uint32_t icr_ctscf = 1U << 9U;

void configure115200(fil::stm32g4::UsartPeripheral& uart) {
    // USARTDIV=1.0: BRR=0x0010 (mantissa 1, fraction 0) -> 1.8432 MHz / 16
    // = 115200 baud. RM0440 §40.8.5: BRR can only be written while UE=0.
    uart.setInputClockHz(1'843'200U);
    ASSERT_TRUE(uart.write(brr, word, 16U, write_context));
    ASSERT_TRUE(uart.write(cr1, word, ue | te | re, write_context));
}

void configureFifo115200(fil::stm32g4::UsartPeripheral& uart) {
    uart.setInputClockHz(1'843'200U);
    ASSERT_TRUE(uart.write(brr, word, 16U, write_context));
    ASSERT_TRUE(uart.write(cr1, word, fifo_enable | te | re, write_context));
    ASSERT_TRUE(uart.write(cr1, word, ue | te | re | fifo_enable, write_context));
}

// Spec: RM0440 §40.5.1/§40.8.5: USARTDIV=BRR[15:4]+BRR[3:0]/16; with
// OVER8=0, baud=fCK/(16*USARTDIV). 8 data bits + start + stop = 10 bit times.
// §40.8.9: TXE set while TDR is empty, BUSY during the frame, TC cleared by a
// TDR write and set at the end of the stop bit.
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

// MODEL CONTRACT (spec-undefined): the model accepts two TDR writes before
// TXE re-asserts and queues both frames. RM0440 §40.8.9 only defines writing
// TDR when TXE=1; a second immediate write would not be guaranteed.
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

// Spec: RM0440 §40.8.9 ISR PE bit0/FE bit1/NE bit2/ORE bit3/RXNE bit5;
// §40.8.11 ICR clears each flag by writing one. ORE is set when a new frame
// completes while RDR is still full and the received byte is lost.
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

// Spec: RM0440 §40.8.8 RQR.SBKRQ bit1 requests a break; §40.5.9 break
// transmission sets TC at the end. A received break is all-zero data with
// FE=1 (§40.8.9). Trace record names are simulator diagnostics.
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

// Spec: RM0440 §40.5.8/§40.8.4 CR3.RTSE bit8/CTSE bit9. CTS gates the start
// of the next frame; RTS is asserted when the receive register is full (not
// ready to receive) per §40.5.8.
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

// MODEL CONTRACT (spec-undefined): gating the USART kernel clock mid-frame
// freezes the remaining bit/byte time and resumes it. RM0440 defines the baud
// generator but not a software-visible mid-frame freeze.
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

// Spec: RM0440 §40.5.1: start bit low, 8 data bits LSB-first, stop bit high
// (1 stop bit, no parity). The line callback and exact edge timestamps are
// simulator diagnostics.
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

// Spec: RM0440 §40.5.1/§40.5.2: the receiver samples the start bit and then
// each data bit at the configured baud rate, LSB-first, and checks the stop
// bit. GPIO-driven line injection is simulator plumbing.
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

// Spec: RM0440 §40.8.10: with FIFOEN=0, ISR bits 24:23 are reserved and the
// reset value is 0x000000C0 (TC and TXE). RXFF (bit24) is the RXFIFO-full flag,
// not an "empty" flag; TXFE (bit23) exists only with FIFOEN=1.
TEST(UsartTimingTest, NonFifoIsrResetsToTcAndTxeOnly) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    EXPECT_EQ(uart.peekRegister(isr), tc_flag | txe_flag);
    configure115200(uart);
    EXPECT_EQ(uart.peekRegister(isr) & (txfe_flag | rxff_flag | rxft_flag | txft_flag), 0U);
}

// Spec: RM0440 §40.4/§40.8.10/§40.8.11: FIFO mode adds an 8-entry RXFIFO plus
// RDR, TXFNF/RXFNE status, RXFF when the RXFIFO is full, RXFT/TXFT threshold
// flags and ICR.TXFECF clearing TXFE.
TEST(UsartTimingTest, FifoModeReportsNotFullNotEmptyAndThresholdFlags) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    uart.setInputClockHz(1'843'200U);
    ASSERT_TRUE(uart.write(brr, word, 16U, write_context));
    ASSERT_TRUE(uart.write(cr1, word, fifo_enable | te | re, write_context));
    EXPECT_EQ(uart.peekRegister(isr), 0x008004C0U)
        << "FIFO-enabled reset state: TC, TXFNF, TXFE and the idle-high CTS input";
    ASSERT_TRUE(uart.write(cr1, word, ue | te | re | fifo_enable, write_context));
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();
    EXPECT_NE(uart.peekRegister(isr) & txe_flag, 0U) << "TXFNF on an empty FIFO";
    EXPECT_NE(uart.peekRegister(isr) & txfe_flag, 0U);
    EXPECT_EQ(uart.peekRegister(isr) & rxff_flag, 0U);

    ASSERT_TRUE(uart.write(icr, word, icr_txfe, write_context));
    EXPECT_EQ(uart.peekRegister(isr) & txfe_flag, 0U) << "ICR.TXFECF clears TXFE";

    ASSERT_TRUE(uart.write(tdr, byte, 'A', write_context));
    EXPECT_EQ(uart.peekRegister(isr) & txfe_flag, 0U) << "a TDR write fills the TXFIFO";
    static_cast<void>(loop.runDueEvents(frame));

    const std::array<std::uint8_t, 8> fifo_bytes{
        0x10U, 0x11U, 0x12U, 0x13U, 0x14U, 0x15U, 0x16U, 0x17U
    };
    uart.injectRx(fifo_bytes);
    static_cast<void>(loop.runDueEvents(loop.now() + frame * 8U));
    EXPECT_NE(uart.peekRegister(isr) & rxff_flag, 0U) << "RXFF at eight RXFIFO entries";
    EXPECT_NE(uart.peekRegister(isr) & rxft_flag, 0U);
    EXPECT_EQ(uart.peekRegister(isr) & ore_flag, 0U);

    uart.injectRx(0x18U);
    static_cast<void>(loop.runDueEvents(loop.now() + frame));
    EXPECT_EQ(uart.peekRegister(isr) & ore_flag, 0U) << "the RDR still has room";
    uart.injectRx(0x19U);
    static_cast<void>(loop.runDueEvents(loop.now() + frame));
    EXPECT_NE(uart.peekRegister(isr) & ore_flag, 0U) << "RDR plus FIFO are full";

    ASSERT_TRUE(uart.write(rqr, word, 1U << 3U, write_context)); // RXFRQ
    EXPECT_FALSE(uart.hasRxData());
    EXPECT_EQ(uart.peekRegister(isr) & (rxne_flag | rxff_flag), 0U);
}

// Spec: RM0440 §40.5.4: RXFTCFG sets the received-data level for RXFT and its
// interrupt; reading RDR below the threshold deasserts it.
TEST(UsartTimingTest, FifoReceiveThresholdDrivesRxftAndInterrupt) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configureFifo115200(uart);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();
    // RXFTCFG=010 selects half the FIFO depth, i.e. four received data.
    ASSERT_TRUE(uart.write(0x08U, word, rxftie | (2U << 25U), write_context));

    const std::array<std::uint8_t, 4> bytes{0x01U, 0x02U, 0x03U, 0x04U};
    uart.injectRx(bytes);
    static_cast<void>(loop.runDueEvents(frame * 4U));
    EXPECT_NE(uart.peekRegister(isr) & rxft_flag, 0U);
    EXPECT_TRUE(uart.irqLevel(0U));

    static_cast<void>(uart.read(rdr, byte, read_context));
    EXPECT_EQ(uart.peekRegister(isr) & rxft_flag, 0U);
    EXPECT_FALSE(uart.irqLevel(0U));
}

// Spec: RM0440 §40.5.4: TXFTCFG sets the number of empty TXFIFO locations at
// which TXFT is raised; the reset 1/8 threshold fires at one empty slot.
TEST(UsartTimingTest, FifoTransmitThresholdDrivesTxftAndInterrupt) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    configureFifo115200(uart);
    const fil::sim::SimTimeNs frame = uart.frameDurationNs();
    ASSERT_TRUE(uart.write(0x08U, word, txftie, write_context));

    for (std::uint8_t value = 0U; value < 8U; ++value) {
        ASSERT_TRUE(uart.write(tdr, byte, value, write_context));
    }
    EXPECT_EQ(uart.peekRegister(isr) & txft_flag, 0U) << "TXFIFO is full";
    static_cast<void>(loop.runDueEvents(frame));
    EXPECT_NE(uart.peekRegister(isr) & txft_flag, 0U)
        << "one empty TXFIFO location matches the 1/8 threshold";
    EXPECT_TRUE(uart.irqLevel(0U));
}


// Spec: RM0440 §40.8.10/§40.8.11: CTSIF is set on any CTS toggle while CTSE=1
// and cleared by ICR.CTSCF (bit 9).
TEST(UsartTimingTest, CtsToggleRaisesCtsifAndIcrClearsIt) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    ASSERT_TRUE(uart.write(cr1, word, ue | te | re, write_context));
    ASSERT_TRUE(uart.write(0x08U, word, cts_enable | ctsie_enable, write_context));
    uart.setCts(false);
    EXPECT_NE(uart.peekRegister(isr) & ctsif_flag, 0U);
    EXPECT_TRUE(uart.irqLevel(0U)) << "CTSIE gates CTSIF onto the interrupt line";
    ASSERT_TRUE(uart.write(icr, word, icr_ctscf, write_context));
    EXPECT_EQ(uart.peekRegister(isr) & ctsif_flag, 0U);
    EXPECT_FALSE(uart.irqLevel(0U));
}

// Spec: RM0440 §40.8.2: PEIE enables only PE; EIE enables FE, ORE and NE.
TEST(UsartTimingTest, PeieGatesParityAndEieGatesFramingErrors) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    ASSERT_TRUE(uart.write(cr1, word, ue | re | pe_interrupt, write_context));
    ASSERT_TRUE(uart.write(icr, word, 0xffffffffU, write_context));

    uart.injectRxWithError(0x11U, fil::stm32g4::UsartRxError::framing);
    EXPECT_FALSE(uart.irqLevel(0U)) << "PEIE must not gate a framing error";
    ASSERT_TRUE(uart.write(0x08U, word, eie_enable, write_context));
    EXPECT_TRUE(uart.irqLevel(0U)) << "EIE gates FE";
    ASSERT_TRUE(uart.write(icr, word, fe_flag, write_context));
    ASSERT_TRUE(uart.write(0x08U, word, 0U, write_context));
    EXPECT_FALSE(uart.irqLevel(0U));

    uart.injectRxWithError(0x22U, fil::stm32g4::UsartRxError::parity);
    EXPECT_TRUE(uart.irqLevel(0U)) << "PEIE gates PE";
    ASSERT_TRUE(uart.write(cr1, word, ue | re, write_context));
    ASSERT_TRUE(uart.write(0x08U, word, eie_enable, write_context));
    EXPECT_FALSE(uart.irqLevel(0U)) << "EIE must not gate a parity error";
}


// MODEL CONTRACT (spec-undefined): BRR=0 makes the baud rate undefined;
// the model keeps a legacy zero-time transmit path. RM0440 §40.8.5 gives no
// valid baud for USARTDIV=0.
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
