#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace {

constexpr auto byte = fil::mem::AccessSize::byte;
constexpr auto word = fil::mem::AccessSize::word;
constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

constexpr std::uint32_t cr1 = 0x00;
constexpr std::uint32_t cr2 = 0x04;
constexpr std::uint32_t sr = 0x08;
constexpr std::uint32_t dr = 0x0c;
constexpr std::uint32_t crcpr = 0x10;
constexpr std::uint32_t txcrcr = 0x18;

constexpr std::uint32_t cpha = 1U << 0U;
constexpr std::uint32_t cpol = 1U << 1U;
constexpr std::uint32_t mstr = 1U << 2U;
constexpr std::uint32_t spe = 1U << 6U;
constexpr std::uint32_t lsb_first = 1U << 7U;
constexpr std::uint32_t ssi = 1U << 8U;
constexpr std::uint32_t ssm = 1U << 9U;
constexpr std::uint32_t crcnext = 1U << 13U;
constexpr std::uint32_t crcen = 1U << 14U;
constexpr std::uint32_t ssoe = 1U << 2U;
constexpr std::uint32_t rx_dma = 1U << 0U;
constexpr std::uint32_t tx_dma = 1U << 1U;
constexpr std::uint32_t rxne = 1U << 0U;
constexpr std::uint32_t crcerr = 1U << 4U;
constexpr std::uint32_t ovr = 1U << 6U;
constexpr std::uint32_t bsy = 1U << 7U;

std::uint8_t referenceCrc(std::uint8_t value) {
    std::uint8_t crc = 0U;
    for (int bit = 7; bit >= 0; --bit) {
        const bool incoming = ((value >> bit) & 1U) != 0U;
        const bool top = ((crc >> 7) & 1U) != 0U;
        crc = static_cast<std::uint8_t>(crc << 1U);
        if (incoming != top) crc ^= 0x07U;
    }
    return crc;
}

void configureTiming(fil::stm32g4::SpiPeripheral& spi, const std::uint32_t control_bits = 0U) {
    spi.setInputClockHz(16'000'000U);
    ASSERT_TRUE(spi.write(cr1, word, spe | mstr | control_bits, write_context));
}

TEST(SpiTimingTest, CpolCphaMatrixControlsClockAndNssSequencing) {
    for (const std::uint32_t mode : {0U, cpha, cpol, cpha | cpol}) {
        fil::sim::EventLoop loop;
        fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
        spi.setEcho(true);
        ASSERT_TRUE(spi.write(cr2, word, ssoe, write_context));
        configureTiming(spi, mode);
        std::vector<bool> nss_levels;
        spi.setNssCallback([&](const bool asserted) { nss_levels.push_back(asserted); });

        EXPECT_EQ(spi.clockLevel(), (mode & cpol) != 0U);
        const fil::sim::SimTimeNs period = spi.sckPeriodNs();
        ASSERT_EQ(period, 125U); // PCLK / 2
        const fil::sim::SimTimeNs frame = period * 8U;

        ASSERT_TRUE(spi.write(dr, byte, 0x5aU, write_context));
        EXPECT_TRUE(spi.busy());
        EXPECT_TRUE(spi.nssAsserted()) << "master with SSOE asserts NSS for the frame";
        EXPECT_NE(spi.peekRegister(sr) & bsy, 0U);

        ASSERT_EQ(loop.runDueEvents(period / 2U).events_executed, 1U);
        EXPECT_EQ(spi.clockLevel(), (mode & cpol) == 0U)
            << "the first SCK edge leaves the CPOL idle level";

        ASSERT_EQ(loop.runDueEvents(frame).events_executed, 15U);
        EXPECT_FALSE(spi.busy());
        EXPECT_FALSE(spi.nssAsserted());
        ASSERT_EQ(spi.transferLog().size(), 1U);
        ASSERT_EQ(spi.transferLog().front().received.size(), 1U);
        EXPECT_EQ(spi.transferLog().front().received.front(), 0x5aU);
        EXPECT_EQ(spi.peekRegister(sr) & bsy, 0U);
        ASSERT_FALSE(nss_levels.empty());
        EXPECT_TRUE(nss_levels.back() == false);
    }
}

TEST(SpiTimingTest, LsbFirstTransfersStillCompleteAtTheFrameBoundary) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    spi.setEcho(true);
    configureTiming(spi, lsb_first);
    const fil::sim::SimTimeNs frame = spi.sckPeriodNs() * 8U;
    ASSERT_TRUE(spi.write(dr, byte, 0x81U, write_context));
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 16U);
    ASSERT_EQ(spi.transferLog().size(), 1U);
    EXPECT_EQ(spi.transferLog().front().received.front(), 0x81U);
}

TEST(SpiTimingTest, SlaveWaitsForNssBeforeStartingTheFrame) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    spi.setEcho(true);
    spi.setInputClockHz(16'000'000U);
    ASSERT_TRUE(spi.write(cr1, word, spe, write_context)); // slave mode, external NSS
    ASSERT_TRUE(spi.write(dr, byte, 0x33U, write_context));
    EXPECT_FALSE(spi.busy());
    EXPECT_TRUE(spi.transferLog().empty());
    EXPECT_EQ(loop.runDueEvents(spi.sckPeriodNs() * 8U).events_executed, 0U);

    spi.setNss(false);
    EXPECT_TRUE(spi.busy());
    EXPECT_TRUE(spi.nssAsserted());
    ASSERT_EQ(loop.runDueEvents(loop.now() + spi.sckPeriodNs() * 8U).events_executed, 16U);
    EXPECT_EQ(spi.transferLog().size(), 1U);
    EXPECT_EQ(spi.transferLog().front().received.front(), 0x33U);
}

TEST(SpiTimingTest, SoftwareNssFollowsSsmAndSsi) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    ASSERT_TRUE(spi.write(cr1, word, ssm, write_context));
    EXPECT_TRUE(spi.nssAsserted()) << "SSI=0 selects the active-low software NSS";
    ASSERT_TRUE(spi.write(cr1, word, ssm | ssi, write_context));
    EXPECT_FALSE(spi.nssAsserted());
}

TEST(SpiTimingTest, ReceiveFifoOverrunIsStickyUntilDrRead) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    spi.setEcho(true);
    spi.setFifoDepth(2U);
    configureTiming(spi);
    const fil::sim::SimTimeNs frame = spi.sckPeriodNs() * 8U;

    for (std::uint8_t value = 0; value < 3U; ++value) {
        ASSERT_TRUE(spi.write(dr, byte, value, write_context));
        ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 16U);
    }
    EXPECT_NE(spi.peekRegister(sr) & ovr, 0U);
    EXPECT_NE(spi.peekRegister(sr) & rxne, 0U);
    const auto first = spi.read(dr, byte, read_context);
    ASSERT_TRUE(first);
    EXPECT_EQ(first.value(), 0U);
    EXPECT_EQ(spi.peekRegister(sr) & ovr, 0U) << "DR read acknowledges the overrun";
    const auto second = spi.read(dr, byte, read_context);
    ASSERT_TRUE(second);
    EXPECT_EQ(second.value(), 1U);
}

TEST(SpiTimingTest, CrcRegistersAndMismatchFlagFollowCompletedFrames) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    spi.setInputClockHz(16'000'000U);
    ASSERT_TRUE(spi.write(crcpr, word, 0x07U, write_context));
    ASSERT_TRUE(spi.write(cr1, word, spe | mstr | crcen | crcnext, write_context));
    const std::uint8_t expected = referenceCrc(0x12U);
    spi.setTransferCallback([expected](std::span<const std::uint8_t>, std::uint64_t) {
        return std::vector<std::uint8_t>{expected};
    });
    const fil::sim::SimTimeNs frame = spi.sckPeriodNs() * 8U;

    ASSERT_TRUE(spi.write(dr, byte, 0x12U, write_context));
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 16U);
    EXPECT_EQ(spi.peekRegister(txcrcr) & 0xffU, expected);
    EXPECT_EQ(spi.peekRegister(sr) & crcerr, 0U);

    spi.setTransferCallback([](std::span<const std::uint8_t>, std::uint64_t) {
        return std::vector<std::uint8_t>{0x00U};
    });
    ASSERT_TRUE(spi.write(dr, byte, 0x12U, write_context));
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame).events_executed, 16U);
    EXPECT_NE(spi.peekRegister(sr) & crcerr, 0U);
}

TEST(SpiTimingTest, ClockGateFreezesAndResumesInFlightFrame) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    spi.setEcho(true);
    configureTiming(spi);
    const fil::sim::SimTimeNs frame = spi.sckPeriodNs() * 8U;
    const fil::sim::SimTimeNs half = frame / 2U;

    ASSERT_TRUE(spi.write(dr, byte, 0x5aU, write_context));
    EXPECT_TRUE(spi.busy());
    static_cast<void>(loop.runDueEvents(half));
    spi.setClockEnabled(false);
    EXPECT_FALSE(spi.clockEnabled());
    EXPECT_TRUE(spi.busy()) << "gating preserves the in-flight frame";
    ASSERT_EQ(loop.runDueEvents(loop.now() + frame * 2U).events_executed, 0U);
    EXPECT_TRUE(spi.transferLog().empty());

    const fil::sim::SimTimeNs resume = loop.now();
    spi.setClockEnabled(true);
    EXPECT_TRUE(spi.clockEnabled());
    const fil::sim::SimTimeNs remaining = frame - half;
    ASSERT_GT(loop.runDueEvents(resume + remaining).events_executed, 0U);
    EXPECT_FALSE(spi.busy());
    ASSERT_EQ(spi.transferLog().size(), 1U);
    EXPECT_EQ(spi.transferLog().front().received.front(), 0x5aU);

    spi.setInputClockHz(0U);
    EXPECT_FALSE(spi.clockEnabled());
    spi.setInputClockHz(16'000'000U);
    EXPECT_TRUE(spi.clockEnabled());
}

TEST(SpiTimingTest, DmaRequestsFollowFifoThresholds) {
    fil::sim::EventLoop loop;
    fil::stm32g4::SpiPeripheral spi("SPI1", &loop);
    spi.setEcho(true);
    configureTiming(spi);
    std::vector<bool> requests;
    spi.setDmaRequestCallback([&](const bool transmit) { requests.push_back(transmit); });
    ASSERT_TRUE(spi.write(cr2, word, rx_dma | tx_dma, write_context));
    EXPECT_TRUE(!requests.empty() && requests.back()) << "TXE requests when the FIFO has room";
    const std::size_t before_frame = requests.size();
    const fil::sim::SimTimeNs frame = spi.sckPeriodNs() * 8U;
    ASSERT_TRUE(spi.write(dr, byte, 0xa5U, write_context));
    ASSERT_EQ(loop.runDueEvents(frame).events_executed, 16U);
    ASSERT_GT(requests.size(), before_frame);
    EXPECT_NE(std::find(requests.begin() + static_cast<std::ptrdiff_t>(before_frame),
                        requests.end(), false), requests.end())
        << "completed RX data requests receive DMA";
}

} // namespace
