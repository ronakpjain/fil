#include "fil/cortexa/devices.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

namespace {
constexpr std::uint32_t mrs(const std::uint32_t reg) { return 0xd5300000U | (reg << 5U); }
constexpr std::uint32_t msr(const std::uint32_t reg) { return 0xd5100000U | (reg << 5U); }

TEST(CortexADevicesTest, Pl011WritesCharactersAndReportsTransmitReady) {
    fil::cortexa::Devices devices;
    std::vector<char> characters;
    devices.output = [&](const char c) { characters.push_back(c); };

    std::uint64_t value = 'A';
    ASSERT_TRUE(devices.access(0x09000000, 4, value, true));
    EXPECT_EQ(characters, (std::vector<char>{'A'}));
    value = 0;
    ASSERT_TRUE(devices.access(0x09000018, 4, value, false));
    EXPECT_EQ(value, 0x90U);
}

TEST(CortexADevicesTest, GicAcknowledgesEnabledSpiOneAndEndOfInterruptClearsIt) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 1;
    ASSERT_TRUE(devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(devices.access(0x08010000, 4, value, true));
    value = 2;
    ASSERT_TRUE(devices.access(0x08000104, 4, value, true)); // SPI 1 is ID 33.
    ASSERT_TRUE(devices.access(0x08000204, 4, value, true));
    EXPECT_TRUE(devices.irq());
    value = 0;
    ASSERT_TRUE(devices.access(0x0801000c, 4, value, false));
    EXPECT_EQ(value, 33U);
    value = 33;
    ASSERT_TRUE(devices.access(0x08010010, 4, value, true));
    EXPECT_FALSE(devices.irq());
}

TEST(CortexADevicesTest, GicExposesTwoBanksAndByteWidePriorityTargetRegisters) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 0;
    ASSERT_TRUE(devices.access(0x08000004, 4, value, false));
    EXPECT_EQ(value, 1U);
    ASSERT_TRUE(devices.access(0x08000008, 4, value, false));
    EXPECT_EQ(value, 0x0202043bU);
    value = 0x0000a000U;
    ASSERT_TRUE(devices.access(0x08000420, 4, value, true));
    value = 0;
    ASSERT_TRUE(devices.access(0x08000420, 4, value, false));
    EXPECT_EQ(value, 0x0000a000U);
    value = 1;
    ASSERT_TRUE(devices.access(0x08000821, 1, value, true));
    value = 0;
    ASSERT_TRUE(devices.access(0x08000821, 1, value, false));
    EXPECT_EQ(value, 1U);
    value = 0xffffffffU;
    ASSERT_TRUE(devices.access(0x08000f00, 4, value, true)); // mapped RAZ/WI
    ASSERT_TRUE(devices.access(0x08000f00, 4, value, false));
    EXPECT_EQ(value, 0U);
}

TEST(CortexADevicesTest, Pl011TransmitInterruptRoutesThroughSpiOne) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 1;
    ASSERT_TRUE(devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(devices.access(0x08010000, 4, value, true));
    value = 1U << 1U;
    ASSERT_TRUE(devices.access(0x08000104, 4, value, true));
    value = 1U << 5U;
    ASSERT_TRUE(devices.access(0x09000038, 4, value, true)); // TXIM
    EXPECT_TRUE(devices.irq());
    ASSERT_TRUE(devices.access(0x0801000c, 4, value, false));
    EXPECT_EQ(value, 33U);
}

TEST(CortexADevicesTest, Pl011ReceiveFifoAndInterruptStatus) {
    fil::cortexa::Devices devices;
    EXPECT_TRUE(devices.canReceive());
    for (std::uint8_t byte = 0; byte < 16; ++byte) EXPECT_TRUE(devices.receive(byte));
    EXPECT_FALSE(devices.canReceive());
    EXPECT_FALSE(devices.receive(16));
    std::uint64_t value = 0;
    ASSERT_TRUE(devices.access(0x09000018, 4, value, false));
    EXPECT_EQ(value, 0xc0U); // RXFF and TXFE
    ASSERT_TRUE(devices.access(0x0900003c, 4, value, false));
    EXPECT_EQ(value, 0x30U); // RX threshold and always-ready TX.
    value = 1U << 4U;
    ASSERT_TRUE(devices.access(0x09000038, 4, value, true));
    ASSERT_TRUE(devices.access(0x09000040, 4, value, false));
    EXPECT_EQ(value, 1U << 4U);
    value = 0;
    ASSERT_TRUE(devices.access(0x09000000, 4, value, false));
    EXPECT_EQ(value, 0U);
    EXPECT_TRUE(devices.canReceive());
    ASSERT_TRUE(devices.access(0x09000018, 4, value, false));
    EXPECT_EQ(value, 0x80U);
}

TEST(CortexADevicesTest, Pl011ReceiveTimeoutAndClear) {
    fil::cortexa::Devices devices;
    ASSERT_TRUE(devices.receive(0x5a));
    std::uint64_t value = 1U << 6U;
    ASSERT_TRUE(devices.access(0x09000038, 4, value, true));
    for (unsigned tick = 0; tick < 32; ++tick) devices.tick();
    ASSERT_TRUE(devices.access(0x09000040, 4, value, false));
    EXPECT_EQ(value, 1U << 6U);
    value = 1U << 6U;
    ASSERT_TRUE(devices.access(0x09000044, 4, value, true));
    ASSERT_TRUE(devices.access(0x09000040, 4, value, false));
    EXPECT_EQ(value, 0U);
}

TEST(CortexADevicesTest, GicSpiLevelReraisesAfterEoiUntilDeasserted) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 1;
    ASSERT_TRUE(devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(devices.access(0x08010000, 4, value, true));
    value = 1U << 16U;
    ASSERT_TRUE(devices.access(0x08000104, 4, value, true)); // SPI 16 is ID 48.
    devices.setSpi(16, true);
    EXPECT_TRUE(devices.irq());
    value = 0;
    ASSERT_TRUE(devices.access(0x0801000c, 4, value, false));
    EXPECT_EQ(value, 48U);
    value = 48;
    ASSERT_TRUE(devices.access(0x08010010, 4, value, true));
    EXPECT_TRUE(devices.irq());
    devices.setSpi(16, false);
    EXPECT_FALSE(devices.irq());
}

TEST(CortexADevicesTest, PrivateTargetRegistersIdentifyTheCurrentCpu) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 0;
    ASSERT_TRUE(devices.access(0x08000800, 4, value, true));
    ASSERT_TRUE(devices.access(0x08000800, 4, value, false));
    EXPECT_EQ(value, 0x01010101U);
}

TEST(CortexADevicesTest, InterruptWindowTracksUartTimeoutAndUnmaskedTimers) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 1;
    ASSERT_TRUE(devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(devices.access(0x08010000, 4, value, true));
    value = 1U << 6;
    ASSERT_TRUE(devices.access(0x09000038, 4, value, true));
    ASSERT_TRUE(devices.receive('A'));
    EXPECT_EQ(devices.interruptWindow(64), 32U);
    value = 11;
    ASSERT_TRUE(devices.timer(msr(0xdf18), value, true));
    value = 1;
    ASSERT_TRUE(devices.timer(msr(0xdf19), value, true));
    devices.tick(5);
    EXPECT_EQ(devices.interruptWindow(64), 6U);
    EXPECT_EQ(devices.interruptWindow(3), 3U);
    value = 3;
    ASSERT_TRUE(devices.timer(msr(0xdf19), value, true));
    EXPECT_EQ(devices.interruptWindow(64), 27U);
}

TEST(CortexADevicesTest, PhysicalAndVirtualTimersUseRawSystemRegisterInstructions) {
    fil::cortexa::Devices devices;
    std::uint64_t value = 0;
    value = 1;
    ASSERT_TRUE(devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(devices.access(0x08010000, 4, value, true));
    value = (1U << 27U) | (1U << 30U);
    ASSERT_TRUE(devices.access(0x08000100, 4, value, true));
    ASSERT_TRUE(devices.timer(mrs(0xdf00), value, false));
    EXPECT_EQ(value, 24'000'000U);
    EXPECT_FALSE(devices.timer(msr(0xdf20), value, true));
    EXPECT_FALSE(devices.timer(0xd51ce060U, value, true)); // CNTVOFF_EL2
    value = 3;
    ASSERT_TRUE(devices.timer(msr(0xdf10), value, true)); // CNTP_TVAL
    value = 1;
    ASSERT_TRUE(devices.timer(msr(0xdf11), value, true));
    devices.tick();
    devices.tick();
    EXPECT_FALSE(devices.irq());
    devices.tick();
    EXPECT_TRUE(devices.irq());
    ASSERT_TRUE(devices.timer(mrs(0xdf10), value, false));
    EXPECT_EQ(value, 0U);
    ASSERT_TRUE(devices.access(0x0801000c, 4, value, false));
    EXPECT_EQ(value, 30U);
    value = 30;
    ASSERT_TRUE(devices.access(0x08010010, 4, value, true));
    EXPECT_TRUE(devices.irq()) << "an asserted level timer re-pends after EOI";

    value = 2;
    ASSERT_TRUE(devices.timer(msr(0xdf11), value, true)); // disable physical timer
    value = 5;
    ASSERT_TRUE(devices.timer(msr(0xdf18), value, true)); // CNTV_TVAL
    value = 1;
    ASSERT_TRUE(devices.timer(msr(0xdf19), value, true));
    devices.wait_limit = 1;
    devices.wait();
    ASSERT_TRUE(devices.timer(mrs(0xdf02), value, false));
    EXPECT_EQ(value, 3U);
    devices.wait_limit = 8;
    devices.wait();
    EXPECT_TRUE(devices.irq());
    ASSERT_TRUE(devices.timer(mrs(0xdf02), value, false));
    EXPECT_EQ(value, 8U);
}
} // namespace
