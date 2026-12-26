#include "fil/cortexa/image.hpp"
#include "fil/cortexa/virtio_block.hpp"
#include "fil/common/little_endian.hpp"

#include <gtest/gtest.h>

#include <array>
#include <sstream>

namespace fil::cortexa {
namespace {
class CortexAVirtioBlockTest : public testing::Test {
protected:
    static constexpr unsigned table = 0x100, avail = 0x200, used = 0x300, header = 0x400, status = 0x500;
    std::array<std::uint8_t, 8192> ram{};
    std::istringstream disk{std::string(512, 'A') + std::string(512, 'B')};
    bool irq{};
    VirtioBlock device{ram, disk, 1024, [&](bool asserted) { irq = asserted; }};

    void reg(unsigned offset, unsigned value) { ASSERT_TRUE(device.write(offset, mem::AccessSize::word, value, {})); }

    std::uint64_t reg(unsigned offset) { return device.read(offset, mem::AccessSize::word, {}).value(); }

    void descriptor(unsigned index, unsigned data, unsigned length, std::uint16_t flags, std::uint16_t next = 0) {
        const auto start = table + index * 16;
        writeLittle(ram, start, ram_base + data);
        writeLittle(ram, start + 8, length);
        writeLittle(ram, start + 12, flags);
        writeLittle(ram, start + 14, next);
    }

    void SetUp() override {
        reg(0x024, 0);
        reg(0x020, 1U << 5);
        reg(0x024, 1);
        reg(0x020, 1);
        reg(0x038, 8);
        reg(0x080, ram_base + table);
        reg(0x090, ram_base + avail);
        reg(0x0a0, ram_base + used);
        reg(0x044, 1);
        reg(0x070, 15);
        descriptor(0, header, 16, 1, 1);
        descriptor(1, 0x600, 512, 3, 2);
        descriptor(2, status, 1, 2);
        ram[status] = 0xff;
        writeLittle<std::uint16_t>(ram, avail + 2, 1);
    }
};

TEST_F(CortexAVirtioBlockTest, ReadsScatterBuffersInOrderAndAcknowledgesInterrupt) {
    descriptor(2, 0x900, 512, 3, 3);
    descriptor(3, status, 1, 2);
    ASSERT_EQ(reg(0x034), 256U);
    EXPECT_EQ(reg(0x100), 2U);
    reg(0x050, 0);
    EXPECT_EQ(ram[0x600], 'A');
    EXPECT_EQ(ram[0x900], 'B');
    EXPECT_EQ(ram[status], 0);
    EXPECT_EQ(readLittle<std::uint16_t>(ram, used + 2), 1U);
    EXPECT_EQ(readLittle<std::uint32_t>(ram, used + 8), 1025U);
    EXPECT_TRUE(irq);
    EXPECT_EQ(reg(0x060), 1U);
    reg(0x064, 1);
    EXPECT_FALSE(irq);
}

TEST_F(CortexAVirtioBlockTest, RefusesWritesAndResetsQueueState) {
    writeLittle(ram, header, 1U);
    descriptor(1, 0x600, 512, 1, 2);
    reg(0x050, 0);
    EXPECT_EQ(ram[status], 1U);
    EXPECT_EQ(readLittle<std::uint32_t>(ram, used + 8), 1U);
    reg(0x070, 0);
    EXPECT_FALSE(irq);
    EXPECT_EQ(reg(0x044), 0U);
    EXPECT_EQ(reg(0x070), 0U);
}

TEST_F(CortexAVirtioBlockTest, InvalidChainCannotPartiallyOverwriteRam) {
    descriptor(2, 0x900, 512, 3, 1);
    reg(0x050, 0);
    EXPECT_EQ(ram[0x600], 0);
    EXPECT_EQ(ram[status], 0xff);
    EXPECT_NE(reg(0x070) & 64, 0U);
}

TEST_F(CortexAVirtioBlockTest, RejectsOutOfRamQueueWithoutGuestAllocation) {
    reg(0x044, 0);
    reg(0x080, ram_base + 0x1ff0);
    reg(0x044, 1);
    reg(0x050, 0);
    EXPECT_EQ(reg(0x060), 0U);
    EXPECT_EQ(ram[status], 0xff);
}

TEST_F(CortexAVirtioBlockTest, RejectsOverflowingSector) {
    writeLittle(ram, header + 8, ~std::uint64_t{0});
    reg(0x050, 0);
    EXPECT_EQ(ram[status], 1U);
    EXPECT_EQ(ram[0x600], 0);
}
} // namespace
} // namespace fil::cortexa
