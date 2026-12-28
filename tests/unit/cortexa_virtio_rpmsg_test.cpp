#include "fil/common/little_endian.hpp"
#include "fil/cortexa/image.hpp"
#include "fil/cortexa/virtio_rpmsg.hpp"
#include "fil/cpu/cortex_a53.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

namespace fil::cortexa {
namespace {
class VirtioRpmsgTest : public testing::Test {
protected:
    static constexpr std::uint32_t desc_table = 0x100U;
    static constexpr std::uint32_t avail_ring = 0x300U;
    static constexpr std::uint32_t used_ring = 0x400U;
    static constexpr std::uint32_t buffer0 = 0x800U;
    static constexpr std::uint32_t buffer1 = 0xc00U;

    std::vector<std::uint8_t> ram = std::vector<std::uint8_t>(16U * 1024U, 0U);
    VirtioRpmsg device{ram};
    std::vector<std::vector<std::uint8_t>> transmitted;
    bool irq{false};

    void SetUp() override {
        device.setTransmitCallback(
            [&](std::span<const std::uint8_t> packet) { transmitted.emplace_back(packet.begin(), packet.end()); });
        device.setIrqCallback([&](bool asserted) { irq = asserted; });
    }

    void writeReg(std::uint32_t offset, std::uint32_t value) {
        ASSERT_TRUE(device.write(offset, mem::AccessSize::word, value, {}));
    }

    std::uint32_t readReg(std::uint32_t offset) {
        return static_cast<std::uint32_t>(device.read(offset, mem::AccessSize::word, {}).value());
    }

    void negotiate() {
        writeReg(0x024, 0);
        writeReg(0x020, 1U);
        writeReg(0x024, 1);
        writeReg(0x020, 1U);
        writeReg(0x070, 15U);
        ASSERT_EQ(readReg(0x070), 15U);
    }

    void configureQueue(std::uint32_t index, std::uint32_t num, std::uint32_t desc, std::uint32_t avail,
                        std::uint32_t used) {
        writeReg(0x030, index);
        writeReg(0x038, num);
        writeReg(0x080, static_cast<std::uint32_t>(ram_base) + desc);
        writeReg(0x084, 0);
        writeReg(0x090, static_cast<std::uint32_t>(ram_base) + avail);
        writeReg(0x094, 0);
        writeReg(0x0a0, static_cast<std::uint32_t>(ram_base) + used);
        writeReg(0x0a4, 0);
        writeReg(0x044, 1);
    }

    void descriptor(std::uint32_t table, std::uint32_t index, std::uint32_t address, std::uint32_t length,
                    std::uint16_t flags, std::uint16_t next = 0) {
        const auto at = table + index * 16U;
        writeLittle(ram, at, static_cast<std::uint64_t>(ram_base + address));
        writeLittle(ram, at + 8U, length);
        writeLittle(ram, at + 12U, flags);
        writeLittle(ram, at + 14U, next);
    }

    void available(std::uint32_t ring, std::uint32_t index, std::uint16_t head) {
        writeLittle(ram, ring + 2U, static_cast<std::uint16_t>(index));
        writeLittle(ram, ring + 4U + (index - 1U) * 2U, head);
    }

    std::uint16_t usedIndex(std::uint32_t ring) const { return readLittle<std::uint16_t>(ram, ring + 2U); }
    std::uint32_t usedId(std::uint32_t ring, std::uint32_t slot) const {
        return readLittle<std::uint32_t>(ram, ring + 4U + slot * 8U);
    }
    std::uint32_t usedLength(std::uint32_t ring, std::uint32_t slot) const {
        return readLittle<std::uint32_t>(ram, ring + 8U + slot * 8U);
    }
};

TEST_F(VirtioRpmsgTest, ReportsIdentityFeaturesAndFeatureNegotiation) {
    EXPECT_EQ(readReg(0x000), 0x74726976U);
    EXPECT_EQ(readReg(0x004), 2U);
    EXPECT_EQ(readReg(0x008), 7U);
    EXPECT_EQ(readReg(0x034), VirtioRpmsg::queue_max);
    writeReg(0x014, 0);
    EXPECT_EQ(readReg(0x010), 1U);
    writeReg(0x014, 1);
    EXPECT_EQ(readReg(0x010), 1U);
    writeReg(0x024, 0);
    writeReg(0x020, 1U);
    writeReg(0x024, 1);
    writeReg(0x020, 1U);
    writeReg(0x070, 1U | 2U | 4U | 8U);
    EXPECT_EQ(readReg(0x070), 15U);
    writeReg(0x070, 0U);
    EXPECT_EQ(readReg(0x070), 0U);
    writeReg(0x024, 0);
    writeReg(0x020, 1U | 2U);
    writeReg(0x024, 1);
    writeReg(0x020, 1U);
    writeReg(0x070, 1U | 2U | 4U | 8U);
    EXPECT_EQ(readReg(0x070), 7U) << "unsupported feature clears FEATURES_OK";
}

TEST_F(VirtioRpmsgTest, TransmitsGuestRpmmsgPacketAndCompletesUsedRing) {
    negotiate();
    configureQueue(VirtioRpmsg::tx_queue, 8U, desc_table, avail_ring, used_ring);
    const std::array<std::uint8_t, 21> packet{
        0x00, 0x04, 0x00, 0x00, // src = 1024
        0x35, 0x00, 0x00, 0x00, // dst = 53 (name service)
        0x00, 0x00, 0x00, 0x00, // reserved
        0x05, 0x00, // len = 5
        0x00, 0x00, // flags
        'h',  'e',  'l',  'l',  'o',
    };
    std::memcpy(ram.data() + buffer0, packet.data(), packet.size());
    descriptor(desc_table, 0, buffer0, static_cast<std::uint32_t>(packet.size()), 0);
    available(avail_ring, 1, 0);
    writeReg(0x050, VirtioRpmsg::tx_queue);
    ASSERT_EQ(transmitted.size(), 1U);
    EXPECT_EQ(transmitted[0], (std::vector<std::uint8_t>(packet.begin(), packet.end())));
    EXPECT_EQ(usedIndex(used_ring), 1U);
    EXPECT_EQ(usedId(used_ring, 0), 0U);
    EXPECT_EQ(usedLength(used_ring, 0), 0U);
    EXPECT_EQ(readReg(0x060), 1U);
    EXPECT_TRUE(irq);
    writeReg(0x064, 1U);
    EXPECT_EQ(readReg(0x060), 0U);
    EXPECT_FALSE(irq);
}

TEST_F(VirtioRpmsgTest, TransmitSupportsDescriptorChainsAndRejectsMalformedBuffers) {
    negotiate();
    configureQueue(VirtioRpmsg::tx_queue, 8U, desc_table, avail_ring, used_ring);
    writeLittle<std::uint32_t>(ram, buffer0, 0x11223344U);
    writeLittle<std::uint32_t>(ram, buffer0 + 4U, 0x55667788U);
    writeLittle<std::uint32_t>(ram, buffer1, 0x99aabbccU);
    descriptor(desc_table, 0, buffer0, 8U, 1, 1);
    descriptor(desc_table, 1, buffer1, 4U, 0);
    available(avail_ring, 1, 0);
    writeReg(0x050, VirtioRpmsg::tx_queue);
    ASSERT_EQ(transmitted.size(), 1U);
    EXPECT_EQ(transmitted[0].size(), 12U);

    descriptor(desc_table, 2, buffer0, 4U, 2); // write descriptor in TX chain
    available(avail_ring, 2, 2);
    descriptor(desc_table, 3, 0x20000U, 4U, 0); // outside shared RAM
    available(avail_ring, 3, 3);
    writeReg(0x050, VirtioRpmsg::tx_queue);
    EXPECT_EQ(transmitted.size(), 1U);
    EXPECT_EQ(usedIndex(used_ring), 3U);
}

TEST_F(VirtioRpmsgTest, TransmitBoundsTheWholeChain) {
    negotiate();
    configureQueue(VirtioRpmsg::tx_queue, 8U, desc_table, avail_ring, used_ring);
    descriptor(desc_table, 0, buffer0, 257, 1, 1);
    descriptor(desc_table, 1, buffer1, 256, 0);
    descriptor(desc_table, 2, buffer0, 256, 1, 1);
    available(avail_ring, 1, 0);
    available(avail_ring, 2, 2);
    writeReg(0x050, VirtioRpmsg::tx_queue);
    EXPECT_EQ(usedIndex(used_ring), 2U);
    ASSERT_EQ(transmitted.size(), 1U);
    EXPECT_EQ(transmitted.front().size(), 512U);
}

TEST_F(VirtioRpmsgTest, SameValueDmaInvalidatesExclusiveLoad) {
    negotiate();
    configureQueue(VirtioRpmsg::rx_queue, 8U, desc_table, avail_ring, used_ring);
    descriptor(desc_table, 0, buffer0, 512U, 2);
    available(avail_ring, 1, 0);
    cpu::CortexA53 core(ram);
    core.regs.pc = ram_base;
    core.regs.x[1] = ram_base + buffer0;
    writeLittle(ram, 0, 0xc85f7c20U); // ldxr x0,[x1]
    writeLittle(ram, 4, 0xc8027c20U); // stxr w2,x0,[x1]
    ASSERT_EQ(core.step(), cpu::A64Stop::running);
    ASSERT_TRUE(device.receive(std::array<std::uint8_t, 1>{0}));
    ASSERT_EQ(core.step(), cpu::A64Stop::running);
    EXPECT_EQ(core.regs.x[2], 1U);
}

TEST_F(VirtioRpmsgTest, ReceivesIntoPostedRxBuffersIncludingChains) {
    negotiate();
    configureQueue(VirtioRpmsg::rx_queue, 8U, desc_table, avail_ring, used_ring);
    descriptor(desc_table, 0, buffer0, 512U, 2);
    available(avail_ring, 1, 0);
    const std::array<std::uint8_t, 6> packet{'p', 'i', 'n', 'g', '!', '!'};
    ASSERT_TRUE(device.receive(packet));
    EXPECT_EQ(std::memcmp(ram.data() + buffer0, packet.data(), packet.size()), 0);
    EXPECT_EQ(usedIndex(used_ring), 1U);
    EXPECT_EQ(usedId(used_ring, 0), 0U);
    EXPECT_EQ(usedLength(used_ring, 0), 6U);
    EXPECT_EQ(readReg(0x060), 1U);
    EXPECT_TRUE(irq);
    EXPECT_FALSE(device.receive(packet)) << "no posted RX buffers remain";

    // Chained writable descriptors split a packet across two guest buffers.
    descriptor(desc_table, 1, buffer1, 4U, 2 | 1U, 2);
    descriptor(desc_table, 2, buffer1 + 4U, 4U, 2);
    available(avail_ring, 2, 1);
    const std::array<std::uint8_t, 6> chained{'a', 'b', 'c', 'd', 'e', 'f'};
    ASSERT_TRUE(device.receive(chained));
    EXPECT_EQ(std::memcmp(ram.data() + buffer1, "abcd", 4U), 0);
    EXPECT_EQ(std::memcmp(ram.data() + buffer1 + 4U, "ef", 2U), 0);
    EXPECT_EQ(usedIndex(used_ring), 2U);
    EXPECT_EQ(usedLength(used_ring, 1), 6U);

    descriptor(desc_table, 3, buffer0, 2U, 2); // too small for a 6-byte packet
    available(avail_ring, 3, 3);
    EXPECT_FALSE(device.receive(chained));
    EXPECT_EQ(usedIndex(used_ring), 2U) << "a too-small RX buffer stays posted";
}

TEST_F(VirtioRpmsgTest, IgnoresQueuesUntilNegotiatedAndResetsCleanly) {
    EXPECT_FALSE(device.receive(std::array<std::uint8_t, 1>{1}));
    configureQueue(VirtioRpmsg::tx_queue, 8U, desc_table, avail_ring, used_ring);
    descriptor(desc_table, 0, buffer0, 4U, 0);
    available(avail_ring, 1, 0);
    writeReg(0x050, VirtioRpmsg::tx_queue);
    EXPECT_TRUE(transmitted.empty());
    writeReg(0x070, 0U);
    EXPECT_EQ(readReg(0x070), 0U);
    EXPECT_EQ(readReg(0x044), 0U);
    EXPECT_EQ(readReg(0x060), 0U);
}
} // namespace
} // namespace fil::cortexa
