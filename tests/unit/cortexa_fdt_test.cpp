#include "fil/cortexa/fdt.hpp"
#include "fil/cpu/cpu_profiles.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace {

bool contains(const std::vector<std::uint8_t>& bytes, const std::string_view text) {
    return std::search(bytes.begin(), bytes.end(), text.begin(), text.end()) != bytes.end();
}

std::uint32_t readBe32(const std::vector<std::uint8_t>& bytes, const std::size_t offset) {
    return (static_cast<std::uint32_t>(bytes[offset]) << 24U) |
           (static_cast<std::uint32_t>(bytes[offset + 1U]) << 16U) |
           (static_cast<std::uint32_t>(bytes[offset + 2U]) << 8U) | static_cast<std::uint32_t>(bytes[offset + 3U]);
}

TEST(CortexAFdtTest, BuildsAarch64MachineTreeWithDefaultCpu) {
    const auto dtb = fil::cortexa::deviceTree(512ULL * 1024ULL * 1024ULL, "console=ttyAMA0", 0U, 0U);

    ASSERT_GE(dtb.size(), 40U);
    EXPECT_EQ(readBe32(dtb, 0U), 0xd00dfeedU);
    EXPECT_EQ(readBe32(dtb, 4U), dtb.size());
    EXPECT_EQ(readBe32(dtb, 8U), 56U);
    EXPECT_EQ(readBe32(dtb, 16U), 40U);
    ASSERT_GE(dtb.size(), 56U);
    EXPECT_TRUE(std::all_of(dtb.begin() + 40, dtb.begin() + 56, [](auto byte) { return byte == 0; }));
    EXPECT_EQ(readBe32(dtb, 20U), 17U);
    EXPECT_TRUE(contains(dtb, "console=ttyAMA0"));
    EXPECT_TRUE(contains(dtb, "arm,cortex-a53"));
    EXPECT_TRUE(contains(dtb, "arm,armv8-timer"));
    EXPECT_TRUE(contains(dtb, "arm,cortex-a15-gic"));
    EXPECT_TRUE(contains(dtb, "arm,pl011"));
    EXPECT_TRUE(contains(dtb, "arm,psci-0.2"));
    EXPECT_FALSE(contains(dtb, "linux,initrd-start"));
}

TEST(CortexAFdtTest, UsesRequestedCpuAndIncludesOptionalInitrdBounds) {
    const auto dtb = fil::cortexa::deviceTree(0x20000000U, "root=/dev/ram", 0x48000000U, 0x48100000U, "arm,cortex-a72");

    ASSERT_FALSE(dtb.empty());
    EXPECT_TRUE(contains(dtb, "arm,cortex-a72"));
    EXPECT_TRUE(contains(dtb, "linux,initrd-start"));
    EXPECT_TRUE(contains(dtb, "linux,initrd-end"));
    EXPECT_TRUE(contains(dtb, "root=/dev/ram"));
}

TEST(CortexAFdtTest, ExposesEveryAProfileCompatibleString) {
    constexpr std::array<fil::cpu::AProfile, 6> profiles{
        fil::cpu::AProfile::a35, fil::cpu::AProfile::a53, fil::cpu::AProfile::a55,
        fil::cpu::AProfile::a57, fil::cpu::AProfile::a72, fil::cpu::AProfile::a76,
    };
    for (const auto profile : profiles) {
        const auto& info = fil::cpu::aProfile(profile);
        const auto dtb = fil::cortexa::deviceTree(0x20000000U, "", 0U, 0U, info.fdt_compatible);
        SCOPED_TRACE(info.name);
        ASSERT_FALSE(dtb.empty());
        EXPECT_TRUE(contains(dtb, info.fdt_compatible));
        EXPECT_TRUE(contains(dtb, "arm,armv8"));
    }
}

TEST(CortexAFdtTest, RejectsInvalidMemoryAndInitrdRanges) {
    EXPECT_TRUE(fil::cortexa::deviceTree(0U, "", 0U, 0U).empty());
    EXPECT_TRUE(fil::cortexa::deviceTree(1U, "", 0x48000000U, 0U).empty());
    EXPECT_TRUE(fil::cortexa::deviceTree(1U, "", 0x48000000U, 0x48000000U).empty());
    EXPECT_TRUE(fil::cortexa::deviceTree(1U, "", 0U, 0U, "").empty());
    EXPECT_TRUE(fil::cortexa::deviceTree(4096, "", 0x40000000, 0x40001001).empty());
    EXPECT_TRUE(fil::cortexa::deviceTree(4096, std::string_view("a\0b", 3), 0, 0).empty());
}

TEST(CortexAFdtTest, DescribesTheOptionalVirtioBlockDevice) {
    const auto without = fil::cortexa::deviceTree(0x20000000U, "", 0U, 0U, "arm,cortex-a53", false);
    const auto with = fil::cortexa::deviceTree(0x20000000U, "", 0U, 0U, "arm,cortex-a53", true);
    EXPECT_FALSE(contains(without, "virtio,mmio"));
    EXPECT_TRUE(contains(with, "virtio,mmio"));
    EXPECT_TRUE(contains(with, "virtio_mmio@a000000"));
}

} // namespace
