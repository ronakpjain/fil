#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/mem/memory_bus.hpp"

#include <gtest/gtest.h>

namespace fil {
namespace {
using cortexm::SystemControl;
using cpu::MProfile;
using mem::AccessContext;
using mem::AccessSize;

std::uint32_t readWord(SystemControl& sc, const std::uint32_t offset) {
    return static_cast<std::uint32_t>(sc.read(offset, AccessSize::word, {}).value());
}

void writeWord(SystemControl& sc, const std::uint32_t offset, const std::uint32_t value) {
    static_cast<void>(sc.write(offset, AccessSize::word, value, {}));
}

TEST(CortexMProfileTest, CpuIdAndClassificationFollowSelectedProfile) {
    SystemControl sc;
    EXPECT_EQ(sc.profile(), MProfile::m4);
    EXPECT_EQ(readWord(sc, 0xed00U), 0x410fc241U);
    sc.setProfile(MProfile::m7);
    EXPECT_EQ(readWord(sc, 0xed00U), 0x410fc271U);
    sc.setProfile(MProfile::m33);
    EXPECT_EQ(readWord(sc, 0xed00U), 0x410fd211U);
    sc.reset(0x08000000U);
    EXPECT_EQ(sc.profile(), MProfile::m33) << "reset must keep the configured CPU profile";
    EXPECT_EQ(readWord(sc, 0xed00U), 0x410fd211U);
}

TEST(CortexMProfileTest, M4KeepsProfileSpecificRegistersReadAsZero) {
    SystemControl sc;
    EXPECT_EQ(readWord(sc, 0xed78U), 0U);
    EXPECT_EQ(readWord(sc, 0xed90U), 0U);
    EXPECT_EQ(readWord(sc, 0xedd0U), 0U);
}

TEST(CortexMProfileTest, M7ModelsCacheIdentificationAndSelection) {
    SystemControl sc;
    sc.setProfile(MProfile::m7);
    EXPECT_EQ(readWord(sc, 0xed78U), 3U); // Separate L1 instruction/data caches.
    EXPECT_EQ(readWord(sc, 0xed7cU), 0x80004004U);
    const std::uint32_t expected = (127U << 13U) | (3U << 3U) | 3U; // 32 KiB 4-way 64-byte lines.
    EXPECT_EQ(readWord(sc, 0xed80U), expected);
    writeWord(sc, 0xed84U, 1U);
    EXPECT_EQ(readWord(sc, 0xed84U), 1U);
    EXPECT_EQ(readWord(sc, 0xed80U), expected);
    writeWord(sc, 0xed84U, 4U);
    EXPECT_EQ(readWord(sc, 0xed84U), 4U);
    EXPECT_EQ(readWord(sc, 0xed80U), 0U); // Only L1 is modeled.
}

TEST(CortexMProfileTest, M33ModelsMpuAndSauRegisters) {
    SystemControl sc;
    sc.setProfile(MProfile::m33);
    EXPECT_EQ(readWord(sc, 0xed90U), 0x00001000U); // 16 unified MPU regions.
    writeWord(sc, 0xed94U, 0xffffffffU);
    EXPECT_EQ(readWord(sc, 0xed94U), 7U);
    writeWord(sc, 0xed98U, 3U);
    writeWord(sc, 0xed9cU, 0x20000000U);
    writeWord(sc, 0xeda0U, 0x2000ffffU);
    EXPECT_EQ(readWord(sc, 0xed98U), 3U);
    EXPECT_EQ(readWord(sc, 0xed9cU), 0x20000000U);
    EXPECT_EQ(readWord(sc, 0xeda0U), 0x2000fffcU);
    writeWord(sc, 0xedacU, 0x40000000U);
    writeWord(sc, 0xedb0U, 0x40000003U);
    EXPECT_EQ(readWord(sc, 0xedacU), 0x40000000U);
    EXPECT_EQ(readWord(sc, 0xedb0U), 0x40000000U);
    writeWord(sc, 0xedc0U, 0x000000ffU);
    writeWord(sc, 0xedc4U, 0x44ff00ffU);
    EXPECT_EQ(readWord(sc, 0xedc0U), 0xffU);
    EXPECT_EQ(readWord(sc, 0xedc4U), 0x44ff00ffU);
    EXPECT_EQ(readWord(sc, 0xedd0U), 8U);
    writeWord(sc, 0xedd4U, 0xffffffffU);
    EXPECT_EQ(readWord(sc, 0xedd4U), 3U);
    writeWord(sc, 0xedd8U, 2U);
    writeWord(sc, 0xeddcU, 0x20000000U);
    writeWord(sc, 0xede0U, 0x20000003U);
    EXPECT_EQ(readWord(sc, 0xedd8U), 2U);
    EXPECT_EQ(readWord(sc, 0xeddcU), 0x20000000U);
    EXPECT_EQ(readWord(sc, 0xede0U), 0x20000000U);
}

TEST(CortexMProfileTest, CoreForwardsProfileWhenSystemControlAttaches) {
    mem::MemoryBus bus;
    cpu::CortexM4 core{bus};
    SystemControl sc;
    core.setProfile(MProfile::m7);
    core.setSystemControl(&sc);
    EXPECT_EQ(sc.profile(), MProfile::m7);
    core.setProfile(MProfile::m33);
    EXPECT_EQ(sc.profile(), MProfile::m33);
    EXPECT_EQ(core.profile(), MProfile::m33);
}
} // namespace
} // namespace fil
