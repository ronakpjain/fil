#include "fil/cpu/cpu_profiles.hpp"

#include <gtest/gtest.h>

#include <set>

namespace fil::cpu {
namespace {
TEST(CpuProfilesTest, ParsesAllMProfilesAndExposesDistinctCpuids) {
    std::set<std::uint32_t> ids;
    for (const auto name : {"cortex-m4", "cortex-m7", "cortex-m33"}) {
        const auto profile = parseMProfile(name);
        ASSERT_TRUE(profile.has_value()) << name;
        EXPECT_EQ(mcuProfile(*profile).name, name);
        ids.insert(mcuProfile(*profile).cpuid);
    }
    EXPECT_EQ(ids.size(), 3U);
    EXPECT_TRUE(mcuProfile(MProfile::m7).double_precision_fpu);
    EXPECT_TRUE(mcuProfile(MProfile::m33).trustzone);
    EXPECT_EQ(mcuProfile(MProfile::m4).architecture, "armv7e-m");
    EXPECT_EQ(mcuProfile(MProfile::m33).architecture, "armv8-m.main");
    EXPECT_FALSE(parseMProfile("cortex-a53").has_value());
}

TEST(CpuProfilesTest, ParsesAllAProfilesWithMatchingIdsAndDeviceTreeCompatible) {
    for (const auto name : {"cortex-a35", "cortex-a53", "cortex-a55", "cortex-a57", "cortex-a72", "cortex-a76"}) {
        const auto profile = parseAProfile(name);
        ASSERT_TRUE(profile.has_value()) << name;
        const auto& info = aProfile(*profile);
        EXPECT_EQ(info.name, name);
        EXPECT_EQ(info.fdt_compatible, std::string("arm,") + name);
        EXPECT_EQ((info.midr >> 4U) & 0xfffU, info.part);
    }
    EXPECT_FALSE(parseAProfile("cortex-m4").has_value());
}
} // namespace
} // namespace fil::cpu
