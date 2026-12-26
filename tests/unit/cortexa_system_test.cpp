#include "fil/cortexa/system.hpp"
#include "fil/cpu/cpu_profiles.hpp"

#include <gtest/gtest.h>

#include <array>
#include <tuple>

namespace fil::cortexa {
namespace {

constexpr uint32_t mrs(unsigned op0, unsigned op1, unsigned crn, unsigned crm, unsigned op2, unsigned rt) {
    return 0xd5200000U | (op0 << 19U) | (op1 << 16U) | (crn << 12U) | (crm << 8U) | (op2 << 5U) | rt;
}

constexpr uint32_t msr(unsigned op0, unsigned op1, unsigned crn, unsigned crm, unsigned op2, unsigned rt) {
    return 0xd5000000U | (op0 << 19U) | (op1 << 16U) | (crn << 12U) | (crm << 8U) | (op2 << 5U) | rt;
}

constexpr uint64_t ccsidr(const unsigned ways, const unsigned sets) {
    return ((ways - 1U) << 3U) | ((sets - 1U) << 13U) | 2U;
}

constexpr std::array<cpu::AProfile, 6> all_profiles{
    cpu::AProfile::a35, cpu::AProfile::a53, cpu::AProfile::a55,
    cpu::AProfile::a57, cpu::AProfile::a72, cpu::AProfile::a76,
};

TEST(CortexASystemTest, ReadsCpuIdentityAndWritesArchitecturalState) {
    System system;
    Registers r;
    EXPECT_EQ(system.profile, cpu::AProfile::a53);
    ASSERT_TRUE(system.reg(r, mrs(3, 0, 0, 0, 0, 0)));
    EXPECT_EQ(r.x[0], 0x410fd034U);

    r.x[1] = 0x123456789abcdef0ULL;
    ASSERT_TRUE(system.reg(r, msr(3, 0, 12, 0, 0, 1)));
    EXPECT_EQ(system.vbar, 0x123456789abcd800ULL);
    ASSERT_TRUE(system.reg(r, mrs(3, 0, 12, 0, 0, 2)));
    EXPECT_EQ(r.x[2], system.vbar);
}

TEST(CortexASystemTest, AllProfilesExposeCatalogMidrAndCacheGeometry) {
    for (const auto profile : all_profiles) {
        const auto& info = cpu::aProfile(profile);
        System system;
        system.profile = profile;
        Registers r;
        SCOPED_TRACE(info.name);
        ASSERT_TRUE(system.reg(r, mrs(3, 0, 0, 0, 0, 0)));
        EXPECT_EQ(r.x[0], info.midr);
        EXPECT_EQ((r.x[0] >> 4U) & 0xfffU, info.part);

        for (const auto& [csselr, ways, sets] : {
                 std::tuple{0U, info.l1_dcache_ways, info.l1_dcache_sets},
                 std::tuple{1U, info.l1_icache_ways, info.l1_icache_sets},
                 std::tuple{2U, info.l2_ways, info.l2_sets},
                 std::tuple{3U, info.l2_ways, info.l2_sets},
             }) {
            system.csselr = csselr;
            ASSERT_TRUE(system.reg(r, mrs(3, 1, 0, 0, 0, 1)));
            EXPECT_EQ(r.x[1], ccsidr(ways, sets));
        }
        system.csselr = 4; // No L3.
        ASSERT_TRUE(system.reg(r, mrs(3, 1, 0, 0, 0, 1)));
        EXPECT_EQ(r.x[1], 0U);
    }
}

TEST(CortexASystemTest, PreservesExistingA53A57A72IdentityAndCoreGeometry) {
    struct Expectation {
        cpu::AProfile profile;
        uint64_t midr;
        uint64_t l1_icache;
        uint64_t l1_dcache;
        uint64_t l2;
    };
    constexpr std::array<Expectation, 3> expectations{{
        {cpu::AProfile::a53, 0x410fd034U, ccsidr(2U, 256U), ccsidr(4U, 128U), ccsidr(8U, 1024U)},
        {cpu::AProfile::a57, 0x410fd074U, ccsidr(3U, 256U), ccsidr(4U, 128U), ccsidr(16U, 2048U)},
        {cpu::AProfile::a72, 0x410fd084U, ccsidr(3U, 256U), ccsidr(4U, 128U), ccsidr(16U, 1024U)},
    }};
    for (const auto& expected : expectations) {
        System system;
        system.profile = expected.profile;
        Registers r;
        SCOPED_TRACE(cpu::aProfile(expected.profile).name);
        ASSERT_TRUE(system.reg(r, mrs(3, 0, 0, 0, 0, 0)));
        EXPECT_EQ(r.x[0], expected.midr);
        for (const auto& [csselr, geometry] : {
                 std::tuple{1U, expected.l1_icache},
                 std::tuple{0U, expected.l1_dcache},
                 std::tuple{2U, expected.l2},
             }) {
            system.csselr = csselr;
            ASSERT_TRUE(system.reg(r, mrs(3, 1, 0, 0, 0, 1)));
            EXPECT_EQ(r.x[1], geometry);
        }
    }
}

TEST(CortexASystemTest, MsrDaifPreservesOtherPstateAndMrsReturnsDaif) {
    System system;
    Registers r;
    r.pstate = 0x25;
    r.x[3] = 0x240;
    ASSERT_TRUE(system.reg(r, msr(3, 3, 4, 2, 1, 3)));
    EXPECT_EQ(r.pstate, 0x265U);
    ASSERT_TRUE(system.reg(r, mrs(3, 3, 4, 2, 1, 4)));
    EXPECT_EQ(r.x[4], 0x240U);
}

TEST(CortexASystemTest, ExceptionsSaveCurrentPcAndReturnFromEl1) {
    System system;
    Registers r;
    system.vbar = 0x8000;
    r.pc = 0x1234;
    r.sp = 0x9000;
    r.pstate = 0x5;
    system.exception(r, 0x25, 0x5678, false);
    EXPECT_EQ(system.elr, 0x1234U);
    EXPECT_EQ(system.esr, 0x25U);
    EXPECT_EQ(system.far, 0x5678U);
    EXPECT_EQ(r.pc, 0x8200U);
    EXPECT_EQ(r.sp, 0x9000U);
    ASSERT_TRUE(system.eret(r));
    EXPECT_EQ(r.pc, 0x1234U);
    EXPECT_EQ(r.pstate, 0x5U);
    EXPECT_EQ(r.sp, 0x9000U);
}

TEST(CortexASystemTest, ImmediateInterruptMasksAndIrqVector) {
    System system;
    Registers r;
    r.pstate = 5;
    ASSERT_TRUE(system.reg(r, 0xd5034fdf)); // msr daifset, #15
    EXPECT_EQ(r.pstate, 0x3c5U);
    ASSERT_TRUE(system.reg(r, 0xd50342ff)); // msr daifclr, #2
    EXPECT_EQ(r.pstate, 0x345U);
    system.esr = 123;
    system.exception(r, 0, 0, true);
    EXPECT_EQ(r.pc, 0x280U);
    EXPECT_EQ(system.esr, 123U);
}

TEST(CortexASystemTest, ExceptionFromEl0BanksSp0AndReturnsToIt) {
    System system;
    Registers r;
    system.sp0 = 0x7000;
    system.sp1 = 0x9000;
    r.pc = 0x1234;
    r.sp = system.sp0;
    r.pstate = 0;
    system.exception(r, 0x25, 0x5678, false);
    EXPECT_EQ(system.sp0, 0x7000U);
    EXPECT_EQ(r.sp, 0x9000U);
    ASSERT_TRUE(system.eret(r));
    EXPECT_EQ(r.sp, 0x7000U);
    EXPECT_EQ(r.pc, 0x1234U);
}

TEST(CortexASystemTest, UnrecognizedInstructionsAndSystemRegistersAreNotHandled) {
    System system;
    Registers r;
    EXPECT_FALSE(system.reg(r, 0xd503201fU)); // NOP.
    EXPECT_FALSE(system.reg(r, msr(3, 0, 15, 15, 7, 0)));
}

} // namespace
} // namespace fil::cortexa
