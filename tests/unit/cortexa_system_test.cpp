#include "fil/cortexa/system.hpp"

#include <gtest/gtest.h>

namespace fil::cortexa {
namespace {

constexpr uint32_t mrs(unsigned op0, unsigned op1, unsigned crn, unsigned crm, unsigned op2, unsigned rt) {
    return 0xd5200000U | (op0 << 19U) | (op1 << 16U) | (crn << 12U) | (crm << 8U) | (op2 << 5U) | rt;
}

constexpr uint32_t msr(unsigned op0, unsigned op1, unsigned crn, unsigned crm, unsigned op2, unsigned rt) {
    return 0xd5000000U | (op0 << 19U) | (op1 << 16U) | (crn << 12U) | (crm << 8U) | (op2 << 5U) | rt;
}

TEST(CortexASystemTest, ReadsCpuIdentityAndWritesArchitecturalState) {
    System system;
    Registers r;
    ASSERT_TRUE(system.reg(r, mrs(3, 0, 0, 0, 0, 0)));
    EXPECT_EQ(r.x[0], 0x410fd034);

    r.x[1] = 0x123456789abcdef0;
    ASSERT_TRUE(system.reg(r, msr(3, 0, 12, 0, 0, 1)));
    EXPECT_EQ(system.vbar, 0x123456789abcd800);
    ASSERT_TRUE(system.reg(r, mrs(3, 0, 12, 0, 0, 2)));
    EXPECT_EQ(r.x[2], system.vbar);
}

TEST(CortexASystemTest, CpuProfilesExposeTheirPartAndCacheGeometry) {
    for (const unsigned part : {0xd03U, 0xd07U, 0xd08U}) {
        System system;
        Registers r;
        system.part = part;
        ASSERT_TRUE(system.reg(r, mrs(3, 0, 0, 0, 0, 0)));
        EXPECT_EQ((r.x[0] >> 4U) & 0xfffU, part);

        system.csselr = 2; // Unified L2.
        ASSERT_TRUE(system.reg(r, mrs(3, 1, 0, 0, 0, 1)));
        EXPECT_EQ((r.x[1] >> 3U) & 0x3ffU, part == 0xd03 ? 7U : 15U);
        EXPECT_EQ((r.x[1] >> 13U) & 0x7fffU, part == 0xd07 ? 2047U : 1023U);
    }
}

TEST(CortexASystemTest, MsrDaifPreservesOtherPstateAndMrsReturnsDaif) {
    System system;
    Registers r;
    r.pstate = 0x25;
    r.x[3] = 0x240;
    ASSERT_TRUE(system.reg(r, msr(3, 3, 4, 2, 1, 3)));
    EXPECT_EQ(r.pstate, 0x265);
    ASSERT_TRUE(system.reg(r, mrs(3, 3, 4, 2, 1, 4)));
    EXPECT_EQ(r.x[4], 0x240);
}

TEST(CortexASystemTest, ExceptionsSaveCurrentPcAndReturnFromEl1) {
    System system;
    Registers r;
    system.vbar = 0x8000;
    r.pc = 0x1234;
    r.sp = 0x9000;
    r.pstate = 0x5;
    system.exception(r, 0x25, 0x5678, false);
    EXPECT_EQ(system.elr, 0x1234);
    EXPECT_EQ(system.esr, 0x25);
    EXPECT_EQ(system.far, 0x5678);
    EXPECT_EQ(r.pc, 0x8200);
    EXPECT_EQ(r.sp, 0x9000);
    ASSERT_TRUE(system.eret(r));
    EXPECT_EQ(r.pc, 0x1234);
    EXPECT_EQ(r.pstate, 0x5);
    EXPECT_EQ(r.sp, 0x9000);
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
    EXPECT_EQ(system.sp0, 0x7000);
    EXPECT_EQ(r.sp, 0x9000);
    ASSERT_TRUE(system.eret(r));
    EXPECT_EQ(r.sp, 0x7000);
    EXPECT_EQ(r.pc, 0x1234);
}

TEST(CortexASystemTest, UnrecognizedInstructionsAndSystemRegistersAreNotHandled) {
    System system;
    Registers r;
    EXPECT_FALSE(system.reg(r, 0xd503201fU)); // NOP.
    EXPECT_FALSE(system.reg(r, msr(3, 0, 15, 15, 7, 0)));
}

} // namespace
} // namespace fil::cortexa
