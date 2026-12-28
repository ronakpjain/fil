#include "fil/cortexa/registers.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace {

TEST(CortexARegistersTest, RegisterThirtyOneSelectsZeroOrStackPointer) {
    fil::cortexa::Registers r;
    r.sp = 0x1234U;
    EXPECT_EQ(r.get(31), 0U);
    EXPECT_EQ(r.get(31, true), 0x1234U);
    r.set(31, 0x5678U);
    EXPECT_EQ(r.sp, 0x1234U);
    r.set(31, 0x5678U, true);
    EXPECT_EQ(r.sp, 0x5678U);
}

TEST(CortexARegistersTest, EvaluatesAllConditionCodesFromNzcv) {
    fil::cortexa::Registers r;
    r.pstate = (1U << 31U) | (1U << 29U);
    const bool expected[] = {false, true,  true,  false, true,  false, false, true,
                             true,  false, false, true,  false, true,  true,  true};
    for (unsigned cond = 0; cond < 16U; ++cond) { EXPECT_EQ(r.condition(cond), expected[cond]) << cond; }
}

TEST(CortexAIntegerTest, AddImmediateAndSetFlags) {
    fil::cortexa::Registers r;
    r.x[1] = 0xffffffffU;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x3100043fU)); // ADDS WZR, W1, #1
    EXPECT_EQ(r.x[1], 0xffffffffU);
    EXPECT_EQ(r.pstate & 0xf0000000U, 0x60000000U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x91000422U)); // ADD X2, X1, #1
    EXPECT_EQ(r.x[2], 0x100000000ULL);
}

TEST(CortexAIntegerTest, AddImmediateReadsStackPointerWithAndWithoutFlags) {
    fil::cortexa::Registers r;
    r.sp = 41U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x910007e0U)); // ADD X0, SP, #1
    EXPECT_EQ(r.x[0], 42U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0xb10007ffU)); // CMN SP, #1
    EXPECT_EQ(r.pstate & 0xf0000000U, 0U);
    r.x[1] = 41;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xeb2143ffU)); // CMP SP, W1, UXTW
    EXPECT_EQ(r.pstate & 0xf0000000U, 0x60000000U);
    EXPECT_EQ(r.sp, 41U);
}

TEST(CortexAIntegerTest, AddSubtractWithCarrySetCorrectOverflowFlags) {
    fil::cortexa::Registers r;
    r.x[1] = 0x7fffffffffffffffULL;
    r.x[2] = 0U;
    r.pstate = 1U << 29U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xba020020U)); // ADCS X0, X1, X2
    EXPECT_EQ(r.x[0], 0x8000000000000000ULL);
    EXPECT_EQ(r.pstate & 0xf0000000U, 0x90000000U);

    r.x[1] = 0x8000000000000000ULL;
    r.x[2] = 1U;
    r.pstate = 1U << 29U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xfa020020U)); // SBCS X0, X1, X2
    EXPECT_EQ(r.x[0], 0x7fffffffffffffffULL);
    EXPECT_EQ(r.pstate & 0xf0000000U, 0x30000000U);
}

TEST(CortexAIntegerTest, ShiftedArithmeticAndLogicalOperations) {
    fil::cortexa::Registers r;
    r.x[1] = 7U;
    r.x[2] = 3U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x8b020c23U)); // ADD X3, X1, X2, LSL #3
    EXPECT_EQ(r.x[3], 31U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0xaa020023U)); // ORR X3, X1, X2
    EXPECT_EQ(r.x[3], 7U);
}

TEST(CortexAIntegerTest, LogicalImmediateAndsUsesNonInvertedMask) {
    fil::cortexa::Registers r;
    r.x[1] = 0x1234U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xf2401c20U)); // ANDS X0, X1, #0xff
    EXPECT_EQ(r.x[0], 0x34U);
    EXPECT_EQ(r.pstate & 0xf0000000U, 0U);
}

TEST(CortexAIntegerTest, MoveWideAndBitfieldOperations) {
    fil::cortexa::Registers r;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xd2a24681U)); // MOVZ X1, #0x1234, LSL #16
    EXPECT_EQ(r.x[1], 0x12340000ULL);
    EXPECT_TRUE(fil::cortexa::integer(r, 0xf2cacf01U)); // MOVK X1, #0x5678, LSL #32
    EXPECT_EQ(r.x[1], 0x567812340000ULL);
    r.x[2] = 0x12345678U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x530c4c43U)); // UBFX W3, W2, #12, #8
    EXPECT_EQ(r.x[3], 0x45U);
}

TEST(CortexAIntegerTest, BitfieldInsertAndSignedExtract) {
    fil::cortexa::Registers r;
    r.x[0] = 0xffffffffffffffffULL;
    r.x[1] = 0x5aU;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xb3781c20U)); // BFI X0, X1, #8, #8
    EXPECT_EQ(r.x[0], 0xffffffffffff5affULL);
    r.x[1] = 0x8001U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x93783c20U)); // SBFIZ X0, X1, #8, #16
    EXPECT_EQ(r.x[0], 0xffffffffff800100ULL);
    r.x[3] = ~0ULL;
    ASSERT_TRUE(fil::cortexa::integer(r, 0xb3483c23U)); // BFXIL X3, X1, #8, #8
    EXPECT_EQ(r.x[3], 0xffffffffffffff80ULL);
    r.x[2] = 0x1234;
    ASSERT_TRUE(fil::cortexa::integer(r, 0x93c22023U)); // EXTR X3, X1, X2, #8
    EXPECT_EQ(r.x[3], 0x0100000000000012ULL);
}

TEST(CortexAIntegerTest, ConditionalSelectAndVariableShift) {
    fil::cortexa::Registers r;
    r.x[1] = 5U;
    r.x[2] = 9U;
    r.pstate = 1U << 30U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9a820023U)); // CSEL X3, X1, X2, EQ
    EXPECT_EQ(r.x[3], 5U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9ac22023U)); // LSLV X3, X1, X2
    EXPECT_EQ(r.x[3], 2560U);
}

TEST(CortexAIntegerTest, ConditionalSelectVariantsApplyCorrectFallback) {
    fil::cortexa::Registers r;
    r.x[1] = 5U;
    r.x[2] = 9U;
    r.pstate = 0U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x1a820423U)); // CSINC X3, X1, X2, EQ
    EXPECT_EQ(r.x[3], 10U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x5a820023U)); // CSINV W3, W1, W2, EQ
    EXPECT_EQ(r.x[3], 0xfffffff6ULL);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x5a820423U)); // CSNEG W3, W1, W2, EQ
    EXPECT_EQ(r.x[3], 0xfffffff7ULL);
}

TEST(CortexAIntegerTest, ConditionalCompareUsesImmediateAndFallbackNzcv) {
    fil::cortexa::Registers r;
    r.x[0] = 5U;
    r.pstate = 1U << 30U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xfa430805U)); // CCMP X0, #3, #5, EQ
    EXPECT_EQ(r.pstate & 0xf0000000U, 0x20000000U);
    r.pstate = 0U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xfa430805U));
    EXPECT_EQ(r.pstate & 0xf0000000U, 0x50000000U);
}

TEST(CortexAIntegerTest, Rev32AndRevReverseTheCorrectByteGroups) {
    fil::cortexa::Registers r;
    r.x[1] = 0x0123456789abcdefULL;
    EXPECT_TRUE(fil::cortexa::integer(r, 0xdac00820U)); // REV32 X0, X1
    EXPECT_EQ(r.x[0], 0x67452301efcdab89ULL);
    EXPECT_TRUE(fil::cortexa::integer(r, 0xdac00c20U)); // REV X0, X1
    EXPECT_EQ(r.x[0], 0xefcdab8967452301ULL);
}

TEST(CortexAIntegerTest, MultiplyDivideAndPcRelativeAddress) {
    fil::cortexa::Registers r;
    r.x[1] = 7U;
    r.x[2] = 6U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9b027c23U)); // MUL X3, X1, X2
    EXPECT_EQ(r.x[3], 42U);
    r.x[1] = 41U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9ac20c23U)); // SDIV X3, X1, X2
    EXPECT_EQ(r.x[3], 6U);
    r.x[2] = 0;
    ASSERT_TRUE(fil::cortexa::integer(r, 0x9ac20c23U));
    EXPECT_EQ(r.x[3], 0U);
    r.pc = 0x1000U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x10000004U)); // ADR X4, #0
    EXPECT_EQ(r.x[4], r.pc);
}

TEST(CortexAIntegerTest, MultiplyAccumulateLongAndHighProducts) {
    fil::cortexa::Registers r;
    r.x[1] = 0xffffffffU;
    r.x[2] = 2U;
    r.x[3] = 7U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9b220c20U)); // SMADDL X0, W1, W2, X3
    EXPECT_EQ(r.x[0], 5U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9ba20c20U)); // UMADDL X0, W1, W2, X3
    EXPECT_EQ(r.x[0], 0x200000005ULL);
    r.x[1] = 0x8000000000000000ULL;
    r.x[2] = 2U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9b427c20U)); // SMULH X0, X1, X2
    EXPECT_EQ(r.x[0], ~0ULL);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9bc27c20U)); // UMULH X0, X1, X2
    EXPECT_EQ(r.x[0], 1U);
}

TEST(CortexAIntegerTest, MultiplyAccumulateUsesTheAccumulatorRegister) {
    fil::cortexa::Registers r;
    r.x[1] = 3U;
    r.x[2] = 5U;
    r.x[3] = 7U;
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9b020c20U)); // MADD X0, X1, X2, X3
    EXPECT_EQ(r.x[0], 22U);
    EXPECT_TRUE(fil::cortexa::integer(r, 0x9b028c20U)); // MSUB X0, X1, X2, X3
    EXPECT_EQ(r.x[0], static_cast<std::uint64_t>(-8LL));
}

TEST(CortexAIntegerTest, UnsupportedInstructionLeavesStateUnchanged) {
    fil::cortexa::Registers r;
    r.x[0] = 42U;
    EXPECT_FALSE(fil::cortexa::integer(r, 0x14000000U)); // B
    EXPECT_EQ(r.x[0], 42U);
}

} // namespace
