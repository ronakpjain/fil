#include "fil/cortexa/jit.hpp"
#include "fil/cortexa/registers.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fil::cortexa {
namespace {

template <std::size_t N>
void putWord(std::array<std::uint8_t, N>& code, const std::size_t index, const std::uint32_t word) {
    const auto offset = index * 4U;
    code[offset] = static_cast<std::uint8_t>(word);
    code[offset + 1U] = static_cast<std::uint8_t>(word >> 8U);
    code[offset + 2U] = static_cast<std::uint8_t>(word >> 16U);
    code[offset + 3U] = static_cast<std::uint8_t>(word >> 24U);
}

TEST(CortexAJitTest, NativeBlockMatchesIntegerInterpreter) {
    std::array<std::uint8_t, 16> code{};
    putWord(code, 0U, 0x91000C00U); // add x0, x0, #3
    putWord(code, 1U, 0xD1000401U); // sub x1, x0, #1
    putWord(code, 2U, 0xD297DDE2U); // movz x2, #0xbeef
    putWord(code, 3U, 0xF2A24682U); // movk x2, #0x1234, lsl #16

    Registers expected;
    expected.pc = 0x1000U;
    expected.x[0] = 9U;
    Registers actual = expected;
    for (std::size_t offset = 0U; offset < code.size(); offset += 4U) {
        const auto instruction = static_cast<std::uint32_t>(code[offset]) |
                                 (static_cast<std::uint32_t>(code[offset + 1U]) << 8U) |
                                 (static_cast<std::uint32_t>(code[offset + 2U]) << 16U) |
                                 (static_cast<std::uint32_t>(code[offset + 3U]) << 24U);
        ASSERT_TRUE(integer(expected, instruction));
        expected.pc += 4U;
    }

    Jit jit;
    EXPECT_EQ(jit.run(actual, std::span<const std::uint8_t>(code)), 4U);
    EXPECT_EQ(actual.pc, 0x1000U); // The caller retires the returned count.
    actual.pc += 4U * 4U;
    EXPECT_EQ(actual.pc, expected.pc);
    EXPECT_EQ(actual.x, expected.x);
    EXPECT_EQ(actual.sp, expected.sp);
    EXPECT_EQ(actual.pstate, expected.pstate);
}

TEST(CortexAJitTest, ShiftedArithmeticAndLogicalBlockStopsBeforeBranch) {
    constexpr std::array words{
        0x8b010c02U, // add x2,x0,x1,lsl #3
        0x4b810fe3U, // neg w3,w1,asr #3
        0x8a421004U, // and x4,x0,x2,lsr #4
        0x0a210005U, // bic w5,w0,w1
        0xaa0203e6U, // mov x6,x2
        0x2a6108c7U, // orn w7,w6,w1,lsr #2
        0xcac1fcc8U, // eor x8,x6,x1,ror #63
        0xca3f0108U, // eon x8,x8,xzr
        0x8b02001fU, // discarded result
        0xab010000U, // adds x0,x0,x1
        0x54000040U, // b.eq: interpreter
    };
    std::array<std::uint8_t, words.size() * 4> code{};
    Registers actual;
    actual.x[0] = 0x13572468abcdef01ULL;
    actual.x[1] = 0xfedcba9887654321ULL;
    actual.sp = 0xfeed;
    actual.pstate = 0xa0000000;
    auto expected = actual;
    for (std::size_t i = 0; i < words.size(); ++i) {
        putWord(code, i, words[i]);
        if (i + 1 < words.size()) ASSERT_TRUE(integer(expected, words[i]));
    }
    Jit jit;
    EXPECT_EQ(jit.run(actual, code), words.size() - 1);
    EXPECT_EQ(actual.x, expected.x);
    EXPECT_EQ(actual.sp, expected.sp);
    EXPECT_EQ(actual.pstate, expected.pstate);
    EXPECT_FALSE(Jit::supports(0x0ac18000)); // invalid 32-bit shift
    EXPECT_FALSE(Jit::supports(0x8bc10000)); // ADD has no ROR
}

class CortexAJitFlagsTest : public testing::TestWithParam<std::uint32_t> {};

TEST_P(CortexAJitFlagsTest, PreservesNonFlagBitsAndMatchesInterpreter) {
    Registers actual;
    actual.pstate = 0xf00003c5;
    actual.sp = 1;
    actual.x[0] = 0x7fffffffffffffffULL;
    actual.x[1] = 1;
    auto expected = actual;
    ASSERT_TRUE(integer(expected, GetParam()));
    std::array<std::uint8_t, 4> code{};
    putWord(code, 0, GetParam());
    Jit jit;
    ASSERT_EQ(jit.run(actual, code), 1U);
    EXPECT_EQ(actual.pstate, expected.pstate);
    EXPECT_EQ(actual.x, expected.x);
    EXPECT_EQ(actual.sp, expected.sp);
}

INSTANTIATE_TEST_SUITE_P(Nzcv, CortexAJitFlagsTest,
                         testing::Values(0xab010002U, // ADDS: signed overflow
                                         0x2b01001fU, // CMN: zero and carry
                                         0xeb000022U, // SUBS: borrow
                                         0xf10007ffU, // CMP SP,#1
                                         0x31000402U, // ADDS W2,W0,#1
                                         0xea01001fU, // TST
                                         0x6a210002U)); // BICS

TEST(CortexAJitTest, PcRelativeAddressAndMaskOperationsMatchInterpreter) {
    constexpr std::array words{
        0x10ffffc2U, // adr x2,.-8
        0xb0000003U, // adrp x3,+4096
        0xb2089fe4U, // orr x4,xzr,#0xff00ff00ff00ff00
        0x92781c9fU, // and sp,x4,#0xff00
        0xd3444c85U, // ubfx x5,x4,#4,#16
        0x13183c86U, // sbfiz w6,w4,#8,#16
        0x937ffc87U, // asr x7,x4,#63
        0xf2781c9fU, // tst x4,#0xff00
    };
    std::array<std::uint8_t, words.size() * 4> code{};
    Registers actual;
    actual.pc = 0xffff800000001ffcULL;
    actual.pstate = 0x3c5;
    auto expected = actual;
    for (std::size_t i = 0; i < words.size(); ++i) {
        putWord(code, i, words[i]);
        ASSERT_TRUE(integer(expected, words[i]));
        expected.pc += 4;
    }
    Jit jit;
    ASSERT_EQ(jit.run(actual, code), words.size());
    EXPECT_EQ(actual.x, expected.x);
    EXPECT_EQ(actual.pstate, expected.pstate);
    EXPECT_EQ(actual.sp, expected.sp);
    EXPECT_FALSE(Jit::supports(0x9240fc00)); // reserved all-ones logical mask
    EXPECT_FALSE(Jit::supports(0x1200fc00)); // no element size
    EXPECT_FALSE(Jit::supports(0x13400000)); // N != sf
}

TEST(CortexAJitTest, TerminalBranchesUseLiveInputsAndRespectWindow) {
    Jit jit;
    std::array<std::uint8_t, 12> code{};
    putWord(code, 0, 0xf100041f); // cmp x0,#1
    putWord(code, 2, 0x91000421); // never included past a branch
    Registers r;
    r.pc = 0x1000;
    std::uint64_t next{};
    const auto run = [&](std::uint32_t branch, std::uint64_t value) {
        putWord(code, 1, branch);
        r.x[0] = value;
        EXPECT_EQ(jit.run(r, code, 1, &next), 2U);
        EXPECT_EQ(r.pc, 0x1000U);
        EXPECT_EQ(r.x[1], 0U);
        return next;
    };
    EXPECT_EQ(run(0x54ffffe0, 1), 0x1000U); // b.eq -4
    EXPECT_EQ(run(0x54ffffe0, 2), 0x1008U);
    EXPECT_EQ(run(0x34ffffe0, 1ULL << 32), 0x1000U); // cbz w0,-4
    EXPECT_EQ(run(0xb5000060, 1ULL << 32), 0x1010U); // cbnz x0,+12
    EXPECT_EQ(run(0xb7f80060, 1ULL << 63), 0x1010U); // tbnz x0,#63,+12
    EXPECT_EQ(run(0xb7f80060, 0), 0x1008U);
    EXPECT_EQ(run(0x3600007f, 0), 0x1010U); // tbz wzr,#0,+12
    EXPECT_EQ(jit.run(r, std::span(code).first(4), 1, &next), 0U);
    EXPECT_EQ(jit.run(r, code), 1U); // Straight-line callers cannot reuse a branch exit.
}

TEST(CortexAJitTest, CachedCodeIsRevalidatedBeforeExecution) {
    std::array<std::uint8_t, 16> code{};
    putWord(code, 0U, 0x91000400U); // add x0, x0, #1
    putWord(code, 1U, 0x91000800U); // add x0, x0, #2

    Jit jit;
    Registers registers;
    EXPECT_EQ(jit.run(registers, std::span<const std::uint8_t>(code)), 2U);
    EXPECT_EQ(registers.x[0], 3U);

    putWord(code, 0U, 0x91000C00U); // add x0, x0, #3
    EXPECT_EQ(jit.run(registers, std::span<const std::uint8_t>(code)), 2U);
    EXPECT_EQ(registers.x[0], 8U);
}

TEST(CortexAJitTest, ColdCollisionsDoNotEvictAHotBlock) {
    std::array<std::uint8_t, 8> code{};
    putWord(code, 0, 0x91000400U);
    putWord(code, 1, 0x91000400U);
    Registers r;
    Jit jit;
    ASSERT_EQ(jit.run(r, code), 2U);
    for (unsigned i = 1; i <= 16; ++i) {
        r.pc = i * 4096U;
        EXPECT_EQ(jit.run(r, code, 8), 0U);
        r.pc = 0;
        ASSERT_EQ(jit.run(r, code, 8), 2U);
    }
    EXPECT_EQ(jit.stats().native_compilations, 1U);
    EXPECT_EQ(r.x[0], 34U);
}

TEST(CortexAJitTest, WordOperationsZeroExtendAndMoveWideMatchesInterpreter) {
    std::array<std::uint8_t, 20> code{};
    putWord(code, 0U, 0x11000463U); // add w3, w3, #1
    putWord(code, 1U, 0x51000863U); // sub w3, w3, #2
    putWord(code, 2U, 0x12800004U); // movn w4, #0
    putWord(code, 3U, 0x72AACF04U); // movk w4, #0x5678, lsl #16
    putWord(code, 4U, 0x910043FFU); // add sp, sp, #16

    Registers expected;
    expected.pc = 0x2000U;
    expected.x[3] = 0xFFFFFFFF00000005ULL;
    expected.sp = 0xFFFFFFFF00001000ULL;
    Registers actual = expected;
    for (std::size_t offset = 0U; offset < code.size(); offset += 4U) {
        const auto instruction = static_cast<std::uint32_t>(code[offset]) |
                                 (static_cast<std::uint32_t>(code[offset + 1U]) << 8U) |
                                 (static_cast<std::uint32_t>(code[offset + 2U]) << 16U) |
                                 (static_cast<std::uint32_t>(code[offset + 3U]) << 24U);
        ASSERT_TRUE(integer(expected, instruction));
    }

    Jit jit;
    EXPECT_EQ(jit.run(actual, std::span<const std::uint8_t>(code)), 5U);
    EXPECT_EQ(actual.x, expected.x);
    EXPECT_EQ(actual.sp, expected.sp);
    EXPECT_EQ(actual.pc, expected.pc);
}

TEST(CortexAJitTest, UnsupportedFirstInstructionFallsBackWithoutChangingState) {
    std::array<std::uint8_t, 16> code{};
    putWord(code, 0U, 0xD503201FU); // nop

    Jit jit;
    Registers registers;
    registers.pc = 0x4000U;
    registers.x[3] = 42U;
    EXPECT_EQ(jit.run(registers, std::span<const std::uint8_t>(code)), 0U);
    EXPECT_EQ(registers.pc, 0x4000U);
    EXPECT_EQ(registers.x[3], 42U);
}

} // namespace
} // namespace fil::cortexa
