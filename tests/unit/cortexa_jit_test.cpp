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
