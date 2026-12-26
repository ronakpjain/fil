#include "fil/cortexa/simd.hpp"

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using fil::cortexa::Registers;
using fil::cortexa::Simd;
using Access = std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>;

struct Memory {
    std::unordered_map<std::uint64_t, std::uint8_t> bytes;
    std::vector<std::pair<std::uint64_t, unsigned>> calls;

    bool access(std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        EXPECT_LE(count, 8U);
        calls.emplace_back(address, count);
        if (write) {
            for (unsigned i = 0; i < count; ++i) { bytes[address + i] = static_cast<std::uint8_t>(value >> (i * 8U)); }
        } else {
            value = 0;
            for (unsigned i = 0; i < count; ++i) {
                value |= static_cast<std::uint64_t>(bytes[address + i]) << (i * 8U);
            }
        }
        return true;
    }

    Access callback() {
        return [this](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
            return access(address, count, value, write);
        };
    }
};

TEST(CortexASimdTest, LoadsAndStoresQRegistersUsingAtMostEightByteAccesses) {
    Simd simd;
    Registers regs;
    Memory memory;
    regs.x[1] = 0x1000;
    memory.bytes[0x1000] = 0x11;
    memory.bytes[0x1007] = 0x88;
    memory.bytes[0x1008] = 0x99;
    memory.bytes[0x100f] = 0xff;

    EXPECT_TRUE(simd.execute(regs, 0x3dc00020, memory.callback())); // ldr q0, [x1]
    EXPECT_EQ(simd.v[0].lo, 0x8800000000000011ULL);
    EXPECT_EQ(simd.v[0].lo & 0xffU, 0x11U);
    EXPECT_EQ(simd.v[0].hi >> 56U, 0xffU);
    ASSERT_EQ(memory.calls.size(), 2U);
    EXPECT_EQ(memory.calls[0], (std::pair<std::uint64_t, unsigned>{0x1000, 8}));
    EXPECT_EQ(memory.calls[1], (std::pair<std::uint64_t, unsigned>{0x1008, 8}));

    memory.calls.clear();
    EXPECT_TRUE(simd.execute(regs, 0x3d800420, memory.callback())); // str q0, [x1, #16]
    EXPECT_EQ(memory.bytes[0x1010], 0x11U);
    EXPECT_EQ(memory.bytes[0x101f], 0xffU);
    EXPECT_EQ(memory.calls.size(), 2U);
}

TEST(CortexASimdTest, PairLoadAndPreindexedStoreHandleBothRegistersAndWriteback) {
    Simd simd;
    Registers regs;
    Memory memory;
    regs.x[2] = 0x2000;
    for (unsigned i = 0; i < 32; ++i) memory.bytes[0x2020 + i] = static_cast<std::uint8_t>(i);

    EXPECT_TRUE(simd.execute(regs, 0xad410440, memory.callback())); // ldp q0, q1, [x2, #32]
    EXPECT_EQ(simd.v[0].lo, 0x0706050403020100ULL);
    EXPECT_EQ(simd.v[1].hi, 0x1f1e1d1c1b1a1918ULL);
    EXPECT_EQ(regs.x[2], 0x2000U);

    regs.sp = 0x3000;
    simd.v[3] = {0x1122334455667788ULL, 0x99aabbccddeeff00ULL};
    simd.v[4] = {0x0123456789abcdefULL, 0xfedcba9876543210ULL};
    EXPECT_TRUE(simd.execute(regs, 0xadbf13e3, memory.callback())); // stp q3, q4, [sp, #-32]!
    EXPECT_EQ(regs.sp, 0x2fe0U);
    EXPECT_EQ(memory.bytes[0x2fe0], 0x88U);
    EXPECT_EQ(memory.bytes[0x2fe8], 0x00U);
    EXPECT_EQ(memory.bytes[0x2fef], 0x99U);
    EXPECT_EQ(memory.bytes[0x2ff0], 0xefU);
    EXPECT_EQ(memory.bytes[0x2fff], 0xfeU);
}

TEST(CortexASimdTest, MovedImmediateAndLogicalOperationsUseArchitecturalEncodings) {
    Simd simd;
    Registers regs;
    const auto no_memory = [](std::uint64_t, unsigned, std::uint64_t&, bool) { return false; };

    EXPECT_TRUE(simd.execute(regs, 0x4f05e4a5, no_memory)); // movi v5.16b, #0xa5
    EXPECT_EQ(simd.v[5].lo, 0xa5a5a5a5a5a5a5a5ULL);
    EXPECT_EQ(simd.v[5].hi, 0xa5a5a5a5a5a5a5a5ULL);
    simd.v[7] = {0x0f0f0f0f0f0f0f0fULL, 0xaaaaaaaaaaaaaaaaULL};

    EXPECT_TRUE(simd.execute(regs, 0x4ea71ca6, no_memory)); // orr v6.16b, v5.16b, v7.16b
    EXPECT_EQ(simd.v[6].lo, 0xafafafafafafafafULL);
    EXPECT_EQ(simd.v[6].hi, 0xafafafafafafafafULL);
    simd.v[9] = {0xf0f0f0f0f0f0f0f0ULL, 0x0f0f0f0f0f0f0f0fULL};
    EXPECT_TRUE(simd.execute(regs, 0x4e291cc8, no_memory)); // and v8.16b, v6.16b, v9.16b
    EXPECT_EQ(simd.v[8].lo, 0xa0a0a0a0a0a0a0a0ULL);
    EXPECT_EQ(simd.v[8].hi, 0x0f0f0f0f0f0f0f0fULL);
    EXPECT_TRUE(simd.execute(regs, 0x6e271d0a, no_memory)); // eor v10.16b, v8.16b, v7.16b
    EXPECT_EQ(simd.v[10].lo, 0xafafafafafafafafULL);
    EXPECT_EQ(simd.v[10].hi, 0xa5a5a5a5a5a5a5a5ULL);
}

TEST(CortexASimdTest, FmovTransfersBitsAndScalarArithmeticPreservesFloatSemantics) {
    Simd simd;
    Registers regs;
    const auto no_memory = [](std::uint64_t, unsigned, std::uint64_t&, bool) { return false; };

    regs.x[1] = 0x3f800000U;
    EXPECT_TRUE(simd.execute(regs, 0x1e270020, no_memory)); // fmov s0, w1
    EXPECT_EQ(simd.v[0].lo, 0x3f800000U);
    EXPECT_TRUE(simd.execute(regs, 0x1e2e1000, no_memory)); // fmov s0, #1.0
    EXPECT_FLOAT_EQ(std::bit_cast<float>(static_cast<std::uint32_t>(simd.v[0].lo)), 1.0F);
    EXPECT_TRUE(simd.execute(regs, 0x1e601001, no_memory)); // fmov d1, #2.0
    EXPECT_DOUBLE_EQ(std::bit_cast<double>(simd.v[1].lo), 2.0);
    simd.v[1].lo = 0x3f800000U;
    simd.v[2].lo = 0x40000000U;
    EXPECT_TRUE(simd.execute(regs, 0x1e222820, no_memory)); // fadd s0, s1, s2
    EXPECT_FLOAT_EQ(std::bit_cast<float>(static_cast<std::uint32_t>(simd.v[0].lo)), 3.0F);
    EXPECT_TRUE(simd.execute(regs, 0x1e260062, no_memory)); // fmov w2, s3
    EXPECT_EQ(regs.x[2], simd.v[3].lo);

    simd.v[8].lo = std::bit_cast<std::uint64_t>(8.0);
    simd.v[9].lo = std::bit_cast<std::uint64_t>(2.0);
    EXPECT_TRUE(simd.execute(regs, 0x1e693907, no_memory)); // fsub d7, d8, d9
    EXPECT_DOUBLE_EQ(std::bit_cast<double>(simd.v[7].lo), 6.0);
    simd.v[11].lo = std::bit_cast<std::uint32_t>(3.0F);
    simd.v[12].lo = std::bit_cast<std::uint32_t>(4.0F);
    EXPECT_TRUE(simd.execute(regs, 0x1e2c096a, no_memory)); // fmul s10, s11, s12
    EXPECT_FLOAT_EQ(std::bit_cast<float>(static_cast<std::uint32_t>(simd.v[10].lo)), 12.0F);
    simd.v[14].lo = std::bit_cast<std::uint64_t>(8.0);
    simd.v[15].lo = std::bit_cast<std::uint64_t>(2.0);
    EXPECT_TRUE(simd.execute(regs, 0x1e6f19cd, no_memory)); // fdiv d13, d14, d15
    EXPECT_DOUBLE_EQ(std::bit_cast<double>(simd.v[13].lo), 4.0);
}

TEST(CortexASimdTest, RejectsUnsupportedEncodingWithoutChangingVectorState) {
    Simd simd;
    Registers regs;
    simd.v[0] = {1, 2};
    const auto no_memory = [](std::uint64_t, unsigned, std::uint64_t&, bool) { return false; };

    EXPECT_FALSE(simd.execute(regs, 0xffffffffU, no_memory));
    EXPECT_EQ(simd.v[0].lo, 1U);
    EXPECT_EQ(simd.v[0].hi, 2U);
}

} // namespace
