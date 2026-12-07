#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace {

constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};
constexpr auto word = fil::mem::AccessSize::word;

// RM0440 §10.2.1: MEMRMP.MEM_MODE bits 2:0 and FB_MODE bit 8 select the
// physical memory mapped at address zero.
TEST(SyscfgFeaturesTest, MemoryRemapAndFlashBankModeReadBack) {
    fil::stm32g4::SyscfgPeripheral syscfg;
    EXPECT_EQ(syscfg.memoryRemap(), 0U);
    EXPECT_FALSE(syscfg.flashBankMode());
    ASSERT_TRUE(syscfg.write(0x00U, word, 0x103U, write_context));
    EXPECT_EQ(syscfg.memoryRemap(), 3U);
    EXPECT_TRUE(syscfg.flashBankMode());
    ASSERT_TRUE(syscfg.write(0x00U, word, 0x2U, write_context));
    EXPECT_EQ(syscfg.memoryRemap(), 2U);
    EXPECT_FALSE(syscfg.flashBankMode());
    syscfg.reset();
    EXPECT_EQ(syscfg.read(0x00U, word, read_context).value(), 0U);
}

// RM0440 §10.2.8: CFGR2 lock bits are set-only until a system reset, and SPF
// is write-one-to-clear with no modeled parity error source.
TEST(SyscfgFeaturesTest, Config2LocksAreSetOnlyUntilReset) {
    fil::stm32g4::SyscfgPeripheral syscfg;
    ASSERT_TRUE(syscfg.write(0x1cU, word, 0x5U, write_context)); // CLL + PVDL
    EXPECT_EQ(syscfg.config2Locks(), 0x5U);
    ASSERT_TRUE(syscfg.write(0x1cU, word, 0U, write_context));
    EXPECT_EQ(syscfg.config2Locks(), 0x5U) << "lock bits cannot be cleared by software";
    ASSERT_TRUE(syscfg.write(0x1cU, word, 0x2U, write_context));
    EXPECT_EQ(syscfg.config2Locks(), 0x7U);
    ASSERT_TRUE(syscfg.write(0x1cU, word, 1U << 8U, write_context)); // SPF W1C
    EXPECT_EQ(syscfg.read(0x1cU, word, read_context).value() & (1U << 8U), 0U);
    ASSERT_TRUE(syscfg.write(0x1cU, word, 0xffffffffU, write_context));
    EXPECT_EQ(syscfg.config2Locks(), 0x0fU);
    EXPECT_EQ(syscfg.read(0x1cU, word, read_context).value() & ~0x0fU, 0U)
        << "reserved CFGR2 bits stay clear";
    syscfg.reset();
    EXPECT_EQ(syscfg.config2Locks(), 0U);
}

// RM0440 §10.2.7-§10.2.11: CCM SRAM page protection is set-only without a key;
// SCSR.CCMER needs the 0xCA/0x53 SKR sequence; SWPR2 does not exist.
TEST(SyscfgFeaturesTest, Sram2ProtectionAndCcmEraseUseSpecKeySequence) {
    fil::stm32g4::SyscfgPeripheral syscfg;
    // RM0440 §10.2.9: SWPR is set-only and needs no SKR unlock.
    ASSERT_TRUE(syscfg.write(0x20U, word, 0x5U, write_context));
    EXPECT_EQ(syscfg.sram2WriteProtection(), 0x5U);
    ASSERT_TRUE(syscfg.write(0x20U, word, 0U, write_context));
    EXPECT_EQ(syscfg.sram2WriteProtection(), 0x5U) << "protection bits are set-only";

    // RM0440 §10.2.10: 0xCA alone does not unlock CCMER.
    ASSERT_TRUE(syscfg.write(0x24U, word, 0xcaU, write_context));
    ASSERT_TRUE(syscfg.write(0x18U, word, 1U, write_context));
    EXPECT_EQ(syscfg.read(0x18U, word, read_context).value() & 1U, 0U);
    // Wrong second key re-locks.
    ASSERT_TRUE(syscfg.write(0x24U, word, 0x12U, write_context));
    ASSERT_TRUE(syscfg.write(0x18U, word, 1U, write_context));
    EXPECT_EQ(syscfg.read(0x18U, word, read_context).value() & 1U, 0U);

    ASSERT_TRUE(syscfg.write(0x24U, word, 0xcaU, write_context));
    ASSERT_TRUE(syscfg.write(0x24U, word, 0x53U, write_context));
    ASSERT_TRUE(syscfg.write(0x18U, word, 1U, write_context));
    // The functional model completes the erase immediately: CCMER self-clears
    // and CCMBSY reads zero.
    EXPECT_EQ(syscfg.read(0x18U, word, read_context).value() & 0x3U, 0U);

    // SWPR2 does not exist on STM32G474.
    ASSERT_TRUE(syscfg.write(0x28U, word, 0x3U, write_context));
    EXPECT_EQ(syscfg.read(0x28U, word, read_context).value(), 0U);
    EXPECT_EQ(syscfg.sram2WriteProtection2(), 0U);

    syscfg.reset();
    EXPECT_EQ(syscfg.sram2WriteProtection(), 0U);
}

// RM0440 §10.2.2: CFGR1 resets to 0x7C000000 and reserved bits stay clear.
TEST(SyscfgFeaturesTest, Config1ResetAndWritableFields) {
    fil::stm32g4::SyscfgPeripheral syscfg;
    EXPECT_EQ(syscfg.read(0x04U, word, read_context).value(), 0x7c000000U);
    ASSERT_TRUE(syscfg.write(0x04U, word, 0xffffffffU, write_context));
    EXPECT_EQ(syscfg.read(0x04U, word, read_context).value(), 0xfcff0301U);
    syscfg.reset();
    EXPECT_EQ(syscfg.read(0x04U, word, read_context).value(), 0x7c000000U);
}

} // namespace
