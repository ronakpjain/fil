#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <utility>
#include <vector>

namespace {

constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};
constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr auto word = fil::mem::AccessSize::word;

std::uint32_t pending1(fil::stm32g4::ExtiPeripheral& exti) {
    return exti.peekRegister(0x14U) & 0xffffU;
}

// §9.3: rising/falling selection, SWIER, W1C PR and event-mode latching.
TEST(ExtiEventTest, RisingFallingSoftwareAndEventModesAreDistinct) {
    fil::stm32g4::ExtiPeripheral exti;
    std::vector<std::pair<std::uint32_t, bool>> levels;
    exti.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });

    // Rising edge on line 2.
    ASSERT_TRUE(exti.write(0x00U, word, 1U << 2U, write_context)); // IMR1
    ASSERT_TRUE(exti.write(0x08U, word, 1U << 2U, write_context)); // RTSR1
    levels.clear();
    exti.notifyLine(2U, false);
    EXPECT_FALSE(exti.linePending(2U)) << "falling is not armed";
    exti.notifyLine(2U, true);
    EXPECT_TRUE(exti.linePending(2U));
    EXPECT_NE(pending1(exti) & (1U << 2U), 0U);
    EXPECT_EQ(levels, (std::vector<std::pair<std::uint32_t, bool>>{{2U, true}}));
    ASSERT_TRUE(exti.write(0x14U, word, 1U << 2U, write_context)); // PR1 W1C
    EXPECT_FALSE(exti.linePending(2U));
    EXPECT_EQ(levels.back().first, 2U);
    EXPECT_FALSE(levels.back().second);

    // Falling edge on line 3.
    ASSERT_TRUE(exti.write(0x00U, word, (1U << 2U) | (1U << 3U), write_context));
    ASSERT_TRUE(exti.write(0x0cU, word, 1U << 3U, write_context)); // FTSR1
    levels.clear();
    exti.notifyLine(3U, true);
    EXPECT_FALSE(exti.linePending(3U));
    exti.notifyLine(3U, false);
    EXPECT_TRUE(exti.linePending(3U));
    EXPECT_EQ(levels, (std::vector<std::pair<std::uint32_t, bool>>{{3U, true}}));
    ASSERT_TRUE(exti.write(0x14U, word, 1U << 3U, write_context));

    // SWIER is a write-one-to-set software trigger.
    ASSERT_TRUE(exti.write(0x00U, word, (1U << 2U) | (1U << 3U) | (1U << 4U), write_context));
    levels.clear();
    ASSERT_TRUE(exti.write(0x10U, word, 1U << 4U, write_context)); // SWIER1
    EXPECT_TRUE(exti.linePending(4U));
    EXPECT_EQ(levels, (std::vector<std::pair<std::uint32_t, bool>>{{4U, true}}));
    EXPECT_EQ(exti.peekRegister(0x10U), 0U) << "SWIER reads back zero";
    ASSERT_TRUE(exti.write(0x14U, word, 1U << 4U, write_context));

    // Event-only line 5 latches an event and sets no NVIC level.
    ASSERT_TRUE(exti.write(0x04U, word, 1U << 5U, write_context)); // EMR1
    ASSERT_TRUE(exti.write(0x08U, word, (1U << 2U) | (1U << 5U), write_context)); // RTSR1
    levels.clear();
    exti.notifyLine(5U, true);
    EXPECT_NE(exti.eventLatch() & (std::uint64_t{1U} << 5U), 0U);
    EXPECT_FALSE(exti.linePending(5U)) << "EMR does not create an NVIC pending source";
    EXPECT_TRUE(levels.empty());
    exti.clearEventLatch(std::uint64_t{1U} << 5U);
    EXPECT_EQ(exti.eventLatch() & (std::uint64_t{1U} << 5U), 0U);
    exti.notifyLine(5U, true);
    EXPECT_NE(exti.eventLatch() & (std::uint64_t{1U} << 5U), 0U);

    // Both masks on line 6 latch the event and assert the NVIC line.
    // RM0440 §15.4: EXTI lines 5-9 share one NVIC line (IRQ 23); the model
    // reports that shared output as internal line 5.
    ASSERT_TRUE(exti.write(0x00U, word, (1U << 2U) | (1U << 3U) | (1U << 4U) | (1U << 6U),
                           write_context));
    ASSERT_TRUE(exti.write(0x04U, word, (1U << 5U) | (1U << 6U), write_context));
    ASSERT_TRUE(exti.write(0x08U, word, (1U << 2U) | (1U << 5U) | (1U << 6U), write_context));
    levels.clear();
    exti.notifyLine(6U, true);
    EXPECT_TRUE(exti.linePending(6U));
    EXPECT_NE(exti.eventLatch() & (std::uint64_t{1U} << 6U), 0U);
    EXPECT_EQ(levels, (std::vector<std::pair<std::uint32_t, bool>>{{5U, true}}));
}

// §9.3: bank-2 registers model lines 32-37 and 40-43; only the configurable
// lines 32,33,40,41 have PR/SWIER/RTSR/FTSR bits. Their pending sources OR
// onto the spare device-local interrupt line (7 in this peripheral).
TEST(ExtiEventTest, Bank2LinesUseSecondRegistersAndShareOneOutput) {
    fil::stm32g4::ExtiPeripheral exti;
    std::vector<std::pair<std::uint32_t, bool>> levels;
    exti.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });

    ASSERT_TRUE(exti.write(0x20U, word, 1U << 0U, write_context)); // IMR2 line 32
    ASSERT_TRUE(exti.write(0x28U, word, 1U << 0U, write_context)); // RTSR2 line 32
    levels.clear();
    exti.notifyLine(32U, true);
    EXPECT_TRUE(exti.linePending(32U));
    EXPECT_NE(exti.peekRegister(0x34U) & 1U, 0U) << "PR2 latches the bank-2 line";
    EXPECT_EQ(levels, (std::vector<std::pair<std::uint32_t, bool>>{{7U, true}}));

    ASSERT_TRUE(exti.write(0x20U, word, 0x3U, write_context)); // lines 32,33
    ASSERT_TRUE(exti.write(0x28U, word, 0x3U, write_context));
    exti.notifyLine(33U, true);
    EXPECT_TRUE(exti.linePending(33U));
    EXPECT_EQ(levels.size(), 1U) << "shared output stays asserted without a new edge";

    ASSERT_TRUE(exti.write(0x34U, word, 1U << 0U, write_context)); // clear line 32
    EXPECT_FALSE(exti.linePending(32U));
    EXPECT_TRUE(exti.linePending(33U));
    EXPECT_EQ(levels.size(), 1U) << "the shared output stays high for line 33";
    ASSERT_TRUE(exti.write(0x34U, word, 1U << 1U, write_context)); // clear line 33
    EXPECT_FALSE(exti.linePending(33U));
    ASSERT_EQ(levels.size(), 2U);
    EXPECT_EQ(levels.back().first, 7U);
    EXPECT_FALSE(levels.back().second);

    // SWIER2 uses the same configurable-line mask: line 40 (bit 8) works,
    // line 34 is a direct line and has no PR/SWIER bit.
    ASSERT_TRUE(exti.write(0x20U, word, (1U << 8U) | (1U << 2U), write_context));
    levels.clear();
    ASSERT_TRUE(exti.write(0x30U, word, 1U << 2U, write_context)); // line 34 ignored
    EXPECT_FALSE(exti.linePending(34U));
    EXPECT_EQ(levels.size(), 0U);
    ASSERT_TRUE(exti.write(0x30U, word, 1U << 8U, write_context)); // line 40
    EXPECT_TRUE(exti.linePending(40U));
    EXPECT_NE(exti.peekRegister(0x34U) & (1U << 8U), 0U);
    EXPECT_EQ(levels, (std::vector<std::pair<std::uint32_t, bool>>{{7U, true}}));
    ASSERT_TRUE(exti.write(0x34U, word, 1U << 8U, write_context));
}

// §9.3: bank-2 event mode latches events without asserting the NVIC output.
TEST(ExtiEventTest, Bank2EventModeLatchesWithoutInterrupt) {
    fil::stm32g4::ExtiPeripheral exti;
    std::vector<std::pair<std::uint32_t, bool>> levels;
    std::vector<std::uint32_t> events;
    exti.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });
    exti.setEventCallback([&](const std::uint32_t line, const fil::sim::SimTimeNs) {
        events.push_back(line);
    });
    ASSERT_TRUE(exti.write(0x24U, word, 1U << 8U, write_context)); // EMR2 line 40
    ASSERT_TRUE(exti.write(0x28U, word, 1U << 8U, write_context)); // RTSR2 line 40
    levels.clear();
    exti.notifyLine(40U, true);
    EXPECT_NE(exti.peekRegister(0x34U) & (1U << 8U), 0U);
    EXPECT_FALSE(exti.linePending(40U));
    EXPECT_TRUE(levels.empty()) << "no IMR2 bit means no shared NVIC assertion";
    EXPECT_NE(exti.eventLatch() & (std::uint64_t{1U} << 40U), 0U);
    EXPECT_EQ(events, (std::vector<std::uint32_t>{40U}));
    exti.clearEventLatch(std::uint64_t{1U} << 40U);
    exti.notifyLine(40U, true);
    EXPECT_EQ(events, (std::vector<std::uint32_t>{40U, 40U}));
}

// §9.3: PR1 and PR2 are independent W1C banks; clearing one bank leaves the
// other latched. Lines above the modeled range are ignored without side effects.
TEST(ExtiEventTest, BankPendingRegistersAreIndependentAndOutOfRangeLinesIgnored) {
    fil::stm32g4::ExtiPeripheral exti;
    ASSERT_TRUE(exti.write(0x00U, word, 1U, write_context)); // IMR1 line 0
    ASSERT_TRUE(exti.write(0x10U, word, 1U, write_context)); // SWIER1 line 0
    ASSERT_TRUE(exti.write(0x20U, word, 0x3U, write_context)); // IMR2 lines 32,33
    ASSERT_TRUE(exti.write(0x30U, word, 0x3U, write_context)); // SWIER2 lines 32,33
    EXPECT_NE(pending1(exti) & 1U, 0U);
    EXPECT_EQ(exti.peekRegister(0x34U) & 0x3U, 0x3U);
    ASSERT_TRUE(exti.write(0x34U, word, 1U << 0U, write_context));
    EXPECT_EQ(exti.peekRegister(0x34U) & 0x3U, 1U << 1U);
    EXPECT_NE(pending1(exti) & 1U, 0U) << "clearing PR2 does not clear PR1";
    ASSERT_TRUE(exti.write(0x14U, word, 1U, write_context));
    EXPECT_EQ(pending1(exti) & 1U, 0U);
    EXPECT_EQ(exti.peekRegister(0x34U) & 0x3U, 1U << 1U);

    const std::uint64_t before = exti.eventLatch();
    exti.notifyLine(40U, true);
    exti.notifyLine(0xffffffffU, false);
    EXPECT_EQ(exti.eventLatch(), before);
    EXPECT_FALSE(exti.linePending(40U));
    EXPECT_EQ(exti.peekRegister(0x34U) & 0x3U, 1U << 1U);
}

// §15.5.1/§15.5.7: direct-line IMR reset values and bank-2 writable masks.
TEST(ExtiEventTest, ImrResetAndBank2MasksFollowTheLineMap) {
    fil::stm32g4::ExtiPeripheral exti;
    EXPECT_EQ(exti.read(0x00U, word, read_context).value(), 0x1f840000U)
        << "IMR1 direct lines 18 and 23-28 are unmasked after reset";
    EXPECT_EQ(exti.read(0x20U, word, read_context).value(), 0x00000c3cU)
        << "IMR2 direct lines 34-37, 42 and 43 are unmasked after reset";

    ASSERT_TRUE(exti.write(0x20U, word, 0xffffffffU, write_context));
    EXPECT_EQ(exti.read(0x20U, word, read_context).value(), 0x00000f3fU)
        << "lines 38/39 are reserved";
    ASSERT_TRUE(exti.write(0x28U, word, 0xffffffffU, write_context));
    EXPECT_EQ(exti.read(0x28U, word, read_context).value(), 0x00000303U);
    ASSERT_TRUE(exti.write(0x2cU, word, 0xffffffffU, write_context));
    EXPECT_EQ(exti.read(0x2cU, word, read_context).value(), 0x00000303U);

    // Line 40/41 pending bits exist even though they are outside the old
    // 32-39 range.
    ASSERT_TRUE(exti.write(0x20U, word, (1U << 8U) | (1U << 9U), write_context));
    ASSERT_TRUE(exti.write(0x28U, word, (1U << 8U) | (1U << 9U), write_context));
    exti.notifyLine(41U, true);
    EXPECT_TRUE(exti.linePending(41U));
    EXPECT_NE(exti.peekRegister(0x34U) & (1U << 9U), 0U);
}

} // namespace
