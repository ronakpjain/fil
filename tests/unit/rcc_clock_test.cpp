#include "fil/sim/event_loop.hpp"
#include "fil/sim/trace.hpp"
#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <string>
#include <vector>
#include <gtest/gtest.h>

namespace {

using fil::mem::AccessSize;
using fil::stm32g4::ClockDiagnostic;
using fil::stm32g4::ClockDomain;
using fil::stm32g4::RccPeripheral;

constexpr auto word = AccessSize::word;

class RccClockTest : public ::testing::Test {
protected:
    void write(const std::uint32_t offset, const std::uint32_t value) {
        ASSERT_TRUE(rcc.write(offset, word, value, {}));
    }
    [[nodiscard]] std::uint32_t read(const std::uint32_t offset) {
        const auto result = rcc.read(offset, word, {});
        EXPECT_TRUE(result);
        return result ? static_cast<std::uint32_t>(result.value()) : 0U;
    }

    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    RccPeripheral rcc{true, 8'000'000U, &loop, &trace};
};

TEST_F(RccClockTest, ComputesAhbApbTimerAndUartDomainsFromRegisters) {
    EXPECT_EQ(rcc.clockDomain("sysclk").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("ahb").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("apb1").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("pclk2").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("tim_clk").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("uart_clk").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("usart2_clk").hz, 16'000'000U);

    // HSI SYSCLK, HPRE=/2, PPRE1=/4, PPRE2=/2. Divided APB clocks double
    // the timer kernel rate (RM0440 timer clock selection).
    write(0x08U, 1U | (8U << 4U) | (5U << 8U) | (4U << 11U));
    EXPECT_EQ(rcc.clockDomain("sysclk").hz, 16'000'000U);
    EXPECT_EQ(rcc.clockDomain("ahb").hz, 8'000'000U);
    EXPECT_EQ(rcc.clockDomain("apb1").hz, 2'000'000U);
    EXPECT_EQ(rcc.clockDomain("tim_clk").hz, 4'000'000U);
    EXPECT_EQ(rcc.clockDomain("apb2").hz, 4'000'000U);
    EXPECT_EQ(rcc.clockDomain("tim_clk_apb2").hz, 8'000'000U);
    EXPECT_EQ(rcc.clockDomain("uart_clk").hz, 4'000'000U);
    EXPECT_EQ(rcc.clockDomain("usart2_clk").hz, 2'000'000U);

    const auto* node = rcc.clockNode("SYSCLK");
    ASSERT_NE(node, nullptr);
    EXPECT_EQ(node->hz, 16'000'000U);
    ASSERT_EQ(node->consumers.size(), 3U);
}

TEST_F(RccClockTest, LegacyReadyFlagsMirrorEnableBits) {
    write(0x00U, (1U << 8U) | (1U << 16U) | (1U << 24U));
    const std::uint32_t ready = read(0x00U);
    EXPECT_NE(ready & (1U << 10U), 0U);
    EXPECT_NE(ready & (1U << 17U), 0U);
    EXPECT_NE(ready & (1U << 25U), 0U);

    write(0x00U, 0U);
    const std::uint32_t stopped = read(0x00U);
    EXPECT_EQ(stopped & ((1U << 10U) | (1U << 17U) | (1U << 25U)), 0U);
}

TEST_F(RccClockTest, LegacyPllAndSourceSwitchArithmetic) {
    write(0x0cU, 3U | (20U << 8U) | (1U << 25U)); // HSE * 20 / 4.
    write(0x00U, (1U << 16U) | (1U << 24U));
    write(0x08U, 3U);
    EXPECT_EQ(rcc.systemClockHz(), 40'000'000U);
    write(0x08U, 2U);
    EXPECT_EQ(rcc.systemClockHz(), 8'000'000U);
    write(0x08U, 1U);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
}

TEST_F(RccClockTest, LegacyPermissiveSourceSelectionIsPreserved) {
    // The historical estimator selects the configured source whenever the
    // oscillator is present, even before firmware raises its ON bit.
    RccPeripheral permissive{true, 8'000'000U};
    ASSERT_TRUE(permissive.write(0x08U, word, 2U, {}));
    EXPECT_EQ(permissive.systemClockHz(), 8'000'000U);

    RccPeripheral absent{false, 8'000'000U};
    ASSERT_TRUE(absent.write(0x08U, word, 2U, {}));
    EXPECT_EQ(absent.systemClockHz(), 16'000'000U);
}

TEST_F(RccClockTest, DomainSubscriptionsPublishInitialValueAndOnlyChanges) {
    std::vector<ClockDomain> observed;
    rcc.subscribeClockDomain("sysclk", [&observed](const ClockDomain& domain) {
        observed.push_back(domain);
    });
    ASSERT_EQ(observed.size(), 1U);
    EXPECT_EQ(observed.back().hz, 16'000'000U);

    write(0x08U, 1U | (9U << 4U)); // HPRE /4 changes AHB, not SYSCLK.
    EXPECT_EQ(observed.size(), 1U);

    write(0x00U, (1U << 8U) | (1U << 16U));
    write(0x08U, 2U); // HSE selected.
    ASSERT_EQ(observed.size(), 2U);
    EXPECT_EQ(observed.back().hz, 8'000'000U);

    write(0x08U, 2U);
    EXPECT_EQ(observed.size(), 2U) << "unchanged domain updates are not republished";
}

TEST_F(RccClockTest, ClockGateAndResetSubscriptionsSelectOnlyOnePeripheral) {
    std::vector<bool> gate_events;
    rcc.subscribeClockGate("TIM2", 0x58U, 0U, [&gate_events](const bool enabled) {
        gate_events.push_back(enabled);
    });
    ASSERT_EQ(gate_events.size(), 1U);
    EXPECT_FALSE(gate_events.back());

    write(0x58U, 1U << 0U);
    ASSERT_EQ(gate_events.size(), 2U);
    EXPECT_TRUE(gate_events.back());
    write(0x58U, (1U << 0U) | (1U << 1U)); // Another gate changes only.
    write(0x58U, 1U << 0U);                // Already enabled.
    EXPECT_EQ(gate_events.size(), 2U);
    write(0x58U, 0U);
    ASSERT_EQ(gate_events.size(), 3U);
    EXPECT_FALSE(gate_events.back());
    EXPECT_FALSE(rcc.clockGateEnabled(0x58U, 0U));
    EXPECT_TRUE(rcc.clockGateEnabled(0x58U, 1U) == false);

    unsigned resets = 0U;
    rcc.subscribePeripheralReset("TIM2", 0x38U, 0U, [&resets] { ++resets; });
    write(0x38U, 1U << 0U);
    EXPECT_EQ(resets, 1U);
    write(0x38U, 1U << 0U);
    EXPECT_EQ(resets, 1U) << "a held reset bit is not a second rising edge";
    EXPECT_TRUE(rcc.resetAsserted(0x38U, 0U));
    write(0x38U, 0U);
    write(0x38U, 1U << 0U);
    EXPECT_EQ(resets, 2U);
}

TEST_F(RccClockTest, ResetBitOnlyResetsItsOwnSubscriberGroup) {
    unsigned adc12_resets = 0U;
    unsigned adc345_resets = 0U;
    rcc.subscribePeripheralReset("ADC12", 0x2cU, 13U, [&adc12_resets] { ++adc12_resets; });
    rcc.subscribePeripheralReset("ADC345", 0x2cU, 14U, [&adc345_resets] { ++adc345_resets; });

    write(0x2cU, 1U << 13U);
    EXPECT_EQ(adc12_resets, 1U);
    EXPECT_EQ(adc345_resets, 0U);
    write(0x2cU, 0U);
    write(0x2cU, 1U << 14U);
    EXPECT_EQ(adc12_resets, 1U);
    EXPECT_EQ(adc345_resets, 1U);
}

TEST_F(RccClockTest, DeterministicHseStartupDelayDefersReadyAndSwitch) {
    RccPeripheral delayed{true, 8'000'000U, &loop, &trace};
    delayed.setOscillatorStartupDelays(RccPeripheral::OscillatorStartupDelays{
        0U, 100U, 0U, 0U, 0U, 0U,
    });
    ASSERT_TRUE(delayed.write(0x00U, word, 1U << 16U, {}));
    EXPECT_EQ(delayed.read(0x00U, word, {}).value() & (1U << 17U), 0U);
    ASSERT_TRUE(delayed.write(0x08U, word, 2U, {}));
    EXPECT_EQ(delayed.systemClockHz(), 16'000'000U);

    EXPECT_EQ(loop.runDueEvents(99U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(100U).events_executed, 1U);
    EXPECT_EQ(delayed.read(0x00U, word, {}).value() & (1U << 17U), 1U << 17U);
    EXPECT_EQ(delayed.systemClockHz(), 8'000'000U);
    EXPECT_EQ(delayed.read(0x08U, word, {}).value() & 0x0cU, 2U << 2U);
}

TEST_F(RccClockTest, InvalidPllProgrammingIsDiagnosedAndNotSelected) {
    std::vector<ClockDiagnostic> diagnostics;
    rcc.setClockDiagnosticCallback([&diagnostics](const ClockDiagnostic& diagnostic) {
        diagnostics.push_back(diagnostic);
    });
    write(0x0cU, (24U << 8U)); // Reserved PLL source; otherwise sized like a PLL config.
    ASSERT_FALSE(diagnostics.empty());
    EXPECT_EQ(diagnostics.back().offset, 0x0cU);
    EXPECT_NE(diagnostics.back().reason.find("source"), std::string::npos);

    write(0x00U, (1U << 8U) | (1U << 24U));
    write(0x08U, 3U);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
    EXPECT_FALSE(rcc.clockDomain("pll").enabled);

    // A valid HSI-sourced PLL becomes usable without an event-loop deadline.
    write(0x0cU, 2U | (20U << 8U));
    EXPECT_EQ(rcc.systemClockHz(), 160'000'000U);
    EXPECT_EQ(rcc.clockDomain("pll").hz, 160'000'000U);
    EXPECT_EQ(read(0x00U) & (1U << 25U), 1U << 25U);
}

TEST_F(RccClockTest, PllQFeedsFdcanWhilePllRRemainsIndependent) {
    write(0x0cU, 2U | (24U << 8U) | (1U << 21U)); // HSI * 24, Q=/2.
    write(0x00U, (1U << 8U) | (1U << 24U));
    write(0x88U, (1U << 24U)); // FDCANSEL = PLLQ.
    EXPECT_EQ(rcc.clockDomain("fdcan_clk").hz, 192'000'000U);
}

TEST_F(RccClockTest, ClockSecurityFallsBackToHsiAndSetsCssf) {
    write(0x00U, (1U << 16U) | (1U << 19U)); // HSE on, CSS on.
    write(0x08U, 2U);
    ASSERT_EQ(rcc.systemClockHz(), 8'000'000U);

    rcc.setHsePresent(false);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
    EXPECT_NE(read(0x1cU) & (1U << 8U), 0U);
    EXPECT_EQ(read(0x08U) & 0x0fU, 0x5U) << "SW/SWS reflect the forced HSI selection";
    EXPECT_EQ(read(0x00U) & (1U << 17U), 0U);
}

TEST_F(RccClockTest, WatchdogResetCausesAreRoAndRmvfIsAWriteStrobe) {
    rcc.setWatchdogResetCause(false);
    EXPECT_EQ(rcc.resetCauseFlags() & (1U << 29U), 1U << 29U);
    rcc.setWatchdogResetCause(true);
    EXPECT_EQ(rcc.resetCauseFlags() & ((1U << 29U) | (1U << 30U)),
              (1U << 29U) | (1U << 30U));

    // Direct cause-flag writes are ignored; RMVF is not retained.
    write(0x94U, 1U | (1U << 28U) | (1U << 23U));
    EXPECT_EQ(rcc.resetCauseFlags(), 0U);
    EXPECT_EQ(read(0x94U) & (1U << 23U), 0U);
    EXPECT_EQ(read(0x94U) & 1U, 1U) << "LSION remains writable";

    rcc.setResetCause(fil::stm32g4::ResetCause::software);
    EXPECT_EQ(rcc.resetCauseFlags(), 1U << 28U);
    rcc.reset();
    EXPECT_EQ(rcc.resetCauseFlags(), 0U);
    // The board restart path records the watchdog after the peripheral reset.
    rcc.setWatchdogResetCause(true);
    write(0x08U, 1U | (9U << 4U));
    EXPECT_EQ(rcc.resetCauseFlags(), 1U << 30U);
}

TEST_F(RccClockTest, UnmodeledRccReadbackSurvivesClockRecomputation) {
    write(0x10U, 0x12345678U); // Reserved/not modeled in this emulator.
    write(0x08U, 1U | (8U << 4U));
    write(0x0cU, 2U | (24U << 8U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    EXPECT_EQ(read(0x10U), 0x12345678U);

    write(0x88U, 2U << 28U);
    EXPECT_EQ(read(0x10U), 0x12345678U);
}

} // namespace
