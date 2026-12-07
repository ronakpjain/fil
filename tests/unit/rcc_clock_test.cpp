#include "fil/sim/event_loop.hpp"
#include "fil/sim/trace.hpp"
#include "fil/stm32g4/peripheral.hpp"

#include <cstdint>
#include <string>
#include <vector>
#include <gtest/gtest.h>

// Spec-backed checks for the STM32G4 RCC clock tree.
// Source: RM0440 Rev 9 chapter 7 (§7.4.1 CR, §7.4.3 CFGR, §7.4.4 PLLCFGR,
// §7.4.6-7 CIFR/CICR, §7.4.9 AHB2RSTR, §7.4.18-19 APB1ENR1/APB2ENR,
// §7.4.26 CCIPR, §7.4.28 CSR).
// Conflicts are recorded in CONFLICTS.md.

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

// Spec: RM0440 §7.4.3 CFGR: HPRE bits 7:4, PPRE1 bits 10:8, PPRE2 bits
// 13:11; a divided APB clock doubles the timer kernel clock (§7.4.3 note).
// USART1 is on APB2, USART2 on APB1 (§7.4.26 selects the kernel source).
// MODEL CONTRACT: clockNode consumer list is simulator metadata.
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

// Spec: RM0440 §7.4.1: HSION is forced to 1 by hardware while HSI16 is used
// directly or indirectly as SYSCLK, and HSIRDY follows HSION; HSEON/PLLON are
// software enables with read-only RDY bits. CONFLICT: model clears all three
// (see CONFLICTS.md).
TEST_F(RccClockTest, LegacyReadyFlagsMirrorEnableBits) {
    // Valid PLL configuration so PLLRDY is meaningful: HSI/1*18/2 = 144 MHz.
    ASSERT_TRUE(rcc.write(0x0cU, word, 2U | (18U << 8U) | (1U << 24U), {}));
    write(0x00U, (1U << 8U) | (1U << 16U) | (1U << 24U));
    const std::uint32_t ready = read(0x00U);
    EXPECT_NE(ready & (1U << 10U), 0U);
    EXPECT_NE(ready & (1U << 17U), 0U);
    EXPECT_NE(ready & (1U << 25U), 0U);

    write(0x00U, 0U);
    const std::uint32_t stopped = read(0x00U);
    // RM0440 §7.4.1: HSION is forced to 1 while HSI16 is SYSCLK, so HSIRDY
    // cannot drop; HSE and PLL are ordinary enables and do drop.
    EXPECT_EQ(stopped & ((1U << 10U) | (1U << 17U) | (1U << 25U)), 1U << 10U);
}

// Spec: RM0440 §7.4.4/§7.4.3: PLLSRC=11 (HSE 8 MHz), PLLN=20, PLLR=01
// (/4), PLLREN=1 -> 40 MHz; SW=10/01 select HSE/HSI. MODEL CONTRACT: PLL lock
// is immediate. (Function name says legacy but the values are spec-correct.)
TEST_F(RccClockTest, LegacyPllAndSourceSwitchArithmetic) {
    // RM0440 §7.4.4: PLLSRC=11 (HSE), PLLN=20, PLLR=01 (/4), PLLREN=1.
    write(0x0cU, 3U | (20U << 8U) | (1U << 24U) | (1U << 25U));
    write(0x00U, (1U << 16U) | (1U << 24U));
    write(0x08U, 3U);
    EXPECT_EQ(rcc.systemClockHz(), 40'000'000U);
    write(0x08U, 2U);
    EXPECT_EQ(rcc.systemClockHz(), 8'000'000U);
    write(0x08U, 1U);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
}

// MODEL CONTRACT (spec-undefined): selecting HSE before HSEON/HSERDY is not a
// valid clock switch in RM0440 §7.4.3; the model's permissive estimator that
// returns 8 MHz whenever HSE is present is simulator policy. An absent HSE
// keeps HSI16 (spec-consistent).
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

// MODEL CONTRACT: clock-domain subscription and publish-on-change are
// simulator APIs. The underlying CFGR HPRE/SW/SWS semantics are §7.4.3.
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

// MODEL CONTRACT: subscription callbacks are simulator APIs. Gate bits are
// RCC APB1ENR1 (0x58) and reset bits APB1RSTR1 (0x38), per §7.4.11/§7.4.17;
// a held reset bit is not a new assertion edge.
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

// Spec: RM0440 §7.4.9 AHB2RSTR: ADC12RST bit13 and ADC345RST bit14 are
// independent reset bits; setting one must not reset the other group.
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

// Spec: RM0440 §7.4.1/§7.4.3: HSEON sets HSERDY only after oscillator
// startup; the SW switch completes when the target is ready and SWS follows.
// MODEL CONTRACT: the 100 ns startup delay is scripted.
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

// Spec: RM0440 §7.4.4: PLLSRC=00/01 means no clock, so PLLON cannot lock;
// SWS must stay HSI16 and the PLL domain is disabled. A valid config needs
// PLLREN=1 and PLLCFGR written with PLL disabled; 16*20/2=160 MHz.
// MODEL CONTRACT: clock diagnostic records.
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
    // RM0440 §7.4.4 requires PLL disabled for PLLCFGR writes and PLLREN=1.
    // Default PWR reset is Range 1 normal, so the 150 MHz ceiling applies.
    write(0x00U, 1U << 8U); // PLL off, HSI on
    write(0x0cU, 2U | (18U << 8U) | (1U << 24U)); // 16*18/2 = 144 MHz
    write(0x00U, (1U << 8U) | (1U << 24U)); // PLL on
    EXPECT_EQ(rcc.systemClockHz(), 144'000'000U);
    EXPECT_EQ(rcc.clockDomain("pll").hz, 144'000'000U);
    EXPECT_EQ(read(0x00U) & (1U << 25U), 1U << 25U);
}

// Spec: RM0440 §7.4.4/§7.4.26: PLLQ[1:0]=00 -> /2, PLLQEN bit20 enables Q;
// FDCANSEL[1:0]=01 selects PLLQ. VCO=160 MHz, Q=80 MHz. CONFLICT: the old
// config used N=24 (384 MHz VCO, above the 344 MHz max) and expected 192 MHz.
TEST_F(RccClockTest, PllQFeedsFdcanWhilePllRRemainsIndependent) {
    // HSI 16 MHz, PLLM=0 (/1), PLLN=10 -> 160 MHz VCO; PLLQ=00 (/2) ->
    // 80 MHz; PLLQEN=1. FDCANSEL=01 selects PLLQ (RM0440 §7.4.4/§7.4.26).
    // CONFLICT: the old config used N=24 (384 MHz VCO, above the 344 MHz
    // limit) with Q=/4 and expected 192 MHz.
    write(0x0cU, 2U | (10U << 8U) | (1U << 20U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    write(0x88U, (1U << 24U)); // FDCANSEL = PLLQ.
    EXPECT_EQ(rcc.clockDomain("fdcan_clk").hz, 80'000'000U);
}

// Spec: RM0440 §7.4.6 CSSF bit8: an HSE failure with CSS enabled forces the
// system clock to HSI16, sets CSSF, clears HSERDY and reports SW/SWS=01.
// The model's setHsePresent(false) injects that failure.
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

// Spec: RM0440 §7.4.28 CSR: IWDGRSTF bit29, WWDGRSTF bit30, SFTRSTF bit28,
// RMVF bit23. Cause flags are read-only hardware status; RMVF is a write-only
// strobe that clears them. LSION bit0 remains writable.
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
    // RM0440 §7.4.28: reset causes survive a system reset until RMVF.
    EXPECT_EQ(rcc.resetCauseFlags(), 1U << 28U);
    write(0x94U, 1U << 23U); // RMVF
    EXPECT_EQ(rcc.resetCauseFlags(), 0U);
    // The board restart path records the watchdog after the peripheral reset.
    rcc.setWatchdogResetCause(true);
    write(0x08U, 1U | (9U << 4U));
    EXPECT_EQ(rcc.resetCauseFlags(), 1U << 30U);
}

// MODEL CONTRACT (spec-undefined): preserving an unmodeled register value
// across clock recomputation is simulator bookkeeping; RM0440 defines the
// real register at offset 0x10 (reserved/other RCC fields).
TEST_F(RccClockTest, UnmodeledRccReadbackSurvivesClockRecomputation) {
    write(0x10U, 0x12345678U); // Reserved/not modeled in this emulator.
    write(0x08U, 1U | (8U << 4U));
    write(0x0cU, 2U | (24U << 8U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    EXPECT_EQ(read(0x10U), 0x12345678U);

    write(0x88U, 2U << 28U);
    EXPECT_EQ(read(0x10U), 0x12345678U);
}

// RM0440 §7.4.28: power-on CSR carries BORRSTF and PINRSTF and the reserved
// bits are not software-writable.
TEST_F(RccClockTest, CsrResetValueAndReservedBits) {
    EXPECT_EQ(read(0x94U), 0x0c000000U);
    write(0x94U, 0xffffffffU);
    EXPECT_EQ(read(0x94U) & 0xffffffe0U, 0U)
        << "only LSION remains writable; RMVF clears the cause flags";
}

// DS12288 §5.3.1 / RM0440 §7.4.4: PLL VCO, output and SYSCLK limits.
TEST_F(RccClockTest, PllAndSysclkLimitsAreDiagnosedAndRejected) {
    std::vector<ClockDiagnostic> diagnostics;
    rcc.setClockDiagnosticCallback([&diagnostics](const ClockDiagnostic& diagnostic) {
        diagnostics.push_back(diagnostic);
    });

    // 16 MHz * 127 = 2032 MHz VCO, far above the 344 MHz Range-1 ceiling.
    write(0x00U, 1U << 8U);
    write(0x0cU, 2U | (127U << 8U) | (1U << 24U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    EXPECT_FALSE(diagnostics.empty());
    EXPECT_NE(diagnostics.back().reason.find("VCO"), std::string::npos);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U) << "invalid PLL never locks";

    // VCO 320 MHz, PLLR=00 (/2) = 160 MHz exceeds Range 1 normal (150 MHz).
    diagnostics.clear();
    write(0x00U, 1U << 8U);
    write(0x0cU, 2U | (20U << 8U) | (1U << 24U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    EXPECT_FALSE(diagnostics.empty());
    EXPECT_NE(diagnostics.back().reason.find("PLLR"), std::string::npos);
    write(0x08U, 3U);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U)
        << "out-of-range PLL output cannot become SYSCLK";

    // PLLREN=0 disables PLLR as a SYSCLK source even with valid arithmetic.
    diagnostics.clear();
    write(0x00U, 1U << 8U);
    write(0x0cU, 2U | (18U << 8U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    EXPECT_EQ(read(0x00U) & (1U << 25U), 1U << 25U) << "the PLL itself can lock";
    write(0x08U, 3U);
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
    EXPECT_FALSE(diagnostics.empty());
    EXPECT_NE(diagnostics.back().reason.find("PLLREN"), std::string::npos);
}

// RM0440 §6.4.1/§6.4.22 + Table 38: the PWR range bounds the SYSCLK maximum.
TEST_F(RccClockTest, PwrVoltageRangeBoundsPllConfiguration) {
    fil::stm32g4::PwrPeripheral pwr(&loop, &trace);
    ASSERT_TRUE(pwr.write(0x00U, word, 2U << 9U, {})); // Range 2 (<=26 MHz)
    // 16 MHz * 10 / 2 = 80 MHz: legal VCO, illegal Range-2 output.
    write(0x00U, 1U << 8U);
    write(0x0cU, 2U | (10U << 8U) | (1U << 24U));
    write(0x00U, (1U << 8U) | (1U << 24U));
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
    EXPECT_FALSE(rcc.clockDomain("pll").enabled);

    // Range 1 boost (R1MODE=0) permits PLLR up to 170 MHz.
    ASSERT_TRUE(pwr.write(0x00U, word, 1U << 9U, {}));
    ASSERT_TRUE(pwr.write(0x80U, word, 0U, {}));
    write(0x00U, 1U << 8U);
    write(0x0cU, 2U | (20U << 8U) | (1U << 24U)); // 160 MHz
    write(0x00U, (1U << 8U) | (1U << 24U));
    write(0x08U, 3U);
    EXPECT_EQ(rcc.systemClockHz(), 160'000'000U);
}

} // namespace
