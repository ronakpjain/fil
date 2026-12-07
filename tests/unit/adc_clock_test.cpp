#include "fil/cortexm/system_control.hpp"
#include "fil/stm32g4/stm32g4.hpp"
#include "../fixture_support.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <gtest/gtest.h>

namespace {

// Encodings are from RM0440 sections 7.4 and 21.8.2, not from the model.
class AdcClockTest : public ::testing::Test {
protected:
    void SetUp() override {
        auto result = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system, true, 16'000'000U);
        ASSERT_TRUE(result);
        mcu = std::move(result).value();
        writeRcc(0x4cU, (1U << 13U) | (1U << 14U)); // AHB2ENR ADC12/345EN
    }
    void writeRcc(const std::uint32_t offset, const std::uint32_t value) {
        ASSERT_TRUE(mcu->router().write(0x21000U + offset, word, value, {}));
    }
    void writeCommon(const std::uint32_t value, const bool group345 = false) {
        ASSERT_TRUE(mcu->router().write(group345 ? 0x10000708U : 0x10000308U,
                                       word, value, {}));
    }
    void start(fil::stm32g4::AdcPeripheral* adc) {
        ASSERT_NE(adc, nullptr);
        ASSERT_TRUE(adc->write(0x08U, word, 1U, {}));
        ASSERT_TRUE(adc->write(0x08U, word, 5U, {}));
    }
    static std::uint64_t delay(const std::uint64_t hz) {
        return (15'000'000'000ULL + hz - 1U) / hz;
    }
    void expectConversion(fil::stm32g4::AdcPeripheral* adc, const std::uint64_t hz) {
        const auto before = adc->samples().size();
        const auto deadline = rig.events.now() + delay(hz);
        start(adc);
        ASSERT_EQ(rig.events.runDueEvents(deadline - 1U).events_executed, 0U);
        EXPECT_EQ(adc->samples().size(), before);
        ASSERT_EQ(rig.events.runDueEvents(deadline).events_executed, 1U);
        ASSERT_EQ(adc->samples().size(), before + 1U);
        EXPECT_EQ(adc->samples().back().time_ns, deadline);
        ASSERT_TRUE(adc->write(0x08U, word, 1U << 1U, {})); // disable before CCR changes
    }
    static constexpr auto word = fil::mem::AccessSize::word;
    fil::test::SimulationRig rig;
    std::unique_ptr<fil::stm32g4::Stm32G4> mcu;
};

TEST_F(AdcClockTest, AsynchronousSysclkHonorsEveryPrescalerAndIgnoresHpre) {
    constexpr std::array<std::uint32_t, 12> divisors{1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
    writeRcc(0x88U, 2U << 28U); // ADC12SEL = SYSCLK
    writeRcc(0x08U, 1U | (9U << 4U)); // HSI SYSCLK, HCLK = SYSCLK/4
    auto* adc = mcu->adc("ADC1");
    for (std::uint32_t presc = 0; presc < divisors.size(); ++presc) {
        SCOPED_TRACE(presc);
        writeCommon(presc << 18U);
        expectConversion(adc, 16'000'000U / divisors[presc]);
    }
}

TEST_F(AdcClockTest, SynchronousModesHonorEveryAhbDividerAndIgnoreAsyncPrescaler) {
    constexpr std::array<std::uint32_t, 16> divisors{
        1, 1, 1, 1, 1, 1, 1, 1, 2, 4, 8, 16, 64, 128, 256, 512};
    auto* adc = mcu->adc("ADC1");
    for (std::uint32_t hpre = 0; hpre < divisors.size(); ++hpre) {
        writeRcc(0x08U, 1U | (hpre << 4U));
        for (std::uint32_t mode = hpre < 8U ? 1U : 2U; mode <= 3U; ++mode) {
            SCOPED_TRACE(hpre);
            SCOPED_TRACE(mode);
            writeCommon((mode << 16U) | (11U << 18U));
            expectConversion(adc, 16'000'000U / divisors[hpre] / (1U << (mode - 1U)));
        }
    }
}

TEST_F(AdcClockTest, IndependentGroupsSelectPllpOrSysclkWithoutChangingSysclk) {
    // HSI / M=2 * N=24 = 192 MHz VCO, P=8 => 24 MHz. SYSCLK stays HSI.
    writeRcc(0x0cU, 2U | (1U << 4U) | (24U << 8U) | (1U << 16U) | (8U << 27U));
    writeRcc(0x00U, (1U << 8U) | (1U << 24U));
    writeRcc(0x88U, (1U << 28U) | (2U << 30U));
    EXPECT_EQ(mcu->rcc().systemClockHz(), 16'000'000U);
    writeCommon(0U);
    writeCommon(0U, true);
    auto* adc1 = mcu->adc("ADC1");
    auto* adc3 = mcu->adc("ADC3");
    start(adc1);
    start(adc3);
    ASSERT_EQ(rig.events.runDueEvents(625U).events_executed, 1U);
    ASSERT_EQ(adc1->samples().size(), 1U);
    EXPECT_TRUE(adc3->samples().empty());
    ASSERT_EQ(rig.events.runDueEvents(938U).events_executed, 1U);
    ASSERT_EQ(adc3->samples().size(), 1U);
    EXPECT_EQ(adc3->samples().front().time_ns, 938U);
}

TEST_F(AdcClockTest, PllpSupportsLegacyAndProgrammableDividers) {
    // HSE=16MHz /2 * N=34 => 272MHz VCO. All PLLP divisor encodings.
    // PLLCFGR is writable only while PLLON=0 (RM0440 §7.4.4), so toggle it.
    writeRcc(0x00U, (1U << 8U) | (1U << 16U)); // HSI+HSE on, PLL off
    writeRcc(0x88U, 1U << 28U);
    auto* adc = mcu->adc("ADC1");
    for (std::uint32_t p = 2U; p <= 31U; ++p) {
        SCOPED_TRACE(p);
        writeRcc(0x00U, (1U << 8U) | (1U << 16U)); // PLL off
        writeRcc(0x0cU, 3U | (1U << 4U) | (34U << 8U) | (1U << 16U) | (p << 27U));
        writeRcc(0x00U, (1U << 8U) | (1U << 16U) | (1U << 24U)); // PLL on
        expectConversion(adc, 272'000'000U / p);
    }
    for (const bool legacy17 : {false, true}) {
        writeRcc(0x00U, (1U << 8U) | (1U << 16U)); // PLL off
        writeRcc(0x0cU, 3U | (1U << 4U) | (34U << 8U) | (1U << 16U)
                          | (legacy17 ? 1U << 17U : 0U));
        writeRcc(0x00U, (1U << 8U) | (1U << 16U) | (1U << 24U)); // PLL on
        expectConversion(adc, 272'000'000U / (legacy17 ? 17U : 7U));
    }
}

TEST_F(AdcClockTest, MissingAndReservedAsyncSourcesProduceNoConversions) {
    auto* adc = mcu->adc("ADC1");
    for (const std::uint32_t selector : {0U, 1U, 3U}) {
        SCOPED_TRACE(selector);
        writeRcc(0x88U, selector << 28U); // PLL is disabled for selector 1
        start(adc);
        ASSERT_EQ(rig.events.advanceBy(1'000'000U).events_executed, 0U);
        EXPECT_TRUE(adc->samples().empty());
        ASSERT_TRUE(adc->write(0x08U, word, 1U << 1U, {}));
    }
    writeRcc(0x88U, 2U << 28U);
    for (std::uint32_t presc = 12U; presc < 16U; ++presc) {
        writeCommon(presc << 18U);
        start(adc);
        ASSERT_EQ(rig.events.advanceBy(1'000'000U).events_executed, 0U);
        EXPECT_TRUE(adc->samples().empty());
        ASSERT_TRUE(adc->write(0x08U, word, 1U << 1U, {}));
    }
}

TEST_F(AdcClockTest, DisabledPllpOutputAndMissingPllSourceDoNotFallBack) {
    auto* adc = mcu->adc("ADC1");
    writeRcc(0x88U, 1U << 28U);
    writeRcc(0x00U, 1U << 8U); // HSI on, PLL/HSE off
    for (const auto config : {
             2U | (24U << 8U) | (8U << 27U), // output disabled
             (24U << 8U) | (1U << 16U) | (8U << 27U), // no source
             1U | (24U << 8U) | (1U << 16U) | (8U << 27U), // reserved source (no MSI on G4)
             3U | (24U << 8U) | (1U << 16U) | (8U << 27U), // HSE disabled
             2U | (24U << 8U) | (1U << 16U) | (1U << 27U) // reserved P divider
         }) {
        writeRcc(0x00U, 1U << 8U); // PLL off before PLLCFGR
        writeRcc(0x0cU, config);
        writeRcc(0x00U, (1U << 8U) | (1U << 24U)); // PLL on
        start(adc);
        ASSERT_EQ(rig.events.advanceBy(1'000'000U).events_executed, 0U);
        EXPECT_TRUE(adc->samples().empty());
        ASSERT_TRUE(adc->write(0x08U, word, 1U << 1U, {}));
    }
}

TEST_F(AdcClockTest, ClockMuxStopAndResumePreservesRemainingConversionProgress) {
    auto* adc = mcu->adc("ADC1");
    writeRcc(0x88U, 2U << 28U);
    start(adc); // 938 ns deadline at 16 MHz
    ASSERT_EQ(rig.events.advanceBy(400U).events_executed, 0U);
    writeRcc(0x88U, 0U);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_TRUE(adc->samples().empty());
    writeRcc(0x88U, 2U << 28U);
    ASSERT_EQ(rig.events.runDueEvents(10'937U).events_executed, 0U);
    ASSERT_EQ(rig.events.runDueEvents(10'938U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 10'938U);
}

TEST_F(AdcClockTest, RccAhbDividerChangeReschedulesSynchronousConversion) {
    auto* adc = mcu->adc("ADC1");
    writeCommon(2U << 16U); // HCLK/2: 1875 ns
    start(adc);
    ASSERT_EQ(rig.events.advanceBy(375U).events_executed, 0U);
    writeRcc(0x08U, 1U | (8U << 4U)); // HCLK /2, ADC remaining time doubles
    ASSERT_EQ(rig.events.runDueEvents(3374U).events_executed, 0U);
    ASSERT_EQ(rig.events.runDueEvents(3375U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 3375U);
}

TEST_F(AdcClockTest, ConversionStartedWithoutAClockWaitsUntilSourceIsSelected) {
    auto* adc = mcu->adc("ADC1");
    start(adc);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_TRUE(adc->samples().empty());
    writeRcc(0x88U, 2U << 28U);
    ASSERT_EQ(rig.events.runDueEvents(10'937U).events_executed, 0U);
    ASSERT_EQ(rig.events.runDueEvents(10'938U).events_executed, 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 10'938U);
}

TEST_F(AdcClockTest, SynchronousBusClockGatePausesAndResumesConversion) {
    auto* adc = mcu->adc("ADC1");
    writeCommon(3U << 16U); // HCLK/4: 3750 ns
    start(adc);
    ASSERT_EQ(rig.events.advanceBy(750U).events_executed, 0U);
    writeRcc(0x4cU, 1U << 14U); // gate ADC12 only
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_TRUE(adc->samples().empty());
    writeRcc(0x4cU, (1U << 13U) | (1U << 14U));
    ASSERT_EQ(rig.events.runDueEvents(13'749U).events_executed, 0U);
    ASSERT_EQ(rig.events.runDueEvents(13'750U).events_executed, 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 13'750U);
}

TEST_F(AdcClockTest, ClockStopPreservesLazyContinuousDeadline) {
    auto* adc = mcu->adc("ADC1");
    rig.trace.setEnabled(false);
    adc->setSampleHistoryEnabled(false);
    ASSERT_TRUE(adc->write(0x0cU, word, 1U << 13U, {}));
    writeRcc(0x88U, 2U << 28U);
    start(adc);
    ASSERT_EQ(rig.events.advanceBy(400U).events_executed, 0U);
    writeRcc(0x88U, 0U);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    ASSERT_TRUE(adc->read(0x00U, word, {}));
    writeRcc(0x88U, 2U << 28U);
    adc->setSampleHistoryEnabled(true);
    ASSERT_EQ(rig.events.runDueEvents(10'937U).events_executed, 0U);
    ASSERT_EQ(rig.events.runDueEvents(10'938U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 10'938U);
}

TEST_F(AdcClockTest, ClockStopPreservesDecimationGapLanding) {
    auto* adc = mcu->adc("ADC1");
    adc->setDecimation(2U);
    ASSERT_TRUE(adc->write(0x0cU, word, 1U << 13U, {}));
    writeRcc(0x88U, 2U << 28U);
    start(adc);
    ASSERT_EQ(rig.events.runDueEvents(938U).events_executed, 1U);
    ASSERT_EQ(rig.events.advanceBy(62U).events_executed, 0U);
    writeRcc(0x88U, 0U);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    writeRcc(0x88U, 2U << 28U);
    ASSERT_EQ(rig.events.runDueEvents(11'876U).events_executed, 1U);
    EXPECT_EQ(adc->samples().size(), 1U); // skipped scan remains skipped
    ASSERT_EQ(rig.events.runDueEvents(12'814U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 2U);
    EXPECT_EQ(adc->samples().back().time_ns, 12'814U);
}

TEST_F(AdcClockTest, DisablingSuspendedConversionDoesNotResurrectItOnResume) {
    auto* adc = mcu->adc("ADC1");
    writeRcc(0x88U, 2U << 28U);
    start(adc);
    ASSERT_EQ(rig.events.advanceBy(400U).events_executed, 0U);
    writeRcc(0x88U, 0U);
    ASSERT_TRUE(adc->write(0x08U, word, 1U << 1U, {}));
    writeRcc(0x88U, 2U << 28U);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_TRUE(adc->samples().empty());
    expectConversion(adc, 16'000'000U);
}

TEST_F(AdcClockTest, FullMachineResetClearsLiveAdcClockInputs) {
    writeRcc(0x88U, 2U << 28U);
    expectConversion(mcu->adc("ADC1"), 16'000'000U);
    mcu->reset();
    start(mcu->adc("ADC1"));
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_TRUE(mcu->adc("ADC1")->samples().empty());
    writeRcc(0x4cU, 1U << 13U);
    writeRcc(0x88U, 2U << 28U);
    const auto deadline = rig.events.now() + 938U;
    ASSERT_EQ(rig.events.runDueEvents(deadline).events_executed, 1U);
    EXPECT_EQ(mcu->adc("ADC1")->samples().front().time_ns, deadline);
}

TEST_F(AdcClockTest, CcrClockFieldsCannotChangeWhileAnyGroupMemberIsEnabled) {
    writeCommon(3U << 16U);
    auto* adc2 = mcu->adc("ADC2");
    ASSERT_TRUE(adc2->write(0x08U, word, 1U, {}));
    writeCommon((1U << 16U) | (5U << 18U) | (1U << 22U));
    const auto ccr = mcu->router().read(0x10000308U, word, {});
    ASSERT_TRUE(ccr);
    EXPECT_EQ(ccr.value() & ((3U << 16U) | (15U << 18U)), 3U << 16U);
    EXPECT_NE(ccr.value() & (1U << 22U), 0U); // unrelated VREFEN remains writable
    ASSERT_TRUE(adc2->write(0x08U, word, 1U << 1U, {}));
    writeCommon(2U << 16U);
    expectConversion(mcu->adc("ADC1"), 8'000'000U);
}

TEST_F(AdcClockTest, PllpFrequencyIsIndependentOfPllrDivider) {
    // Nonintegral VCO source/M deliberately exercises the order of operations.
    writeRcc(0x00U, (1U << 8U) | (1U << 16U)); // PLL off
    writeRcc(0x88U, 1U << 28U);
    for (std::uint32_t r = 0U; r < 4U; ++r) {
        writeRcc(0x00U, (1U << 8U) | (1U << 16U)); // PLL off before PLLCFGR
        writeRcc(0x0cU, 3U | (2U << 4U) | (31U << 8U) | (1U << 16U)
                          | (7U << 27U) | (r << 25U));
        writeRcc(0x00U, (1U << 8U) | (1U << 16U) | (1U << 24U)); // PLL on
        expectConversion(mcu->adc("ADC1"), (16'000'000ULL * 31U) / (3U * 7U));
    }
}

TEST_F(AdcClockTest, RccGroupResetCancelsOnlyItsOwnConversionsAndCommonRegisters) {
    writeRcc(0x88U, (2U << 28U) | (2U << 30U));
    auto* adc1 = mcu->adc("ADC1");
    auto* adc3 = mcu->adc("ADC3");
    start(adc1);
    start(adc3);
    ASSERT_EQ(rig.events.advanceBy(400U).events_executed, 0U);
    writeRcc(0x2cU, 1U << 13U); // AHB2RSTR ADC12RST
    ASSERT_EQ(rig.events.runDueEvents(938U).events_executed, 1U);
    EXPECT_TRUE(adc1->samples().empty());
    ASSERT_EQ(adc3->samples().size(), 1U);
    const auto control = adc1->read(0x08U, word, {});
    ASSERT_TRUE(control);
    EXPECT_EQ(control.value() & 5U, 0U);
    writeRcc(0x2cU, 0U);
    expectConversion(adc1, 16'000'000U);
    EXPECT_EQ(adc3->samples().size(), 1U);
}

TEST_F(AdcClockTest, SynchronousDivideByOneRejectsDividedAhbClock) {
    writeRcc(0x08U, 1U | (8U << 4U));
    writeCommon(1U << 16U);
    auto* adc = mcu->adc("ADC1");
    start(adc);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_TRUE(adc->samples().empty());
    writeRcc(0x08U, 1U); // permitted HPRE restores the pending clock budget
    ASSERT_EQ(rig.events.runDueEvents(10'938U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 10'938U);
}

TEST_F(AdcClockTest, StoppingClockInsideSampleCallbackSuspendsTheNextRank) {
    writeRcc(0x88U, 2U << 28U);
    auto* adc = mcu->adc("ADC1");
    ASSERT_TRUE(adc->write(0x30U, word, 1U | (1U << 6U) | (2U << 12U), {}));
    adc->setSampleCallback([&](const fil::stm32g4::AdcSample&) {
        if (adc->samples().size() == 1U) writeRcc(0x88U, 0U);
    });
    start(adc);
    ASSERT_EQ(rig.events.runDueEvents(938U).events_executed, 1U);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    ASSERT_EQ(adc->samples().size(), 1U);
    writeRcc(0x88U, 2U << 28U);
    ASSERT_EQ(rig.events.runDueEvents(11'876U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 2U);
    EXPECT_EQ(adc->samples().back().time_ns, 11'876U);
    EXPECT_EQ(adc->samples().back().channel, 2U);
}

TEST_F(AdcClockTest, BothGroupsHonorBusGatesInEverySynchronousMode) {
    for (const bool group345 : {false, true}) {
        auto* adc = mcu->adc(group345 ? "ADC3" : "ADC1");
        for (std::uint32_t mode = 1U; mode <= 3U; ++mode) {
            SCOPED_TRACE(group345);
            SCOPED_TRACE(mode);
            writeCommon(mode << 16U, group345);
            writeRcc(0x4cU, group345 ? 1U << 13U : 1U << 14U);
            const auto before = adc->samples().size();
            start(adc);
            ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
            EXPECT_EQ(adc->samples().size(), before);
            writeRcc(0x4cU, (1U << 13U) | (1U << 14U));
            const auto deadline = rig.events.now() + delay(16'000'000U / (1U << (mode - 1U)));
            ASSERT_EQ(rig.events.runDueEvents(deadline).events_executed, 1U);
            ASSERT_EQ(adc->samples().size(), before + 1U);
            EXPECT_EQ(adc->samples().back().time_ns, deadline);
            ASSERT_TRUE(adc->write(0x08U, word, 1U << 1U, {}));
        }
    }
}

TEST_F(AdcClockTest, AsynchronousKernelIsIndependentOfTheBusClockGate) {
    writeRcc(0x88U, (2U << 28U) | (2U << 30U));
    auto* adc1 = mcu->adc("ADC1");
    auto* adc3 = mcu->adc("ADC3");
    start(adc1);
    start(adc3);
    ASSERT_EQ(rig.events.advanceBy(400U).events_executed, 0U);
    writeRcc(0x4cU, 0U); // Gate interface HCLK, not the asynchronous kernel.
    ASSERT_EQ(rig.events.runDueEvents(938U).events_executed, 2U);
    ASSERT_EQ(adc1->samples().size(), 1U);
    ASSERT_EQ(adc3->samples().size(), 1U);
    EXPECT_EQ(adc1->samples().front().time_ns, 938U);
    EXPECT_EQ(adc3->samples().front().time_ns, 938U);
}

constexpr auto adc_word = fil::mem::AccessSize::word;

std::uint32_t adcRead(fil::stm32g4::AdcPeripheral& adc, const std::uint32_t offset) {
    const auto result = adc.read(offset, adc_word, {});
    EXPECT_TRUE(result);
    return result ? static_cast<std::uint32_t>(result.value()) : 0U;
}

TEST(AdcInjectedTest, ResultsApplyOffsetAndAlignment) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(6U, 1000U);
    // OFR2 applies a negative 250 offset to channel 6.
    ASSERT_TRUE(adc.write(0x64U, adc_word,
        (1U << 31U) | (6U << 26U) | 250U, {}));
    ASSERT_TRUE(adc.write(0x4cU, adc_word, 6U << 9U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.runDueEvents(100U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x80U), 750U);

    // JQDIS stays set so JEXTEN=00 keeps selecting the software trigger.
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (1U << 15U) | (1U << 31U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.runDueEvents(200U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x80U), 750U << 4U);
}

TEST(AdcInjectedTest, StopCommandsCancelTheirGroupAndClearStartBits) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(1U, 101U);
    adc.setChannelValue(5U, 505U);
    ASSERT_TRUE(adc.write(0x30U, adc_word, 1U << 6U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.advanceBy(40U).events_executed == 0U);
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 4U), {})); // ADEN|ADSTP
    EXPECT_EQ(adcRead(adc, 0x08U) & ((1U << 2U) | (1U << 4U)), 0U);
    ASSERT_TRUE(loop.advanceBy(1'000U).events_executed == 0U);
    EXPECT_TRUE(adc.samples().empty());

    ASSERT_TRUE(adc.write(0x4cU, adc_word, 5U << 9U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.advanceBy(50U).events_executed == 0U);
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 5U), {})); // ADEN|JADSTP
    EXPECT_EQ(adcRead(adc, 0x08U) & ((1U << 3U) | (1U << 5U)), 0U);
    ASSERT_TRUE(loop.advanceBy(1'000U).events_executed == 0U);
    EXPECT_EQ(adcRead(adc, 0x80U), 0U);
}

TEST_F(AdcClockTest, StoppingClockOnFinalSingleShotSampleDoesNotRestartOnResume) {
    writeRcc(0x88U, 2U << 28U);
    auto* adc = mcu->adc("ADC1");
    adc->setSampleCallback([&](const fil::stm32g4::AdcSample&) { writeRcc(0x88U, 0U); });
    start(adc);
    ASSERT_EQ(rig.events.runDueEvents(938U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 1U);
    const auto control = adc->read(0x08U, word, {});
    ASSERT_TRUE(control);
    EXPECT_EQ(control.value() & (1U << 2U), 0U);
    writeRcc(0x88U, 2U << 28U);
    ASSERT_EQ(rig.events.advanceBy(10'000U).events_executed, 0U);
    EXPECT_EQ(adc->samples().size(), 1U);
}

// The remaining ADC behavior is exercised on the standalone peripheral so it
// stays independent of the MCU trigger-routing tables owned by board wiring.
TEST(AdcInjectedTest, SoftwareSequenceWritesJdrAndSetsJeocJeos) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(5U, 1505U);
    adc.setChannelValue(6U, 1606U);
    adc.setChannelValue(7U, 1707U);
    std::vector<fil::stm32g4::AdcSample> injected;
    adc.setInjectedSampleCallback([&](const fil::stm32g4::AdcSample& sample) {
        injected.push_back(sample);
    });

    // JL=2 -> three ranks; JEXTEN=00 -> software trigger.
    ASSERT_TRUE(adc.write(0x4cU, adc_word,
        2U | (5U << 9U) | (6U << 15U) | (7U << 21U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.runDueEvents(99U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(100U).events_executed == 1U);
    auto status = adcRead(adc, 0x00U);
    EXPECT_NE(status & (1U << 5U), 0U) << "JEOC after each injected rank";
    EXPECT_EQ(status & (1U << 6U), 0U);
    EXPECT_NE(adcRead(adc, 0x08U) & (1U << 3U), 0U)
        << "software-triggered JADSTART stays set until JEOS";
    EXPECT_EQ(adcRead(adc, 0x80U), 1505U)
        << "JDR read returns rank data and clears JEOC";
    EXPECT_EQ(adcRead(adc, 0x84U), 0U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 5U), 0U);

    ASSERT_TRUE(loop.runDueEvents(200U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x84U), 1606U);
    ASSERT_TRUE(loop.runDueEvents(300U).events_executed == 1U);
    status = adcRead(adc, 0x00U);
    EXPECT_NE(status & (1U << 5U), 0U);
    EXPECT_NE(status & (1U << 6U), 0U);
    EXPECT_EQ(adcRead(adc, 0x88U), 1707U);
    EXPECT_EQ(adcRead(adc, 0x08U) & (1U << 3U), 0U)
        << "software-triggered JADSTART clears at JEOS";
    ASSERT_EQ(injected.size(), 3U);
    for (const auto& sample : injected) EXPECT_TRUE(sample.injected);

    ASSERT_TRUE(adc.write(0x00U, adc_word, 1U << 6U, {}));
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 6U), 0U)
        << "JEOS requires an explicit ISR write-one-to-clear";
}

TEST(AdcInjectedTest, PreemptsRegularAndResumesTheInterruptedRank) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(1U, 1101U);
    adc.setChannelValue(2U, 1202U);
    adc.setChannelValue(7U, 1707U);
    std::vector<std::uint32_t> regular;
    std::vector<std::uint32_t> injected;
    adc.setSampleCallback([&](const fil::stm32g4::AdcSample& sample) {
        regular.push_back(sample.channel);
    });
    adc.setInjectedSampleCallback([&](const fil::stm32g4::AdcSample& sample) {
        injected.push_back(sample.channel);
    });

    ASSERT_TRUE(adc.write(0x30U, adc_word, 1U | (1U << 6U) | (2U << 12U), {}));
    ASSERT_TRUE(adc.write(0x4cU, adc_word, 7U << 9U, {}));
    // OVRMOD=1 preserves every rank result for this ranking test; JQDIS keeps
    // the injected software trigger path enabled.
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (1U << 12U) | (1U << 31U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(50U).events_executed == 0U);

    // Software JADSTART during the first regular rank resets that rank.
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U) | (1U << 3U), {}));
    ASSERT_TRUE(loop.runDueEvents(149U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(150U).events_executed == 1U);
    ASSERT_EQ(injected, std::vector<std::uint32_t>{7U});
    EXPECT_TRUE(regular.empty()) << "the interrupted regular rank was discarded";

    ASSERT_TRUE(loop.runDueEvents(249U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(250U).events_executed == 1U)
        << "regular conversion resumes from the interrupted rank";
    ASSERT_TRUE(loop.runDueEvents(350U).events_executed == 1U);
    EXPECT_EQ(regular, (std::vector<std::uint32_t>{1U, 2U}));
    EXPECT_EQ(adcRead(adc, 0x40U), 1202U);
}

TEST(AdcTriggerTest, HardwareRegularEdgesHonorSelectionPolarityAndHeldLevel) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(0U, 321U);
    ASSERT_TRUE(adc.write(0x30U, adc_word, 0U, {}));

    // EXTSEL=9, EXTEN=01 (rising edge).
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (9U << 5U) | (1U << 10U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    EXPECT_TRUE(loop.pending() == 0U) << "hardware trigger only arms ADSTART";

    adc.notifyTrigger(false, 8U, true, 0U);
    ASSERT_TRUE(loop.runDueEvents(50U).events_executed == 0U)
        << "a different trigger selection is ignored";
    adc.notifyTrigger(false, 9U, true, 50U);
    ASSERT_TRUE(loop.runDueEvents(149U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(150U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x40U), 321U);
    EXPECT_NE(adcRead(adc, 0x08U) & (1U << 2U), 0U)
        << "ADSTART remains armed for the next hardware trigger";

    adc.notifyTrigger(false, 9U, true, 160U); // Held level is not a new edge.
    ASSERT_TRUE(loop.runDueEvents(500U).events_executed == 0U);
    adc.notifyTrigger(false, 9U, false, 600U); // Falling edge is not selected.
    ASSERT_TRUE(loop.runDueEvents(700U).events_executed == 0U);
    adc.notifyTrigger(false, 9U, true, 800U);
    ASSERT_TRUE(loop.runDueEvents(899U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(900U).events_executed == 1U);

    // Reconfigure to both edges after the sequence stops.
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U << 1U, {})); // ADDIS
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (9U << 5U) | (3U << 10U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    adc.notifyTrigger(false, 9U, false, 950U); // Arm a fresh rising edge.
    adc.notifyTrigger(false, 9U, true, 1'000U);
    ASSERT_TRUE(loop.runDueEvents(1'100U).events_executed == 1U);
    adc.notifyTrigger(false, 9U, false, 1'200U);
    ASSERT_TRUE(loop.runDueEvents(1'300U).events_executed == 1U)
        << "EXTEN=11 triggers on the falling edge too";
}

TEST(AdcTriggerTest, InjectedHardwareTriggerRearmsWhileJadstartIsHeld) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(5U, 555U);
    // JL=0, JEXTSEL=2, JEXTEN=01 (rising), JSQ1=5.
    ASSERT_TRUE(adc.write(0x4cU, adc_word,
        (2U << 2U) | (1U << 7U) | (5U << 9U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    EXPECT_TRUE(loop.pending() == 0U);

    adc.notifyTrigger(true, 2U, true, 50U);
    ASSERT_TRUE(loop.runDueEvents(149U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(150U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x80U), 555U);
    EXPECT_NE(adcRead(adc, 0x08U) & (1U << 3U), 0U)
        << "JEXTEN != 0 keeps JADSTART armed after JEOS";

    adc.notifyTrigger(true, 2U, true, 160U); // Held level, no edge.
    ASSERT_TRUE(loop.runDueEvents(500U).events_executed == 0U);
    adc.notifyTrigger(true, 2U, false, 600U);
    adc.notifyTrigger(true, 2U, true, 700U);
    ASSERT_TRUE(loop.runDueEvents(800U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 6U), 1U << 6U)
        << "each injected sequence raises JEOS again";
}

TEST(AdcWatchdogTest, Aw1WindowLatchesFirstViolationAndClearsOnIsrWriteOne) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(3U, 50U);
    std::vector<bool> levels;
    adc.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        if (line == 0U) levels.push_back(asserted);
    });
    // AWD1 monitors channel 3, window [100, 200], regular scope, interrupt on.
    ASSERT_TRUE(adc.write(0x20U, adc_word, (200U << 16U) | 100U, {}));
    ASSERT_TRUE(adc.write(0x0cU, adc_word,
        (1U << 23U) | (1U << 22U) | (3U << 26U) | (1U << 31U), {}));
    ASSERT_TRUE(adc.write(0x04U, adc_word, 1U << 7U, {}));
    ASSERT_TRUE(adc.write(0x30U, adc_word, 3U << 6U, {}));

    levels.clear();
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(100U).events_executed == 1U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 7U), 0U);
    EXPECT_EQ(levels, std::vector<bool>{true});

    // An in-window sample after acknowledging must not re-latch immediately.
    ASSERT_TRUE(adc.write(0x00U, adc_word, 1U << 7U, {}));
    EXPECT_EQ(levels, (std::vector<bool>{true, false}));
    adc.setChannelValue(3U, 150U);
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(200U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 7U), 0U);

    adc.setChannelValue(3U, 250U);
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(300U).events_executed == 1U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 7U), 0U);
}

TEST(AdcWatchdogTest, FlexibleWatchdogsUseChannelMasksAndInjectedScope) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(4U, 50U);
    adc.setChannelValue(5U, 2000U);
    // AWD2 only channel 5; AWD3 only channel 6 (never converted).
    ASSERT_TRUE(adc.write(0x24U, adc_word, 0x20U << 16U, {}));
    ASSERT_TRUE(adc.write(0x28U, adc_word, 0x20U << 16U, {}));
    ASSERT_TRUE(adc.write(0xa0U, adc_word, 1U << 5U, {}));
    ASSERT_TRUE(adc.write(0xa4U, adc_word, 1U << 6U, {}));
    ASSERT_TRUE(adc.write(0x04U, adc_word, (1U << 8U) | (1U << 9U), {}));

    ASSERT_TRUE(adc.write(0x30U, adc_word, 4U << 6U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(100U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 8U), 0U)
        << "AWD2 ignores channels outside AWD2CR";
    ASSERT_TRUE(adc.write(0x30U, adc_word, 5U << 6U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(200U).events_executed == 1U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 8U), 0U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 9U), 0U)
        << "AWD3 selected channel 6 was not converted";

    // AWD1 injected-only scope: regular conversion must not latch it.
    ASSERT_TRUE(adc.write(0x00U, adc_word, 1U << 7U, {}));
    ASSERT_TRUE(adc.write(0x20U, adc_word, (200U << 16U) | 100U, {}));
    ASSERT_TRUE(adc.write(0x0cU, adc_word,
        (1U << 24U) | (1U << 22U) | (4U << 26U) | (1U << 31U), {}));
    ASSERT_TRUE(adc.write(0x30U, adc_word, 4U << 6U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(300U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 7U), 0U)
        << "AWD1EN is clear, so a regular channel-4 violation is not guarded";
    ASSERT_TRUE(adc.write(0x4cU, adc_word, 4U << 9U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.runDueEvents(400U).events_executed == 1U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 7U), 0U)
        << "JAWD1EN guards injected conversions only";
}

TEST(AdcOversamplingTest, RatioShiftAndTimingApplyToRegularResults) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    std::uint32_t provider_calls = 0U;
    adc.setChannelProvider([&](const std::uint32_t, const fil::sim::SimTimeNs) {
        ++provider_calls;
        return static_cast<std::uint16_t>(1000U);
    });
    ASSERT_TRUE(adc.write(0x30U, adc_word, 0U, {}));
    // ROVSE, OVSR=001 (4x), OVSS=2.
    ASSERT_TRUE(adc.write(0x10U, adc_word, 1U | (1U << 2U) | (2U << 5U), {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(399U).events_executed == 0U)
        << "four physical samples take four conversion periods";
    ASSERT_TRUE(loop.runDueEvents(400U).events_executed == 1U);
    EXPECT_EQ(provider_calls, 4U);
    EXPECT_EQ(adcRead(adc, 0x40U), 1000U) << "(4 * 1000) >> 2";
    ASSERT_EQ(adc.samples().size(), 1U);
    EXPECT_EQ(adc.samples().front().value, 1000U);

    // TROVS: every raw conversion in the accumulation requires a new trigger.
    // CONT=1 must not auto-relaunch the triggered oversampling sequence.
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (1U << 13U) | (1U << 31U), {}));
    ASSERT_TRUE(adc.write(0x10U, adc_word,
        1U | (1U << 2U) | (2U << 5U) | (1U << 9U), {}));
    // Acknowledge the untriggered result before checking per-trigger EOC.
    ASSERT_TRUE(adc.write(0x00U, adc_word, (1U << 3U) | (1U << 4U), {}));
    ASSERT_EQ(adcRead(adc, 0x40U), 1000U);
    ASSERT_EQ(adcRead(adc, 0x00U) & ((1U << 2U) | (1U << 3U) | (1U << 4U)), 0U);
    std::uint32_t raw_triggers = 0U;
    for (std::uint32_t index = 0U; index < 4U; ++index) {
        ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        ASSERT_TRUE(loop.runDueEvents(loop.now() + 100U).events_executed == 1U);
        ++raw_triggers;
        const std::uint32_t status = adcRead(adc, 0x00U);
        if (index + 1U < 4U) {
            EXPECT_EQ(status & (1U << 2U), 0U)
                << "EOC only after the fourth triggered raw conversion";
            EXPECT_EQ(adcRead(adc, 0x40U), 1000U)
                << "DR retains the previous completed result";
        }
    }
    EXPECT_EQ(raw_triggers, 4U);
    EXPECT_EQ(provider_calls, 8U) << "four untriggered + four TROVS samples";
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 2U), 0U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 3U), 0U)
        << "EOS follows the completed oversampled sequence";
    EXPECT_EQ(adcRead(adc, 0x08U) & (1U << 2U), 0U)
        << "a software-triggered TROVS sequence clears ADSTART at EOS";
    EXPECT_EQ(adcRead(adc, 0x40U), 1000U) << "(4 * 1000) >> 2";
    ASSERT_TRUE(loop.runDueEvents(loop.now() + 1'000U).events_executed == 0U)
        << "TROVS does not auto-relaunch the oversampled sequence";
}

TEST(AdcOversamplingTest, OffsetAndAlignmentApplyToRegularResults) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(4U, 1000U);
    ASSERT_TRUE(adc.write(0x30U, adc_word, 4U << 6U, {}));
    // OFR1 enabled for channel 4, negative offset 200.
    ASSERT_TRUE(adc.write(0x60U, adc_word,
        (1U << 31U) | (4U << 26U) | 200U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(100U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x40U), 800U);

    // Left-align the same offset result in the 16-bit data register.
    ASSERT_TRUE(adc.write(0x0cU, adc_word, 1U << 15U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(200U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x40U), 800U << 4U);

    // RM0440 §21.4.26: offset correction is ignored while oversampling.
    ASSERT_TRUE(adc.write(0x0cU, adc_word, 0U, {}));
    ASSERT_TRUE(adc.write(0x10U, adc_word, 1U, {})); // ROVSE, 2x, shift 0.
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(400U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x40U), 2000U);
}

TEST(AdcReadyTest, CalibrationAndEnableDelaysGateReadinessAndSoftwareStart) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setCalibrationDelay(30U);
    adc.setEnableDelay(50U);
    adc.setChannelValue(0U, 77U);

    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U << 31U, {}));
    EXPECT_TRUE(adc.calibrating());
    EXPECT_NE(adcRead(adc, 0x08U) & (1U << 31U), 0U);
    ASSERT_TRUE(loop.runDueEvents(29U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(30U).events_executed == 1U);
    EXPECT_FALSE(adc.calibrating());
    EXPECT_EQ(adcRead(adc, 0x08U) & (1U << 31U), 0U);
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 0U), 0U)
        << "calibration alone does not enable the ADC";

    // ADSTART is captured before ADRDY and starts from the ready event.
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(79U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(80U).events_executed == 1U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 0U), 0U);
    ASSERT_TRUE(loop.runDueEvents(180U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x40U), 77U);
}

TEST(AdcInjectedTest, ClockRateChangeRescalesRemainingInjectedProgress) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setInputClockHz(16'000'000U);
    adc.setChannelValue(5U, 555U);
    ASSERT_TRUE(adc.write(0x4cU, adc_word, 5U << 9U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.advanceBy(400U).events_executed == 0U);
    adc.setInputClockHz(8'000'000U); // Remaining 538 ns doubles to 1076 ns.
    ASSERT_TRUE(loop.runDueEvents(1'475U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(1'476U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x80U), 555U);
}

TEST(AdcInjectedTest, ClockStopResumesInjectedSequenceProgress) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(5U, 555U);
    ASSERT_TRUE(adc.write(0x4cU, adc_word, 5U << 9U, {}));
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    ASSERT_TRUE(loop.advanceBy(40U).events_executed == 0U);
    adc.setInputClockHz(0U);
    ASSERT_TRUE(loop.advanceBy(1'000U).events_executed == 0U);
    EXPECT_EQ(adcRead(adc, 0x80U), 0U);
    adc.setInputClockHz(16'000'000U);
    ASSERT_TRUE(loop.runDueEvents(1'099U).events_executed == 0U);
    ASSERT_TRUE(loop.runDueEvents(1'100U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x80U), 555U);
}

// RM0440 §21.4.21/§21.7.4: JQDIS resets to 1 and the JSQR context queue is two
// entries deep. A third write overflows (JQOVF), and JQM=1 empties the queue.
TEST(AdcQueueTest, JqdisResetQueueOverflowAndJqmEmpty) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    adc.setChannelValue(5U, 1505U);
    adc.setChannelValue(6U, 1606U);
    EXPECT_EQ(adcRead(adc, 0x0cU), 0x80000000U) << "CFGR.JQDIS resets to 1";

    // Enable the queue: the transition clears JSQR.
    ASSERT_TRUE(adc.write(0x4cU, adc_word, 5U << 9U, {}));
    ASSERT_TRUE(adc.write(0x0cU, adc_word, 0U, {}));
    EXPECT_EQ(adcRead(adc, 0x4cU), 0U) << "JQDIS transition flushes JSQR";

    // P1: JEXTEN=01, JEXTSEL=2, JSQ1=5. P2 selects channel 6.
    const std::uint32_t p1 = (2U << 2U) | (1U << 7U) | (5U << 9U);
    const std::uint32_t p2 = (2U << 2U) | (1U << 7U) | (6U << 9U);
    ASSERT_TRUE(adc.write(0x4cU, adc_word, p1, {}));
    ASSERT_TRUE(adc.write(0x4cU, adc_word, p2, {}));
    ASSERT_TRUE(adc.write(0x4cU, adc_word, p1, {}));
    EXPECT_EQ(adcRead(adc, 0x4cU), p1) << "overflowing write is ignored";
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 10U), 0U) << "JQOVF on queue overflow";

    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 3U), {}));
    adc.notifyTrigger(true, 2U, true, 10U);
    ASSERT_TRUE(loop.runDueEvents(110U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x80U), 1505U);
    EXPECT_EQ(adcRead(adc, 0x4cU), p2) << "P2 becomes active after P1 completes";

    // JQM=1: consuming P2 leaves the queue empty and JSQR reads zero.
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (1U << 21U), {}));
    adc.notifyTrigger(true, 2U, false, 120U);
    adc.notifyTrigger(true, 2U, true, 130U);
    ASSERT_TRUE(loop.runDueEvents(230U).events_executed == 1U);
    EXPECT_EQ(adcRead(adc, 0x4cU), 0U);
    ASSERT_TRUE(adc.write(0x00U, adc_word, (1U << 6U) | (1U << 10U), {}));
    adc.notifyTrigger(true, 2U, false, 240U);
    adc.notifyTrigger(true, 2U, true, 250U);
    ASSERT_TRUE(loop.runDueEvents(500U).events_executed == 0U)
        << "an empty JQM=1 queue ignores hardware triggers";
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 6U), 0U);
}

// RM0440 §21.4.23/§21.4.26: EOSMP on every regular sample and OVR handling.
TEST(AdcStatusTest, EosmpOverrunAndOvrmod) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(100U);
    auto convert = [&](const std::uint16_t value) {
        adc.setChannelValue(0U, value);
        EXPECT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        EXPECT_EQ(loop.runDueEvents(loop.now() + 100U).events_executed, 1U);
    };
    ASSERT_TRUE(adc.write(0x30U, adc_word, 0U, {}));
    convert(100U);
    const std::uint32_t first = adcRead(adc, 0x00U);
    EXPECT_NE(first & (1U << 1U), 0U) << "EOSMP after the sampling phase";
    EXPECT_NE(first & (1U << 2U), 0U);
    EXPECT_EQ(adcRead(adc, 0x40U), 100U);

    // EOC is clear after the DR read. The second result sets EOC; the third
    // completes while EOC is still set and is discarded under OVRMOD=0.
    convert(200U);
    convert(300U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 4U), 0U) << "EOC still set raises OVR";
    EXPECT_EQ(adcRead(adc, 0x40U), 200U) << "OVRMOD=0 preserves the old data";

    ASSERT_TRUE(adc.write(0x00U, adc_word, (1U << 4U) | (1U << 3U), {}));
    ASSERT_TRUE(adc.write(0x0cU, adc_word, (1U << 12U) | (1U << 31U), {}));
    convert(400U);
    convert(500U);
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 4U), 0U);
    EXPECT_EQ(adcRead(adc, 0x40U), 500U) << "OVRMOD=1 overwrites DR";
}

// RM0440 §21.7.8: AWDFILT requires N consecutive out-of-window detections.
TEST(AdcWatchdogTest, AwdfiltRequiresConsecutiveViolations) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(10U);
    adc.setChannelValue(0U, 10U);
    ASSERT_TRUE(adc.write(0x30U, adc_word, 0U, {}));
    // AWD1 channel 0, single channel, regular scope, window [100,200], filter 4.
    ASSERT_TRUE(adc.write(0x20U, adc_word, (200U << 16U) | 100U | (3U << 12U), {}));
    ASSERT_TRUE(adc.write(0x0cU, adc_word,
        (1U << 23U) | (1U << 22U) | (1U << 31U), {}));
    for (std::uint32_t sample = 1U; sample <= 4U; ++sample) {
        ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        ASSERT_TRUE(loop.runDueEvents(sample * 10U).events_executed == 1U);
        if (sample < 4U) {
            EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 7U), 0U)
                << "sample " << sample << " alone does not raise AWD1";
        }
    }
    EXPECT_NE(adcRead(adc, 0x00U) & (1U << 7U), 0U)
        << "four consecutive violations raise AWD1";

    // An in-window sample breaks the consecutive sequence.
    ASSERT_TRUE(adc.write(0x00U, adc_word, 1U << 7U, {}));
    adc.setChannelValue(0U, 150U);
    ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
    ASSERT_TRUE(loop.runDueEvents(50U).events_executed == 1U);
    adc.setChannelValue(0U, 10U);
    for (std::uint32_t sample = 1U; sample <= 3U; ++sample) {
        ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        ASSERT_TRUE(loop.runDueEvents(50U + sample * 10U).events_executed == 1U);
    }
    EXPECT_EQ(adcRead(adc, 0x00U) & (1U << 7U), 0U);
}

// RM0440 §21.4.26: negative offset results are sign-extended, 6-bit left
// alignment is byte based, and oversampling rounds the shifted result.
TEST(AdcFormatTest, SignedOffsetSixBitAlignmentAndOversamplingRounding) {
    {
        fil::sim::EventLoop loop;
        fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
        adc.setConversionDelay(10U);
        adc.setChannelValue(3U, 1000U);
        ASSERT_TRUE(adc.write(0x30U, adc_word, 3U << 6U, {}));
        ASSERT_TRUE(adc.write(0x60U, adc_word,
            (1U << 31U) | (3U << 26U) | 1250U, {}));
        ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        ASSERT_TRUE(loop.runDueEvents(10U).events_executed == 1U);
        EXPECT_EQ(adcRead(adc, 0x40U), 0xff06U)
            << "1000 - 1250 is sign-extended to 16 bits";
    }
    {
        fil::sim::EventLoop loop;
        fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
        adc.setConversionDelay(10U);
        adc.setChannelValue(0U, 0xfc0U);
        ASSERT_TRUE(adc.write(0x30U, adc_word, 0U, {}));
        // 6-bit resolution, left aligned; byte-based shift is 8.
        ASSERT_TRUE(adc.write(0x0cU, adc_word, (3U << 3U) | (1U << 15U) | (1U << 31U), {}));
        ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        ASSERT_TRUE(loop.runDueEvents(10U).events_executed == 1U);
        EXPECT_EQ(adcRead(adc, 0x40U), 0x3f00U);
    }
    {
        fil::sim::EventLoop loop;
        fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
        adc.setConversionDelay(10U);
        std::uint32_t calls = 0U;
        adc.setChannelProvider([&](const std::uint32_t, const fil::sim::SimTimeNs) {
            return static_cast<std::uint16_t>(++calls == 1U ? 1U : 2U);
        });
        ASSERT_TRUE(adc.write(0x30U, adc_word, 0U, {}));
        // ROVSE 2x, shift 1: (1 + 2) >> 1 rounds to 2.
        ASSERT_TRUE(adc.write(0x10U, adc_word, 1U | (1U << 5U), {}));
        ASSERT_TRUE(adc.write(0x08U, adc_word, 1U | (1U << 2U), {}));
        ASSERT_TRUE(loop.runDueEvents(20U).events_executed == 1U);
        EXPECT_EQ(adcRead(adc, 0x40U), 2U) << "oversampling rounds to nearest";
    }
}

} // namespace
