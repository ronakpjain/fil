#include "fil/cortexm/system_control.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include "../fixture_support.hpp"

#include <cstdint>
#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};


// DMA/locality tests need an explicitly selected and enabled ADC kernel clock.
auto createAdcMcu(fil::sim::EventLoop& events, fil::sim::TraceRecorder& trace,
                  fil::cortexm::SystemControl& system) {
    auto mcu = fil::stm32g4::Stm32G4::create(events, trace, system, true);
    if (mcu) {
        EXPECT_TRUE(mcu.value()->router().write(0x2104cU, fil::mem::AccessSize::word,
                                               (1U << 13U) | (1U << 14U), {}));
        EXPECT_TRUE(mcu.value()->router().write(0x21088U, fil::mem::AccessSize::word,
                                               (2U << 28U) | (2U << 30U), {}));
    }
    return mcu;
}

struct AdcDmaRig : fil::test::SimulationRig {
    static constexpr auto word = fil::mem::AccessSize::word;
    static constexpr std::uint32_t ram = 0x20000000U;
    static constexpr fil::sim::EventOwner owner = 2U;

    fil::mem::MemoryBus memory;
    std::unique_ptr<fil::stm32g4::Stm32G4> mcu;
    fil::stm32g4::AdcPeripheral* adc{};
    std::vector<fil::sim::EventObservation> observations;

    void configure(std::uint32_t destination = ram, std::uint32_t count = 1U,
                   std::uint32_t extra_control = 0U) {
        trace.setEnabled(false);
        auto created = createAdcMcu(events, trace, system);
        ASSERT_TRUE(created);
        mcu = std::move(created).value();
        auto& peripherals = mcu->router();
        ASSERT_TRUE(memory.mapRam(ram, 0x1000U, "ram"));
        ASSERT_TRUE(memory.mapMmio(0x40000000U, 0x20000000U, peripherals, "peripherals"));
        mcu->attachMemory(memory);
        ASSERT_TRUE(peripherals.write(0x20800U, word, 5U, {})); // ADC1 request
        ASSERT_TRUE(peripherals.write(0x2000cU, word, count, {}));
        ASSERT_TRUE(peripherals.write(0x20010U, word, 0x50000040U, {})); // ADC1 DR
        ASSERT_TRUE(peripherals.write(0x20014U, word, destination, {}));
        ASSERT_TRUE(peripherals.write(0x20008U, word, 1U | (1U << 8U) | (1U << 10U) | extra_control, {}));
        mcu->setAdcDiagnosticsEnabled(false);
        adc = mcu->adc("ADC1");
        ASSERT_NE(adc, nullptr);
        adc->setConversionDelay(10U);
    }

    void start() {
        auto scope = events.useOwner(owner);
        ASSERT_TRUE(adc->write(0x0cU, word, (1U << 13U) | 1U, {}));
        ASSERT_TRUE(adc->write(0x08U, word, 1U | (1U << 2U), {}));
    }

    void observe() {
        static_cast<void>(events.exchangeObservationBarrier(
            [this](fil::sim::SimTimeNs, fil::sim::EventOwner, fil::sim::EventObservation observation) {
                observations.push_back(observation);
            }));
    }
};

/** @brief Enters/leaves an exception twice, expecting re-pend until @p clear runs. */
template <typename Clear>
void expectRependsUntilCleared(fil::cortexm::SystemControl& system,
                               const std::uint16_t exception, Clear&& clear) {
    ASSERT_EQ(system.nextPending(0U, 0U, 0U), exception);
    system.enter(exception);
    system.leave(exception);
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), exception);
    system.enter(exception);
    clear();
    system.leave(exception);
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
}

TEST(Stm32G4Test, TimerPwmDrivesSelectedGpioAlternateFunction) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto& router = mcu.value()->router();
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t gpioa = 0x08000000U;
    ASSERT_TRUE(router.write(0x2104cU, word, 1U, {})); // GPIOA clock
    ASSERT_TRUE(router.write(0x21058U, word, 1U, {})); // TIM2 clock
    ASSERT_TRUE(router.write(gpioa + 0x20U, word, 1U, {})); // PA0 AF1 = TIM2_CH1
    ASSERT_TRUE(router.write(gpioa, word, 2U, {})); // PA0 alternate-function mode
    ASSERT_TRUE(router.write(0x2cU, word, 3U, {})); // ARR
    ASSERT_TRUE(router.write(0x34U, word, 2U, {})); // CCR1
    ASSERT_TRUE(router.write(0x18U, word, 6U << 4U, {})); // PWM1
    ASSERT_TRUE(router.write(0x20U, word, 1U, {})); // CC1E
    ASSERT_TRUE(router.write(0x00U, word, 1U, {})); // CEN
    EXPECT_EQ(router.read(gpioa + 0x10U, word, {}).value() & 1U, 1U);
    static_cast<void>(rig.events.runDueEvents(125U));
    EXPECT_EQ(router.read(gpioa + 0x10U, word, {}).value() & 1U, 0U);
    static_cast<void>(rig.events.runDueEvents(250U));
    EXPECT_EQ(router.read(gpioa + 0x10U, word, {}).value() & 1U, 1U);

    ASSERT_TRUE(router.write(gpioa + 0x20U, word, 0U, {})); // Disconnect TIM2
    EXPECT_EQ(router.read(gpioa + 0x10U, word, {}).value() & 1U, 0U);
}

TEST(Stm32G4Test, UsartTxWaveformAppearsOnTheSelectedAlternateFunction) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto& router = mcu.value()->router();
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t gpioa = 0x08000000U;
    constexpr std::uint32_t usart1 = 0x13800U;
    const auto tx_high = [&] { return (router.read(gpioa + 0x10U, word, {}).value() & (1U << 9U)) != 0U; };
    ASSERT_TRUE(router.write(0x21060U, word, 1U << 14U, {})); // USART1 clock
    ASSERT_TRUE(router.write(usart1 + 0x0cU, word, 16U, {})); // 1 Mbaud at 16 MHz
    ASSERT_TRUE(router.write(usart1, word, 1U | (1U << 3U), {})); // UE, TE
    ASSERT_TRUE(router.write(gpioa + 0x24U, word, 7U << 4U, {})); // PA9 AF7
    ASSERT_TRUE(router.write(gpioa, word, 2U << 18U, {})); // PA9 alternate function
    EXPECT_TRUE(tx_high());
    ASSERT_TRUE(router.write(usart1 + 0x28U, word, 0x55U, {}));
    EXPECT_FALSE(tx_high()); // Start bit
    static_cast<void>(rig.events.runDueEvents(1000U));
    EXPECT_TRUE(tx_high()); // First data bit
    ASSERT_TRUE(router.write(gpioa + 0x24U, word, 0U, {}));
    EXPECT_FALSE(tx_high()); // AF0 releases the pin
}

TEST(Stm32G4Test, ApbClockDividerGateAndResetAffectOnlyWiredTimers) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto& router = mcu.value()->router();
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(router.write(0x21058U, word, 3U, {})); // TIM2EN, TIM3EN
    ASSERT_TRUE(router.write(0x0000U, word, 1U, {})); // TIM2 CEN
    ASSERT_TRUE(router.write(0x0400U, word, 1U, {})); // TIM3 CEN
    static_cast<void>(rig.events.runDueEvents(1'000U));
    EXPECT_EQ(router.read(0x0024U, word, {}).value(), 16U);
    EXPECT_EQ(router.read(0x0424U, word, {}).value(), 16U);

    ASSERT_TRUE(router.write(0x21008U, word, (5U << 8U) | 1U, {})); // HSI, APB1 / 4, timer ×2
    static_cast<void>(rig.events.runDueEvents(2'000U));
    EXPECT_EQ(router.read(0x0024U, word, {}).value(), 24U);
    EXPECT_EQ(router.read(0x0424U, word, {}).value(), 24U);

    ASSERT_TRUE(router.write(0x21058U, word, 2U, {})); // Stop TIM2 clock
    static_cast<void>(rig.events.runDueEvents(3'000U));
    EXPECT_EQ(router.read(0x0024U, word, {}).value(), 24U);
    EXPECT_EQ(router.read(0x0424U, word, {}).value(), 32U);
    ASSERT_TRUE(router.write(0x21038U, word, 1U, {})); // Reset TIM2 only
    EXPECT_EQ(router.read(0x0024U, word, {}).value(), 0U);
    EXPECT_EQ(router.read(0x0424U, word, {}).value(), 32U);
}

TEST(Stm32G4Test, QueuedTimerTriggerStartsArmedAdcAtTheUpdateTimestamp) {
    fil::test::SimulationRig rig;
    auto mcu = createAdcMcu(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto& router = mcu.value()->router();
    auto& adc = *mcu.value()->adc("ADC1");
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(router.write(0x21058U, word, 1U << 4U, {})); // TIM6 clock
    ASSERT_TRUE(router.write(0x1004U, word, 2U << 4U, {})); // MMS = update
    adc.setConversionDelay(100U);
    adc.setSampleHistoryEnabled(true);
    ASSERT_TRUE(adc.write(0x0cU, word, (13U << 5U) | (1U << 10U), {})); // TIM6_TRGO rising
    ASSERT_TRUE(adc.write(0x08U, word, 1U, {}));
    static_cast<void>(rig.events.runDueEvents(10'000U));
    ASSERT_TRUE(adc.write(0x08U, word, 1U | (1U << 2U), {})); // Arm ADSTART
    EXPECT_FALSE(rig.events.nextScheduledTime());
    ASSERT_TRUE(router.write(0x1014U, word, 1U, {})); // UG
    EXPECT_EQ(rig.events.nextScheduledTime(), 10'000U);
    EXPECT_TRUE(adc.samples().empty());
    static_cast<void>(rig.events.runDueEvents(10'099U));
    EXPECT_TRUE(adc.samples().empty());
    static_cast<void>(rig.events.runDueEvents(10'100U));
    ASSERT_EQ(adc.samples().size(), 1U);
    EXPECT_EQ(adc.samples().front().time_ns, 10'100U);
}

TEST(Stm32G4Test, TimerUpdateQueuesTimedDmaAndResumesAfterItsGateOpens) {
    fil::test::SimulationRig rig;
    fil::mem::MemoryBus memory;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t ram = 0x20000000U;
    auto& router = mcu.value()->router();
    ASSERT_TRUE(memory.mapRam(ram, 0x100U, "ram"));
    ASSERT_TRUE(memory.mapMmio(0x40000000U, 0x20000000U, router, "peripherals"));
    mcu.value()->attachMemory(memory);
    ASSERT_TRUE(router.write(0x21048U, word, 1U, {})); // DMA1 clock
    ASSERT_TRUE(router.write(0x20800U, word, 60U, {})); // TIM2_UP request
    ASSERT_TRUE(router.write(0x2000cU, word, 1U, {})); // CNDTR
    ASSERT_TRUE(router.write(0x20010U, word, 0x4000002cU, {})); // TIM2 ARR
    ASSERT_TRUE(router.write(0x20014U, word, ram, {})); // CMAR
    ASSERT_TRUE(router.write(0x20008U, word, (2U << 10U) | (2U << 8U) | 1U, {}));
    ASSERT_TRUE(router.write(0x2cU, word, 0x77U, {})); // ARR
    ASSERT_TRUE(router.write(0x0cU, word, 1U << 8U, {})); // DIER.UDE
    ASSERT_TRUE(router.write(0x14U, word, 1U, {})); // EGR.UG
    EXPECT_EQ(memory.read32(ram).value(), 0U);
    static_cast<void>(rig.events.runDueEvents(100U));
    EXPECT_EQ(rig.events.nextScheduledTime(), 250U);
    ASSERT_TRUE(router.write(0x21048U, word, 0U, {}));
    static_cast<void>(rig.events.runDueEvents(1000U));
    EXPECT_EQ(memory.read32(ram).value(), 0U);
    ASSERT_TRUE(router.write(0x21048U, word, 1U, {}));
    static_cast<void>(rig.events.runDueEvents(1250U));
    EXPECT_EQ(memory.read32(ram).value(), 0x77U);
    EXPECT_EQ(router.read(0x2000cU, word, {}).value(), 0U);
}

TEST(Stm32G4Test, FlashProgramsMappedBackingOnlyAfterTheBusyInterval) {
    fil::test::SimulationRig rig;
    fil::mem::MemoryBus memory;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t flash_base = 0x08000000U;
    ASSERT_TRUE(memory.mapFlash(flash_base, 4096U, "flash"));
    mcu.value()->attachMemory(memory);
    auto& flash = mcu.value()->flash();
    flash.setOperationDuration(100U);
    constexpr fil::mem::AccessContext guest{fil::mem::AccessType::data_write, 0x08000100U, true};
    ASSERT_TRUE(flash.write(0x08U, word, 0x45670123U, guest));
    ASSERT_TRUE(flash.write(0x08U, word, 0xcdef89abU, guest));
    ASSERT_TRUE(flash.write(0x14U, word, 1U, guest)); // PG
    ASSERT_TRUE(memory.write32(flash_base, 0x55667788U, guest));
    ASSERT_TRUE(memory.write32(flash_base + 4U, 0x11223344U, guest));
    EXPECT_TRUE(flash.busy());
    EXPECT_EQ(memory.read64(flash_base).value(), UINT64_MAX);
    static_cast<void>(rig.events.runDueEvents(100U));
    EXPECT_FALSE(flash.busy());
    EXPECT_EQ(memory.read64(flash_base).value(), 0x1122334455667788ULL);
}

TEST(Stm32G4Test, AdcCommonCkmodeClocksSeparateGroupsAndHonorsPartialCcrWrites) {
    fil::sim::EventLoop events;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::AdcPeripheral adc1("ADC1", &events, &trace);
    fil::stm32g4::AdcPeripheral adc2("ADC2", &events, &trace);
    fil::stm32g4::AdcPeripheral adc3("ADC3", &events, &trace);
    fil::stm32g4::AdcPeripheral adc4("ADC4", &events, &trace);
    fil::stm32g4::AdcPeripheral adc5("ADC5", &events, &trace);
    adc1.setSampleHistoryEnabled(true);
    adc2.setSampleHistoryEnabled(true);
    adc3.setSampleHistoryEnabled(true);
    adc4.setSampleHistoryEnabled(true);
    adc5.setSampleHistoryEnabled(true);
    fil::stm32g4::AdcCommonPeripheral adc12("ADC12_COMMON", {&adc1, &adc2}, &events, &trace);
    fil::stm32g4::AdcCommonPeripheral adc345("ADC345_COMMON", {&adc3, &adc4, &adc5}, &events, &trace);
    adc12.setSystemClockHz(170'000'000U);
    adc345.setSystemClockHz(170'000'000U);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto half = fil::mem::AccessSize::halfword;
    // A halfword write to CCR[31:16] exercises merge/write-mask behavior.
    ASSERT_TRUE(adc12.write(0x0aU, half, 3U, {})); // CKMODE=11: HCLK/4
    ASSERT_TRUE(adc345.write(0x0aU, half, 1U, {})); // CKMODE=01: HCLK
    ASSERT_TRUE(adc1.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(adc2.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(adc3.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(adc4.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(adc5.write(0x08U, word, 1U, {}));
    for (auto* adc : {&adc1, &adc2, &adc3, &adc4, &adc5}) {
        ASSERT_TRUE(adc->write(0x08U, word, 1U | (1U << 2U), {}));
    }
    EXPECT_EQ(events.nextScheduledTime(), 89U)
        << "ADC3/4 use 170 MHz HCLK (15 conversion cycles, rounded up)";
    ASSERT_EQ(events.runDueEvents(1000U).events_executed, 5U);
    const std::array<fil::stm32g4::AdcPeripheral*, 5> adcs{&adc1, &adc2, &adc3, &adc4, &adc5};
    const std::array<std::uint32_t, 5> sample_times{353U, 353U, 89U, 89U, 89U};
    for (std::size_t index = 0U; index < adcs.size(); ++index) {
        SCOPED_TRACE(index);
        EXPECT_EQ(adcs[index]->samples().size(), 1U);
        EXPECT_EQ(adcs[index]->samples().front().time_ns, sample_times[index])
            << (index < 2U ? "ADC1/2 use 42.5 MHz HCLK/4 without suppressing conversions" : "");
    }

    // A mid-conversion CCR change carries forward elapsed clock cycles rather
    // than leaving the already-armed event at its old timestamp.
    fil::sim::EventLoop switched_events;
    fil::stm32g4::AdcPeripheral switched_adc("ADC1", &switched_events, &trace);
    fil::stm32g4::AdcCommonPeripheral switched_common(
        "ADC12_COMMON", {&switched_adc}, &switched_events, &trace);
    switched_common.setSystemClockHz(170'000'000U);
    ASSERT_TRUE(switched_common.write(0x0aU, half, 3U, {}));
    ASSERT_TRUE(switched_adc.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(switched_adc.write(0x08U, word, 1U | (1U << 2U), {}));
    ASSERT_EQ(switched_events.advanceBy(100U).events_executed, 0U);
    switched_adc.setInputClockHz(170'000'000U); // RCC input changes may occur while active.
    EXPECT_EQ(switched_events.nextScheduledTime(), 164U);
    ASSERT_EQ(switched_events.runDueEvents(164U).events_executed, 1U);
    EXPECT_EQ(switched_events.now(), 164U);

    // Lazy conversions have a logical deadline despite having no queued event.
    fil::sim::EventLoop lazy_events;
    fil::stm32g4::AdcPeripheral lazy_adc("ADC1", &lazy_events, &trace);
    fil::stm32g4::AdcCommonPeripheral lazy_common(
        "ADC12_COMMON", {&lazy_adc}, &lazy_events, &trace);
    lazy_common.setSystemClockHz(170'000'000U);
    ASSERT_TRUE(lazy_common.write(0x0aU, half, 1U, {}));
    lazy_adc.setSampleHistoryEnabled(false);
    ASSERT_TRUE(lazy_adc.write(0x0cU, word, 1U << 13U, {}));
    ASSERT_TRUE(lazy_adc.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(lazy_adc.write(0x08U, word, 1U | (1U << 2U), {}));
    ASSERT_EQ(lazy_events.advanceBy(40U).events_executed, 0U);
    lazy_adc.setInputClockHz(85'000'000U); // Retain the lazy deadline on an input-clock change.
    lazy_adc.setSampleHistoryEnabled(true);
    EXPECT_EQ(lazy_events.nextScheduledTime(), 138U);
    ASSERT_EQ(lazy_events.runDueEvents(138U).events_executed, 1U);
    EXPECT_EQ(lazy_adc.samples().front().time_ns, 138U);

    // A decimation gap uses a specialized skipped-scan event. Clock changes
    // must retain its scan count rather than turn the landing into a sample.
    fil::sim::EventLoop gap_events;
    fil::stm32g4::AdcPeripheral gap_adc("ADC1", &gap_events, &trace);
    fil::stm32g4::AdcCommonPeripheral gap_common(
        "ADC12_COMMON", {&gap_adc}, &gap_events, &trace);
    gap_common.setSystemClockHz(170'000'000U);
    gap_adc.setSampleHistoryEnabled(true);
    gap_adc.setDecimation(2U);
    ASSERT_TRUE(gap_common.write(0x0aU, half, 1U, {}));
    ASSERT_TRUE(gap_adc.write(0x0cU, word, 1U << 13U, {}));
    ASSERT_TRUE(gap_adc.write(0x08U, word, 1U, {}));
    ASSERT_TRUE(gap_adc.write(0x08U, word, 1U | (1U << 2U), {}));
    ASSERT_EQ(gap_events.runDueEvents(89U).events_executed, 1U);
    ASSERT_TRUE(gap_events.advanceBy(11U).events_executed == 0U);
    gap_adc.setInputClockHz(85'000'000U);
    EXPECT_EQ(gap_events.nextScheduledTime(), 256U);
    ASSERT_EQ(gap_events.runDueEvents(256U).events_executed, 1U);
    EXPECT_EQ(gap_adc.samples().size(), 1U) << "the gap landing remains suppressed";
    ASSERT_EQ(gap_events.runDueEvents(433U).events_executed, 1U);
    ASSERT_EQ(gap_adc.samples().size(), 2U);
    EXPECT_EQ(gap_adc.samples().back().time_ns, 433U);
}

TEST(Stm32G4Test, AdcCommonClockTracksRccPllChanges) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system, true, 16'000'000U);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto half = fil::mem::AccessSize::halfword;
    // HSE=16 MHz, PLLM=3 (/4), PLLN=85 -> 340 MHz VCO, PLLR=00 (/2),
    // PLLREN=1 -> 170 MHz SYSCLK/HCLK (RM0440 §7.4.4; VCO must stay <=344 MHz).
    // 170 MHz needs Range-1 boost (R1MODE=0) per DS12288.
    ASSERT_TRUE(mcu.value()->router().write(0x7080U, word, 0U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x2100cU, word,
        3U | (3U << 4U) | (85U << 8U) | (1U << 24U) | (0U << 25U), {}));
    ASSERT_TRUE(mcu.value()->router().write(0x21000U, word,
        (1U << 16U) | (1U << 24U), {}));
    ASSERT_TRUE(mcu.value()->router().write(0x21008U, word, 3U, {}));
    ASSERT_EQ(mcu.value()->rcc().systemClockHz(), 170'000'000U);
    ASSERT_TRUE(mcu.value()->router().write(0x2104cU, word, 1U << 13U, {}));
    auto* adc = mcu.value()->adc("ADC1");
    ASSERT_NE(adc, nullptr);
    ASSERT_TRUE(mcu.value()->router().write(0x1000030aU, half, 3U, {}));
    ASSERT_TRUE(adc->write(0x08U, word, 1U, {}));
    ASSERT_TRUE(adc->write(0x08U, word, 1U | (1U << 2U), {}));
    ASSERT_EQ(rig.events.runDueEvents(400U).events_executed, 1U);
    ASSERT_EQ(adc->samples().size(), 1U);
    EXPECT_EQ(adc->samples().front().time_ns, 353U)
        << "RCC SYSCLK updates the ADC12 group, whose CKMODE=11 divides HCLK by four";
}

TEST(Stm32G4Test, Adc5RoutesItsDmaRequestAndDedicatedInterrupt) {
    fil::sim::EventLoop events;
    fil::sim::TraceRecorder trace;
    trace.setEnabled(false);
    fil::cortexm::SystemControl system;
    auto mcu = createAdcMcu(events, trace, system);
    ASSERT_TRUE(mcu);
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapRam(0x20000000U, 0x1000U, "ram"));
    ASSERT_TRUE(memory.mapMmio(0x40000000U, 0x20000000U,
                               mcu.value()->router(), "peripherals"));
    mcu.value()->attachMemory(memory);
    auto& router = mcu.value()->router();
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(router.write(0x20800U, word, 39U, {})); // DMAMUX request ADC5.
    ASSERT_TRUE(router.write(0x2000cU, word, 1U, {}));
    ASSERT_TRUE(router.write(0x20010U, word, 0x50000640U, {}));
    ASSERT_TRUE(router.write(0x20014U, word, 0x20000000U, {}));
    ASSERT_TRUE(router.write(0x20008U, word, 1U | (1U << 8U) | (1U << 10U), {}));
    ASSERT_TRUE(system.write(0xe104U, word, 1U << 30U, {})); // IRQ62 = ADC5.
    auto* adc5 = mcu.value()->adc("ADC5");
    ASSERT_NE(adc5, nullptr);
    adc5->setChannelValue(0U, 0x5a5U);
    ASSERT_TRUE(adc5->write(0x04U, word, 1U << 2U, {})); // EOC interrupt.
    ASSERT_TRUE(adc5->write(0x0cU, word, 1U, {})); // CFGR.DMAEN.
    ASSERT_TRUE(adc5->write(0x08U, word, 1U, {}));
    ASSERT_TRUE(adc5->write(0x08U, word, 1U | (1U << 2U), {}));
    ASSERT_EQ(events.runDueEvents(5000U).events_executed, 1U);
    const auto transferred = memory.read16(0x20000000U);
    ASSERT_TRUE(transferred);
    EXPECT_EQ(transferred.value(), 0x5a5U);
    const auto remaining = router.read(0x2000cU, word, {});
    ASSERT_TRUE(remaining);
    EXPECT_EQ(remaining.value(), 0U);
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 78U)
        << "ADC5 asserts external IRQ62 (exception number 78), not ADC3's IRQ47";
}

TEST(Stm32G4Test, CertifiesOnlyTrustedAdcEventsAndRechecksPendingHooks) {
    AdcDmaRig rig;
    ASSERT_NO_FATAL_FAILURE(rig.configure());
    rig.adc->setChannelValue(0U, 321U);
    rig.observe();
    ASSERT_NO_FATAL_FAILURE(rig.start());
    ASSERT_EQ(rig.events.runOwnedEvents(rig.owner, 10U).events_executed, 1U);
    ASSERT_EQ(rig.observations.size(), 1U);
    EXPECT_EQ(rig.observations.back(), fil::sim::EventObservation::owner_local);
    const auto dma_value = rig.memory.read16(rig.ram);
    ASSERT_TRUE(dma_value);
    EXPECT_EQ(dma_value.value(), 321U) << "certified ADC DMA writes into RAM without a global callback";

    rig.observations.clear();
    rig.adc->setChannelProvider([](std::uint32_t, fil::sim::SimTimeNs) { return std::uint16_t{123U}; });
    ASSERT_EQ(rig.events.runOwnedEvents(rig.owner, 20U).events_executed, 1U);
    ASSERT_EQ(rig.observations.size(), 1U);
    EXPECT_EQ(rig.observations.back(), fil::sim::EventObservation::global)
        << "a public provider replacement invalidates certification before dispatch";
}

class Stm32G4HookMutationTest : public testing::TestWithParam<std::uint32_t> {};

TEST_P(Stm32G4HookMutationTest, PublicAdcHookChangesForceGlobalDispatch) {
    const std::uint32_t mutation = GetParam();
    AdcDmaRig rig;
    ASSERT_NO_FATAL_FAILURE(rig.configure());
    rig.adc->setChannelValue(0U, 321U);
    ASSERT_NO_FATAL_FAILURE(rig.start());
    if (mutation == 0U) {
        rig.adc->setSampleCallback([](const fil::stm32g4::AdcSample&) {});
    } else if (mutation == 1U) {
        rig.adc->setInterruptCallback([]() {});
    } else {
        rig.adc->setInterruptLevelCallback([](std::uint32_t, bool) {});
    }
    rig.observe();
    ASSERT_EQ(rig.events.runOwnedEvents(rig.owner, 10U).events_executed, 1U);
    ASSERT_EQ(rig.observations.size(), 1U);
    EXPECT_EQ(rig.observations.front(), fil::sim::EventObservation::global)
        << "public ADC hook mutation " << mutation << " invalidates owner-local trust";
}

INSTANTIATE_TEST_SUITE_P(Stm32G4Test, Stm32G4HookMutationTest, testing::Values(0U, 1U, 2U),
    [](const testing::TestParamInfo<std::uint32_t>& info) {
        return "mutation_" + std::to_string(info.param);
    });

TEST(Stm32G4Test, ObservationBarrierRechecksAfterProviderReplacement) {
    AdcDmaRig rig;
    ASSERT_NO_FATAL_FAILURE(rig.configure());
    static_cast<void>(rig.events.exchangeObservationBarrier(
        [&](fil::sim::SimTimeNs, fil::sim::EventOwner,
            fil::sim::EventObservation observation) {
            rig.observations.push_back(observation);
            if (observation == fil::sim::EventObservation::owner_local) {
                rig.adc->setChannelProvider([](std::uint32_t, fil::sim::SimTimeNs) {
                    return std::uint16_t{123U};
                });
            }
        }));
    ASSERT_NO_FATAL_FAILURE(rig.start());
    ASSERT_EQ(rig.events.runOwnedEvents(rig.owner, 10U).events_executed, 1U);
    EXPECT_EQ(rig.observations, (std::vector<fil::sim::EventObservation>{
        fil::sim::EventObservation::owner_local, fil::sim::EventObservation::global
    })) << "provider replacement during observation adds a downgrade barrier before callback";
}

TEST(Stm32G4Test, ReplacingAttachedMemoryBusInvalidatesAdcDmaLocality) {
    fil::stm32g4::UnknownMmioDevice source_fake_peripherals("source-fake-peripherals", 0x40000000U);
    fil::mem::MemoryBus source_fake_bus;
    AdcDmaRig rig;
    ASSERT_NO_FATAL_FAILURE(rig.configure());
    rig.adc->setChannelValue(0U, 321U);
    ASSERT_NO_FATAL_FAILURE(rig.start());
    ASSERT_TRUE(source_fake_bus.mapRam(0x20000000U, 0x1000U, "source-fake-ram"));
    ASSERT_TRUE(source_fake_bus.mapMmio(0x40000000U, 0x20000000U,
                                        source_fake_peripherals, "source-fake-peripherals"));
    rig.mcu->attachMemory(source_fake_bus);
    rig.observe();
    ASSERT_EQ(rig.events.runOwnedEvents(rig.owner, 10U).events_executed, 1U);
    ASSERT_EQ(rig.observations.size(), 1U);
    EXPECT_EQ(rig.observations.front(), fil::sim::EventObservation::global)
        << "an equivalent source-fake mapping is not the trusted router MemoryBus";
}

TEST(Stm32G4Test, PartiallyConsumedAdcDmaRechecksNextDestinationRange) {
    AdcDmaRig rig;
    ASSERT_NO_FATAL_FAILURE(rig.configure(rig.ram + 0xffeU, 2U, 1U << 7U)); // Increment destination.
    rig.adc->setChannelValue(0U, 321U);
    rig.observe();
    ASSERT_NO_FATAL_FAILURE(rig.start());
    EXPECT_EQ(rig.events.runOwnedEvents(rig.owner, 10U).events_executed, 1U);
    ASSERT_EQ(rig.observations.size(), 1U);
    EXPECT_EQ(rig.observations.back(), fil::sim::EventObservation::owner_local);
    rig.observations.clear();
    EXPECT_EQ(rig.events.runOwnedEvents(rig.owner, 20U).events_executed, 1U);
    ASSERT_EQ(rig.observations.size(), 1U);
    EXPECT_EQ(rig.observations.back(), fil::sim::EventObservation::global)
        << "the effective next halfword is outside RAM, despite a RAM starting address";
}

TEST(Stm32G4Test, FdcanInterruptRependsUntilSourceCleared) {
    using Fdcan = fil::stm32g4::FdcanPeripheral;
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system, true);
    ASSERT_TRUE(mcu);
    auto* fdcan = mcu.value()->fdcan("FDCAN1");
    ASSERT_NE(fdcan, nullptr);
    ASSERT_TRUE(rig.system.write(0xe100U, fil::mem::AccessSize::word, 1U << 21U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::cccrOffset, fil::mem::AccessSize::word, 0U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::ieOffset, fil::mem::AccessSize::word,
                            Fdcan::interruptTransmissionComplete, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::ileOffset, fil::mem::AccessSize::word, 1U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::txbtieOffset, fil::mem::AccessSize::word, 1U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::txbarOffset, fil::mem::AccessSize::word, 1U, {}));
    ASSERT_EQ(rig.system.nextPending(0U, 0U, 0U), 37U);

    rig.system.enter(37U);
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
    rig.system.leave(37U); // ISR did not acknowledge the peripheral source.
    EXPECT_TRUE(rig.system.hasEnabledPending());
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 37U);

    rig.system.enter(37U);
    ASSERT_TRUE(fdcan->write(Fdcan::irOffset, fil::mem::AccessSize::word,
                            Fdcan::interruptTransmissionComplete, {}));
    rig.system.leave(37U);
    EXPECT_FALSE(rig.system.hasEnabledPending());
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
}

TEST(Stm32G4Test, TimerInterruptRependsUntilSourceCleared) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system, true);
    ASSERT_TRUE(mcu);
    auto& timer = mcu.value()->router(); // TIM2 is at peripheral offset zero.
    ASSERT_TRUE(rig.system.write(0xe100U, fil::mem::AccessSize::word, 1U << 28U, {}));
    ASSERT_TRUE(timer.write(0x0cU, fil::mem::AccessSize::word, 1U, {})); // DIER.UIE
    ASSERT_TRUE(timer.write(0x14U, fil::mem::AccessSize::word, 1U, {})); // EGR.UG
    expectRependsUntilCleared(rig.system, 44U, [&] {
        ASSERT_TRUE(timer.write(0x10U, fil::mem::AccessSize::word, 0U, {})); // Clear SR.UIF.
    });
}

TEST(Stm32G4Test, UsartInterruptStopsRependingAfterReceiveConsumed) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto* usart = mcu.value()->usart("USART1");
    ASSERT_NE(usart, nullptr);
    ASSERT_TRUE(rig.system.write(0xe104U, fil::mem::AccessSize::word, 1U << 5U, {}));
    ASSERT_TRUE(usart->write(0U, fil::mem::AccessSize::word, 1U | (1U << 5U), {}));
    usart->injectRx(0x42U);
    ASSERT_EQ(rig.system.nextPending(0U, 0U, 0U), 53U);
    expectRependsUntilCleared(rig.system, 53U, [&] {
        const auto received = usart->read(0x24U, fil::mem::AccessSize::word, {});
        ASSERT_TRUE(received);
        EXPECT_EQ(received.value(), 0x42U);
    });
}

TEST(Stm32G4Test, SharedTimerIrqRemainsAssertedUntilAllSourcesClear) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto& router = mcu.value()->router();
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(rig.system.write(0xe100U, word, 1U << 25U, {}));
    // TIM1 update and TIM16 share IRQ25. Both have UIE/UIF set.
    for (const std::uint32_t base : {0x12c00U, 0x14400U}) {
        ASSERT_TRUE(router.write(base + 0x0cU, word, 1U, {}));
        ASSERT_TRUE(router.write(base + 0x14U, word, 1U, {}));
    }
    ASSERT_EQ(rig.system.nextPending(0U, 0U, 0U), 41U);
    rig.system.enter(41U);
    ASSERT_TRUE(router.write(0x12c10U, word, 0U, {})); // Clear only TIM1.
    rig.system.leave(41U);
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 41U);
    rig.system.enter(41U);
    ASSERT_TRUE(router.write(0x1440cU, word, 0U, {})); // Disable TIM16 interrupt.
    rig.system.leave(41U);
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
    ASSERT_TRUE(router.write(0x1440cU, word, 1U, {})); // UIF still set: assert again.
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 41U);
    rig.system.enter(41U);
    mcu.value()->reset();
    rig.system.leave(41U);
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
}

TEST(Stm32G4Test, FdcanInterruptLineRoutingAndDisableUpdateNvicLevels) {
    using Fdcan = fil::stm32g4::FdcanPeripheral;
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    auto* fdcan = mcu.value()->fdcan("FDCAN1");
    ASSERT_NE(fdcan, nullptr);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(rig.system.write(0xe100U, word, (1U << 21U) | (1U << 22U), {}));
    ASSERT_TRUE(fdcan->write(Fdcan::cccrOffset, word, 0U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::ieOffset, word, Fdcan::interruptTransmissionComplete, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::ileOffset, word, 3U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::txbtieOffset, word, 1U, {}));
    ASSERT_TRUE(fdcan->write(Fdcan::txbarOffset, word, 1U, {}));
    ASSERT_EQ(rig.system.nextPending(0U, 0U, 0U), 37U);
    rig.system.enter(37U);
    ASSERT_TRUE(fdcan->write(Fdcan::ilsOffset, word, 1U << 2U, {}));
    rig.system.leave(37U);
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 38U);
    rig.system.enter(38U);
    ASSERT_TRUE(fdcan->write(Fdcan::ileOffset, word, 0U, {}));
    rig.system.leave(38U);
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
    ASSERT_TRUE(fdcan->write(Fdcan::ileOffset, word, 2U, {}));
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 38U);
    rig.system.enter(38U);
    fdcan->reset();
    rig.system.leave(38U);
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
}

TEST(Stm32G4Test, ResetDoesNotRelatchStaleSharedInterruptSources) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    for (const std::uint32_t base : {0x12c00U, 0x14400U}) {
        ASSERT_TRUE(mcu.value()->router().write(base + 0x0cU, word, 1U, {}));
        ASSERT_TRUE(mcu.value()->router().write(base + 0x14U, word, 1U, {}));
    }
    // Board::reset resets SystemControl before the peripherals.
    rig.system.reset(0x08000000U);
    mcu.value()->reset();
    ASSERT_TRUE(rig.system.write(0xe100U, word, 1U << 25U, {}));
    EXPECT_FALSE(rig.system.hasEnabledPending());
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
}

TEST(Stm32G4Test, DestructionDeassertsPeripheralInterruptLines) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    ASSERT_TRUE(rig.system.write(0xe100U, fil::mem::AccessSize::word, 1U << 28U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x0cU, fil::mem::AccessSize::word, 1U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x14U, fil::mem::AccessSize::word, 1U, {}));
    ASSERT_EQ(rig.system.nextPending(0U, 0U, 0U), 44U);
    rig.system.enter(44U);
    mcu.value().reset();
    rig.system.leave(44U);
    EXPECT_FALSE(rig.system.hasEnabledPending());
    EXPECT_FALSE(rig.system.nextPending(0U, 0U, 0U));
}

TEST(Stm32G4Test, RoutesIntegratedPeripherals) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system, true, 16'000'000U);
    EXPECT_TRUE(mcu.hasValue()) << "constructs integrated STM32G4 peripheral map";
    if (!mcu) return;

    EXPECT_TRUE(mcu.value()->adc("ADC1")->sampleHistoryEnabled())
        << "integrated ADC diagnostics default to enabled";
    mcu.value()->setAdcDiagnosticsEnabled(false);
    EXPECT_TRUE(!mcu.value()->adc("ADC1")->sampleHistoryEnabled() &&
                !mcu.value()->adc("ADC4")->sampleHistoryEnabled())
        << "integrated ADC diagnostics toggle applies to every ADC";

    auto rcc_write = mcu.value()->router().write(0x00021000U, fil::mem::AccessSize::word, 1U << 8U, {});
    auto rcc_read = mcu.value()->router().read(0x00021000U, fil::mem::AccessSize::word, {});
    EXPECT_TRUE(rcc_write && rcc_read && (rcc_read.value() & (1U << 10U)) != 0)
        << "routes RCC and asserts HSI ready";
    auto hse_enable = mcu.value()->router().write(
        0x00021000U, fil::mem::AccessSize::word, 1U << 16U, {}
    );
    auto hse_select = mcu.value()->router().write(
        0x00021008U, fil::mem::AccessSize::word, 2U, {}
    );
    EXPECT_TRUE(hse_enable && hse_select && mcu.value()->rcc().systemClockHz() == 16'000'000U)
        << "uses the configured HSE frequency";

    fil::config::BoardConfig board;
    board.gpio.push_back({"PB7", "output", false, true});
    fil::test::TemporaryDirectory directory{"fil-stm32g4-uart"};
    const auto uart_log = directory.root() / "uart.bin";
    board.usart.push_back({"USART1", uart_log, {0x42U}});
    board.spi.push_back({"SPI1", "echo"});
    EXPECT_TRUE(mcu.value()->configure(board).hasValue()) << "applies board device configuration";
    auto gpio_write = mcu.value()->router().write(0x08000418U, fil::mem::AccessSize::word, 1U << 7U, {});
    EXPECT_TRUE(gpio_write && mcu.value()->gpio("GPIOB")->output(7))
        << "routes GPIO BSRR side effect";
    auto uart_read = mcu.value()->router().read(0x00013824U, fil::mem::AccessSize::word, {});
    EXPECT_TRUE(uart_read && (uart_read.value() & 0xffU) == 0x42U)
        << "routes scripted USART RX byte";
    auto uart_write = mcu.value()->router().write(0x00013828U, fil::mem::AccessSize::word, 0x5aU, {});
    std::ifstream uart_input(uart_log, std::ios::binary);
    const std::int32_t logged_byte = uart_input.get();
    EXPECT_TRUE(uart_write && logged_byte == 0x5a) << "writes configured USART TX byte log";
    auto fdcan_read = mcu.value()->router().read(
        fil::stm32g4::FdcanPeripheral::baseAddresses[0] - 0x40000000U +
            fil::stm32g4::FdcanPeripheral::cccrOffset,
        fil::mem::AccessSize::word,
        {}
    );
    EXPECT_TRUE(fdcan_read && mcu.value()->fdcan("FDCAN1") != nullptr)
        << "routes and exposes FDCAN controllers";
    auto ram_write = mcu.value()->router().write(
        fil::stm32g4::FdcanMessageRam::baseAddress - 0x40000000U,
        fil::mem::AccessSize::word,
        0x12345678U,
        {}
    );
    auto ram_read = mcu.value()->router().read(
        fil::stm32g4::FdcanMessageRam::baseAddress - 0x40000000U,
        fil::mem::AccessSize::word,
        {}
    );
    EXPECT_TRUE(ram_write && ram_read && ram_read.value() == 0x12345678U)
        << "routes shared FDCAN message RAM";
}

TEST(Stm32G4Test, ExtiRoutesGpioEdgeToNvic) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    // Enable EXTI0 NVIC line and route EXTI0 to PB via SYSCFG EXTICR1.
    ASSERT_TRUE(rig.system.write(0xe100U, word, 1U << 6U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x00010008U, word, 0x1U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x00010400U, word, 1U << 0U, {})); // IMR1.IM0
    ASSERT_TRUE(mcu.value()->router().write(0x00010408U, word, 1U << 0U, {})); // RTSR1.RT0
    auto* gpiob = mcu.value()->gpio("GPIOB");
    ASSERT_NE(gpiob, nullptr);
    ASSERT_TRUE(gpiob->write(0x00U, word, 0U, {})); // PB0 digital input.
    gpiob->setInput(0, false);
    EXPECT_FALSE(rig.system.hasEnabledPending());
    gpiob->setInput(0, true); // Rising edge on PB0 -> EXTI0.
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 22U); // 16+6
    rig.system.enter(22U);
    // Clear PR1.PIF0 like dashboard EXTI0_IRQHandler does.
    ASSERT_TRUE(mcu.value()->router().write(0x00010414U, word, 1U << 0U, {}));
    rig.system.leave(22U);
    EXPECT_FALSE(rig.system.hasEnabledPending());
}

TEST(Stm32G4Test, ExtiIgnoresUnroutedPortAndFallingWithoutTrigger) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(rig.system.write(0xe100U, word, 1U << 6U, {}));
    // Default SYSCFG routes EXTI0 to PA; PB0 edge must not pend.
    ASSERT_TRUE(mcu.value()->router().write(0x00010400U, word, 1U << 0U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x00010408U, word, 1U << 0U, {}));
    auto* gpiob = mcu.value()->gpio("GPIOB");
    ASSERT_NE(gpiob, nullptr);
    ASSERT_TRUE(gpiob->write(0x00U, word, 0U, {})); // PB0 digital input.
    gpiob->setInput(0, false);
    gpiob->setInput(0, true);
    EXPECT_FALSE(rig.system.hasEnabledPending());
    // Route to PB but only rising armed; falling edge must not pend.
    ASSERT_TRUE(mcu.value()->router().write(0x00010008U, word, 0x1U, {}));
    gpiob->setInput(0, true);
    gpiob->setInput(0, false); // Falling with only RTSR set.
    EXPECT_FALSE(rig.system.hasEnabledPending());
    // Arm falling too; now falling pends.
    ASSERT_TRUE(mcu.value()->router().write(0x0001040cU, word, 1U << 0U, {}));
    gpiob->setInput(0, true);
    gpiob->setInput(0, false);
    EXPECT_TRUE(rig.system.hasEnabledPending());
}

TEST(Stm32G4Test, ExtiSharedLinesOrIntoSingleIrq) {
    fil::test::SimulationRig rig;
    auto mcu = fil::stm32g4::Stm32G4::create(rig.events, rig.trace, rig.system);
    ASSERT_TRUE(mcu);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(rig.system.write(0xe100U, word, 1U << 23U, {})); // EXTI9_5.
    // Route EXTI5 to PA (default), EXTI6 to PC via EXTICR2.
    ASSERT_TRUE(mcu.value()->router().write(0x0001000cU, word, 0x2U << 8U, {}));
    ASSERT_TRUE(mcu.value()->router().write(0x00010400U, word, (1U << 5U) | (1U << 6U), {}));
    ASSERT_TRUE(mcu.value()->router().write(0x00010408U, word, (1U << 5U) | (1U << 6U), {}));
    auto* gpioa = mcu.value()->gpio("GPIOA");
    auto* gpioc = mcu.value()->gpio("GPIOC");
    ASSERT_NE(gpioa, nullptr);
    ASSERT_NE(gpioc, nullptr);
    ASSERT_TRUE(gpioa->write(0x00U, word, 0U, {})); // PA5 digital input.
    ASSERT_TRUE(gpioc->write(0x00U, word, 0U, {})); // PC6 digital input.
    gpioa->setInput(5, false);
    gpioc->setInput(6, false);
    gpioa->setInput(5, true);
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 39U); // 16+23
    gpioc->setInput(6, true);
    rig.system.enter(39U);
    ASSERT_TRUE(mcu.value()->router().write(0x00010414U, word, 1U << 5U, {}));
    rig.system.leave(39U);
    // EXTI6 still pending, shared IRQ remains asserted.
    EXPECT_EQ(rig.system.nextPending(0U, 0U, 0U), 39U);
    rig.system.enter(39U);
    ASSERT_TRUE(mcu.value()->router().write(0x00010414U, word, 1U << 6U, {}));
    rig.system.leave(39U);
    EXPECT_FALSE(rig.system.hasEnabledPending());
}

class Stm32G4SyscfgLineTest : public testing::TestWithParam<std::uint32_t> {};

TEST_P(Stm32G4SyscfgLineTest, SyscfgRoutesEveryExtiLineAcrossPorts) {
    const std::uint32_t line = GetParam();
    fil::stm32g4::SyscfgPeripheral syscfg;
    fil::stm32g4::ExtiPeripheral exti;
    exti.setSyscfg(&syscfg);
    ASSERT_TRUE(exti.write(0x00U, fil::mem::AccessSize::word, 0xffffU, write_context));
    ASSERT_TRUE(exti.write(0x08U, fil::mem::AccessSize::word, 0xffffU, write_context));
    const std::uint32_t register_offset = 0x08U + (line / 4U) * 4U;
    const std::uint32_t shift = (line % 4U) * 4U;
    const std::uint32_t port = line % 7U;
    const std::uint32_t old_value = syscfg.peekRegister(register_offset);
    ASSERT_TRUE(syscfg.write(register_offset, fil::mem::AccessSize::word,
                             (old_value & ~(0xfU << shift)) | (port << shift), write_context));
    EXPECT_EQ(syscfg.portForLine(line), static_cast<std::int32_t>(port));
    exti.notifyGpioEdge(port, line, true);
    EXPECT_NE(exti.peekRegister(0x14U) & (1U << line), 0U) << "EXTI line=" << line;
    ASSERT_TRUE(exti.write(0x14U, fil::mem::AccessSize::word, 1U << line, write_context));
    EXPECT_EQ(exti.peekRegister(0x14U) & (1U << line), 0U);
}

INSTANTIATE_TEST_SUITE_P(Stm32G4Test, Stm32G4SyscfgLineTest, testing::Range(0U, 16U),
    [](const testing::TestParamInfo<std::uint32_t>& info) {
        return "line_" + std::to_string(info.param);
    });

class Stm32G4SyscfgReservedTest
    : public testing::TestWithParam<std::tuple<std::uint32_t, std::uint32_t>> {};

TEST_P(Stm32G4SyscfgReservedTest, SyscfgRejectsReservedSelectorsForEveryLine) {
    const auto [line, reserved] = GetParam();
    fil::stm32g4::SyscfgPeripheral syscfg;
    fil::stm32g4::ExtiPeripheral exti;
    exti.setSyscfg(&syscfg);
    ASSERT_TRUE(exti.write(0x00U, fil::mem::AccessSize::word, 0xffffU, write_context));
    ASSERT_TRUE(exti.write(0x08U, fil::mem::AccessSize::word, 0xffffU, write_context));
    const std::uint32_t register_offset = 0x08U + (line / 4U) * 4U;
    const std::uint32_t shift = (line % 4U) * 4U;
    const std::uint32_t old_value = syscfg.peekRegister(register_offset);
    ASSERT_TRUE(syscfg.write(register_offset, fil::mem::AccessSize::word,
                             (old_value & ~(0xfU << shift)) | (reserved << shift), write_context));
    EXPECT_EQ(syscfg.portForLine(line), -1);
    for (std::uint32_t port = 0; port < 7U; ++port) exti.notifyGpioEdge(port, line, true);
    EXPECT_EQ(exti.peekRegister(0x14U) & (1U << line), 0U)
        << "reserved EXTICR selector=" << reserved << " line=" << line;
}

INSTANTIATE_TEST_SUITE_P(Stm32G4Test, Stm32G4SyscfgReservedTest,
    testing::Combine(testing::Range(0U, 16U), testing::Range(7U, 16U)),
    [](const testing::TestParamInfo<std::tuple<std::uint32_t, std::uint32_t>>& info) {
        return "line_" + std::to_string(std::get<0>(info.param)) + "_reserved_"
            + std::to_string(std::get<1>(info.param));
    });

constexpr std::array<std::pair<std::uint32_t, std::uint32_t>, 9> exti_output_routes{{
    {0U, 0U}, {1U, 1U}, {2U, 2U}, {3U, 3U}, {4U, 4U},
    {5U, 5U}, {9U, 5U}, {10U, 6U}, {15U, 6U},
}};

class Stm32G4ExtiRouteTest
    : public testing::TestWithParam<std::pair<std::uint32_t, std::uint32_t>> {};

TEST_P(Stm32G4ExtiRouteTest, ExtiDedicatedAndSharedInterruptOutputsAssertAndClear) {
    const auto [pin, output] = GetParam();
    fil::stm32g4::ExtiPeripheral exti;
    std::vector<bool> transitions;
    exti.setInterruptLevelCallback([&](std::uint32_t line, bool level) {
        if (line == output) transitions.push_back(level);
    });
    transitions.clear();
    ASSERT_TRUE(exti.write(0x00U, fil::mem::AccessSize::word, 1U << pin, write_context));
    ASSERT_TRUE(exti.write(0x10U, fil::mem::AccessSize::word, 1U << pin, write_context));
    EXPECT_EQ(transitions, (std::vector<bool>{true})) << "pin=" << pin;
    ASSERT_TRUE(exti.write(0x14U, fil::mem::AccessSize::word, 1U << pin, write_context));
    EXPECT_EQ(transitions, (std::vector<bool>{true, false})) << "pin=" << pin;
}

INSTANTIATE_TEST_SUITE_P(Stm32G4Test, Stm32G4ExtiRouteTest, testing::ValuesIn(exti_output_routes),
    [](const testing::TestParamInfo<std::pair<std::uint32_t, std::uint32_t>>& info) {
        return "pin_" + std::to_string(info.param.first) + "_output_"
            + std::to_string(info.param.second);
    });

TEST(Stm32G4Test, IntegratedUsartAndSpiTransfersReachDmaThroughDmamux) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    trace.setEnabled(false);
    fil::cortexm::SystemControl system;
    auto created = fil::stm32g4::Stm32G4::create(loop, trace, system);
    ASSERT_TRUE(created);
    auto& mcu = *created.value();
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "serial-dma"));
    ASSERT_TRUE(bus.mapMmio(0x40000000U, 0x20000000U, mcu.router(), "peripherals"));
    mcu.attachMemory(bus);
    const auto reg = [&](std::uint32_t address, std::uint32_t value) {
        return mcu.router().write(address, fil::mem::AccessSize::word, value, write_context);
    };

    // USART1 TX DMA request 25 -> DMAMUX channel 0 -> DMA1 channel 1.
    ASSERT_TRUE(bus.write8(0x20000000U, 0x41U));
    ASSERT_TRUE(bus.write8(0x20000001U, 0x42U));
    ASSERT_TRUE(reg(0x20800U, 25U));
    ASSERT_TRUE(reg(0x2000cU, 2U));
    ASSERT_TRUE(reg(0x20010U, 0x40013828U));
    ASSERT_TRUE(reg(0x20014U, 0x20000000U));
    ASSERT_TRUE(reg(0x20008U, 1U | (1U << 4U) | (1U << 7U)));
    ASSERT_TRUE(reg(0x13808U, 1U << 7U)); // USART1 DMAT
    auto* uart = mcu.usart("USART1");
    ASSERT_NE(uart, nullptr);
    ASSERT_EQ(uart->txLog().size(), 2U);
    EXPECT_EQ(uart->txLog()[0].value, 0x41U);
    EXPECT_EQ(uart->txLog()[1].value, 0x42U);

    // SPI1 RX request 10 -> DMAMUX channel 1 -> DMA1 channel 2.
    auto* spi = mcu.spi("SPI1");
    ASSERT_NE(spi, nullptr);
    spi->setTransferCallback([](std::span<const std::uint8_t>, std::uint64_t) {
        return std::vector<std::uint8_t>{0xa5U};
    });
    ASSERT_TRUE(reg(0x20804U, 10U));
    ASSERT_TRUE(reg(0x20020U, 1U));
    ASSERT_TRUE(reg(0x20024U, 0x4001300cU));
    ASSERT_TRUE(reg(0x20028U, 0x20000010U));
    ASSERT_TRUE(reg(0x2001cU, 1U));
    ASSERT_TRUE(reg(0x13004U, 1U)); // SPI1 RXDMAEN
    ASSERT_TRUE(reg(0x1300cU, 0x55U)); // starts peripheral exchange
    auto received = bus.read8(0x20000010U);
    ASSERT_TRUE(received);
    EXPECT_EQ(received.value(), 0xa5U);
}

TEST(Stm32G4Test, ExtiSoftwareTriggerW1SAndSelectivePendingClear) {
    fil::stm32g4::ExtiPeripheral exti;
    std::vector<std::pair<std::uint32_t, bool>> levels;
    exti.setInterruptLevelCallback([&](std::uint32_t line, bool level) { levels.emplace_back(line, level); });
    ASSERT_TRUE(exti.write(0x00, fil::mem::AccessSize::word, (1U << 3U) | (1U << 10U), write_context)); // IMR1
    ASSERT_TRUE(exti.write(0x10, fil::mem::AccessSize::word, (1U << 3U) | (1U << 10U), write_context)); // SWIER1 W1S
    EXPECT_EQ(exti.peekRegister(0x14) & ((1U << 3U) | (1U << 10U)), (1U << 3U) | (1U << 10U));
    ASSERT_TRUE(exti.write(0x14, fil::mem::AccessSize::word, 1U << 3U, write_context)); // PR1 W1C only line 3
    EXPECT_EQ(exti.peekRegister(0x14) & ((1U << 3U) | (1U << 10U)), 1U << 10U);
    ASSERT_TRUE(exti.write(0x00, fil::mem::AccessSize::word, 0U, write_context));
    EXPECT_EQ(exti.peekRegister(0x14) & (1U << 10U), 1U << 10U); // masking leaves PR latched
}

} // namespace
