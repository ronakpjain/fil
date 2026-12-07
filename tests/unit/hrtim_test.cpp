#include "fil/stm32g4/hrtim.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace {

using fil::stm32g4::HrtimEventRecord;
using fil::stm32g4::HrtimPeripheral;

constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

std::uint32_t readWord(HrtimPeripheral& hrtim, const std::uint32_t offset) {
    const auto result = hrtim.read(
        offset, fil::mem::AccessSize::word, {}
    );
    EXPECT_TRUE(result.hasValue()) << "reads HRTIM word 0x" << std::hex << offset;
    return result ? static_cast<std::uint32_t>(result.value()) : 0U;
}

void writeWord(
    HrtimPeripheral& hrtim,
    const std::uint32_t offset,
    const std::uint32_t value
) {
    EXPECT_TRUE(hrtim.write(
        offset, fil::mem::AccessSize::word, value, write_context
    ).hasValue()) << "writes HRTIM word 0x" << std::hex << offset;
}

std::uint32_t unitOffset(const std::uint32_t unit, const std::uint32_t relative) {
    return HrtimPeripheral::unitBase(unit) + relative;
}

constexpr std::uint32_t mcr = HrtimPeripheral::masterBase + 0x000U;
constexpr std::uint32_t misr = HrtimPeripheral::masterBase + 0x004U;
constexpr std::uint32_t mper = HrtimPeripheral::masterBase + 0x014U;
constexpr std::uint32_t mrep = HrtimPeripheral::masterBase + 0x018U;
constexpr std::uint32_t mc1r = HrtimPeripheral::masterBase + 0x01CU;
constexpr std::uint32_t timCr = 0x00U;
constexpr std::uint32_t timIsr = 0x04U;
constexpr std::uint32_t timIcr = 0x08U;
constexpr std::uint32_t timDier = 0x0CU;
constexpr std::uint32_t per = 0x14U;
constexpr std::uint32_t rep = 0x18U;
constexpr std::uint32_t cmp1 = 0x1CU;
constexpr std::uint32_t cmp1c = 0x20U;
constexpr std::uint32_t cmp2 = 0x24U;
constexpr std::uint32_t cmp3 = 0x28U;
constexpr std::uint32_t cpt1 = 0x30U;
constexpr std::uint32_t dt = 0x38U;
constexpr std::uint32_t set1 = 0x3CU;
constexpr std::uint32_t rst1 = 0x40U;
constexpr std::uint32_t set2 = 0x44U;
constexpr std::uint32_t rst2 = 0x48U;
constexpr std::uint32_t cpt1cr = 0x5CU;
constexpr std::uint32_t out = 0x64U;
constexpr std::uint32_t flt = 0x68U;
constexpr std::uint32_t commonIsr = HrtimPeripheral::commonBase + 0x08U;
constexpr std::uint32_t commonIcr = HrtimPeripheral::commonBase + 0x0CU;
constexpr std::uint32_t commonOenr = HrtimPeripheral::commonBase + 0x14U;
constexpr std::uint32_t commonBmcr = HrtimPeripheral::commonBase + 0x20U;
constexpr std::uint32_t commonBmtrgr = HrtimPeripheral::commonBase + 0x24U;
constexpr std::uint32_t commonAdc1 = HrtimPeripheral::commonBase + 0x3CU;
constexpr std::uint32_t commonAdc3 = HrtimPeripheral::commonBase + 0x44U;
constexpr std::uint32_t commonDllcr = HrtimPeripheral::commonBase + 0x4CU;
constexpr std::uint32_t commonFltinr1 = HrtimPeripheral::commonBase + 0x50U;
constexpr std::uint32_t commonFltinr2 = HrtimPeripheral::commonBase + 0x54U;
constexpr std::uint32_t commonAdcer = HrtimPeripheral::commonBase + 0x78U;
constexpr std::uint32_t commonAdcps1 = HrtimPeripheral::commonBase + 0x80U;

constexpr std::uint32_t mcrMcen = 1U << 16U;
constexpr std::uint32_t mcrUnitEnable = 1U << 17U;
constexpr std::uint32_t mcrMrepu = 1U << 29U;
constexpr std::uint32_t crCkPsc1Mhz = 5U;
constexpr std::uint32_t crCont = 1U << 3U;
constexpr std::uint32_t crRepu = 1U << 17U;
constexpr std::uint32_t crRstu = 1U << 18U;
constexpr std::uint32_t crMstu = 1U << 24U;
constexpr std::uint32_t crPren = 1U << 27U;
constexpr std::uint32_t compareFlag = 1U << 0U;
constexpr std::uint32_t repetitionFlag = 1U << 4U;
constexpr std::uint32_t updateFlag = 1U << 6U;
constexpr std::uint32_t setCmp1 = 1U << 3U;
constexpr std::uint32_t setCmp2 = 1U << 4U;
constexpr std::uint32_t setMasterCmp1 = 1U << 8U;
constexpr std::uint32_t outDten = 1U << 8U;
constexpr std::uint32_t outIdlem1 = 1U << 2U;
constexpr std::uint32_t outIdles1 = 1U << 3U;

std::vector<HrtimEventRecord> eventsOfKind(
    const HrtimPeripheral& hrtim,
    const HrtimEventRecord::Kind kind
) {
    std::vector<HrtimEventRecord> result;
    for (const auto& event : hrtim.eventHistory()) {
        if (event.kind == kind) result.push_back(event);
    }
    return result;
}

HrtimPeripheral makeHrtim(
    fil::sim::EventLoop& loop,
    const std::uint64_t clock_hz = 1'000'000U
) {
    return HrtimPeripheral("HRTIM1", clock_hz, &loop);
}

std::uint32_t unitControl(const std::uint32_t extra = 0U) {
    return crCkPsc1Mhz | extra;
}

TEST(HrtimTest, CountsAndFiresCompareAndPeriodForEveryUnit) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    for (std::uint32_t unit = 0U; unit < HrtimPeripheral::unitCount; ++unit) {
        writeWord(hrtim, unitOffset(unit, per), 10U);
        writeWord(hrtim, unitOffset(unit, cmp1), 4U);
        writeWord(hrtim, unitOffset(unit, timCr), unitControl(crCont | crRstu));
    }
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable * 0x3FU);

    ASSERT_EQ(loop.runDueEvents(4'000U).events_executed, 1U);
    for (std::uint32_t unit = 0U; unit < HrtimPeripheral::unitCount; ++unit) {
        EXPECT_EQ(hrtim.counterValue(unit), 4U) << "unit " << unit;
        EXPECT_NE(readWord(hrtim, unitOffset(unit, timIsr)) & compareFlag, 0U)
            << "unit " << unit;
    }

    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    for (std::uint32_t unit = 0U; unit < HrtimPeripheral::unitCount; ++unit) {
        EXPECT_EQ(hrtim.counterValue(unit), 10U) << "unit " << unit;
        EXPECT_NE(readWord(hrtim, unitOffset(unit, timIsr)) & updateFlag, 0U)
            << "unit " << unit;
    }
    EXPECT_EQ(eventsOfKind(hrtim, HrtimEventRecord::Kind::compare).size(),
              HrtimPeripheral::unitCount);
    EXPECT_EQ(eventsOfKind(hrtim, HrtimEventRecord::Kind::period).size(),
              HrtimPeripheral::unitCount);
}

TEST(HrtimTest, CounterClockIs32TimesHrtimClockAndUnitsIgnoreMasterPrescaler) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop, 1'000'000U);
    writeWord(hrtim, unitOffset(0U, per), 1000U);
    writeWord(hrtim, unitOffset(0U, cmp1), 32U);
    writeWord(hrtim, unitOffset(0U, timCr), crCont); // CKPSC=000 -> 32 MHz
    // Master prescaler 001 = /2; it must not divide the unit clock.
    writeWord(hrtim, mcr, 1U | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(999U).events_executed, 0U);
    EXPECT_EQ(hrtim.counterValue(0U), 31U);
    ASSERT_EQ(loop.runDueEvents(1'000U).events_executed, 1U);
    EXPECT_EQ(hrtim.counterValue(0U), 32U);
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & compareFlag, 0U);

    fil::sim::EventLoop master_loop;
    auto master = makeHrtim(master_loop, 1'000'000U);
    writeWord(master, mper, 1000U);
    writeWord(master, mcr, mcrMcen); // CKPSC=0 -> 32 MHz
    ASSERT_EQ(master_loop.runDueEvents(1'000U).events_executed, 0U);
    EXPECT_EQ(master.masterCounter(), 32U);
}

TEST(HrtimTest, ProcessesMasterEventsBeforeUnitEventsAtTheSameTimestamp) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, mper, 10U);
    writeWord(hrtim, mc1r, 5U);
    writeWord(hrtim, unitOffset(0U, per), 10U);
    writeWord(hrtim, unitOffset(0U, cmp1), 5U);
    writeWord(hrtim, unitOffset(0U, set1), setMasterCmp1);
    writeWord(hrtim, unitOffset(0U, rst1), setCmp1);
    writeWord(hrtim, commonOenr, 1U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrMcen | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(5'000U).events_executed, 1U);
    EXPECT_FALSE(hrtim.outputActive(0U, 0U))
        << "the later unit reset wins in master-then-unit order";

    const auto& history = hrtim.eventHistory();
    const auto master = std::find_if(history.begin(), history.end(), [](const auto& event) {
        return event.kind == HrtimEventRecord::Kind::master_compare;
    });
    const auto unit = std::find_if(history.begin(), history.end(), [](const auto& event) {
        return event.kind == HrtimEventRecord::Kind::compare;
    });
    ASSERT_NE(master, history.end());
    ASSERT_NE(unit, history.end());
    EXPECT_LT(master, unit) << "master compare is dispatched first";
    EXPECT_EQ(master->time_ns, 5'000U);
    EXPECT_EQ(unit->time_ns, 5'000U);
}

TEST(HrtimTest, EmitsAdcTriggersAtCompareAndPeriodEvents) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    std::vector<std::pair<std::uint32_t, fil::sim::SimTimeNs>> triggers;
    hrtim.setAdcTriggerCallback([&](const std::uint32_t adc, const fil::sim::SimTimeNs time) {
        triggers.emplace_back(adc, time);
    });

    writeWord(hrtim, unitOffset(1U, per), 7U);
    writeWord(hrtim, unitOffset(1U, cmp3), 3U);
    // ADC1/ADC3 select timer B compare 3 and period.
    writeWord(hrtim, commonAdc1, (1U << 16U) | (1U << 18U));
    writeWord(hrtim, commonAdc3, (1U << 16U) | (1U << 18U));
    writeWord(hrtim, unitOffset(1U, timCr), unitControl(crCont));
    writeWord(hrtim, mcr, crCkPsc1Mhz | (mcrUnitEnable << 1U));

    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 1U);
    ASSERT_EQ(triggers.size(), 2U);
    EXPECT_EQ(triggers[0].first, 1U);
    EXPECT_EQ(triggers[1].first, 3U);
    EXPECT_EQ(triggers[0].second, 3'000U);
    EXPECT_EQ(triggers[1].second, 3'000U);

    ASSERT_EQ(loop.runDueEvents(7'000U).events_executed, 1U);
    ASSERT_EQ(triggers.size(), 4U);
    EXPECT_EQ(triggers[2].first, 1U);
    EXPECT_EQ(triggers[3].first, 3U);
    EXPECT_EQ(triggers[2].second, 7'000U);
    EXPECT_EQ(triggers[3].second, 7'000U);
}

TEST(HrtimTest, ExtendedAdcTriggersAndPostScalers) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    std::vector<std::pair<std::uint32_t, fil::sim::SimTimeNs>> triggers;
    hrtim.setAdcTriggerCallback([&](const std::uint32_t adc, const fil::sim::SimTimeNs time) {
        triggers.emplace_back(adc, time);
    });

    writeWord(hrtim, unitOffset(0U, per), 10U);
    writeWord(hrtim, unitOffset(0U, cmp1), 100U);
    writeWord(hrtim, unitOffset(0U, cmp2), 2U);
    writeWord(hrtim, unitOffset(0U, cmp3), 3U);
    writeWord(hrtim, unitOffset(0U, 0x2CU), 100U);
    // ADC5: timer A CMP3 (10); ADC6: timer A CMP2 (10).
    writeWord(hrtim, commonAdcer, 10U | (10U << 5U));
    // ADC5 post-scaler = 1 -> divide by 2.
    writeWord(hrtim, commonAdcps1, 1U << 24U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(2'000U).events_executed, 1U);
    ASSERT_EQ(triggers.size(), 1U);
    EXPECT_EQ(triggers[0].first, 6U);
    EXPECT_EQ(triggers[0].second, 2'000U);

    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 1U);
    EXPECT_EQ(triggers.size(), 1U) << "ADC5 post-scaler suppresses the first event";

    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U)
        << "period event has no extended ADC source selected";
    ASSERT_EQ(loop.runDueEvents(13'000U).events_executed, 1U);
    ASSERT_EQ(triggers.size(), 2U);
    EXPECT_EQ(triggers[1].first, 6U);

    ASSERT_EQ(loop.runDueEvents(14'000U).events_executed, 1U);
    ASSERT_EQ(triggers.size(), 3U);
    EXPECT_EQ(triggers[2].first, 5U);
    EXPECT_EQ(triggers[2].second, 14'000U);
}

TEST(HrtimTest, SetResetCrossbarAndAsymmetricDeadTimeShapeOutputs) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 20U);
    writeWord(hrtim, unitOffset(0U, cmp1), 5U);
    writeWord(hrtim, unitOffset(0U, cmp2), 15U);
    // DTPRSC=011 -> tDTG=1us; DTR=3, DTF=2.
    writeWord(hrtim, unitOffset(0U, dt), 3U | (3U << 10U) | (2U << 16U));
    writeWord(hrtim, unitOffset(0U, out), outDten);
    writeWord(hrtim, unitOffset(0U, set1), setCmp1);
    writeWord(hrtim, unitOffset(0U, rst1), setCmp2);
    writeWord(hrtim, unitOffset(0U, set2), setCmp1);
    writeWord(hrtim, unitOffset(0U, rst2), setCmp2);
    writeWord(hrtim, commonOenr, 0x3U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(6'000U).events_executed, 1U);
    EXPECT_FALSE(hrtim.outputActive(0U, 0U));
    EXPECT_FALSE(hrtim.outputActive(0U, 1U));

    ASSERT_EQ(loop.runDueEvents(7'999U).events_executed, 0U);
    EXPECT_FALSE(hrtim.outputActive(0U, 0U)) << "output 1 waits DTR";
    ASSERT_EQ(loop.runDueEvents(8'000U).events_executed, 1U);
    EXPECT_TRUE(hrtim.outputActive(0U, 0U));
    EXPECT_TRUE(hrtim.pinLevel(0U, 0U));
    EXPECT_FALSE(hrtim.outputActive(0U, 1U))
        << "SETx2R/RSTx2R are ignored when DTEN=1";

    ASSERT_EQ(loop.runDueEvents(15'000U).events_executed, 1U);
    EXPECT_FALSE(hrtim.outputActive(0U, 0U)) << "main reset is immediate";
    EXPECT_FALSE(hrtim.outputActive(0U, 1U));
    ASSERT_EQ(loop.runDueEvents(16'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(17'000U).events_executed, 1U);
    EXPECT_TRUE(hrtim.outputActive(0U, 1U)) << "complementary waits DTF";
}

TEST(HrtimTest, NegativeDeadTimeProducesOverlap) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, cmp1), 10U);
    writeWord(hrtim, unitOffset(0U, cmp2), 50U);
    // DTR=2 tDTG negative, DTF=2 tDTG negative, DTPRSC=000.
    writeWord(hrtim, unitOffset(0U, dt),
              (1U << 9U) | 2U | (1U << 25U) | (2U << 16U));
    writeWord(hrtim, unitOffset(0U, out), outDten);
    writeWord(hrtim, unitOffset(0U, set1), setCmp1);
    writeWord(hrtim, unitOffset(0U, rst1), setCmp2);
    writeWord(hrtim, commonOenr, 0x3U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_TRUE(hrtim.outputActive(0U, 0U)) << "negative DTR removes the turn-on delay";
}

TEST(HrtimTest, DllCalibrationCompletesAndSupportsPeriodicRecalibration) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    hrtim.setDllCalibrationDelay(1'000U);

    writeWord(hrtim, commonDllcr, 1U);
    EXPECT_TRUE(hrtim.dllCalibrating());
    EXPECT_FALSE(hrtim.dllReady());

    ASSERT_EQ(loop.runDueEvents(999U).events_executed, 0U);
    EXPECT_FALSE(hrtim.dllReady());
    ASSERT_EQ(loop.runDueEvents(1'000U).events_executed, 1U);
    EXPECT_FALSE(hrtim.dllCalibrating());
    EXPECT_TRUE(hrtim.dllReady());
    EXPECT_NE(readWord(hrtim, commonIsr) & (1U << 16U), 0U);
    EXPECT_EQ(eventsOfKind(hrtim, HrtimEventRecord::Kind::dll_ready).size(), 1U);

    writeWord(hrtim, commonIcr, 1U << 16U);
    EXPECT_FALSE(hrtim.dllReady());

    // CALRTE=11 -> 2048 tHRTIM = 2048 us at 1 MHz.
    writeWord(hrtim, commonDllcr, (1U << 1U) | (3U << 2U));
    ASSERT_EQ(loop.runDueEvents(2'048'999U).events_executed, 0U);
    EXPECT_FALSE(hrtim.dllCalibrating());
    ASSERT_EQ(loop.runDueEvents(2'049'000U).events_executed, 1U);
    EXPECT_TRUE(hrtim.dllCalibrating());
    EXPECT_FALSE(hrtim.dllReady());
    ASSERT_EQ(loop.runDueEvents(2'050'000U).events_executed, 1U);
    EXPECT_TRUE(hrtim.dllReady());
}

TEST(HrtimTest, ClockChangeRephasesActiveCountersWithoutLosingPosition) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop, 1'000'000U);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(0U));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 0U);
    EXPECT_EQ(hrtim.counterValue(0U), 3U);

    hrtim.setInputClockHz(2'000'000U);
    EXPECT_EQ(hrtim.counterValue(0U), 3U)
        << "the change rephases at the current counter position";
    ASSERT_EQ(loop.runDueEvents(4'000U).events_executed, 0U);
    EXPECT_EQ(hrtim.counterValue(0U), 5U);

    hrtim.setInputClockHz(0U);
    EXPECT_EQ(hrtim.counterValue(0U), 5U);
    ASSERT_EQ(loop.runDueEvents(20'000U).events_executed, 0U);
    EXPECT_EQ(hrtim.counterValue(0U), 5U) << "a gated clock freezes the counter";
    hrtim.setInputClockHz(1'000'000U);
    ASSERT_EQ(loop.runDueEvents(21'000U).events_executed, 0U);
    EXPECT_EQ(hrtim.counterValue(0U), 6U) << "the counter resumes from its held value";
}

TEST(HrtimTest, InterruptLevelTracksStatusAndEnableMasks) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    std::vector<std::pair<std::uint32_t, bool>> levels;
    hrtim.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });

    writeWord(hrtim, unitOffset(0U, per), 10U);
    writeWord(hrtim, unitOffset(0U, cmp1), 2U);
    writeWord(hrtim, unitOffset(0U, timDier), compareFlag);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(0U));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(2'000U).events_executed, 1U);
    ASSERT_FALSE(levels.empty());
    EXPECT_EQ(levels.back().first, HrtimPeripheral::firstUnitIrqLine);
    EXPECT_TRUE(levels.back().second);

    writeWord(hrtim, unitOffset(0U, timIcr), compareFlag);
    ASSERT_FALSE(levels.empty());
    EXPECT_EQ(levels.back().first, HrtimPeripheral::firstUnitIrqLine);
    EXPECT_FALSE(levels.back().second);
}

TEST(HrtimTest, CompareAndPeriodAtTheSameTickUseCompareFirstOrdering) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 5U);
    writeWord(hrtim, unitOffset(0U, cmp1), 5U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crRstu));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(5'000U).events_executed, 1U);
    const auto compare = eventsOfKind(hrtim, HrtimEventRecord::Kind::compare);
    const auto period = eventsOfKind(hrtim, HrtimEventRecord::Kind::period);
    ASSERT_EQ(compare.size(), 1U);
    ASSERT_EQ(period.size(), 1U);
    EXPECT_EQ(compare.front().time_ns, 5'000U);
    EXPECT_EQ(period.front().time_ns, 5'000U);
    const auto& history = hrtim.eventHistory();
    const auto compare_it = std::find_if(history.begin(), history.end(), [](const auto& event) {
        return event.kind == HrtimEventRecord::Kind::compare;
    });
    const auto period_it = std::find_if(history.begin(), history.end(), [](const auto& event) {
        return event.kind == HrtimEventRecord::Kind::period;
    });
    ASSERT_NE(compare_it, history.end());
    ASSERT_NE(period_it, history.end());
    EXPECT_LT(compare_it, period_it);
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & compareFlag, 0U);
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & updateFlag, 0U);
}

TEST(HrtimTest, ExternalEventDrivesCrossbarAndCapture) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, set1), 1U << 21U); // EXTVNT1 sets output 1
    writeWord(hrtim, unitOffset(0U, cpt1cr), 1U << 2U); // EXEV1 captures CPT1
    writeWord(hrtim, commonOenr, 1U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(0U));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 0U);
    hrtim.injectExternalEvent(1U, true);
    EXPECT_TRUE(hrtim.outputActive(0U, 0U));
    EXPECT_TRUE(hrtim.pinLevel(0U, 0U));
    EXPECT_EQ(readWord(hrtim, unitOffset(0U, cpt1)) & 0xffffU, 3U);
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & (1U << 7U), 0U);

    hrtim.injectExternalEvent(1U, true);
    EXPECT_EQ(eventsOfKind(hrtim, HrtimEventRecord::Kind::external_event).size(), 1U)
        << "a held level produces no second edge";
}

TEST(HrtimTest, UpdateFlagsRequireConfiguredUpdateSources) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 10U);
    writeWord(hrtim, unitOffset(0U, cmp1), 100U);
    writeWord(hrtim, unitOffset(0U, cmp2), 100U);
    writeWord(hrtim, unitOffset(0U, cmp3), 100U);
    writeWord(hrtim, unitOffset(0U, 0x2CU), 100U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_EQ(readWord(hrtim, unitOffset(0U, timIsr)) & updateFlag, 0U)
        << "no update source means no UPD flag";
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & repetitionFlag, 0U);

    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont | crRepu));
    writeWord(hrtim, unitOffset(0U, rep), 1U);
    writeWord(hrtim, unitOffset(0U, timIsr), 0U);
    ASSERT_EQ(loop.runDueEvents(21'000U).events_executed, 1U);
    EXPECT_EQ(readWord(hrtim, unitOffset(0U, timIsr)) & updateFlag, 0U)
        << "REP=1 defers the repetition update to the next roll-over";
    ASSERT_EQ(loop.runDueEvents(32'000U).events_executed, 1U);
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & updateFlag, 0U)
        << "the repetition event updates the timer";
}

TEST(HrtimTest, MasterUpdatePropagatesThroughMstuAndSoftwareUpdateDoesNotResetRep) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, mper, 10U);
    writeWord(hrtim, mrep, 1U);
    // Keep unused master compares above the period.
    writeWord(hrtim, HrtimPeripheral::masterBase + 0x01CU, 100U);
    writeWord(hrtim, HrtimPeripheral::masterBase + 0x024U, 100U);
    writeWord(hrtim, HrtimPeripheral::masterBase + 0x028U, 100U);
    writeWord(hrtim, HrtimPeripheral::masterBase + 0x02CU, 100U);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crMstu));
    writeWord(hrtim, mcr,
              crCkPsc1Mhz | mcrMcen | mcrMrepu | mcrUnitEnable | crCont);

    // The master repetition event fires on the second roll-over (21 us).
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_EQ(readWord(hrtim, misr) & updateFlag, 0U);
    ASSERT_EQ(loop.runDueEvents(21'000U).events_executed, 1U);
    EXPECT_NE(readWord(hrtim, misr) & updateFlag, 0U);
    EXPECT_NE(readWord(hrtim, unitOffset(0U, timIsr)) & updateFlag, 0U)
        << "MSTU propagates the master update";

    writeWord(hrtim, HrtimPeripheral::commonBase + 0x04U, 1U); // MSWU
    EXPECT_NE(readWord(hrtim, misr) & updateFlag, 0U);
}

TEST(HrtimTest, FaultPolarityFilterFault6AndLatching) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, flt), 1U);
    // FLT1E | FLT1P (active high)
    writeWord(hrtim, commonFltinr1, 1U | (1U << 1U));
    writeWord(hrtim, unitOffset(0U, out), 2U << 4U); // FAULT1 = inactive
    writeWord(hrtim, commonOenr, 1U);
    writeWord(hrtim, unitOffset(0U, set1), 1U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(0U));
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);

    ASSERT_TRUE(hrtim.outputActive(0U, 0U));
    hrtim.injectFault(1U, false);
    EXPECT_TRUE(hrtim.outputActive(0U, 0U)) << "active-high fault ignores a low level";
    hrtim.injectFault(1U, true);
    EXPECT_FALSE(hrtim.outputActive(0U, 0U));
    EXPECT_FALSE(hrtim.pinLevel(0U, 0U));
    EXPECT_NE(readWord(hrtim, commonIsr) & 1U, 0U);

    hrtim.injectFault(1U, false);
    EXPECT_FALSE(hrtim.outputActive(0U, 0U))
        << "fault force-idle is not undone by deasserting the input";
    writeWord(hrtim, commonOenr, 1U);
    EXPECT_TRUE(hrtim.outputActive(0U, 0U)) << "writing OENR re-enters RUN";

    // Fault 6 uses common ISR bit 6, not SYSFLT (bit 5).
    fil::sim::EventLoop fault6_loop;
    auto fault6 = makeHrtim(fault6_loop);
    writeWord(fault6, unitOffset(0U, flt), 1U << 5U);
    writeWord(fault6, commonFltinr2, 1U << 8U); // FLT6E, active low
    fault6.injectFault(6U, true);
    fault6.injectFault(6U, false);
    const auto status = readWord(fault6, commonIsr);
    EXPECT_NE(status & (1U << 6U), 0U);
    EXPECT_EQ(status & (1U << 5U), 0U) << "SYSFLT is not FLT6";

    // Filtered fault: FLT1F=0001 (fHRTIM, N=2).
    fil::sim::EventLoop filter_loop;
    auto filtered = makeHrtim(filter_loop);
    writeWord(filtered, unitOffset(0U, flt), 1U);
    writeWord(filtered, commonFltinr1, 1U | (1U << 1U) | (1U << 3U));
    writeWord(filtered, unitOffset(0U, out), 2U << 4U);
    writeWord(filtered, commonOenr, 1U);
    writeWord(filtered, unitOffset(0U, set1), 1U);
    writeWord(filtered, unitOffset(0U, timCr), unitControl(0U));
    writeWord(filtered, mcr, crCkPsc1Mhz | mcrUnitEnable);
    filtered.injectFault(1U, true);
    filtered.injectFault(1U, false);
    ASSERT_EQ(filter_loop.runDueEvents(100U).events_executed, 0U);
    EXPECT_EQ(readWord(filtered, commonIsr) & 1U, 0U)
        << "a pulse shorter than the filter is discarded";
    filtered.injectFault(1U, true);
    ASSERT_EQ(filter_loop.runDueEvents(2'099U).events_executed, 0U);
    ASSERT_EQ(filter_loop.runDueEvents(2'100U).events_executed, 1U);
    EXPECT_NE(readWord(filtered, commonIsr) & 1U, 0U);
}

TEST(HrtimTest, BurstModeUsesIdlemIdlesAndDoesNotLatchCompareShadows) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, timCr), unitControl(crCont | crPren));
    writeWord(hrtim, unitOffset(0U, cmp1), 10U);
    EXPECT_EQ(hrtim.activeCompare(0U, 0U), 0U);
    EXPECT_EQ(hrtim.preloadCompare(0U, 0U), 10U);

    writeWord(hrtim, HrtimPeripheral::commonBase + 0x04U, 1U << 1U); // TASWU
    EXPECT_EQ(hrtim.activeCompare(0U, 0U), 10U);

    writeWord(hrtim, unitOffset(0U, cmp1), 20U);
    EXPECT_EQ(hrtim.activeCompare(0U, 0U), 10U);
    EXPECT_EQ(hrtim.preloadCompare(0U, 0U), 20U);

    writeWord(hrtim, unitOffset(0U, out), outIdlem1 | outIdles1);
    writeWord(hrtim, unitOffset(0U, set1), 1U);
    writeWord(hrtim, commonOenr, 1U);
    writeWord(hrtim, mcr, crCkPsc1Mhz | mcrUnitEnable);
    EXPECT_TRUE(hrtim.pinLevel(0U, 0U));

    writeWord(hrtim, commonBmcr, 1U); // BME arms the controller
    EXPECT_FALSE(hrtim.burstActive());
    writeWord(hrtim, commonBmtrgr, 1U); // software trigger
    EXPECT_TRUE(hrtim.burstActive());
    EXPECT_FALSE(hrtim.outputActive(0U, 0U)) << "IDLEM1 enters IDLE";
    EXPECT_TRUE(hrtim.pinLevel(0U, 0U)) << "IDLES1 selects the active idle level";

    writeWord(hrtim, commonBmcr, 0U);
    EXPECT_FALSE(hrtim.burstActive());
    EXPECT_TRUE(hrtim.outputActive(0U, 0U)) << "RUN state resumes";
    EXPECT_EQ(hrtim.activeCompare(0U, 0U), 10U)
        << "leaving burst mode does not reload the preload shadow";
}

TEST(HrtimTest, UpdateEnableInputAndCmp1cCompoundRegister) {
    fil::sim::EventLoop loop;
    auto hrtim = makeHrtim(loop);
    writeWord(hrtim, unitOffset(0U, per), 100U);
    writeWord(hrtim, unitOffset(0U, timCr),
              unitControl(crPren | (3U << 28U)));
    writeWord(hrtim, unitOffset(0U, cmp1), 7U);
    writeWord(hrtim, unitOffset(0U, cmp1c), 7U | (2U << 16U));
    hrtim.injectUpdateEnableInput(1U);
    EXPECT_EQ(readWord(hrtim, unitOffset(0U, cmp1c)), 7U | (2U << 16U));
    EXPECT_EQ(hrtim.activeCompare(0U, 0U), 7U)
        << "UPDGAT=0011 updates on hrtim_upd_en1";
    EXPECT_EQ(readWord(hrtim, unitOffset(0U, rep)), 2U);
}

} // namespace
