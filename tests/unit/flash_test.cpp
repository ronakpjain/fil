#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/stm32g4/peripheral.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

// Spec-backed checks for STM32G4 FLASH (category 3, 512-Kbyte devices).
// Source: RM0440 Rev 9 chapter 3 (§3.3.3/Table 9 wait states, §3.3.5-3.3.7
// unlock/erase/program, §3.4 option bytes, §3.7 registers). ACR reset value is
// 0x00040601; LATENCY is the 4-bit field 3:0.
// Conflicts are recorded in CONFLICTS.md.

namespace {

constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

constexpr std::uint32_t flash_keyr = 0x08;
constexpr std::uint32_t flash_sr = 0x10;
constexpr std::uint32_t flash_cr = 0x14;

std::vector<std::uint8_t> erasedPage(const std::uint32_t size) {
    return std::vector<std::uint8_t>(size, 0xffU);
}

/** @brief Wires a FLASH peripheral to a memory backing exactly like Stm32G4 does. */
void attachEraseToMemory(
    fil::stm32g4::FlashPeripheral& flash,
    fil::mem::MemoryBus& memory,
    const std::uint32_t flash_base = 0x08000000U,
    const std::uint32_t page_size = 4096U,
    const std::uint32_t bank_size = 512U * 1024U
) {
    flash.setEraseGeometry(flash_base, page_size, bank_size);
    flash.setPageEraseCallback(
        [&memory](const std::uint32_t page_base, const std::uint32_t page_size) {
            return memory.loadBytes(page_base, erasedPage(page_size));
        }
    );
}

// MODEL CONTRACT: the reversible-cycle snapshot must agree with the live
// FLASH timing model at every address/boundary. Architectural timing source is
// RM0440 §3.3.3/Table 9 and §3.3.4 ART; the snapshot API is simulator-only.
TEST(FlashTimingTest, ReversibleFetchSnapshotMatchesLiveTimingAtEveryBoundary) {
    fil::stm32g4::FlashPeripheral flash;
    for (const auto& [base, size] :
         {std::pair{0x08100000U, 8192U}, std::pair{0U, 8192U}, std::pair{0x08000000U, 0U},
          std::pair{0xffffe000U, 8192U}, std::pair{0xfffffff0U, 32U}}) {
        flash.setEraseGeometry(base, 4096U, size);
        for (std::uint32_t latency = 0U; latency < 16U; ++latency) {
            for (std::uint32_t art = 0U; art < 4U; ++art) {
                ASSERT_TRUE(flash.write(0U, fil::mem::AccessSize::word, latency | (art << 8U),
                                        write_context));
                fil::cpu::CortexM4::ReversibleCycleBudget budget;
                const auto wait = static_cast<std::uint16_t>(flash.waitStates());
                budget.fetch_timing = {
                    flash.flashBase(),
                    flash.flashBase() + flash.bankSize(),
                    0U,
                    flash.bankSize(),
                    wait,
                    static_cast<std::uint16_t>(
                        (flash.prefetchEnabled() || flash.instructionCacheEnabled()) ? 0U : wait)};
                for (const auto pc :
                     {0U, 8191U, 8192U, 0x080fffffU, 0x08100000U, 0x08101fffU, 0x08102000U,
                      0x20000000U, 0xffffffffU, base, base + size, size}) {
                    for (const bool sequential : {false, true}) {
                        EXPECT_EQ(budget.fetchStallCycles(pc, sequential),
                                  flash.fetchStallCycles(pc, sequential))
                            << "pc=" << pc << " latency=" << latency << " art=" << art;
                    }
                }
            }
        }
    }
}

void unlockFlash(fil::stm32g4::FlashPeripheral& flash) {
    ASSERT_TRUE(flash.write(flash_keyr, fil::mem::AccessSize::word, 0x45670123U, write_context)
            .hasValue());
    ASSERT_TRUE(flash.write(flash_keyr, fil::mem::AccessSize::word, 0xcdef89abU, write_context)
            .hasValue());
}

/** @brief Verifies mapped flash is erased-initialized, writable, and executable. */
// Spec: RM0440 chapter 2 memory map: flash is at 0x08000000 and is
// executable; erased flash reads 0xFFFFFFFF. Writable test backing and the
// region metadata are simulator policy.
TEST(FlashRegionTest, MappedFlashIsWritableAndExecutable) {
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 16U * 1024U, "flash", true).hasValue())
        << "maps writable flash";

    const auto erased = memory.read32(0x08000000U);
    EXPECT_TRUE(erased && erased.value() == 0xffffffffU)
        << "flash backing initializes to erased bytes";
    const auto region = memory.regions();
    const auto flash = std::find_if(region.begin(), region.end(), [](const auto& info) {
        return info.name == "flash";
    });
    ASSERT_TRUE(flash != region.end());
    EXPECT_TRUE(flash->writable && flash->executable)
        << "flash region is writable and executable";

    EXPECT_TRUE(memory.write32(0x08000000U, 0xdeadbeefU).hasValue())
        << "firmware programming writes flash words";
    const auto programmed = memory.read32(0x08000000U);
    EXPECT_TRUE(programmed && programmed.value() == 0xdeadbeefU)
        << "reads back programmed words";
    const auto fetched = memory.read16(
        0x08000000U,
        fil::mem::AccessContext{fil::mem::AccessType::instruction_fetch, 0x08000000U}
    );
    EXPECT_TRUE(fetched && fetched.value() == 0xbeefU)
        << "instruction fetches read programmed flash";
}

/** @brief Verifies the FLASH CR PER/PNB/BKER/STRT sequence erases one mapped page. */
// Spec: RM0440 §3.3.6 page erase: unlock KEYR, set PER, PNB[6:0] bits 9:3,
// STRT bit16, wait BSY; BKER must be 0 in single-bank mode. SR.EOP bit0.
// 4-Kbyte page geometry is an STM32G474 property.
TEST(FlashPeripheralTest, ErasesSelectedPageThroughMappedBacking) {
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 16U * 1024U, "flash", true).hasValue());

    fil::stm32g4::FlashPeripheral flash;
    attachEraseToMemory(flash, memory, 0x08000000U, 4096U, 16U * 1024U);

    ASSERT_TRUE(memory.write32(0x08000000U, 0x11111111U).hasValue());
    ASSERT_TRUE(memory.write32(0x08001000U, 0x22222222U).hasValue());
    ASSERT_TRUE(memory.write32(0x08002000U, 0x33333333U).hasValue());

    unlockFlash(flash);

    // Erase page 2 (PNB = 2): CR = PER | (2 << 3) | STRT | EOPIE.
    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    constexpr std::uint32_t eopie = 1U << 24U;
    EXPECT_TRUE(
        flash.write(flash_cr, fil::mem::AccessSize::word, per | (2U << 3U) | strt | eopie,
                    write_context)
            .hasValue())
        << "starts a page erase through FLASH_CR";

    const auto status = flash.read(flash_sr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status.hasValue());
    EXPECT_TRUE((status.value() & (1U << 0U)) != 0U)
        << "FLASH_SR reports EOP after the erase";
    EXPECT_TRUE((status.value() & (1U << 16U)) == 0U)
        << "FLASH_SR reports BSY clear so PHAL_FLASH_erase returns success";

    const auto erased = memory.read32(0x08002000U);
    EXPECT_TRUE(erased && erased.value() == 0xffffffffU) << "selected page is erased";
    const auto page0 = memory.read32(0x08000000U);
    EXPECT_TRUE(page0 && page0.value() == 0x11111111U) << "other pages retain program data";
    const auto page1 = memory.read32(0x08001000U);
    EXPECT_TRUE(page1 && page1.value() == 0x22222222U) << "page 1 retains program data";
}

/** @brief Verifies erased flash can be reprogrammed after an erase. */
// Spec: RM0440 §3.3.7: after page erase (all 0xFF) the page can be
// programmed again; programming only clears bits.
TEST(FlashPeripheralTest, ReprogramsErasedPages) {
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 8U * 1024U, "flash", true).hasValue());

    fil::stm32g4::FlashPeripheral flash;
    attachEraseToMemory(flash, memory, 0x08000000U, 4096U, 8U * 1024U);
    unlockFlash(flash);

    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    ASSERT_TRUE(memory.write32(0x08000000U, 0xcafebabeU).hasValue());
    EXPECT_TRUE(
        flash.write(flash_cr, fil::mem::AccessSize::word, per | strt, write_context).hasValue())
        << "erases page 0";
    const auto after_erase = memory.read32(0x08000000U);
    ASSERT_TRUE(after_erase && after_erase.value() == 0xffffffffU);

    EXPECT_TRUE(memory.write32(0x08000000U, 0xfeedfaceU).hasValue())
        << "reprograms the erased page";
    const auto reprogrammed = memory.read32(0x08000000U);
    EXPECT_TRUE(reprogrammed && reprogrammed.value() == 0xfeedfaceU)
        << "read back reprogrammed flash";
}

/** @brief Verifies the erase sequence is ignored while FLASH_CR stays locked. */
// Spec: RM0440 §3.3.5: CR writes are ignored until the exact
// KEY1=0x45670123 / KEY2=0xCDEF89AB sequence; LOCK bit31 reads 1.
TEST(FlashPeripheralTest, IgnoresEraseWhileLocked) {
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 8U * 1024U, "flash", true).hasValue());

    fil::stm32g4::FlashPeripheral flash;
    attachEraseToMemory(flash, memory, 0x08000000U, 4096U, 8U * 1024U);
    ASSERT_TRUE(memory.write32(0x08000000U, 0x12345678U).hasValue());

    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    EXPECT_TRUE(
        flash.write(flash_cr, fil::mem::AccessSize::word, per | strt, write_context).hasValue());
    const auto control = flash.read(flash_cr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(control.hasValue());
    EXPECT_TRUE((control.value() & (1U << 31U)) != 0U)
        << "locked CR rejects erase control writes";
    const auto preserved = memory.read32(0x08000000U);
    EXPECT_TRUE(preserved && preserved.value() == 0x12345678U)
        << "locked flash is not erased";
}

/** @brief Verifies the integrated STM32G4 wires flash erase to memory. */
// Spec: RM0440 memory map: FLASH registers at 0x40022000; §3.3.6 erase
// sequence. BSY/EOP are SR bits 16/0. MODEL CONTRACT: operationDuration and
// the shared event-loop deadline.
TEST(FlashIntegrationTest, RoutesEraseThroughStm32G4) {
    fil::sim::EventLoop events;
    fil::sim::TraceRecorder trace;
    fil::cortexm::SystemControl system;
    auto mcu = fil::stm32g4::Stm32G4::create(events, trace, system, true, 16'000'000U);
    ASSERT_TRUE(mcu.hasValue()) << "constructs the integrated STM32G4 peripheral map";

    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 512U * 1024U, "flash", true).hasValue())
        << "maps a full-size STM32G474 flash";
    mcu.value()->attachMemory(memory);

    EXPECT_TRUE(
        mcu.value()->router()
            .write(0x00022008U, fil::mem::AccessSize::word, 0x45670123U, write_context)
            .hasValue());
    EXPECT_TRUE(
        mcu.value()->router()
            .write(0x00022008U, fil::mem::AccessSize::word, 0xcdef89abU, write_context)
            .hasValue());

    ASSERT_TRUE(memory.write32(0x08000000U, 0x5a5a5a5aU).hasValue());
    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    EXPECT_TRUE(
        mcu.value()->router()
            .write(0x00022014U, fil::mem::AccessSize::word, per | strt | (1U << 24U), write_context)
            .hasValue())
        << "routes a page-erase start";
    const auto busy =
        mcu.value()->router().read(0x00022010U, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(busy && (busy.value() & (1U << 16U)) != 0U)
        << "integrated FLASH_SR reports BSY while the erase interval runs";
    ASSERT_EQ(events.runDueEvents(mcu.value()->flash().operationDuration()).events_executed, 1U)
        << "the erase completion deadline runs on the shared event loop";
    const auto status =
        mcu.value()->router().read(0x00022010U, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(status && (status.value() & (1U << 0U)) != 0U)
        << "integrated FLASH_SR reports EOP";
    const auto page = memory.read32(0x08000000U);
    EXPECT_TRUE(page && page.value() == 0xffffffffU)
        << "integrated erase clears the mapped flash page";
}

// RM0440 §3.7.1: LATENCY[2:0], PRFTEN/ICEN/DCEN, ICRST/DCRST.
// Spec: RM0440 §3.7.1 FLASH_ACR: LATENCY[3:0] bits 3:0 (0-15), PRFTEN bit8,
// ICEN bit9, DCEN bit10, ICRST bit11, DCRST bit12, RUN_PD bit13 (PDKEYR),
// SLEEP_PD bit14 (PDKEYR), DBG_SWEN bit18 (rw, reset 1). ICRST/DCRST only
// writable with the corresponding cache disabled. CONFLICT: the model masks
// LATENCY to 3 bits and treats DBG_SWEN as non-writable (see CONFLICTS.md).
TEST(FlashPeripheralTest, AcrMasksWritesAndClearsCacheResetPulses) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto byte = fil::mem::AccessSize::byte;
    EXPECT_EQ(flash.read(0, word, read_context).value(), 0x00040601U);
    ASSERT_TRUE(flash.write(0, word, 0xffffffffU, write_context));
    auto acr = flash.read(0, word, read_context);
    ASSERT_TRUE(acr);
    // RM0440 §3.7.1: LATENCY is 4 bits (values 0-15), PRFTEN/ICEN/DCEN are
    // bits 8-10; ICRST/DCRST are ignored while the caches are enabled and
    // SLEEP_PD/RUN_PD require the power-down key. DBG_SWEN (bit18) is rw and
    // remains at its reset value 1. 0xFFFFFFFF therefore stores 0x0004070F.
    // CONFLICT: model masks LATENCY to 3 bits (yields 0x00040707).
    EXPECT_EQ(acr.value(), 0x0004070fU);
    EXPECT_EQ(flash.waitStates(), 15U);
    EXPECT_TRUE(flash.prefetchEnabled());
    EXPECT_TRUE(flash.instructionCacheEnabled());
    ASSERT_TRUE(flash.write(0, byte, 3U, write_context)); // byte lane update retains cache enables.
    EXPECT_EQ(flash.read(0, word, read_context).value(), 0x00040703U);
    ASSERT_TRUE(flash.write(0, word, 0U, write_context));
    // DBG_SWEN is software-writable (rw), so a zero word clears it too.
    // CONFLICT: model treats bit18 as sticky (yields 0x00040000).
    EXPECT_EQ(flash.read(0, word, read_context).value(), 0U);
    EXPECT_GT(flash.acrGeneration(), 1U); // effective ACR changes invalidate timing generations
}

// RM0440 §3.5.5, §3.7.3–3.7.4: key sequences unlock CR and option lock.
// Spec: RM0440 §3.3.5 and §3.4.2: KEYR 0x45670123/0xCDEF89AB unlocks CR;
// OPTKEYR 0x08192A3B/0x4C5D6E7F unlocks option bytes. CR.LOCK bit31 and
// CR.OPTLOCK bit30 reflect the state; writing LOCK relocks.
TEST(FlashPeripheralTest, KeySequencesUnlockAndRelockControlAndOptionLock) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t lock_bits = (1U << 31U) | (1U << 30U);
    ASSERT_EQ(flash.read(0x14, word, read_context).value() & lock_bits, lock_bits);
    EXPECT_EQ(flash.read(0x08, word, read_context).value(), 0U);
    EXPECT_EQ(flash.read(0x0c, word, read_context).value(), 0U);
    ASSERT_TRUE(flash.write(0x08, word, 0x1234U, write_context));
    ASSERT_TRUE(flash.write(0x08, word, 0xcdef89abU, write_context));
    EXPECT_EQ(flash.read(0x14, word, read_context).value() & lock_bits, lock_bits);
    ASSERT_TRUE(flash.write(0x08, word, 0x45670123U, write_context));
    ASSERT_TRUE(flash.write(0x08, word, 0xcdef89abU, write_context));
    EXPECT_EQ(flash.read(0x14, word, read_context).value() & lock_bits, 1U << 30U);
    ASSERT_TRUE(flash.write(0x0c, word, 0x08192a3bU, write_context));
    ASSERT_TRUE(flash.write(0x0c, word, 0x4c5d6e7fU, write_context));
    EXPECT_EQ(flash.read(0x14, word, read_context).value() & lock_bits, 0U);
    ASSERT_TRUE(flash.write(0x14, word, (1U << 31U) | 1U, write_context));
    EXPECT_NE(flash.read(0x14, word, read_context).value() & (1U << 31U), 0U);
}

// RM0440 §3.5.6, §3.7.5–6: erase selects PNB/BKER; EOP is cleared by writing one.
// Spec: RM0440 §3.3.6/§3.7.6: PER bit1, PNB bits 9:3, BKER bit11 selects the
// bank in dual-bank mode; SR.EOP bit0 is rc_w1. MODEL CONTRACT: applying BKER
// without first setting the DBANK option bit is a model shortcut (RM requires
// DBANK=1 for BKER).
TEST(FlashPeripheralTest, StatusW1cAndPageEraseMapsBankAndPage) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> erased;
    flash.setEraseGeometry(0x08000000U, 2048U, 128U * 1024U);
    flash.setPageEraseCallback([&](std::uint32_t base, std::uint32_t size) {
        erased.emplace_back(base, size);
        return fil::Result<void>{};
    });
    ASSERT_TRUE(flash.write(0x08, word, 0x45670123U, write_context));
    ASSERT_TRUE(flash.write(0x08, word, 0xcdef89abU, write_context));
    constexpr std::uint32_t per = 1U << 1U, start = 1U << 16U, bker = 1U << 11U;
    constexpr std::uint32_t eopie = 1U << 24U;
    ASSERT_TRUE(flash.write(0x14, word, per | start | (3U << 3U) | bker | eopie,
                            write_context));
    EXPECT_EQ(erased, (std::vector<std::pair<std::uint32_t, std::uint32_t>>{
                          {0x08000000U + 128U * 1024U + 3U * 2048U, 2048U}}));
    EXPECT_EQ(flash.read(0x10, word, read_context).value() & 1U, 1U);
    ASSERT_TRUE(flash.write(0x10, word, 1U, write_context));
    EXPECT_EQ(flash.read(0x10, word, read_context).value() & 1U, 0U);
}

// RM0440 §3.5.6 and §3.7.5–6: failed operation must not be represented as EOP success;
// LOCK prevents CR writes, including byte-lane writes.
// Spec: RM0440 §3.7.5 FLASH_SR: OPERR bit1 reports a failed operation; EOP is
// not set on failure. §3.3.5: LOCK blocks all CR writes, including byte lanes.
TEST(FlashPeripheralTest, EraseFailureClearsBusyWithoutReportingEopAndLockedPartialCrWriteIsIgnored) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto byte = fil::mem::AccessSize::byte;
    flash.setPageEraseCallback([](std::uint32_t, std::uint32_t) {
        return fil::Error{fil::ErrorCategory::runtime, "backing erase failed", {}};
    });
    ASSERT_TRUE(flash.write(0x08, word, 0x45670123U, write_context));
    ASSERT_TRUE(flash.write(0x08, word, 0xcdef89abU, write_context));
    ASSERT_TRUE(flash.write(0x14, word, (1U << 1U) | (1U << 16U), write_context));
    EXPECT_EQ(flash.read(0x10, word, read_context).value() & ((1U << 16U) | 1U), 0U);
    ASSERT_TRUE(flash.write(0x14, word, 1U << 31U, write_context));
    const auto locked_before = flash.read(0x14, word, read_context).value();
    ASSERT_TRUE(flash.write(0x14, byte, 0U, write_context));
    EXPECT_EQ(flash.read(0x14, word, read_context).value(), locked_before);
}

// RM0440 §3.5.6, §3.7.5–6: erase holds BSY for a deterministic interval,
// then sets EOP and raises the shared FLASH interrupt when EOPIE is set.
// Spec: RM0440 §3.3.6/§3.7.5: BSY bit16 is set for the erase interval, then
// EOP bit0; EOPIE bit24 gates the FLASH interrupt. MODEL CONTRACT: the exact
// operationDuration.
TEST(FlashPeripheralTest, TimedEraseReportsBusyEopAndInterrupt) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 8U * 1024U, "flash", true).hasValue());

    fil::stm32g4::FlashPeripheral flash(&loop, &trace);
    attachEraseToMemory(flash, memory, 0x08000000U, 4096U, 8U * 1024U);
    ASSERT_TRUE(memory.write32(0x08000000U, 0xa5a5a5a5U).hasValue());
    ASSERT_TRUE(memory.write32(0x08001000U, 0x5a5a5a5aU).hasValue());

    bool asserted = false;
    std::uint32_t assertions = 0U;
    flash.setInterruptLevelCallback([&](std::uint32_t line, const bool level) {
        if (line != 0U) return;
        if (level && !asserted) ++assertions;
        asserted = level;
    });
    unlockFlash(flash);

    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    constexpr std::uint32_t eopie = 1U << 24U;
    const auto duration = flash.operationDuration();
    ASSERT_GT(duration, 0U);
    ASSERT_TRUE(flash.write(
        flash_cr, fil::mem::AccessSize::word, per | strt | eopie, write_context
    ).hasValue());

    auto status = flash.read(flash_sr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & (1U << 16U), 0U) << "BSY is observable while erasing";
    EXPECT_EQ(status.value() & 1U, 0U) << "EOP is not set before the interval ends";
    EXPECT_TRUE(flash.busy());

    ASSERT_EQ(loop.runDueEvents(duration - 1U).events_executed, 0U);
    EXPECT_TRUE(flash.busy()) << "operation is still busy one nanosecond early";
    ASSERT_EQ(loop.runDueEvents(duration).events_executed, 1U);
    EXPECT_FALSE(flash.busy());

    status = flash.read(flash_sr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & 1U, 0U) << "completion sets EOP";
    EXPECT_EQ(status.value() & (1U << 16U), 0U) << "completion clears BSY";
    EXPECT_TRUE(asserted && assertions == 1U) << "EOPIE raises the FLASH interrupt";
    const auto erased = memory.read32(0x08000000U);
    EXPECT_TRUE(erased && erased.value() == 0xffffffffU);
    const auto neighbor = memory.read32(0x08001000U);
    EXPECT_TRUE(neighbor && neighbor.value() == 0x5a5a5a5aU)
        << "neighbor page is preserved";

    ASSERT_TRUE(flash.write(flash_sr, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_FALSE(asserted) << "clearing EOP deasserts the level-derived interrupt";
}

// RM0440 §3.7.5: an attached-backing failure reports OPERR, clears BSY and
// raises the error interrupt instead of pretending EOP succeeded.
// Spec: RM0440 §3.7.5: OPERR bit1 and ERRIE bit25 route a failed erase to
// the FLASH interrupt; EOP stays clear. MODEL CONTRACT: failure timing.
TEST(FlashPeripheralTest, TimedEraseFailureSetsOperrAndErrorInterrupt) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FlashPeripheral flash(&loop);
    flash.setPageEraseCallback([](std::uint32_t, std::uint32_t) {
        return fil::Error{fil::ErrorCategory::runtime, "backing erase failed", {}};
    });
    bool asserted = false;
    flash.setInterruptLevelCallback([&](std::uint32_t, const bool level) {
        asserted = level;
    });
    unlockFlash(flash);

    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    constexpr std::uint32_t errie = 1U << 25U;
    ASSERT_TRUE(flash.write(
        flash_cr, fil::mem::AccessSize::word, per | strt | errie, write_context
    ).hasValue());
    ASSERT_TRUE(flash.busy());
    ASSERT_EQ(loop.runDueEvents(flash.operationDuration()).events_executed, 1U);
    EXPECT_FALSE(flash.busy());

    const auto status = flash.read(flash_sr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_EQ(status.value() & 1U, 0U) << "failure must not report EOP";
    EXPECT_NE(status.value() & (1U << 1U), 0U) << "failure sets OPERR";
    EXPECT_TRUE(asserted) << "ERRIE raises the FLASH interrupt";

    ASSERT_TRUE(flash.write(flash_sr, fil::mem::AccessSize::word, 1U << 1U, write_context));
    EXPECT_FALSE(asserted) << "clearing OPERR deasserts the error interrupt";
}

// RM0440 §3.7.8: an option-byte reload applies OPTR bits and DBANK geometry.
// Spec: RM0440 §3.4.1/§3.7.8: OPTR DBANK bit22 selects dual-bank geometry;
// CR.OBL_LAUNCH bit27 forces option-byte reload. MODEL CONTRACT: halving the
// configured bank size and the reload callback.
TEST(FlashPeripheralTest, OptionByteReloadAppliesBootAndBankBits) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t dbank = 1U << 22U;
    constexpr std::uint32_t obl_launch = 1U << 27U;
    flash.setEraseGeometry(0x08000000U, 4096U, 128U * 1024U);
    ASSERT_EQ(flash.bankSize(), 128U * 1024U);
    ASSERT_NE(flash.optionBytes() & dbank, 0U)
        << "ST production image has DBANK=1";

    std::uint32_t observed = 0U;
    flash.setOptionReloadCallback([&](const std::uint32_t bits) { observed = bits; });

    // Unlock both main and option control.
    unlockFlash(flash);
    ASSERT_TRUE(flash.write(0x0c, word, 0x08192a3bU, write_context));
    ASSERT_TRUE(flash.write(0x0c, word, 0x4c5d6e7fU, write_context));
    const auto reset_bits = flash.optionBytes();
    ASSERT_TRUE(flash.write(0x20, word, reset_bits | dbank, write_context));
    ASSERT_TRUE(flash.write(0x14, word, obl_launch, write_context));

    EXPECT_EQ(flash.optionReloadCount(), 1U);
    EXPECT_EQ(observed, reset_bits | dbank);
    EXPECT_NE(flash.optionBytes() & dbank, 0U);
    EXPECT_EQ(flash.bankSize(), 64U * 1024U) << "DBANK splits the configured bank";

    ASSERT_TRUE(flash.write(0x14, word, obl_launch, write_context));
    EXPECT_EQ(flash.optionReloadCount(), 2U);
    EXPECT_EQ(flash.bankSize(), 64U * 1024U) << "reload without an OPTR rewrite is stable";
}

// RM0440 §3.7.7: ECC status flags are injectable and drive the FLASH interrupt
// through ECCIE; writing one clears the corresponding flag.
// Spec: RM0440 §3.7.7 FLASH_ECCR: ECCC bit30 / ECCD bit31, ECCCIE bit24;
// ECC error address in EADDR. Writing one clears the flag.
TEST(FlashPeripheralTest, EccInjectionSetsStatusAndGatesInterrupt) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    bool asserted = false;
    flash.setInterruptLevelCallback([&](std::uint32_t, const bool level) {
        asserted = level;
    });
    flash.injectEccError(flash.flashBase() + 0x1234U);
    EXPECT_TRUE(flash.eccCorrectionFlag());
    EXPECT_FALSE(flash.eccDoubleErrorFlag());
    EXPECT_EQ(flash.eccErrorAddress(), flash.flashBase() + 0x1234U);
    EXPECT_FALSE(asserted) << "ECCCIE is clear after reset";

    ASSERT_TRUE(flash.write(0x18, word, 1U << 24U, write_context));
    EXPECT_TRUE(asserted) << "ECCCIE raises the FLASH interrupt";
    // ECCIE is a normal RW bit (RM0440 §3.7.7), so keep it set while clearing
    // ECCC with a write-one.
    ASSERT_TRUE(flash.write(0x18, word, (1U << 30U) | (1U << 24U), write_context));
    EXPECT_FALSE(flash.eccCorrectionFlag());
    EXPECT_FALSE(asserted) << "writing one clears ECCC and drops the interrupt";

    flash.injectEccError(flash.flashBase() + 0x40U, true);
    EXPECT_TRUE(flash.eccDoubleErrorFlag());
    EXPECT_TRUE(asserted) << "double-bit detection also reports through the FLASH line";
}

// RM0440 §3.3.6/§3.5.3: PG programming requires the low word followed by the
// high word; the callback runs only at the scheduled doubleword completion.
// Spec: RM0440 §3.3.7: 64-bit programming is performed as two 32-bit writes,
// low word first then high word; PG bit0 enables programming; BSY during the
// operation and EOP on completion. MODEL CONTRACT: the scheduled completion.
TEST(FlashPeripheralTest, ProgramsWordPairAtScheduledCompletion) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FlashPeripheral flash(&loop);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t pg = 1U << 0U;
    struct Program { std::uint32_t address; std::uint64_t data; };
    std::vector<Program> programs;
    flash.setProgramCallback([&](const std::uint32_t address, const std::uint64_t data) {
        programs.push_back({address, data});
        return fil::Result<void>{};
    });

    unlockFlash(flash);
    ASSERT_TRUE(flash.write(flash_cr, word, pg | (1U << 24U), write_context));
    ASSERT_FALSE(flash.busy());

    flash.programData(0x08000010U, word, 0xc0000001U);
    EXPECT_FALSE(flash.busy()) << "one word only stages; it does not start programming";
    EXPECT_TRUE(programs.empty());

    flash.programData(0x08000014U, word, 0xa0000002U);
    EXPECT_TRUE(flash.busy());
    EXPECT_EQ(loop.runDueEvents(flash.operationDuration() - 1U).events_executed, 0U);
    EXPECT_TRUE(programs.empty()) << "callback waits for the busy interval";
    ASSERT_EQ(loop.runDueEvents(flash.operationDuration()).events_executed, 1U);
    ASSERT_EQ(programs.size(), 1U);
    EXPECT_EQ(programs.front().address, 0x08000010U);
    EXPECT_EQ(programs.front().data, 0xa0000002c0000001ULL)
        << "staged words assemble little-endian";

    const auto status = flash.read(flash_sr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & 1U, 0U);
    EXPECT_EQ(status.value() & (1U << 16U), 0U);
}

// A naturally aligned doubleword access is accepted as one programming op.
// Spec: RM0440 §3.3.7: a naturally aligned 64-bit write can be accepted as a
// single doubleword programming operation; the callback is model plumbing.
TEST(FlashPeripheralTest, ProgramsAlignedDoublewordDirectly) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FlashPeripheral flash(&loop);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto doubleword = fil::mem::AccessSize::doubleword;
    std::uint32_t address = 0U;
    std::uint64_t data = 0U;
    flash.setProgramCallback([&](const std::uint32_t a, const std::uint64_t d) {
        address = a;
        data = d;
        return fil::Result<void>{};
    });
    unlockFlash(flash);
    ASSERT_TRUE(flash.write(flash_cr, word, 1U << 0U, write_context));

    flash.programData(0x08000020U, doubleword, 0x1122334455667788ULL);
    EXPECT_TRUE(flash.busy());
    ASSERT_EQ(loop.runDueEvents(flash.operationDuration()).events_executed, 1U);
    EXPECT_EQ(address, 0x08000020U);
    EXPECT_EQ(data, 0x1122334455667788ULL);
}

// Programming validation: lock/PG, size, alignment and ordered-pair errors set
// the corresponding SR flags without starting a busy operation.
// Spec: RM0440 §3.7.5 FLASH_SR: WRPERR bit4, PGAERR bit5, SIZERR bit6,
// PGSERR bit7; §3.3.5 lock, §3.3.7 size/order/alignment rules. Errors must
// not start a busy operation or set EOP.
TEST(FlashPeripheralTest, ProgramValidationSetsSequenceAlignmentAndSizeFlags) {
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto half = fil::mem::AccessSize::halfword;
    constexpr auto doubleword = fil::mem::AccessSize::doubleword;
    constexpr std::uint32_t err_wrperr = 1U << 4U;
    constexpr std::uint32_t err_pgaerr = 1U << 5U;
    constexpr std::uint32_t err_sizerr = 1U << 6U;
    constexpr std::uint32_t err_pgserr = 1U << 7U;
    auto callback_count = 0U;
    const auto callback = [&](std::uint32_t, std::uint64_t) {
        ++callback_count;
        return fil::Result<void>{};
    };

    {
        fil::stm32g4::FlashPeripheral locked;
        locked.setProgramCallback(callback);
        locked.programData(0x08000000U, word, 0U);
        EXPECT_NE(locked.peekRegister(flash_sr) & err_wrperr, 0U);
        EXPECT_FALSE(locked.busy());
    }
    {
        fil::stm32g4::FlashPeripheral flash;
        flash.setProgramCallback(callback);
        unlockFlash(flash);
        flash.programData(0x08000000U, word, 0U);
        EXPECT_NE(flash.peekRegister(flash_sr) & err_pgserr, 0U)
            << "PG must be set before data writes";

        ASSERT_TRUE(flash.write(flash_cr, word, 1U << 0U, write_context));
        flash.programData(0x08000004U, word, 0U);
        EXPECT_NE(flash.peekRegister(flash_sr) & err_pgserr, 0U)
            << "high word without a staged low word";
        ASSERT_TRUE(flash.write(flash_sr, word, err_pgserr, write_context));

        flash.programData(0x08000002U, word, 0U);
        EXPECT_NE(flash.peekRegister(flash_sr) & err_pgaerr, 0U)
            << "misaligned 32-bit programming data";
        ASSERT_TRUE(flash.write(flash_sr, word, err_pgaerr, write_context));

        flash.programData(0x08000004U, doubleword, 0U);
        EXPECT_NE(flash.peekRegister(flash_sr) & err_pgaerr, 0U)
            << "misaligned 64-bit programming data";
        ASSERT_TRUE(flash.write(flash_sr, word, err_pgaerr, write_context));

        flash.programData(0x08000000U, half, 0U);
        EXPECT_NE(flash.peekRegister(flash_sr) & err_sizerr, 0U)
            << "byte/halfword programming is not a doubleword sequence";

        ASSERT_TRUE(flash.write(flash_sr, word, err_sizerr, write_context));
        flash.programData(0x08000000U, word, 0x11111111U);
        flash.programData(0x08000008U, word, 0x22222222U);
        EXPECT_NE(flash.peekRegister(flash_sr) & err_pgserr, 0U)
            << "high word must directly follow the staged low word";
        EXPECT_FALSE(flash.busy());
        EXPECT_EQ(callback_count, 0U);
    }
}

// A failed backing program reports PROGERR, clears BSY and raises ERRIE.
// Spec: RM0440 §3.7.5 FLASH_SR: PROGERR bit3 reports a programming failure;
// model callback failure maps to it without EOP. MODEL CONTRACT: mapping a
// host callback error to the architectural flag.
TEST(FlashPeripheralTest, ProgramCallbackFailureReportsProgerr) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FlashPeripheral flash(&loop);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto doubleword = fil::mem::AccessSize::doubleword;
    bool asserted = false;
    flash.setInterruptLevelCallback([&](std::uint32_t line, const bool level) {
        if (line == 0U) asserted = level;
    });
    flash.setProgramCallback([](std::uint32_t, std::uint64_t) {
        return fil::Error{fil::ErrorCategory::runtime, "program failed", {}};
    });
    unlockFlash(flash);
    ASSERT_TRUE(flash.write(
        flash_cr, word, (1U << 0U) | (1U << 25U), write_context
    ));

    flash.programData(0x08000000U, doubleword, 0xdeadbeefcafebabeULL);
    ASSERT_TRUE(flash.busy());
    ASSERT_EQ(loop.runDueEvents(flash.operationDuration()).events_executed, 1U);
    EXPECT_FALSE(flash.busy());

    const auto status = flash.read(flash_sr, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_EQ(status.value() & 1U, 0U) << "failure does not report EOP";
    EXPECT_NE(status.value() & (1U << 1U), 0U)
        << "a generic backing-program failure sets OPERR";
    EXPECT_TRUE(asserted) << "ERRIE raises the FLASH error interrupt";
    ASSERT_TRUE(flash.write(flash_sr, word, 1U << 1U, write_context));
    EXPECT_FALSE(asserted);
}

// RM0440 §3.7.5: EOP requires EOPIE and OPERR requires ERRIE.
TEST(FlashPeripheralTest, CompletionAndErrorFlagsAreInterruptGated) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    unlockFlash(flash);
    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    // No EOPIE: the operation succeeds but EOP stays clear.
    ASSERT_TRUE(flash.write(flash_cr, word, per | strt, write_context));
    EXPECT_EQ(flash.read(flash_sr, word, read_context).value() & 1U, 0U)
        << "EOP is set only when EOPIE=1";
    ASSERT_TRUE(flash.write(flash_cr, word, per | strt | (1U << 24U), write_context));
    EXPECT_NE(flash.read(flash_sr, word, read_context).value() & 1U, 0U);

    fil::stm32g4::FlashPeripheral failing;
    failing.setPageEraseCallback([](std::uint32_t, std::uint32_t) {
        return fil::Error{fil::ErrorCategory::runtime, "erase failed", {}};
    });
    unlockFlash(failing);
    // No ERRIE: the specific error is not reported as OPERR.
    ASSERT_TRUE(failing.write(flash_cr, word, per | strt, write_context));
    EXPECT_EQ(failing.read(flash_sr, word, read_context).value() & (1U << 1U), 0U)
        << "OPERR is set only when ERRIE=1";
    ASSERT_TRUE(failing.write(flash_cr, word, per | strt | (1U << 25U), write_context));
    EXPECT_NE(failing.read(flash_sr, word, read_context).value() & (1U << 1U), 0U);
}

// RM0440 §3.3.6/§3.3.7: previous errors block new operations, PG cannot be
// combined with an erase selection, and single-bank BKER/MER rules apply.
TEST(FlashPeripheralTest, SequenceChecksRejectIllegalCommands) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    std::uint32_t erases = 0U;
    flash.setEraseGeometry(0x08000000U, 2048U, 8U * 1024U);
    flash.setPageEraseCallback([&](std::uint32_t, std::uint32_t) {
        ++erases;
        return fil::Result<void>{};
    });
    unlockFlash(flash);
    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t pg = 1U << 0U;
    constexpr std::uint32_t strt = 1U << 16U;
    // PG combined with PER is rejected and raises PGSERR.
    ASSERT_TRUE(flash.write(flash_cr, word, pg | per | strt, write_context));
    EXPECT_EQ(erases, 0U) << "PG combined with PER is a sequence error";
    EXPECT_NE(flash.read(flash_sr, word, read_context).value() & (1U << 7U), 0U);
    // The latched error blocks the next otherwise-valid erase.
    ASSERT_TRUE(flash.write(flash_cr, word, per | strt, write_context));
    EXPECT_EQ(erases, 0U) << "a prior error blocks a new erase";
    ASSERT_TRUE(flash.write(flash_sr, word, 1U << 7U, write_context));
    ASSERT_TRUE(flash.write(flash_cr, word, per | strt, write_context));
    EXPECT_EQ(erases, 1U) << "clearing the error re-opens the command path";

    // Select single-bank DBANK=0 through an option reload.
    ASSERT_TRUE(flash.write(0x0cU, word, 0x08192a3bU, write_context));
    ASSERT_TRUE(flash.write(0x0cU, word, 0x4c5d6e7fU, write_context));
    const std::uint32_t single_bank = flash.optionBytes() & ~(1U << 22U);
    ASSERT_TRUE(flash.write(0x20U, word, single_bank, write_context));
    ASSERT_TRUE(flash.write(flash_cr, word, 1U << 27U, write_context));
    ASSERT_TRUE(flash.write(flash_cr, word, per | (1U << 11U) | strt, write_context));
    EXPECT_NE(flash.read(flash_sr, word, read_context).value() & (1U << 7U), 0U)
        << "single-bank page erase requires BKER=0";
    ASSERT_TRUE(flash.write(flash_sr, word, 1U << 7U, write_context));
    ASSERT_TRUE(flash.write(flash_cr, word, (1U << 2U) | strt, write_context));
    EXPECT_NE(flash.read(flash_sr, word, read_context).value() & (1U << 7U), 0U)
        << "single-bank mass erase requires MER1 and MER2 together";
}

// RM0440 §3.3.6: MER1/MER2 mass-erase the selected bank(s) and both banks
// together erase the whole device.
TEST(FlashPeripheralTest, MassEraseSelectsBanks) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    std::vector<std::uint32_t> pages;
    flash.setEraseGeometry(0x08000000U, 2048U, 8U * 1024U);
    flash.reset(); // apply the DBANK=1 two-bank geometry to the configured size.
    flash.setPageEraseCallback([&](std::uint32_t base, std::uint32_t size) {
        pages.push_back(base);
        EXPECT_EQ(size, 2048U);
        return fil::Result<void>{};
    });
    unlockFlash(flash);
    constexpr std::uint32_t mer1 = 1U << 2U;
    constexpr std::uint32_t mer2 = 1U << 15U;
    constexpr std::uint32_t strt = 1U << 16U;
    constexpr std::uint32_t eopie = 1U << 24U;
    ASSERT_TRUE(flash.write(flash_cr, word, mer1 | strt | eopie, write_context));
    EXPECT_EQ(pages, (std::vector<std::uint32_t>{0x08000000U, 0x08000800U}));
    pages.clear();
    ASSERT_TRUE(flash.write(flash_cr, word, mer2 | strt | eopie, write_context));
    EXPECT_EQ(pages, (std::vector<std::uint32_t>{0x08001000U, 0x08001800U}));
}

// RM0440 §3.3.2: erase/program are not possible in voltage Range 2.
TEST(FlashPeripheralTest, ProgramAndEraseRejectRange2) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::PwrPeripheral pwr(&loop, &trace);
    ASSERT_TRUE(pwr.write(0x00U, fil::mem::AccessSize::word, 2U << 9U, write_context));
    fil::stm32g4::FlashPeripheral flash(&loop, &trace);
    constexpr auto word = fil::mem::AccessSize::word;
    std::uint32_t erases = 0U;
    flash.setPageEraseCallback([&](std::uint32_t, std::uint32_t) {
        ++erases;
        return fil::Result<void>{};
    });
    unlockFlash(flash);
    ASSERT_TRUE(flash.write(flash_cr, word, (1U << 1U) | (1U << 16U), write_context));
    EXPECT_EQ(erases, 0U);
    EXPECT_NE(flash.read(flash_sr, word, read_context).value() & (1U << 7U), 0U);
}

// RM0440 §3.3.3 Table 9: LATENCY below the HCLK requirement is diagnosed.
TEST(FlashPeripheralTest, LatencyBelowClockRequirementIsDiagnosed) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::RccPeripheral rcc(true, 16'000'000U, &loop, &trace);
    fil::stm32g4::PwrPeripheral pwr(&loop, &trace);
    ASSERT_TRUE(pwr.write(0x80U, fil::mem::AccessSize::word, 0U, write_context)); // boost
    // HSE 16 MHz /4 * 85 /2 = 170 MHz.
    ASSERT_TRUE(rcc.write(0x0cU, fil::mem::AccessSize::word,
        3U | (3U << 4U) | (85U << 8U) | (1U << 24U), write_context));
    ASSERT_TRUE(rcc.write(0x00U, fil::mem::AccessSize::word,
        (1U << 16U) | (1U << 24U), write_context));
    ASSERT_TRUE(rcc.write(0x08U, fil::mem::AccessSize::word, 3U, write_context));
    ASSERT_EQ(rcc.systemClockHz(), 170'000'000U);

    fil::stm32g4::FlashPeripheral flash(&loop, &trace);
    ASSERT_TRUE(flash.write(0x00U, fil::mem::AccessSize::word, 0U, write_context));
    bool diagnosed = false;
    for (const auto& record : trace.records()) {
        if (record.source != "FLASH" || record.type != "clock_diagnostic") continue;
        for (const auto& field : record.fields) {
            if (field.first == "reason"
                && field.second.find("LATENCY") != std::string::npos) {
                diagnosed = true;
            }
        }
    }
    EXPECT_TRUE(diagnosed) << "0 wait states at 170 MHz is illegal";
}

} // namespace
