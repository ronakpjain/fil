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

TEST(FlashTimingTest, ReversibleFetchSnapshotMatchesLiveTimingAtEveryBoundary) {
    fil::stm32g4::FlashPeripheral flash;
    for (const auto [base, size] :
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
TEST(FlashPeripheralTest, ErasesSelectedPageThroughMappedBacking) {
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 16U * 1024U, "flash", true).hasValue());

    fil::stm32g4::FlashPeripheral flash;
    attachEraseToMemory(flash, memory, 0x08000000U, 4096U, 16U * 1024U);

    ASSERT_TRUE(memory.write32(0x08000000U, 0x11111111U).hasValue());
    ASSERT_TRUE(memory.write32(0x08001000U, 0x22222222U).hasValue());
    ASSERT_TRUE(memory.write32(0x08002000U, 0x33333333U).hasValue());

    unlockFlash(flash);

    // Erase page 2 (PNB = 2): CR = PER | (2 << 3) | STRT.
    constexpr std::uint32_t per = 1U << 1U;
    constexpr std::uint32_t strt = 1U << 16U;
    EXPECT_TRUE(
        flash.write(flash_cr, fil::mem::AccessSize::word, per | (2U << 3U) | strt, write_context)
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
            .write(0x00022014U, fil::mem::AccessSize::word, per | strt, write_context)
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
TEST(FlashPeripheralTest, AcrMasksWritesAndClearsCacheResetPulses) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto byte = fil::mem::AccessSize::byte;
    EXPECT_EQ(flash.read(0, word, read_context).value(), 0x00040601U);
    ASSERT_TRUE(flash.write(0, word, 0xffffffffU, write_context));
    auto acr = flash.read(0, word, read_context);
    ASSERT_TRUE(acr);
    EXPECT_EQ(acr.value(), 0x00040707U);
    EXPECT_EQ(flash.waitStates(), 7U);
    EXPECT_TRUE(flash.prefetchEnabled());
    EXPECT_TRUE(flash.instructionCacheEnabled());
    ASSERT_TRUE(flash.write(0, byte, 3U, write_context)); // byte lane update retains cache enables.
    EXPECT_EQ(flash.read(0, word, read_context).value(), 0x00040703U);
    ASSERT_TRUE(flash.write(0, word, 0U, write_context));
    EXPECT_EQ(flash.read(0, word, read_context).value(), 0x00040000U);
    EXPECT_GT(flash.acrGeneration(), 1U); // effective ACR changes invalidate timing generations
}

// RM0440 §3.5.5, §3.7.3–3.7.4: key sequences unlock CR and option lock.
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
    ASSERT_TRUE(flash.write(0x14, word, per | start | (3U << 3U) | bker, write_context));
    EXPECT_EQ(erased, (std::vector<std::pair<std::uint32_t, std::uint32_t>>{
                          {0x08000000U + 128U * 1024U + 3U * 2048U, 2048U}}));
    EXPECT_EQ(flash.read(0x10, word, read_context).value() & 1U, 1U);
    ASSERT_TRUE(flash.write(0x10, word, 1U, write_context));
    EXPECT_EQ(flash.read(0x10, word, read_context).value() & 1U, 0U);
}

// RM0440 §3.5.6 and §3.7.5–6: failed operation must not be represented as EOP success;
// LOCK prevents CR writes, including byte-lane writes.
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
TEST(FlashPeripheralTest, OptionByteReloadAppliesBootAndBankBits) {
    fil::stm32g4::FlashPeripheral flash;
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t dbank = 1U << 22U;
    constexpr std::uint32_t obl_launch = 1U << 27U;
    flash.setEraseGeometry(0x08000000U, 4096U, 128U * 1024U);
    ASSERT_EQ(flash.bankSize(), 128U * 1024U);
    ASSERT_EQ(flash.optionBytes() & dbank, 0U) << "single-bank reset image";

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
    ASSERT_TRUE(flash.write(0x18, word, 1U << 30U, write_context));
    EXPECT_FALSE(flash.eccCorrectionFlag());
    EXPECT_FALSE(asserted) << "writing one clears ECCC and drops the interrupt";

    flash.injectEccError(flash.flashBase() + 0x40U, true);
    EXPECT_TRUE(flash.eccDoubleErrorFlag());
    EXPECT_TRUE(asserted) << "double-bit detection also reports through the FLASH line";
}

// RM0440 §3.3.6/§3.5.3: PG programming requires the low word followed by the
// high word; the callback runs only at the scheduled doubleword completion.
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
    ASSERT_TRUE(flash.write(flash_cr, word, pg, write_context));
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
    EXPECT_NE(status.value() & (1U << 3U), 0U) << "failure sets PROGERR";
    EXPECT_TRUE(asserted) << "ERRIE raises the FLASH error interrupt";
    ASSERT_TRUE(flash.write(flash_sr, word, 1U << 3U, write_context));
    EXPECT_FALSE(asserted);
}

} // namespace
