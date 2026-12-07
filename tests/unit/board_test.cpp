#include "fil/sim/board.hpp"
#include "fil/debug/itm.hpp"
#include "fil/sim/world.hpp"
#include "../fixture_support.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <array>
#include <cstdint>
#include <gtest/gtest.h>

#include <sstream>
#include <vector>

namespace {

fil::config::BoardConfig fixtureBoard() {
    return fil::test::fixtureBoardConfig();
}

TEST(BoardTest, RunsBoardToBreakpoint) {
    auto board = fil::sim::Board::load(fixtureBoard());
    EXPECT_TRUE(board.hasValue()) << "loads integrated fixture board";
    if (!board) return;
    fil::sim::BoardRunOptions options;
    options.max_instructions = 20;
    options.duration_ns = 0;
    options.detect_spin = false;
    const auto result = board.value()->run(options);
    EXPECT_TRUE(result.reason == fil::sim::BoardStopReason::breakpoint)
        << "runs fixture firmware to BKPT";
    EXPECT_TRUE(result.instructions == 3) << "counts fixture instructions deterministically";
    EXPECT_TRUE(result.time_ns > 0) << "advances simulated board time from CPU cycles";
}

TEST(BoardTest, FirmwareItmWriteEmitsTimestampedStimulusOnPort31) {
    auto loaded = fil::sim::Board::load(fixtureBoard(), true);
    ASSERT_TRUE(loaded);
    auto& board = *loaded.value();
    auto& state = board.cpu().state();
    state.r[0] = 0x4241U;
    state.r[1] = 0xe000007cU;
    ASSERT_TRUE(board.memory().write8(state.r[1], 0xffU)); // Disabled stimulus is ignored.
    EXPECT_TRUE(board.itm().empty());
    ASSERT_TRUE(board.memory().write32(0xe000edfcU, 1U << 24U)); // DEMCR.TRCENA
    ASSERT_TRUE(board.memory().write32(0xe0000e80U, 1U)); // ITM_TCR.ITMENA
    ASSERT_TRUE(board.memory().write32(0xe0000e00U, 1U << 31U)); // ITM_TER port 31
    ASSERT_TRUE(board.memory().write16(state.r[15], 0x8008U)); // STRH r0, [r1]
    fil::sim::BoardRunOptions options;
    options.max_instructions = 1;
    options.duration_ns = 0;
    EXPECT_EQ(board.run(options).instructions, 1U);

    const auto runs = board.itm().takeItm();
    ASSERT_EQ(runs.size(), 1U);
    EXPECT_EQ(runs.front().port, 31U);
    EXPECT_EQ(runs.front().time_ns, 0U);
    EXPECT_EQ(runs.front().bytes, (std::vector<std::uint8_t>{0x41U, 0x42U}));
    EXPECT_TRUE(board.itm().takeItm().empty());
}

bool installIdleLoop(fil::sim::Board& board) {
    const std::uint32_t start = board.cpu().state().r[15] & ~1U;
    const std::vector<std::uint8_t> code{
        0x00U, 0xbfU, // nop
        0xfdU, 0xe7U, // b start
    };
    return board.memory().loadBytes(start, code).hasValue();
}

bool installAndWarmJitLoop(fil::sim::Board& board, const bool mmio = false) {
    const auto initial = board.cpu().state();
    const std::uint32_t start = initial.r[15];
    std::vector<std::uint8_t> code{
        0x01U, 0x30U, // adds r0, #1
        0x01U, 0x30U, // adds r0, #1
        0x01U, 0x30U, // adds r0, #1
        0xfbU, 0xe7U, // b start
    };
    if (mmio) { code[4] = 0x0aU; code[5] = 0x68U; } // ldr r2, [r1]
    if (!board.memory().loadBytes(start, code)) return false;
    for (std::uint32_t i = 0U; i < 60U; ++i) {
        board.cpu().state() = initial;
        board.cpu().state().r[1] = 0xe0001004U; // DWT_CYCCNT
        static_cast<void>(board.cpu().tryStepJitBlock());
    }
    board.cpu().state() = initial;
    board.cpu().state().r[1] = 0xe0001004U;
    return board.cpu().jitBlockReady();
}

TEST(BoardTest, StopsAtRequestedBreakpointInsidePreparedBlock) {
    auto board = fil::sim::Board::load(fixtureBoard());
    EXPECT_TRUE(board.hasValue()) << "loads integrated fixture board";
    if (!board) return;
    if (!installAndWarmJitLoop(*board.value())) {
        GTEST_SKIP() << "micro-JIT block is unavailable on this host";
    }
    const std::uint32_t start = board.value()->cpu().state().r[15];
    const std::uint32_t stop = start + 4U; // Third instruction of the warmed block.
    const std::uint32_t base = board.value()->cpu().state().r[0];

    fil::sim::BoardRunOptions options;
    options.max_instructions = 1000U;
    options.duration_ns = 0U;
    options.detect_spin = false;
    const std::uint32_t breakpoints[]{stop};
    options.breakpoints = breakpoints;
    const auto result = board.value()->run(options);

    EXPECT_EQ(result.reason, fil::sim::BoardStopReason::target_reached)
        << "stops before the requested address";
    EXPECT_EQ(result.instructions, 2U) << "prepared block cannot skip a breakpoint";
    EXPECT_EQ(board.value()->cpu().state().r[15], stop);
    EXPECT_EQ(board.value()->cpu().state().r[0], base + 2U);
}

bool warmIdempotentPeriodCache(fil::sim::Board& board) {
    const std::vector<std::uint8_t> code{
        0x08U,0xb5U, 0x00U,0xf0U,0x05U,0xf8U, 0x07U,0x4bU,
        0x1bU,0x68U, 0x01U,0x2bU, 0xf9U,0xd9U, 0xfeU,0xe7U,
        0x08U,0xb5U, 0x00U,0xe0U, 0x00U,0xbfU, 0x02U,0x4bU,
        0x1bU,0x68U, 0x00U,0x2bU, 0xfaU,0xd1U, 0x08U,0xbdU,
        0x40U,0x00U,0x00U,0x20U, 0x44U,0x00U,0x00U,0x20U};
    board.cpu().state().r[3] = 1U;
    if (!board.memory().write32(0x40022000U, 0U) // Pin the period-cache fixture's fetch cost.
        || !board.memory().write32(0x20000040U, 0U)
        || !board.memory().write32(0x20000044U, 1U)
        || !board.memory().write32(0xe0001000U, 1U)
        || !board.memory().loadBytes(board.cpu().state().r[15], code)) return false;
    for (std::uint32_t i = 0U; i < 64U; ++i) {
        static_cast<void>(board.cpu().prepareJitBlock());
    }
    fil::sim::BoardRunOptions warm;
    warm.duration_ns = 0U;
    warm.enable_jit = true;
    warm.max_instructions = 13U;
    if (board.run(warm).instructions != 13U) return false;
    const auto entry = board.cpu().state();
    const auto base = entry.r[15] - 2U;
    for (const auto offset : {2U, 6U, 8U, 10U, 12U, 16U, 18U, 22U, 24U, 26U, 28U, 30U}) {
        board.cpu().state().r[15] = base + offset;
        for (std::uint32_t i = 0U; i < 64U; ++i) {
            static_cast<void>(board.cpu().prepareJitBlock(true));
        }
    }
    board.cpu().state() = entry;
    auto built = board.prepareReversibleRamPrefix(36U);
    if (!built || !built->period_certificate || built->count != 36U) return false;
    static_cast<void>(board.materializeReversibleRamPrefix(*built, built->count));
    const auto reused = board.prepareReversibleRamPrefix(12U);
    if (!reused || reused->memoized_count == 0U) return false;
    static_cast<void>(board.materializeReversibleRamPrefix(*reused, reused->count));
    return true;
}

struct TinyPeriodSetup {
    std::vector<std::uint8_t> code;
    std::uint32_t entry_offset{0U};
    std::uint32_t r0{0U};
    std::uint32_t flash_acr{0U};
};

bool installTinyPeriod(fil::sim::Board& board, const TinyPeriodSetup& setup) {
    const auto base = board.cpu().state().r[15] & ~1U;
    if (setup.flash_acr != 0U
        && !board.memory().write32(0x40022000U, setup.flash_acr)) return false;
    if (!board.memory().loadBytes(base, setup.code)) return false;
    auto& state = board.cpu().state();
    state.r[15] = base + setup.entry_offset;
    state.r[0] = setup.r0;
    state.instruction_address = 0x12345678U;
    const auto entry = state;
    for (const auto offset : {0U, 2U, 4U, 6U}) {
        state.r[15] = base + offset;
        for (unsigned i = 0U; i < 70U; ++i) static_cast<void>(board.cpu().prepareJitBlock());
    }
    state = entry;
    return board.cpu().jitBlockReady();
}

TEST(BoardTest, EndpointDiscoveryKeepsCurrentTwoInstructionPrefixExactAtEveryCut) {
    const TinyPeriodSetup setup{{0x00U,0xbfU, 0xfdU,0xe7U}, 0U, 0U, 0U};
    for (const bool native : {false, true}) {
        for (std::size_t cut = 1U; cut <= 2U; ++cut) {
            SCOPED_TRACE(::testing::Message() << "native=" << native << " cut=" << cut);
            auto exact = fil::sim::Board::load(fixtureBoard());
            auto candidate = fil::sim::Board::load(fixtureBoard());
            ASSERT_TRUE(exact && candidate);
            exact.value()->cpu().setNativeMemoryJitEnabled(native);
            candidate.value()->cpu().setNativeMemoryJitEnabled(native);
            ASSERT_TRUE(installTinyPeriod(*exact.value(), setup));
            ASSERT_TRUE(installTinyPeriod(*candidate.value(), setup));
            const auto prefix = candidate.value()->prepareReversibleRamPrefix(8U);
            ASSERT_TRUE(prefix);
            ASSERT_EQ(prefix->count, 2U);
            ASSERT_EQ(prefix->memoized_count, 0U);
            ASSERT_TRUE(prefix->period_certificate)
                << "incoming instruction metadata/fetch differs but endpoint replay certifies";
            EXPECT_EQ(prefix->folded_instructions, 0U);
            fil::sim::BoardRunOptions options;
            options.duration_ns = 0U;
            options.enable_jit = true;
            options.max_instructions = cut;
            const auto expected = exact.value()->run(options);
            ASSERT_EQ(expected.instructions, cut);
            const auto committed = candidate.value()->materializeReversibleRamPrefix(*prefix, cut);
            EXPECT_EQ(committed.cpu_result.cycles, expected.cycles);
            EXPECT_EQ(committed.elapsed_ns, expected.time_ns);
            EXPECT_TRUE(fil::cpu::bitwiseEqual(candidate.value()->cpu().state(),
                                               exact.value()->cpu().state()));
            EXPECT_EQ(prefix->completion_times_ns[cut - 1U], expected.time_ns);
            if (cut == 2U) {
                const auto reused = candidate.value()->prepareReversibleRamPrefix(8U);
                ASSERT_TRUE(reused);
                EXPECT_GT(reused->memoized_count, 0U);
                static_cast<void>(candidate.value()->materializeReversibleRamPrefix(
                    *reused, reused->memoized_count));
                candidate.value()->cpu().state().instruction_address ^= 2U;
                const auto strict_miss = candidate.value()->prepareReversibleRamPrefix(8U);
                ASSERT_TRUE(strict_miss);
                EXPECT_EQ(strict_miss->memoized_count, 0U)
                    << "cache admission retains exact instruction-address matching";
                static_cast<void>(candidate.value()->materializeReversibleRamPrefix(
                    *strict_miss, strict_miss->count));
            }
        }
    }
}

TEST(BoardTest, EndpointDiscoveryAdjustsPositiveAndNegativeFirstFetchStall) {
    const std::array<TinyPeriodSetup, 2> cases{
        // Entry NOP then B to entry: the observed endpoint fetch is nonsequential.
        TinyPeriodSetup{{0x00U,0xbfU, 0x00U,0xbfU, 0xfdU,0xe7U}, 2U, 0U, 4U | (1U << 8U)},
        // BX to entry followed by B back to the BX: endpoint fetch is sequential.
        TinyPeriodSetup{{0x00U,0x47U, 0xfdU,0xe7U}, 2U, 0U, 4U | (1U << 8U)}
    };
    for (std::size_t which = 0U; which < cases.size(); ++which) {
        const auto& setup = cases[which];
        auto exact = fil::sim::Board::load(fixtureBoard());
        auto candidate = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(exact && candidate);
        for (auto* board : {exact.value().get(), candidate.value().get()}) {
            board->cpu().setNativeMemoryJitEnabled(false);
            const auto base = board->cpu().state().r[15] & ~1U;
            ASSERT_TRUE(board->memory().write32(0x40022000U, setup.flash_acr));
            ASSERT_TRUE(board->memory().loadBytes(base, setup.code));
            board->cpu().state().r[15] = base + (which == 0U ? 0U : 0U);
            if (which == 1U) board->cpu().state().r[0] = base + 2U + 1U;
        }
        if (which == 0U) {
            // Seed a sequential incoming fetch at entry base+2.
            for (auto* board : {exact.value().get(), candidate.value().get()}) {
                fil::sim::BoardRunOptions one;
                one.duration_ns = 0U; one.max_instructions = 1U; one.enable_jit = true;
                ASSERT_EQ(board->run(one).instructions, 1U);
            }
        }
        for (auto* board : {exact.value().get(), candidate.value().get()}) {
            const std::uint32_t base = (board->cpu().state().r[15] & ~1U)
                - (which == 0U ? 2U : 0U);
            board->cpu().state().r[15] = base + 2U;
            board->cpu().state().instruction_address = 0x76543210U;
            const auto entry = board->cpu().state();
            for (const auto offset : {0U, 2U, 4U, 6U}) {
                board->cpu().state().r[15] = base + offset;
                for (unsigned i = 0U; i < 70U; ++i)
                    static_cast<void>(board->cpu().prepareJitBlock());
            }
            board->cpu().state() = entry;
        }
        const auto prefix = candidate.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(prefix) << which;
        ASSERT_EQ(prefix->count, 2U) << which;
        ASSERT_EQ(prefix->memoized_count, 0U) << which;
        ASSERT_TRUE(prefix->period_certificate) << which;
        const std::uint64_t observed_cycles = prefix->cumulative_cycles[1U];
        fil::sim::BoardRunOptions options;
        options.duration_ns = 0U; options.max_instructions = 2U; options.enable_jit = true;
        const auto expected = exact.value()->run(options);
        ASSERT_EQ(expected.instructions, 2U);
        const auto committed = candidate.value()->materializeReversibleRamPrefix(*prefix, 2U);
        EXPECT_EQ(committed.cpu_result.cycles, expected.cycles) << which;
        EXPECT_EQ(committed.elapsed_ns, expected.time_ns - prefix->start_time_ns) << which;
        EXPECT_TRUE(fil::cpu::bitwiseEqual(candidate.value()->cpu().state(),
            exact.value()->cpu().state())) << which;
        const auto reused = candidate.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(reused) << which;
        ASSERT_GT(reused->memoized_count, 0U) << which;
        const std::uint64_t future_period_cycles = reused->period_cycles;
        if (which == 0U) EXPECT_EQ(future_period_cycles, observed_cycles + 4U);
        else EXPECT_EQ(future_period_cycles, observed_cycles - 4U);
        for (std::size_t cut = 1U; cut <= 2U; ++cut) {
            const auto admission = cut == 1U ? reused
                : candidate.value()->prepareReversibleRamPrefix(8U);
            ASSERT_TRUE(admission) << which << " cut=" << cut;
            ASSERT_GT(admission->memoized_count, 0U) << which << " cut=" << cut;
            options.max_instructions = cut;
            const auto exact_start = exact.value()->eventLoop().now();
            const auto reference = exact.value()->run(options);
            ASSERT_EQ(reference.instructions, cut);
            const auto exact_elapsed = exact.value()->eventLoop().now() - exact_start;
            const auto result = candidate.value()->materializeReversibleRamPrefix(*admission, cut);
            EXPECT_EQ(result.cpu_result.cycles, reference.cycles) << which << " cut=" << cut;
            EXPECT_EQ(result.elapsed_ns, exact_elapsed) << which << " cut=" << cut;
            EXPECT_TRUE(fil::cpu::bitwiseEqual(candidate.value()->cpu().state(),
                exact.value()->cpu().state())) << which << " cut=" << cut;
        }
    }
}

bool installWholeRamNeutralPeriod(fil::sim::Board& board, const unsigned nops = 1U,
    const bool warm_interior = true) {
    const auto start = board.cpu().state().r[15] & ~1U;
    constexpr std::uint32_t target = 0x20000080U;
    constexpr std::uint32_t original = 0x13579bdfU;
    constexpr std::uint32_t temporary = 0x2468ace0U;
    std::vector<std::uint8_t> code{
        0x08U, 0x60U, // str r0, [r1]
        0x0aU, 0x60U, // str r2, [r1] -- restore the entry byte value
    };
    for (unsigned i = 0U; i < nops; ++i) code.insert(code.end(), {0x00U, 0xbfU});
    const auto displacement = -static_cast<std::int32_t>((code.size() + 4U) / 2U);
    const auto branch = static_cast<std::uint16_t>(0xe000U
        | (static_cast<std::uint32_t>(displacement) & 0x7ffU));
    code.push_back(static_cast<std::uint8_t>(branch));
    code.push_back(static_cast<std::uint8_t>(branch >> 8U));
    if (!board.memory().write32(target, original)
        || !board.memory().loadBytes(start, code)) return false;
    auto& state = board.cpu().state();
    state.r[15] = start;
    state.r[0] = temporary;
    state.r[1] = target;
    state.r[2] = original;
    state.instruction_address = 0x12345678U;
    const auto entry = state;
    for (std::size_t offset = 0U; offset < code.size(); offset += 2U) {
        if (!warm_interior && offset != 0U) continue;
        state.r[15] = start + static_cast<std::uint32_t>(offset);
        for (unsigned i = 0U; i < 80U; ++i)
            static_cast<void>(board.cpu().prepareJitBlock());
    }
    state = entry;
    return true;
}

TEST(BoardTest, ColdPeriodCertificationKeepsLongCheckedSpansAndExactCuts) {
    for (const bool recurring_entry : {false, true}) {
        for (const std::size_t cut : {1U, 3U, 4U, 7U, 127U, 128U}) {
            auto exact = fil::sim::Board::load(fixtureBoard());
            auto candidate = fil::sim::Board::load(fixtureBoard());
            ASSERT_TRUE(exact && candidate);
            ASSERT_TRUE(installWholeRamNeutralPeriod(*exact.value(), 1U, false));
            ASSERT_TRUE(installWholeRamNeutralPeriod(*candidate.value(), 1U, false));
            fil::sim::BoardRunOptions options;
            options.duration_ns = 0U;
            if (recurring_entry) {
                options.max_instructions = 4U;
                ASSERT_EQ(exact.value()->run(options).instructions, 4U);
                ASSERT_EQ(candidate.value()->run(options).instructions, 4U);
            }
            const auto start = exact.value()->eventLoop().now();
            const auto prefix = candidate.value()->prepareReversibleRamPrefix(128U);
            ASSERT_TRUE(prefix);
            ASSERT_EQ(prefix->count, 128U);
            EXPECT_EQ(prefix->memoized_count, 0U);
            EXPECT_FALSE(prefix->whole_ram_neutral_period_certificate);
            if (recurring_entry) {
                EXPECT_GT(prefix->folded_instructions, 0U);
            }
            options.max_instructions = cut;
            const auto expected = exact.value()->run(options);
            const auto actual = candidate.value()->materializeReversibleRamPrefix(*prefix, cut);
            EXPECT_EQ(actual.cpu_result.cycles, expected.cycles);
            EXPECT_EQ(actual.elapsed_ns, expected.time_ns - start);
            EXPECT_TRUE(fil::cpu::bitwiseEqual(candidate.value()->cpu().state(),
                exact.value()->cpu().state())) << recurring_entry << " cut=" << cut;
            EXPECT_EQ(candidate.value()->memory().read32(0x20000080U).value(),
                exact.value()->memory().read32(0x20000080U).value());
        }
    }
}

TEST(BoardTest, WholeRamNeutralPeriodFoldsAndReplaysEveryPartialCut) {
    for (const std::size_t cut : {1U, 2U, 3U, 4U, 5U, 8U, 11U, 12U}) {
        auto exact = fil::sim::Board::load(fixtureBoard());
        auto cached = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(exact && cached);
        ASSERT_TRUE(installWholeRamNeutralPeriod(*exact.value()));
        ASSERT_TRUE(installWholeRamNeutralPeriod(*cached.value()));

        const auto discovery = cached.value()->prepareReversibleRamPrefix(12U);
        ASSERT_TRUE(discovery);
        ASSERT_EQ(discovery->count, 4U);
        static_cast<void>(cached.value()->materializeReversibleRamPrefix(*discovery, 4U));

        fil::sim::BoardRunOptions options;
        options.duration_ns = 0U;
        options.max_instructions = 4U;
        ASSERT_EQ(exact.value()->run(options).instructions, 4U);
        const auto admission = cached.value()->prepareReversibleRamPrefix(12U);
        ASSERT_TRUE(admission);
        ASSERT_EQ(admission->count, 12U);
        ASSERT_TRUE(admission->whole_ram_neutral_period_certificate);
        EXPECT_EQ(cached.value()->memory().read32(0x20000080U).value(), 0x13579bdfU);

        options.max_instructions = cut;
        const auto expected = exact.value()->run(options);
        ASSERT_EQ(expected.instructions, cut);
        const auto actual = cached.value()->materializeReversibleRamPrefix(*admission, cut);
        EXPECT_EQ(actual.cpu_result.cycles, expected.cycles) << "cut=" << cut;
        EXPECT_TRUE(fil::cpu::bitwiseEqual(cached.value()->cpu().state(),
            exact.value()->cpu().state())) << "cut=" << cut;
        EXPECT_EQ(cached.value()->memory().read32(0x20000080U).value(),
            exact.value()->memory().read32(0x20000080U).value()) << "cut=" << cut;
        if (cut == 12U) {
            const auto hit = cached.value()->prepareReversibleRamPrefix(12U);
            ASSERT_TRUE(hit && hit->whole_ram_neutral_period_certificate);
            EXPECT_EQ(hit->memoized_count, 12U);
            static_cast<void>(cached.value()->materializeReversibleRamPrefix(*hit, hit->count));
        }
    }
}

TEST(BoardTest, WholeRamNeutralCachedPeriodCompressesAdmissionsThrough4096) {
    for (const std::size_t cut : {1U, 127U, 128U, 129U, 255U, 4095U, 4096U}) {
        auto exact = fil::sim::Board::load(fixtureBoard());
        auto cached = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(exact && cached);
        ASSERT_TRUE(exact.value()->memory().write32(0x40022000U, 2U));
        ASSERT_TRUE(cached.value()->memory().write32(0x40022000U, 2U));
        ASSERT_TRUE(installWholeRamNeutralPeriod(*exact.value()));
        ASSERT_TRUE(installWholeRamNeutralPeriod(*cached.value()));

        const auto discovery = cached.value()->prepareReversibleRamPrefix(12U);
        ASSERT_TRUE(discovery);
        ASSERT_EQ(discovery->count, 4U);
        static_cast<void>(cached.value()->materializeReversibleRamPrefix(*discovery, 4U));
        const auto prefix = cached.value()->prepareReversibleRamPrefix(4096U);
        ASSERT_TRUE(prefix);
        ASSERT_TRUE(prefix->whole_ram_neutral_period_certificate);
        ASSERT_TRUE(prefix->compressed_period);
        ASSERT_EQ(prefix->count, 4096U);
        ASSERT_EQ(prefix->memoized_count, 4096U);
        ASSERT_EQ(prefix->evaluated.count, 128U);
        ASSERT_EQ(prefix->completionTime(cut - 1U), prefix->start_time_ns
            + (prefix->cumulativeCycles(cut - 1U) * 1'000'000'000ULL
                + prefix->time_fraction) / prefix->clock_hz);

        fil::sim::BoardRunOptions options;
        options.duration_ns = 0U;
        options.max_instructions = cut;
        const auto expected = exact.value()->run(options);
        ASSERT_EQ(expected.instructions, cut);
        const auto actual = cached.value()->materializeReversibleRamPrefix(*prefix, cut);
        EXPECT_EQ(actual.cpu_result.cycles, expected.cycles) << "cut=" << cut;
        EXPECT_EQ(actual.elapsed_ns, expected.time_ns) << "cut=" << cut;
        EXPECT_TRUE(fil::cpu::bitwiseEqual(cached.value()->cpu().state(),
            exact.value()->cpu().state())) << "cut=" << cut;
        EXPECT_EQ(cached.value()->memory().read32(0x20000080U).value(),
            exact.value()->memory().read32(0x20000080U).value()) << "cut=" << cut;
    }
}

TEST(BoardTest, WholeRamNeutralHighClockKeepsBoundedStrictlyIncreasingTiming) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto cached = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && cached);
    for (auto* board : {exact.value().get(), cached.value().get()}) {
        // Test hook: hold an extreme 1016 MHz graph rate without an illegal PLL program.
        board->peripherals().rcc().forceSystemClockHz(1'016'000'000U);
        ASSERT_EQ(board->peripherals().rcc().systemClockHz(), 1'016'000'000U);
        ASSERT_TRUE(installWholeRamNeutralPeriod(*board, 29U));
    }
    const auto discovery = cached.value()->prepareReversibleRamPrefix(128U);
    ASSERT_TRUE(discovery);
    ASSERT_EQ(discovery->count, 32U);
    static_cast<void>(cached.value()->materializeReversibleRamPrefix(*discovery, discovery->count));
    fil::sim::BoardRunOptions options;
    options.duration_ns = 0U;
    options.max_instructions = 32U;
    ASSERT_EQ(exact.value()->run(options).instructions, 32U);
    const auto start = exact.value()->eventLoop().now();
    const auto prefix = cached.value()->prepareReversibleRamPrefix(4096U);
    ASSERT_TRUE(prefix && prefix->whole_ram_neutral_period_certificate);
    ASSERT_FALSE(prefix->compressed_period);
    ASSERT_LE(prefix->count, 128U);
    ASSERT_GT(prefix->count, 1U);
    for (std::size_t i = 1U; i < prefix->count; ++i)
        EXPECT_GT(prefix->completionTime(i), prefix->completionTime(i - 1U));
    options.max_instructions = prefix->count;
    const auto expected = exact.value()->run(options);
    const auto actual = cached.value()->materializeReversibleRamPrefix(*prefix, prefix->count);
    EXPECT_EQ(actual.cpu_result.cycles, expected.cycles);
    EXPECT_EQ(actual.elapsed_ns, expected.time_ns - start);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(cached.value()->cpu().state(), exact.value()->cpu().state()));
}

TEST(BoardTest, WholeRamNeutralCachedAdmissionStopsStrictlyBeforeBoundaries) {
    auto make_cached = [] {
        auto board = fil::sim::Board::load(fixtureBoard());
        if (!board || !installWholeRamNeutralPeriod(*board.value())) return board;
        const auto discovery = board.value()->prepareReversibleRamPrefix(12U);
        if (!discovery || discovery->count != 4U) return board;
        static_cast<void>(board.value()->materializeReversibleRamPrefix(*discovery, 4U));
        return board;
    };
    {
        auto board = make_cached();
        ASSERT_TRUE(board);
        const auto baseline = board.value()->prepareReversibleRamPrefix(4096U);
        ASSERT_TRUE(baseline && baseline->compressed_period);
        ASSERT_TRUE(board.value()->eventLoop().scheduleAt(
            baseline->completionTime(1U), [] {}));
        EXPECT_FALSE(board.value()->prepareReversibleRamPrefix(4096U));
    }
    {
        auto board = make_cached();
        ASSERT_TRUE(board);
        const auto baseline = board.value()->prepareReversibleRamPrefix(4096U);
        ASSERT_TRUE(baseline && baseline->compressed_period);
        EXPECT_FALSE(board.value()->prepareReversibleRamPrefix(
            4096U, baseline->completionTime(1U)));
    }
}

TEST(BoardTest, WholeRamNeutralFreshFoldReplaysCpuCyclesWithFlashStalls) {
    for (const std::size_t cut : {4U, 5U, 8U, 11U}) {
        auto exact = fil::sim::Board::load(fixtureBoard());
        auto folded = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(exact && folded);
        ASSERT_TRUE(exact.value()->memory().write32(0x40022000U, 2U));
        ASSERT_TRUE(folded.value()->memory().write32(0x40022000U, 2U));
        ASSERT_TRUE(installWholeRamNeutralPeriod(*exact.value()));
        ASSERT_TRUE(installWholeRamNeutralPeriod(*folded.value()));

        const auto discovery = folded.value()->prepareReversibleRamPrefix(12U);
        ASSERT_TRUE(discovery);
        ASSERT_EQ(discovery->count, 4U);
        static_cast<void>(folded.value()->materializeReversibleRamPrefix(*discovery, 4U));
        fil::sim::BoardRunOptions options;
        options.duration_ns = 0U;
        options.max_instructions = 4U;
        ASSERT_EQ(exact.value()->run(options).instructions, 4U);

        // Invalidate the old memoized certificate without changing the store
        // input bytes, forcing a fresh (nonmemoized) period discovery/fold.
        constexpr std::uint32_t target = 0x20000080U;
        const auto checkpoint = folded.value()->memory().sideEffectCheckpoint();
        ASSERT_TRUE(folded.value()->memory().write32(target, 0xabcdef01U));
        ASSERT_TRUE(folded.value()->memory().restoreSideEffects(checkpoint));

        const auto admission = folded.value()->prepareReversibleRamPrefix(12U);
        ASSERT_TRUE(admission);
        ASSERT_EQ(admission->count, 12U);
        ASSERT_EQ(admission->memoized_count, 0U);
        ASSERT_GT(admission->folded_instructions, 0U);
        ASSERT_TRUE(admission->whole_ram_neutral_period_certificate);

        options.max_instructions = cut;
        const auto expected = exact.value()->run(options);
        ASSERT_EQ(expected.instructions, cut);
        const auto actual = folded.value()->materializeReversibleRamPrefix(*admission, cut);
        EXPECT_EQ(actual.cpu_result.cycles, expected.cycles) << "cut=" << cut;
        EXPECT_TRUE(fil::cpu::bitwiseEqual(folded.value()->cpu().state(),
            exact.value()->cpu().state())) << "cut=" << cut;
        EXPECT_EQ(folded.value()->memory().read32(target).value(),
            exact.value()->memory().read32(target).value()) << "cut=" << cut;
    }
}

TEST(BoardTest, WholeRamNeutralPeriodInvalidatesChangedStoreInput) {
    auto board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(board);
    ASSERT_TRUE(installWholeRamNeutralPeriod(*board.value()));
    const auto discovery = board.value()->prepareReversibleRamPrefix(12U);
    ASSERT_TRUE(discovery);
    static_cast<void>(board.value()->materializeReversibleRamPrefix(*discovery, discovery->count));
    const auto seed = board.value()->prepareReversibleRamPrefix(12U);
    ASSERT_TRUE(seed && seed->whole_ram_neutral_period_certificate);
    static_cast<void>(board.value()->materializeReversibleRamPrefix(*seed, seed->count));
    ASSERT_TRUE(board.value()->memory().write32(0x20000080U, 0xdeadbeefU));
    const auto changed = board.value()->prepareReversibleRamPrefix(12U);
    ASSERT_TRUE(changed);
    EXPECT_FALSE(changed->whole_ram_neutral_period_certificate);
    EXPECT_EQ(changed->memoized_count, 0U);
    static_cast<void>(board.value()->materializeReversibleRamPrefix(*changed, changed->count));
    // Checked execution must run the stores, not fold a period whose entry
    // bytes no longer match. The loop itself overwrites the changed input.
    EXPECT_EQ(board.value()->memory().read32(0x20000080U).value(), 0x13579bdfU);
}

TEST(BoardTest, WholeRamNeutralPeriodRebasesValidatedJournalWindows) {
    auto board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(board);
    ASSERT_TRUE(installWholeRamNeutralPeriod(*board.value()));
    const auto discovery = board.value()->prepareReversibleRamPrefix(12U);
    ASSERT_TRUE(discovery);
    static_cast<void>(board.value()->materializeReversibleRamPrefix(*discovery, discovery->count));
    // More mutations than the journal can retain overall, but only a short
    // byte-neutral window between consecutive validated phase-zero hits.
    for (unsigned i = 0U; i < 5000U; ++i) {
        ASSERT_TRUE(board.value()->memory().write8(0x20000100U, 1U));
        ASSERT_TRUE(board.value()->memory().write8(0x20000100U, 0U));
        const auto hit = board.value()->prepareReversibleRamPrefix(12U);
        ASSERT_TRUE(hit && hit->whole_ram_neutral_period_certificate) << i;
        ASSERT_EQ(hit->memoized_count, 12U) << i;
        static_cast<void>(board.value()->materializeReversibleRamPrefix(*hit, hit->count));
    }
}

TEST(BoardTest, RamNeutralTransitionTracksUnreadIdempotentStoreDestinations) {
    for (const bool cpu_origin : {false, true}) {
        for (const std::size_t cut : {1U, 2U, 4U}) {
            auto loaded = fil::sim::Board::load(fixtureBoard());
            ASSERT_TRUE(loaded);
            auto& board = *loaded.value();
            const auto start = board.cpu().state().r[15];
            constexpr std::uint32_t target = 0x20000080U;
            constexpr std::uint32_t value = 0x12345678U;
            ASSERT_TRUE(board.memory().write32(target, value));
            const std::vector<std::uint8_t> code{
                0x08U, 0x60U, // str r0, [r1] (destination never read)
                0x01U, 0x32U, // adds r2, #1
                0x00U, 0xbfU, 0x00U, 0xbfU,
                0xfeU, 0xe7U};
            ASSERT_TRUE(board.memory().loadBytes(start, code));
            board.cpu().state().r[0] = value;
            board.cpu().state().r[1] = target;
            board.cpu().state().r[2] = 0U;
            for (unsigned i = 0U; i < 64U; ++i)
                static_cast<void>(board.cpu().prepareJitBlock(true));
            const auto entry = board.cpu().state();
            bool warmed = false;
            for (unsigned i = 0U; i < 20U && !warmed; ++i) {
                board.cpu().state() = entry;
                const auto prefix = board.prepareReversibleRamPrefix(4U);
                ASSERT_TRUE(prefix);
                ASSERT_EQ(prefix->count, 4U);
                warmed = prefix->transition_certificate != nullptr;
                static_cast<void>(board.materializeReversibleRamPrefix(*prefix, 4U));
            }
            ASSERT_TRUE(warmed) << "fixture must build a transition, not a period";
            board.cpu().state() = entry;
            const auto hit = board.prepareReversibleRamPrefix(4U);
            ASSERT_TRUE(hit && hit->transition_certificate);
            ASSERT_EQ(hit->memoized_count, 4U);
            static_cast<void>(board.materializeReversibleRamPrefix(*hit, 4U));
            board.cpu().state() = entry;
            const fil::mem::AccessContext context{fil::mem::AccessType::data_write,
                cpu_origin ? start : 0U};
            ASSERT_TRUE(board.memory().write32(target, 0x87654321U, context));
            const auto changed = board.prepareReversibleRamPrefix(4U);
            ASSERT_TRUE(changed);
            EXPECT_EQ(changed->memoized_count, 0U)
                << "store destination changes must invalidate skipped stores";
            static_cast<void>(board.materializeReversibleRamPrefix(*changed, cut));
            EXPECT_EQ(board.memory().read32(target).value(), value);
            EXPECT_EQ(board.cpu().state().r[2], cut == 1U ? 0U : 1U);
            EXPECT_EQ(board.cpu().state().r[15], start + 2U * cut);
        }
    }
}

bool installBranchingReversibleProgram(fil::sim::Board& board) {
    const std::uint32_t start = board.cpu().state().r[15];
    std::vector<std::uint8_t> code;
    for (std::uint32_t i = 0U; i < 80U; ++i) {
        code.push_back(0x01U); code.push_back(0x30U); // adds r0, #1
        if (i == 5U) {
            code.push_back(0x00U); code.push_back(0xd1U); // bne +0: skip next halfword
            code.push_back(0x01U); code.push_back(0x30U);
        } else if (i == 12U) {
            code.push_back(0x00U); code.push_back(0xe0U); // b +0: skip next halfword
            code.push_back(0x01U); code.push_back(0x30U);
        }
    }
    if (!board.memory().loadBytes(start, code)) return false;
    const auto initial = board.cpu().state();
    // Warm entry points reached after conditional/unconditional branches and
    // the 16-op CPU block cap; the Board chain itself must never execute cold.
    for (const std::uint32_t instruction : {0U, 8U, 17U, 33U, 49U, 65U, 81U}) {
        for (std::uint32_t attempt = 0U; attempt < 64U; ++attempt) {
            board.cpu().state().r[15] = start + instruction * 2U;
            static_cast<void>(board.cpu().prepareJitBlock());
        }
    }
    board.cpu().state() = initial;
    board.cpu().state().r[0] = 0U;
    return true;
}

TEST(BoardTest, ReversibleRamPrefixChainsBranchesAndReplaysLongCuts) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto speculative = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && speculative);
    ASSERT_TRUE(installBranchingReversibleProgram(*exact.value()));
    ASSERT_TRUE(installBranchingReversibleProgram(*speculative.value()));

    const auto prefix = speculative.value()->prepareReversibleRamPrefix(64U);
    ASSERT_TRUE(prefix);
    EXPECT_EQ(prefix->count, 64U);
    EXPECT_EQ(prefix->evaluated.count, prefix->count);
    bool crossed_branch = false;
    for (std::size_t i = 1U; i < prefix->count; ++i) {
        crossed_branch |= prefix->evaluated.pcs[i]
            != prefix->evaluated.pcs[i - 1U] + prefix->evaluated.sizes[i - 1U];
    }
    EXPECT_TRUE(crossed_branch) << "the chained metadata follows taken conditional/unconditional branches";

    constexpr std::size_t cut = 23U;
    const auto committed = speculative.value()->materializeReversibleRamPrefix(*prefix, cut);
    fil::sim::BoardRunOptions options;
    options.max_instructions = cut;
    options.duration_ns = 0U;
    const auto reference = exact.value()->run(options);
    EXPECT_EQ(reference.instructions, cut);
    EXPECT_EQ(committed.cpu_result.instructions, cut);
    EXPECT_EQ(committed.cpu_result.instruction_address, prefix->evaluated.pcs[cut - 1U]);
    EXPECT_EQ(committed.cpu_result.cycles, reference.cycles);
    EXPECT_EQ(committed.elapsed_ns, reference.time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(speculative.value()->cpu().state(), exact.value()->cpu().state()));

    auto full_exact = fil::sim::Board::load(fixtureBoard());
    auto full_speculative = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(full_exact && full_speculative);
    ASSERT_TRUE(installBranchingReversibleProgram(*full_exact.value()));
    ASSERT_TRUE(installBranchingReversibleProgram(*full_speculative.value()));
    const auto full_prefix = full_speculative.value()->prepareReversibleRamPrefix(64U);
    ASSERT_TRUE(full_prefix);
    ASSERT_EQ(full_prefix->count, 64U);
    const auto full_commit = full_speculative.value()->materializeReversibleRamPrefix(
        *full_prefix, full_prefix->count);
    options.max_instructions = 64U;
    const auto full_reference = full_exact.value()->run(options);
    EXPECT_EQ(full_commit.cpu_result.instructions, 64U);
    EXPECT_EQ(full_commit.cpu_result.cycles, full_reference.cycles);
    EXPECT_EQ(full_commit.elapsed_ns, full_reference.time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(full_speculative.value()->cpu().state(),
                                       full_exact.value()->cpu().state()));
}

TEST(BoardTest, CacheOnlyRamPreparationDoesNotSpeculateOnMiss) {
    auto board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(board);
    ASSERT_TRUE(installBranchingReversibleProgram(*board.value()));
    const auto state = board.value()->cpu().state();
    const auto effects = board.value()->memory().sideEffectGeneration();
    const auto reads = board.value()->memory().readFootprint();
    const auto now = board.value()->eventLoop().now();
    fil::sim::Board::ReversibleRamPrefix prefix;
    EXPECT_FALSE(board.value()->prepareReversibleRamPrefix(
        prefix, 64U, std::nullopt, false, false, true));
    EXPECT_EQ(prefix.count, 0U);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(state, board.value()->cpu().state()));
    EXPECT_EQ(effects, board.value()->memory().sideEffectGeneration());
    EXPECT_EQ(reads.words, board.value()->memory().readFootprint().words);
    EXPECT_EQ(reads.complete, board.value()->memory().readFootprint().complete);
    EXPECT_EQ(now, board.value()->eventLoop().now());
    EXPECT_TRUE(board.value()->prepareReversibleRamPrefix(prefix, 64U));
}

TEST(BoardTest, OwnerNativeProgramsRebuildAfterExecutableWrites) {
    const auto make_world = [] {
        auto directory = std::make_unique<fil::test::TemporaryDirectory>("fil-board-hint");
        const auto fixture = fixtureBoard();
        const auto board_path = directory->write("board.json",
            std::string("{\"schema_version\":1,\"name\":\"hint\",\"mcu\":\"")
                + fixture.mcu_path.string() + "\",\"elf\":\"" + fixture.elf_path.string()
                + "\",\"vector_base\":\"0x08000000\"}");
        fil::config::NetworkConfig config;
        config.name = "hint-network";
        config.source_path = directory->root() / "network.json";
        config.board_paths.push_back(board_path);
        auto world = fil::sim::World::load(config);
        return std::pair{std::move(directory), std::move(world)};
    };
    auto [hint_directory, hinted] = make_world();
    auto [reference_directory, reference] = make_world();
    ASSERT_TRUE(hinted && reference);
    auto* hinted_board = hinted.value()->board("hint");
    auto* reference_board = reference.value()->board("hint");
    ASSERT_NE(hinted_board, nullptr);
    ASSERT_NE(reference_board, nullptr);
    const auto start = hinted_board->cpu().state().r[15] & ~1U;
    const std::vector<std::uint8_t> changing_loop{0x01U,0x30U, 0xfdU,0xe7U};
    ASSERT_TRUE(hinted_board->memory().loadBytes(start, changing_loop));
    ASSERT_TRUE(reference_board->memory().loadBytes(start, changing_loop));
    fil::sim::WorldRunOptions options;
    options.duration_ns = 0U;
    options.cross_board_window_ns = 100'000U;
    options.instruction_quantum = 2U;
    options.max_instructions_per_board = 2U;
    options.enable_ram_capsules = true;
    const auto run_checked = [&] {
        auto checked_options = options;
        checked_options.enable_jit = false;
        checked_options.enable_ram_capsules = false;
        return reference.value()->run(checked_options);
    };
    for (unsigned i = 0U; i < 8U; ++i) {
        const auto hinted_miss = hinted.value()->run(options);
        ASSERT_TRUE(hinted_miss);
        const auto exact_miss = run_checked();
        ASSERT_TRUE(exact_miss);
        ASSERT_EQ(hinted_miss.value().boards[0].result.instructions, 2U);
        EXPECT_EQ(hinted_miss.value().instructions, exact_miss.value().instructions);
        EXPECT_TRUE(fil::cpu::bitwiseEqual(hinted_board->cpu().state(), reference_board->cpu().state()));
    }

    EXPECT_EQ(hinted_board->cpu().state().r[15], start);
    const std::vector<std::uint8_t> idle_loop{0x00U,0xbfU, 0xfdU,0xe7U};
    ASSERT_TRUE(hinted_board->memory().loadBytes(start, idle_loop));
    ASSERT_TRUE(reference_board->memory().loadBytes(start, idle_loop));

    options.max_instructions_per_board = 256U;
    const auto discovery = hinted.value()->run(options);
    ASSERT_TRUE(discovery);
    ASSERT_TRUE(run_checked());

    options.max_instructions_per_board = 256U;
    const auto hinted_result = hinted.value()->run(options);
    const auto exact_result = run_checked();
    ASSERT_TRUE(hinted_result && exact_result);
    ASSERT_EQ(hinted_result.value().boards.size(), 1U);
    EXPECT_EQ(hinted_result.value().boards[0].memoized_instructions, 0U);
    EXPECT_EQ(hinted_result.value().instructions, exact_result.value().instructions);
    EXPECT_EQ(hinted_result.value().boards[0].result.cycles,
              exact_result.value().boards[0].result.cycles);
    EXPECT_EQ(hinted_result.value().end_time_ns, exact_result.value().end_time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(hinted_board->cpu().state(), reference_board->cpu().state()));
    EXPECT_EQ(hinted_board->memory().read32(0x20000040U).value(),
              reference_board->memory().read32(0x20000040U).value());
    const auto initial_r0 = hinted_board->cpu().state().r[0];
    ASSERT_TRUE(hinted_board->memory().loadBytes(start, changing_loop));
    ASSERT_TRUE(reference_board->memory().loadBytes(start, changing_loop));
    const auto changed = hinted.value()->run(options);
    const auto changed_reference = run_checked();
    ASSERT_TRUE(changed && changed_reference);
    EXPECT_EQ(changed.value().instructions, changed_reference.value().instructions);
    EXPECT_EQ(changed.value().cycles, changed_reference.value().cycles);
    EXPECT_EQ(hinted_board->cpu().state().r[0], initial_r0 + 128U);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(hinted_board->cpu().state(), reference_board->cpu().state()));
#if defined(__x86_64__) && !defined(_WIN32)
    if (fil::cpu::MicroJit::regionHostSupported()) {
        EXPECT_GT(hinted_board->cpu().jitStats().native_instructions, 0U);
    }
#endif
}

TEST(BoardTest, CacheOnlyRamPreparationRetainsPeriodHits) {
    auto cached = fil::sim::Board::load(fixtureBoard());
    auto reference = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(cached && reference);
    ASSERT_TRUE(warmIdempotentPeriodCache(*cached.value()));
    ASSERT_TRUE(warmIdempotentPeriodCache(*reference.value()));
    fil::sim::Board::ReversibleRamPrefix hit;
    ASSERT_TRUE(cached.value()->prepareReversibleRamPrefix(
        hit, 31U, std::nullopt, false, false, true));
    ASSERT_EQ(hit.memoized_count, 31U);
    const auto expected = reference.value()->prepareReversibleRamPrefix(31U);
    ASSERT_TRUE(expected);
    const auto actual = cached.value()->materializeReversibleRamPrefix(hit, 31U);
    const auto ordinary = reference.value()->materializeReversibleRamPrefix(*expected, 31U);
    EXPECT_EQ(actual.cpu_result.instructions, ordinary.cpu_result.instructions);
    EXPECT_EQ(actual.cpu_result.cycles, ordinary.cpu_result.cycles);
    EXPECT_EQ(actual.elapsed_ns, ordinary.elapsed_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(cached.value()->cpu().state(), reference.value()->cpu().state()));
}

TEST(BoardTest, ReusableReversibleRamOutputUsesOnlyLiveMetadata) {
    auto board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(board);
    ASSERT_TRUE(installBranchingReversibleProgram(*board.value()));

    fil::sim::Board::ReversibleRamPrefix prefix;
    ASSERT_TRUE(board.value()->prepareReversibleRamPrefix(prefix, 64U));
    ASSERT_EQ(prefix.count, 64U);
    ASSERT_TRUE(board.value()->reset());
    ASSERT_TRUE(installBranchingReversibleProgram(*board.value()));

    ASSERT_TRUE(board.value()->prepareReversibleRamPrefix(prefix, 17U));
    EXPECT_EQ(prefix.count, 17U);
    EXPECT_EQ(prefix.evaluated.count, prefix.count);
    for (std::size_t i = 0U; i < prefix.count; ++i) {
        EXPECT_NE(prefix.evaluated.pcs[i], 0U);
        EXPECT_NE(prefix.completion_times_ns[i], 0U);
        if (i != 0U) {
            EXPECT_GT(prefix.completion_times_ns[i], prefix.completion_times_ns[i - 1U]);
            EXPECT_GT(prefix.cumulative_cycles[i], prefix.cumulative_cycles[i - 1U]);
        }
    }
}

TEST(BoardTest, IdempotentPeriodCacheReusesNonzeroPeriodPhase) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto speculative = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && speculative);
    ASSERT_TRUE(warmIdempotentPeriodCache(*exact.value()));
    ASSERT_TRUE(warmIdempotentPeriodCache(*speculative.value()));

    // Establish a certificate, then leave the cached cycle at a nonzero phase.
    const auto seed = speculative.value()->prepareReversibleRamPrefix(36U);
    ASSERT_TRUE(seed);
    ASSERT_TRUE(seed->period_certificate);
    const auto first = speculative.value()->materializeReversibleRamPrefix(*seed, 1U);
    fil::sim::BoardRunOptions one;
    one.duration_ns = 0U;
    one.max_instructions = 1U;
    const auto first_reference = exact.value()->run(one);
    ASSERT_EQ(first.cpu_result.instructions, first_reference.instructions);
    ASSERT_EQ(first.cpu_result.cycles, first_reference.cycles);
    ASSERT_TRUE(fil::cpu::bitwiseEqual(speculative.value()->cpu().state(),
                                       exact.value()->cpu().state()));

    const auto cached = speculative.value()->prepareReversibleRamPrefix(12U);
    ASSERT_TRUE(cached);
    EXPECT_GT(cached->memoized_count, 0U)
        << "a valid period certificate must be reusable from an interior phase";
    const auto committed = speculative.value()->materializeReversibleRamPrefix(
        *cached, cached->count);
    one.max_instructions = cached->count;
    const auto reference = exact.value()->run(one);
    EXPECT_EQ(committed.cpu_result.cycles, reference.cycles);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(speculative.value()->cpu().state(),
                                       exact.value()->cpu().state()));
}

TEST(BoardTest, CachedPeriodSurvivesTemporaryCpuPhaseMiss) {
    auto loaded = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(loaded);
    auto& board = *loaded.value();
    ASSERT_TRUE(warmIdempotentPeriodCache(board));
    const auto entry = board.cpu().state();
    board.cpu().state().r[0] ^= 0x12345678U;
    const auto excursion = board.prepareReversibleRamPrefix(2U);
    ASSERT_TRUE(excursion);
    EXPECT_EQ(excursion->memoized_count, 0U);
    static_cast<void>(board.materializeReversibleRamPrefix(*excursion, excursion->count));
    board.cpu().state() = entry;
    const auto returned = board.prepareReversibleRamPrefix(12U);
    ASSERT_TRUE(returned);
    EXPECT_EQ(returned->memoized_count, 12U)
        << "a state-only miss must not discard a still-valid immutable certificate";
    static_cast<void>(board.materializeReversibleRamPrefix(*returned, returned->count));
}

TEST(BoardTest, CachedPeriodCutsDoNotUseSpeculativeRollbackSnapshot) {
    for (const std::size_t cut : {1U, 5U, 12U}) {
        auto exact = fil::sim::Board::load(fixtureBoard());
        auto cached = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(exact && cached);
        ASSERT_TRUE(warmIdempotentPeriodCache(*exact.value()));
        ASSERT_TRUE(warmIdempotentPeriodCache(*cached.value()));

        fil::sim::Board::ReversibleRamPrefix prefix;
        // A reused output may retain an unrelated rollback snapshot on hits.
        prefix.entry_state.r.fill(0xdeadbeefU);
        prefix.entry_state.halted = true;
        ASSERT_TRUE(cached.value()->prepareReversibleRamPrefix(prefix, 12U));
        ASSERT_TRUE(prefix.period_certificate);
        ASSERT_EQ(prefix.memoized_count, 12U);
        const auto result = cached.value()->materializeReversibleRamPrefix(prefix, cut);

        fil::sim::BoardRunOptions options;
        options.duration_ns = 0U;
        options.max_instructions = cut;
        const auto reference = exact.value()->run(options);
        EXPECT_EQ(result.cpu_result.instructions, reference.instructions);
        EXPECT_EQ(result.cpu_result.cycles, reference.cycles);
        EXPECT_TRUE(fil::cpu::bitwiseEqual(cached.value()->cpu().state(),
                                         exact.value()->cpu().state()));
    }
}

TEST(BoardTest, IdempotentPeriodCacheRejectsChangedFlashClockAndCodeGeneration) {
    {
        auto board = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(board);
        ASSERT_TRUE(warmIdempotentPeriodCache(*board.value()));
        const auto old_prefix = board.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(old_prefix);
        ASSERT_NE(old_prefix->memoized_count, 0U);
        static_cast<void>(board.value()->materializeReversibleRamPrefix(
            *old_prefix, old_prefix->count));
        const auto old_frequency = board.value()->peripherals().rcc().systemClockHz();
        // SW=00 is reserved on G4 (RM0440 §7.4.3 keeps HSI); HSI and HSE are both
        // 16 MHz here, so force a distinct rate through the test hook to exercise
        // clock-change invalidation.
        board.value()->peripherals().rcc().forceSystemClockHz(old_frequency + 8'000'000U);
        ASSERT_NE(board.value()->peripherals().rcc().systemClockHz(), old_frequency);
        const auto fresh = board.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(fresh);
        EXPECT_EQ(fresh->memoized_count, 0U)
            << "a clock change must not reuse cached cycle cost";
    }
    {
        auto board = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(board);
        ASSERT_TRUE(warmIdempotentPeriodCache(*board.value()));
        const auto old_prefix = board.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(old_prefix);
        ASSERT_NE(old_prefix->memoized_count, 0U);
        static_cast<void>(board.value()->materializeReversibleRamPrefix(
            *old_prefix, old_prefix->count));
        ASSERT_TRUE(board.value()->memory().write32(0x40022000U, 2U)); // FLASH ACR latency
        const auto fresh = board.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(fresh);
        EXPECT_EQ(fresh->memoized_count, 0U)
            << "FLASH ACR changes must not reuse cached fetch costs";
    }
    {
        auto board = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(board);
        ASSERT_TRUE(warmIdempotentPeriodCache(*board.value()));
        const auto old_prefix = board.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(old_prefix);
        ASSERT_NE(old_prefix->memoized_count, 0U);
        static_cast<void>(board.value()->materializeReversibleRamPrefix(
            *old_prefix, old_prefix->count));
        const std::uint32_t pc = board.value()->cpu().state().r[15] & ~1U;
        const auto first = board.value()->memory().read8(pc);
        const auto second = board.value()->memory().read8(pc + 1U);
        ASSERT_TRUE(first && second);
        const std::vector<std::uint8_t> same_instruction{first.value(), second.value()};
        ASSERT_TRUE(board.value()->memory().loadBytes(pc, same_instruction));
        const auto fresh = board.value()->prepareReversibleRamPrefix(8U);
        ASSERT_TRUE(fresh);
        EXPECT_EQ(fresh->memoized_count, 0U)
            << "executable writes must invalidate a cached period certificate";
    }
}

TEST(BoardTest, ReversibleRamPrefixRespectsInstructionAndTimeBoundaries) {
    auto budget_board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(budget_board);
    ASSERT_TRUE(installBranchingReversibleProgram(*budget_board.value()));
    const auto budget = budget_board.value()->prepareReversibleRamPrefix(17U);
    ASSERT_TRUE(budget);
    EXPECT_EQ(budget->count, 17U);

    auto event_board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(event_board);
    ASSERT_TRUE(installBranchingReversibleProgram(*event_board.value()));
    const auto baseline = event_board.value()->prepareReversibleRamPrefix(40U);
    ASSERT_TRUE(baseline);
    ASSERT_GE(baseline->count, 2U);
    const auto event_time = baseline->completion_times_ns[1U];
    ASSERT_TRUE(event_board.value()->eventLoop().scheduleAt(event_time, [] {}));
    EXPECT_FALSE(event_board.value()->prepareReversibleRamPrefix(40U));

    auto deadline_board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(deadline_board);
    ASSERT_TRUE(installBranchingReversibleProgram(*deadline_board.value()));
    const auto deadline_baseline = deadline_board.value()->prepareReversibleRamPrefix(40U);
    ASSERT_TRUE(deadline_baseline);
    EXPECT_FALSE(deadline_board.value()->prepareReversibleRamPrefix(
        40U, deadline_baseline->completion_times_ns[1U]));

    auto tick_board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(tick_board);
    ASSERT_TRUE(installBranchingReversibleProgram(*tick_board.value()));
    const auto tick_baseline = tick_board.value()->prepareReversibleRamPrefix(40U);
    ASSERT_TRUE(tick_baseline);
    ASSERT_GE(tick_baseline->count, 2U);
    const auto tick_cycles = tick_baseline->cumulative_cycles[1U];
    ASSERT_GT(tick_cycles, 0U);
    ASSERT_TRUE(tick_board.value()->memory().write32(
        0xe000e014U, static_cast<std::uint32_t>(tick_cycles - 1U)));
    ASSERT_TRUE(tick_board.value()->memory().write32(0xe000e010U, 7U));
    EXPECT_FALSE(tick_board.value()->prepareReversibleRamPrefix(40U));
}

TEST(BoardTest, DeferredPurePrefixAdmissionDoesNotExecuteAndCanMaterializeOne) {
    auto board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(board);
    ASSERT_TRUE(installAndWarmJitLoop(*board.value()));
    const auto initial = board.value()->cpu().state();
    const auto admitted_time = board.value()->eventLoop().now();
    EXPECT_FALSE(board.value()->prepareDeferredPurePrefix(1U));
    EXPECT_FALSE(board.value()->prepareDeferredPurePrefix(8U, admitted_time + 1U));
    const auto prefix = board.value()->prepareDeferredPurePrefix(8U);
    ASSERT_TRUE(prefix);
    EXPECT_GE(prefix->count, 2U);
    EXPECT_EQ(prefix->entry_pc, initial.r[15]);
    EXPECT_EQ(board.value()->eventLoop().now(), admitted_time);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(board.value()->cpu().state(), initial));

    const auto result = board.value()->materializeDeferredPurePrefix(*prefix, 1U);
    EXPECT_EQ(result.cpu_result.instructions, 1U);
    EXPECT_EQ(board.value()->cpu().state().r[15], initial.r[15] + 2U);
    EXPECT_GT(result.cpu_result.cycles, 0U);
    EXPECT_GT(result.elapsed_ns, 0U);
}

TEST(BoardTest, DeferredPurePrefixWithFractionAndFlashWaitsMatchesExactExecution) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto deferred = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && deferred);
    ASSERT_TRUE(exact.value()->memory().write32(0x40022000U, 2U));
    ASSERT_TRUE(deferred.value()->memory().write32(0x40022000U, 2U));
    ASSERT_TRUE(installAndWarmJitLoop(*exact.value()));
    ASSERT_TRUE(installAndWarmJitLoop(*deferred.value()));

    // Advance both boards by one instruction to leave a fractional-ns phase.
    fil::sim::BoardRunOptions one;
    one.max_instructions = 1U;
    one.duration_ns = 0U;
    const auto exact_first = exact.value()->run(one);
    const auto deferred_first = deferred.value()->run(one);
    ASSERT_EQ(exact_first.instructions, 1U);
    ASSERT_EQ(deferred_first.instructions, 1U);
    ASSERT_TRUE(installAndWarmJitLoop(*exact.value()));
    ASSERT_TRUE(installAndWarmJitLoop(*deferred.value()));

    const auto prefix = deferred.value()->prepareDeferredPurePrefix(8U);
    ASSERT_TRUE(prefix);
    EXPECT_NE(prefix->time_fraction, 0U);
    ASSERT_GE(prefix->count, 2U);
    const std::size_t count = 2U;
    one.max_instructions = count;
    const auto reference = exact.value()->run(one);
    ASSERT_EQ(reference.instructions, count);
    const auto materialized = deferred.value()->materializeDeferredPurePrefix(*prefix, count);
    EXPECT_EQ(materialized.cpu_result.instructions, count);
    EXPECT_EQ(materialized.cpu_result.cycles, reference.cycles);
    EXPECT_EQ(materialized.elapsed_ns, reference.time_ns - exact_first.time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(deferred.value()->cpu().state(), exact.value()->cpu().state()));
}

TEST(BoardTest, DeferredPurePrefixRejectsExecutableCodeInvalidation) {
    auto board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(board);
    ASSERT_TRUE(installAndWarmJitLoop(*board.value()));
    const auto prefix = board.value()->prepareDeferredPurePrefix(8U);
    ASSERT_TRUE(prefix);
    const auto before = board.value()->cpu().state();
    const std::uint32_t pc = before.r[15];
    const std::vector<std::uint8_t> replacement{0x02U, 0x30U};
    ASSERT_TRUE(board.value()->memory().loadBytes(pc, replacement));
    const auto result = board.value()->materializeDeferredPurePrefix(*prefix, 1U);
    EXPECT_EQ(result.cpu_result.instructions, 0U);
    EXPECT_EQ(result.elapsed_ns, 0U);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(board.value()->cpu().state(), before));
}

TEST(BoardTest, DeferredPurePrefixStopsStrictlyBeforeEventAndSysTick) {
    auto event_board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(event_board);
    ASSERT_TRUE(installAndWarmJitLoop(*event_board.value()));
    const auto baseline = event_board.value()->prepareDeferredPurePrefix(8U);
    ASSERT_TRUE(baseline);
    ASSERT_GE(baseline->count, 2U);
    ASSERT_TRUE(event_board.value()->eventLoop().scheduleAt(
        baseline->completion_times_ns[1U], [] {}));
    EXPECT_FALSE(event_board.value()->prepareDeferredPurePrefix(8U));

    auto tick_board = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(tick_board);
    ASSERT_TRUE(installAndWarmJitLoop(*tick_board.value()));
    const auto tick_baseline = tick_board.value()->prepareDeferredPurePrefix(8U);
    ASSERT_TRUE(tick_baseline);
    ASSERT_GE(tick_baseline->count, 2U);
    const auto cycles_to_boundary = tick_baseline->cumulative_cycles[1U];
    ASSERT_GT(cycles_to_boundary, 0U);
    ASSERT_TRUE(tick_board.value()->memory().write32(
        0xe000e014U, static_cast<std::uint32_t>(cycles_to_boundary - 1U)));
    ASSERT_TRUE(tick_board.value()->memory().write32(0xe000e010U, 7U));
    EXPECT_FALSE(tick_board.value()->prepareDeferredPurePrefix(8U));
}

TEST(BoardTest, PureJitBlocksMatchExactAcrossFlashTimingChanges) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto jit = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && jit);
    ASSERT_TRUE(installAndWarmJitLoop(*exact.value()));
    ASSERT_TRUE(installAndWarmJitLoop(*jit.value()));

    fil::sim::BoardRunOptions options;
    options.max_instructions = 37U; // Includes branches and a partial final block.
    options.duration_ns = 0U;
    // Rewrite ACR between spans to exercise generation invalidation, ART on
    // sequential fetches, taken branches, and the zero-latency fast path.
    for (const std::uint32_t acr : {4U, 4U | (1U << 8U), 2U | (1U << 9U), 0U, 3U}) {
        SCOPED_TRACE(acr);
        ASSERT_TRUE(exact.value()->memory().write32(0x40022000U, acr));
        ASSERT_TRUE(jit.value()->memory().write32(0x40022000U, acr));
        options.enable_jit = false;
        const auto reference = exact.value()->run(options);
        options.enable_jit = true;
        const auto accelerated = jit.value()->run(options);
        EXPECT_EQ(accelerated.reason, reference.reason);
        EXPECT_EQ(accelerated.instructions, reference.instructions);
        EXPECT_EQ(accelerated.cycles, reference.cycles);
        EXPECT_EQ(accelerated.time_ns, reference.time_ns);
        EXPECT_TRUE(fil::cpu::bitwiseEqual(jit.value()->cpu().state(), exact.value()->cpu().state()));
    }
}

TEST(BoardTest, SingleInstructionDispatchMatchesWithFlashWaits) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto jit = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && jit);
    ASSERT_TRUE(exact.value()->memory().write32(0x40022000U, 2U));
    ASSERT_TRUE(jit.value()->memory().write32(0x40022000U, 2U));
    ASSERT_TRUE(installAndWarmJitLoop(*exact.value()));
    ASSERT_TRUE(installAndWarmJitLoop(*jit.value()));
    const std::uint32_t target = exact.value()->cpu().state().r[15] + 6U;

    fil::sim::BoardRunOptions options;
    options.max_instructions = 10U;
    options.duration_ns = 0U;
    options.stop_address = target; // Forces exact one-instruction dispatch.
    options.enable_jit = false;
    const auto reference = exact.value()->run(options);
    options.enable_jit = true;
    const auto accelerated = jit.value()->run(options);

    EXPECT_EQ(accelerated.reason, reference.reason);
    EXPECT_EQ(accelerated.instructions, reference.instructions);
    EXPECT_EQ(accelerated.cycles, reference.cycles);
    EXPECT_EQ(accelerated.time_ns, reference.time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(jit.value()->cpu().state(), exact.value()->cpu().state()));
}

TEST(BoardTest, JitPreservesScheduledEventAndDeadlineBoundaries) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto jit = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && jit);
    ASSERT_TRUE(installAndWarmJitLoop(*exact.value()));
    ASSERT_TRUE(installAndWarmJitLoop(*jit.value()));
    std::uint32_t exact_observed = 0U;
    std::uint32_t jit_observed = 0U;
    static_cast<void>(exact.value()->eventLoop().scheduleAt(100U, [&] {
        exact_observed = exact.value()->cpu().state().r[0];
        exact.value()->cpu().state().r[0] += 10U;
    }));
    static_cast<void>(jit.value()->eventLoop().scheduleAt(100U, [&] {
        jit_observed = jit.value()->cpu().state().r[0];
        jit.value()->cpu().state().r[0] += 10U;
    }));
    fil::sim::BoardRunOptions options;
    options.max_instructions = 1'000U;
    options.duration_ns = 1'001U;
    options.enable_jit = false;
    const auto reference = exact.value()->run(options);
    options.enable_jit = true;
    const auto result = jit.value()->run(options);
    EXPECT_EQ(jit_observed, exact_observed);
    EXPECT_EQ(result.reason, reference.reason);
    EXPECT_EQ(result.instructions, reference.instructions);
    EXPECT_EQ(result.cycles, reference.cycles);
    EXPECT_EQ(result.time_ns, reference.time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(jit.value()->cpu().state(), exact.value()->cpu().state()));
}

TEST(BoardTest, JitStopsBeforeInteriorTargetAndHonorsSmallBudget) {
    for (const bool stop_at_target : {false, true}) {
        auto board = fil::sim::Board::load(fixtureBoard());
        ASSERT_TRUE(board);
        ASSERT_TRUE(installAndWarmJitLoop(*board.value()));
        const auto start = board.value()->cpu().state().r[15];
        fil::sim::BoardRunOptions options;
        options.duration_ns = 0U;
        options.max_instructions = stop_at_target ? 100U : 2U;
        options.enable_jit = true;
        if (stop_at_target) options.stop_address = start + 2U;
        const auto result = board.value()->run(options);
        EXPECT_EQ(result.reason, stop_at_target
            ? fil::sim::BoardStopReason::target_reached
            : fil::sim::BoardStopReason::instruction_budget);
        EXPECT_EQ(result.instructions, stop_at_target ? 1U : 2U);
        EXPECT_EQ(board.value()->cpu().state().r[15], start + (stop_at_target ? 2U : 4U));
    }
}

TEST(BoardTest, JitTimesMmioAfterCommittedAluPrefix) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto jit = fil::sim::Board::load(fixtureBoard());
    ASSERT_TRUE(exact && jit);
    ASSERT_TRUE(installAndWarmJitLoop(*exact.value(), true));
    ASSERT_TRUE(installAndWarmJitLoop(*jit.value(), true));
    ASSERT_TRUE(exact.value()->memory().write32(0xe0001000U, 1U));
    ASSERT_TRUE(jit.value()->memory().write32(0xe0001000U, 1U));
    fil::sim::BoardRunOptions options;
    options.max_instructions = 19U;
    options.duration_ns = 0U;
    options.enable_jit = false;
    const auto reference = exact.value()->run(options);
    options.enable_jit = true;
    const auto result = jit.value()->run(options);
    EXPECT_EQ(result.instructions, reference.instructions);
    EXPECT_EQ(result.cycles, reference.cycles);
    EXPECT_EQ(result.time_ns, reference.time_ns);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(jit.value()->cpu().state(), exact.value()->cpu().state()));
    EXPECT_GT(jit.value()->cpu().state().r[2], 0U);
}

TEST(BoardTest, LoopBatchingMatchesExactBoardExecution) {
    auto exact = fil::sim::Board::load(fixtureBoard());
    auto batched = fil::sim::Board::load(fixtureBoard());
    EXPECT_TRUE(exact.hasValue() && batched.hasValue())
        << "loads boards for standalone batching equivalence";
    if (!exact || !batched) return;
    EXPECT_TRUE(installIdleLoop(*exact.value()) && installIdleLoop(*batched.value()))
        << "installs standalone idle loops";
    exact.value()->trace().setEnabled(false);
    batched.value()->trace().setEnabled(false);

    fil::sim::BoardRunOptions exact_options;
    exact_options.max_instructions = 10'000U;
    exact_options.duration_ns = 0U;
    exact_options.detect_spin = false;
    auto batched_options = exact_options;

    const auto exact_result = exact.value()->run(exact_options);
    const auto batched_result = batched.value()->run(batched_options);
    const auto& exact_state = exact.value()->cpu().state();
    const auto& batched_state = batched.value()->cpu().state();
    EXPECT_TRUE(exact_result.reason == fil::sim::BoardStopReason::instruction_budget &&
                batched_result.reason == exact_result.reason &&
                batched_result.instructions == exact_result.instructions &&
                batched_result.cycles == exact_result.cycles &&
                batched_result.time_ns == exact_result.time_ns)
        << "standalone batching preserves limits and logical time";
    EXPECT_TRUE(batched_state.r == exact_state.r && batched_state.xpsr == exact_state.xpsr &&
                batched_state.s == exact_state.s &&
                batched_state.instruction_address == exact_state.instruction_address)
        << "standalone batching preserves final CPU state";
}

TEST(BoardTest, SpinDetectionTakesPriorityOverBatching) {
    auto board = fil::sim::Board::load(fixtureBoard());
    if (!board) {
        EXPECT_TRUE(false) << "loads board for spin detection";
        return;
    }
    EXPECT_TRUE(installIdleLoop(*board.value())) << "installs idle loop for spin detection";
    board.value()->trace().setEnabled(false);

    fil::sim::BoardRunOptions options;
    options.max_instructions = 1'000U;
    options.duration_ns = 0U;
    options.detect_spin = true;
    options.spin_threshold = 20U;
    const auto result = board.value()->run(options);
    EXPECT_TRUE(result.reason == fil::sim::BoardStopReason::spin_detected &&
                result.instructions >= options.spin_threshold &&
                result.instructions < options.max_instructions)
        << "spin diagnosis stops instead of batching through the loop";
}

TEST(BoardTest, StopsAtRequestedAddress) {
    auto board = fil::sim::Board::load(fixtureBoard());
    if (!board) {
        EXPECT_TRUE(false) << "loads board for stop-address test";
        return;
    }
    fil::sim::BoardRunOptions options;
    options.max_instructions = 20;
    options.duration_ns = 0;
    options.stop_address = 0x0800000cU;
    const auto result = board.value()->run(options);
    EXPECT_TRUE(result.reason == fil::sim::BoardStopReason::target_reached)
        << "stops before requested PC";
}

TEST(BoardTest, ProducesByteIdenticalTraceForRepeatedRuns) {
    auto first = fil::sim::Board::load(fixtureBoard());
    auto second = fil::sim::Board::load(fixtureBoard());
    EXPECT_TRUE(first.hasValue() && second.hasValue()) << "loads two deterministic trace boards";
    if (!first || !second) return;
    fil::sim::BoardRunOptions options;
    options.max_instructions = 20;
    options.duration_ns = 0;
    options.detect_spin = false;
    options.trace_instructions = true;
    const auto first_result = first.value()->run(options);
    const auto second_result = second.value()->run(options);
    std::ostringstream first_trace;
    std::ostringstream second_trace;
    first.value()->trace().writeJsonLines(first_trace);
    second.value()->trace().writeJsonLines(second_trace);
    EXPECT_TRUE(first_result.reason == second_result.reason &&
                first_result.instructions == second_result.instructions)
        << "repeated fixture runs reach the same boundary";
    EXPECT_TRUE(first_trace.str() == second_trace.str())
        << "repeated fixture runs produce byte-identical normalized traces";
}

} // namespace
