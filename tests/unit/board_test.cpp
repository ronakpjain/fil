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
    board.cpu().state() = initial;
    board.cpu().state().r[1] = 0xe0001004U;
    return fil::cpu::NativeJit::hostSupported();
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
    if (fil::cpu::NativeJit::hostSupported()) {
        EXPECT_GT(hinted_board->cpu().jitStats().native_instructions, 0U);
    }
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
