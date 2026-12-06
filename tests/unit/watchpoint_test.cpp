#include "fil/sim/board.hpp"
#include "fil/debug/watchpoints.hpp"

#include "../fixture_support.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using fil::sim::Board;
using fil::sim::BoardRunOptions;
using fil::sim::BoardStopReason;
using fil::sim::Watchpoint;

std::unique_ptr<Board> loadFixture() {
    auto board = Board::load(fil::test::fixtureBoardConfig());
    if (!board) return nullptr;
    return std::move(board.value());
}

/// @brief Installs Thumb code at the reset vector and seeds the registers.
bool install(Board& board, const std::vector<std::uint8_t>& code,
             const std::uint32_t r0 = 0U, const std::uint32_t r1 = 0U) {
    board.cpu().state().r[0] = r0;
    board.cpu().state().r[1] = r1;
    return board.memory().loadBytes(board.cpu().state().r[15], code).hasValue();
}

BoardRunOptions optionsFor(const std::span<const Watchpoint> watchpoints) {
    BoardRunOptions options;
    options.max_instructions = 100U;
    options.duration_ns = 0U;
    options.detect_spin = false;
    options.watchpoints = watchpoints;
    return options;
}

} // namespace

TEST(WatchpointTest, FiresOnStoreAfterTheAccessingInstruction) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    const std::uint32_t start = board->cpu().state().r[15];
    // str r0, [r1]; b .
    ASSERT_TRUE(install(*board, {0x08U, 0x60U, 0xfeU, 0xe7U}, 0xdeadbeefU, 0x20000000U));
    const Watchpoint watchpoints[]{Watchpoint{0x20000000U, 4U, Watchpoint::Access::write}};

    const auto result = board->run(optionsFor(watchpoints));

    EXPECT_EQ(result.reason, BoardStopReason::watchpoint);
    ASSERT_TRUE(result.watchpoint.has_value());
    EXPECT_EQ(result.watchpoint->address, 0x20000000U);
    EXPECT_TRUE(result.watchpoint->write);
    EXPECT_EQ(result.instructions, 1U) << "stops after the store retires";
    EXPECT_EQ(board->cpu().state().r[15], start + 2U);
    EXPECT_EQ(board->memory().read32(0x20000000U).value(), 0xdeadbeefU);
}

TEST(WatchpointTest, WriteWatchpointIgnoresLoads) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    // ldr r2, [r1]; b .
    ASSERT_TRUE(install(*board, {0x0aU, 0x68U, 0xfeU, 0xe7U}, 0U, 0x20000000U));
    const Watchpoint watchpoints[]{Watchpoint{0x20000000U, 4U, Watchpoint::Access::write}};

    const auto result = board->run(optionsFor(watchpoints));

    EXPECT_EQ(result.reason, BoardStopReason::instruction_budget);
    EXPECT_FALSE(result.watchpoint.has_value());
    EXPECT_EQ(result.instructions, 100U);
}

TEST(WatchpointTest, ReadWatchpointFiresOnLoadsOnly) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    // ldr r2, [r1]; b .
    ASSERT_TRUE(install(*board, {0x0aU, 0x68U, 0xfeU, 0xe7U}, 0U, 0x20000000U));
    const Watchpoint watchpoints[]{Watchpoint{0x20000000U, 4U, Watchpoint::Access::read}};

    const auto result = board->run(optionsFor(watchpoints));

    EXPECT_EQ(result.reason, BoardStopReason::watchpoint);
    ASSERT_TRUE(result.watchpoint.has_value());
    EXPECT_FALSE(result.watchpoint->write);
    EXPECT_EQ(result.instructions, 1U);
}

TEST(WatchpointTest, AccessWatchpointFiresOnStores) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    // str r0, [r1]; b .
    ASSERT_TRUE(install(*board, {0x08U, 0x60U, 0xfeU, 0xe7U}, 0x11223344U, 0x20000000U));
    const Watchpoint watchpoints[]{Watchpoint{0x20000000U, 4U, Watchpoint::Access::access}};

    const auto result = board->run(optionsFor(watchpoints));

    EXPECT_EQ(result.reason, BoardStopReason::watchpoint);
    EXPECT_TRUE(result.watchpoint->write);
}

TEST(WatchpointTest, FiresOnMmioStore) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    // str r0, [r1]; b .
    ASSERT_TRUE(install(*board, {0x08U, 0x60U, 0xfeU, 0xe7U}, 0x1U, 0x48000000U));
    const Watchpoint watchpoints[]{Watchpoint{0x48000000U, 4U, Watchpoint::Access::write}};

    const auto result = board->run(optionsFor(watchpoints));

    EXPECT_EQ(result.reason, BoardStopReason::watchpoint)
        << "peripheral stores are visible to watchpoints";
    EXPECT_TRUE(result.watchpoint->write);
    EXPECT_EQ(result.instructions, 1U);
}

TEST(WatchpointTest, HonourRangeOverlap) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    // str r0, [r1]; b .
    ASSERT_TRUE(install(*board, {0x08U, 0x60U, 0xfeU, 0xe7U}, 0xaabbccddU, 0x20000000U));
    const Watchpoint watchpoints[]{Watchpoint{0x20000002U, 2U, Watchpoint::Access::write}};

    const auto result = board->run(optionsFor(watchpoints));

    EXPECT_EQ(result.reason, BoardStopReason::watchpoint);
    EXPECT_EQ(result.watchpoint->address, 0x20000002U);
}

TEST(WatchpointTest, DisabledWatchpointsDoNotStop) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    // str r0, [r1]; b .
    ASSERT_TRUE(install(*board, {0x08U, 0x60U, 0xfeU, 0xe7U}, 0U, 0x20000000U));

    const auto result = board->run(optionsFor({}));

    EXPECT_EQ(result.reason, BoardStopReason::instruction_budget);
    EXPECT_FALSE(result.watchpoint.has_value());
}

TEST(RichWatchpointTest, ValuePredicateEmitsCompleteTriggerAndLatchesStop) {
    fil::debug::WatchpointController controller;
    const auto index = controller.add(fil::debug::WatchpointSpec{
        0x20000000U, 4U, fil::sim::Watchpoint::Access::write,
        fil::debug::WatchpointValuePredicate{0x1234U, 0xffffU}, true, 0U,
    });

    fil::debug::WatchpointAccess ignored{1U, 0x08000010U, 0x20000000U, 4U, true,
        0U, 0x9999U};
    EXPECT_FALSE(controller.observe(ignored)) << "predicate mismatch does not trigger";

    fil::debug::WatchpointAccess matched{5U, 0x08000012U, 0x20000002U, 2U, true,
        0xaaaaU, 0x1234U};
    const auto trigger = controller.observe(matched);
    ASSERT_TRUE(trigger.has_value());
    EXPECT_EQ(trigger->time_ns, 5U);
    EXPECT_EQ(trigger->pc, 0x08000012U);
    EXPECT_EQ(trigger->address, 0x20000002U);
    EXPECT_EQ(trigger->old_value, 0xaaaaU);
    EXPECT_EQ(trigger->new_value, 0x1234U);
    EXPECT_TRUE(trigger->write);
    EXPECT_EQ(trigger->watchpoint, index);
    EXPECT_TRUE(trigger->stopped);
    EXPECT_TRUE(controller.stopped());

    fil::sim::TraceRecorder trace;
    fil::debug::recordWatchpoint(trace, "cpu.watch", *trigger);
    ASSERT_EQ(trace.records().size(), 1U);
    EXPECT_EQ(trace.records()[0].type, "watchpoint");
    EXPECT_EQ(trace.records()[0].time_ns, 5U);
    const auto field = [&](const std::string_view name) -> std::string {
        const auto found = std::find_if(trace.records()[0].fields.begin(),
            trace.records()[0].fields.end(),
            [&](const auto& item) { return item.first == name; });
        return found == trace.records()[0].fields.end() ? std::string{} : found->second;
    };
    EXPECT_EQ(field("pc"), "0x08000012");
    EXPECT_EQ(field("address"), "0x20000002");
    EXPECT_EQ(field("access"), "write");
    EXPECT_EQ(field("old"), "0x000000000000aaaa");
    EXPECT_EQ(field("new"), "0x0000000000001234");

    EXPECT_FALSE(controller.observe(matched)) << "a latched stop ignores later accesses";
    controller.resume();
    EXPECT_FALSE(controller.stopped());
    EXPECT_TRUE(controller.observe(matched).has_value()) << "resume re-arms the watchpoint";
}

TEST(RichWatchpointTest, HonoursAccessKindWidthAndTriggerLimit) {
    fil::debug::WatchpointController controller;
    static_cast<void>(controller.add(fil::debug::WatchpointSpec{
        0x20000000U, 4U, fil::sim::Watchpoint::Access::read, std::nullopt, false, 0U,
    }));
    static_cast<void>(controller.add(fil::debug::WatchpointSpec{
        0x30000000U, 2U, fil::sim::Watchpoint::Access::access, std::nullopt, false, 1U,
    }));

    fil::debug::WatchpointAccess store{1U, 10U, 0x20000000U, 4U, true, 0U, 0U};
    EXPECT_FALSE(controller.observe(store)) << "read watchpoints ignore stores";

    fil::debug::WatchpointAccess load{2U, 11U, 0x20000003U, 1U, false, 0U, 0x55U};
    auto trigger = controller.observe(load);
    ASSERT_TRUE(trigger.has_value());
    EXPECT_FALSE(trigger->write);
    EXPECT_FALSE(trigger->stopped) << "non-stopping specs still report a trigger";
    EXPECT_FALSE(controller.stopped());

    fil::debug::WatchpointAccess access{3U, 12U, 0x30000001U, 1U, false, 0U, 0U};
    EXPECT_TRUE(controller.observe(access).has_value());
    EXPECT_FALSE(controller.observe(access).has_value())
        << "maximum_triggers caps diagnostics for one spec";
}

TEST(RichWatchpointTest, BoardStopsOnMatchingStoreAndReportsOldAndNewValues) {
    auto board = loadFixture();
    ASSERT_NE(board, nullptr);
    constexpr std::uint32_t address = 0x20000004U;
    constexpr std::uint32_t value = 0x1122335aU;
    const auto pc = board->cpu().state().r[15];
    // STRB r0, [r1]; STR r0, [r1]; NOP.
    ASSERT_TRUE(install(*board, {0x08U, 0x70U, 0x08U, 0x60U, 0x00U, 0xbfU}, value, address));
    ASSERT_TRUE(board->memory().write32(address, 0xffffffffU));

    fil::debug::WatchpointController controller;
    controller.add({address - 4U, 8U, Watchpoint::Access::write,
        fil::debug::WatchpointValuePredicate{0x5aU, 0xffU}, true, 0U, std::uint8_t{4}});
    auto options = optionsFor({});
    options.watchpoint_controller = &controller;
    const auto result = board->run(options);
    EXPECT_EQ(result.reason, BoardStopReason::watchpoint);
    EXPECT_EQ(result.instructions, 2U);
    EXPECT_EQ(board->cpu().state().r[15], pc + 4U);
    EXPECT_EQ(board->memory().read32(address).value(), value);

    const auto& record = board->trace().records().back();
    EXPECT_EQ(record.type, "watchpoint");
    EXPECT_EQ(record.time_ns, result.time_ns);
    EXPECT_NE(std::find(record.fields.begin(), record.fields.end(),
                        fil::sim::TraceField{"old", "0x00000000ffffff5a"}), record.fields.end());
    EXPECT_NE(std::find(record.fields.begin(), record.fields.end(),
                        fil::sim::TraceField{"new", "0x000000001122335a"}), record.fields.end());
    EXPECT_EQ(board->run(options).instructions, 0U);
    controller.resume();
    options.max_instructions = 1U;
    EXPECT_EQ(board->run(options).instructions, 1U);
}

TEST(RichWatchpointTest, ConvertsStoppingSpecsToBoardWatchpoints) {
    fil::debug::WatchpointController controller;
    static_cast<void>(controller.add(fil::debug::WatchpointSpec{
        0x20000000U, 4U, fil::sim::Watchpoint::Access::write, std::nullopt, true, 0U,
    }));
    static_cast<void>(controller.add(fil::debug::WatchpointSpec{
        0x20000010U, 2U, fil::sim::Watchpoint::Access::read, std::nullopt, false, 0U,
    }));

    const auto board_watchpoints = controller.boardWatchpoints();
    ASSERT_EQ(board_watchpoints.size(), 1U);
    EXPECT_EQ(board_watchpoints[0].address, 0x20000000U);
    EXPECT_EQ(board_watchpoints[0].length, 4U);
    EXPECT_EQ(board_watchpoints[0].access, fil::sim::Watchpoint::Access::write);
}
