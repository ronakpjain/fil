#include "fil/debug/live_gdb.hpp"

#include "fil/debug/gdb_server.hpp"
#include "fil/sim/board.hpp"

#include "../board_fixture.hpp"
#include "../packet_transport.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace {
using fil::debug::LiveGdbSession;
using fil::test::expectReplies;
using fil::test::repliesOf;

class ScriptedTransport final : public fil::test::PacketTransport {
public:
    void reportEndOfInput() { report_eof_pending_ = true; }
    bool inputPending() override { return report_eof_pending_ || !input_.empty(); }

private:
    bool report_eof_pending_{false};
};

class LiveGdbTest : public fil::test::BoardFixture {
protected:
    ScriptedTransport transport;
};

/** @brief Runs every scripted packet through one live session. */
std::vector<std::string> runLive(
    fil::sim::Board& board, ScriptedTransport& transport, const bool running ) {
    LiveGdbSession session(board, transport);
    session.service(running);
    return repliesOf(transport.output());
}
} // namespace

TEST_F(LiveGdbTest, ServesIdentificationAndTargetDescription) {
    transport.sendAll({"?", "qSupported:multiprocess+", "qXfer:features:read:target.xml:0,5", "qfThreadInfo",
        "qsThreadInfo", "qAttached", "qOffsets", "vMustReplyEmpty"});

    const auto replies = runLive(*board, transport, false);
    ASSERT_GE(replies.size(), 8U);
    EXPECT_EQ(replies[0], "S05");
    EXPECT_NE(replies[1].find("qXfer:features:read+"), std::string::npos);
    EXPECT_NE(replies[1].find("QStartNoAckMode+"), std::string::npos);
    expectReplies(replies, 2U, {"m<?xml", "m1", "l", "1", "Text=0;Data=0;Bss=0", ""});
}

TEST_F(LiveGdbTest, ReadsRegistersAndMemoryWhileRunning) {
    board->cpu().state().r[0] = 0x12345678U;
    ASSERT_TRUE(board->memory().write32(0x20000000U, 0xa5a5a5a5U).hasValue());
    transport.sendAll({"g", "p0", "m20000000,4"});

    const auto replies = runLive(*board, transport, true);
    ASSERT_GE(replies.size(), 3U);
    EXPECT_EQ(replies[0].size(), 448U);
    EXPECT_EQ(replies[0].substr(0U, 8U), "78563412");
    expectReplies(replies, 1U, {"78563412", "a5a5a5a5"});
}

TEST_F(LiveGdbTest, RefusesMmioReadsWhileRunning) {
    transport.sendAll({"m40021000,4", "m20000000,4"});

    const auto replies = runLive(*board, transport, true);
    ASSERT_GE(replies.size(), 2U);
    EXPECT_EQ(replies[0], "E01") << "peripheral reads would perturb the target";
    EXPECT_EQ(replies[1], "00000000") << "RAM stays readable while running";
}

TEST_F(LiveGdbTest, AllowsMmioReadsWhenStopped) {
    transport.send("m40021000,4");

    const auto replies = runLive(*board, transport, false);
    ASSERT_GE(replies.size(), 1U);
    EXPECT_EQ(replies[0].find("E01"), std::string::npos);
    EXPECT_EQ(replies[0].size(), 8U) << "register block reads are served while stopped";
}

TEST_F(LiveGdbTest, RefusesEveryWriteAndControlRequest) {
    const auto before = board->cpu().state().r[0];
    const auto before_memory = board->memory().read32(0x20000000U).value();
    transport.sendAll({"M20000000,4:aabbccdd", "X20000000,1:Z", "P0=efbeadde", "G" + std::string(448U, '0'), "c",
        "s", "vCont;c", "Z0,8000012,2", "z0,8000012,2", "R00", "qRcmd,7265736574", "k"});

    const auto replies = runLive(*board, transport, true);
    ASSERT_GE(replies.size(), 12U);
    expectReplies(replies, 0U, {"E01", "E01", "E01", "E01", "E01", "E01", "E01", "E01", "E01", "E01", "", "E01"});
    EXPECT_EQ(board->cpu().state().r[0], before);
    EXPECT_EQ(board->memory().read32(0x20000000U).value(), before_memory);
}

TEST_F(LiveGdbTest, DetachClosesOnlyTheLiveSession) {
    transport.send("D");

    LiveGdbSession session(*board, transport);
    session.service(false);
    const auto replies = repliesOf(transport.output());
    ASSERT_GE(replies.size(), 1U);
    EXPECT_EQ(replies[0], "OK");
    EXPECT_TRUE(session.closed());
}

TEST_F(LiveGdbTest, EndOfInputClosesTheSession) {
    transport.sendAll({"?", "m20000000,4"});

    LiveGdbSession session(*board, transport);
    session.service(false);
    EXPECT_FALSE(session.closed());
    transport.reportEndOfInput();
    session.service(false);
    EXPECT_TRUE(session.closed()) << "an exhausted transport ends the live session";
}
