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
using fil::test::repliesOf;

class ScriptedTransport final : public fil::test::PacketTransport {
public:
    void reportEndOfInput() { report_eof_pending_ = true; }
    bool inputPending() override { return report_eof_pending_ || !input_.empty(); }

private:
    bool report_eof_pending_{false};
};

using LiveGdbTest = fil::test::BoardFixture;

/** @brief Runs every scripted packet through one live session. */
std::vector<std::string> runLive(
    fil::sim::Board& board, ScriptedTransport& transport, const bool running ) {
    LiveGdbSession session(board, transport);
    session.service(running);
    return repliesOf(transport.output());
}
} // namespace

TEST_F(LiveGdbTest, ServesIdentificationAndTargetDescription) {
    ScriptedTransport transport;
    transport.send("?");
    transport.send("qSupported:multiprocess+");
    transport.send("qXfer:features:read:target.xml:0,5");
    transport.send("qfThreadInfo");
    transport.send("qsThreadInfo");
    transport.send("qAttached");
    transport.send("qOffsets");
    transport.send("vMustReplyEmpty");

    const auto replies = runLive(*board, transport, false);
    ASSERT_GE(replies.size(), 8U);
    EXPECT_EQ(replies[0], "S05");
    EXPECT_NE(replies[1].find("qXfer:features:read+"), std::string::npos);
    EXPECT_NE(replies[1].find("QStartNoAckMode+"), std::string::npos);
    EXPECT_EQ(replies[2], "m<?xml");
    EXPECT_EQ(replies[3], "m1");
    EXPECT_EQ(replies[4], "l");
    EXPECT_EQ(replies[5], "1");
    EXPECT_EQ(replies[6], "Text=0;Data=0;Bss=0");
    EXPECT_EQ(replies[7], "");
}

TEST_F(LiveGdbTest, ReadsRegistersAndMemoryWhileRunning) {
    board->cpu().state().r[0] = 0x12345678U;
    ASSERT_TRUE(board->memory().write32(0x20000000U, 0xa5a5a5a5U).hasValue());
    ScriptedTransport transport;
    transport.send("g");
    transport.send("p0");
    transport.send("m20000000,4");

    const auto replies = runLive(*board, transport, true);
    ASSERT_GE(replies.size(), 3U);
    EXPECT_EQ(replies[0].size(), 448U);
    EXPECT_EQ(replies[0].substr(0U, 8U), "78563412");
    EXPECT_EQ(replies[1], "78563412");
    EXPECT_EQ(replies[2], "a5a5a5a5");
}

TEST_F(LiveGdbTest, RefusesMmioReadsWhileRunning) {
    ScriptedTransport transport;
    transport.send("m40021000,4");
    transport.send("m20000000,4");

    const auto replies = runLive(*board, transport, true);
    ASSERT_GE(replies.size(), 2U);
    EXPECT_EQ(replies[0], "E01") << "peripheral reads would perturb the target";
    EXPECT_EQ(replies[1], "00000000") << "RAM stays readable while running";
}

TEST_F(LiveGdbTest, AllowsMmioReadsWhenStopped) {
    ScriptedTransport transport;
    transport.send("m40021000,4");

    const auto replies = runLive(*board, transport, false);
    ASSERT_GE(replies.size(), 1U);
    EXPECT_EQ(replies[0].find("E01"), std::string::npos);
    EXPECT_EQ(replies[0].size(), 8U) << "register block reads are served while stopped";
}

TEST_F(LiveGdbTest, RefusesEveryWriteAndControlRequest) {
    const auto before = board->cpu().state().r[0];
    const auto before_memory = board->memory().read32(0x20000000U).value();
    ScriptedTransport transport;
    transport.send("M20000000,4:aabbccdd");
    transport.send("X20000000,1:Z");
    transport.send("P0=efbeadde");
    transport.send("G" + std::string(448U, '0'));
    transport.send("c");
    transport.send("s");
    transport.send("vCont;c");
    transport.send("Z0,8000012,2");
    transport.send("z0,8000012,2");
    transport.send("R00");
    transport.send("qRcmd,7265736574");
    transport.send("k");

    const auto replies = runLive(*board, transport, true);
    ASSERT_GE(replies.size(), 12U);
    EXPECT_EQ(replies[0], "E01");
    EXPECT_EQ(replies[1], "E01");
    EXPECT_EQ(replies[2], "E01");
    EXPECT_EQ(replies[3], "E01");
    EXPECT_EQ(replies[4], "E01");
    EXPECT_EQ(replies[5], "E01");
    EXPECT_EQ(replies[6], "E01");
    EXPECT_EQ(replies[7], "E01");
    EXPECT_EQ(replies[8], "E01");
    EXPECT_EQ(replies[9], "E01");
    EXPECT_EQ(replies[10], "");
    EXPECT_EQ(replies[11], "E01");
    EXPECT_EQ(board->cpu().state().r[0], before);
    EXPECT_EQ(board->memory().read32(0x20000000U).value(), before_memory);
}

TEST_F(LiveGdbTest, DetachClosesOnlyTheLiveSession) {
    ScriptedTransport transport;
    transport.send("D");

    LiveGdbSession session(*board, transport);
    session.service(false);
    const auto replies = repliesOf(transport.output());
    ASSERT_GE(replies.size(), 1U);
    EXPECT_EQ(replies[0], "OK");
    EXPECT_TRUE(session.closed());
}

TEST_F(LiveGdbTest, EndOfInputClosesTheSession) {
    ScriptedTransport transport;
    transport.send("?");
    transport.send("m20000000,4");

    LiveGdbSession session(*board, transport);
    session.service(false);
    EXPECT_FALSE(session.closed());
    transport.reportEndOfInput();
    session.service(false);
    EXPECT_TRUE(session.closed()) << "an exhausted transport ends the live session";
}
