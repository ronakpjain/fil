#include "fil/devices/can_bus.hpp"
#include "fil/sim/event_loop.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <array>
#include <string>
#include <string_view>
#include <limits>
#include <vector>
#include <thread>
#include <algorithm>

namespace {


fil::devices::CanFrame makeFrame(const std::uint32_t id, const std::uint8_t dlc = 0U) {
    fil::devices::CanFrame frame;
    frame.id = id;
    frame.dlc = dlc;
    return frame;
}

/** @brief Attaches a node that ignores received frames. */
auto attachSilent(fil::devices::VirtualCanBus& bus, const std::string_view name) {
    return bus.attach(std::string(name), false, [](const auto&, auto) {});
}

/** @brief Timed bus wired to its own event loop. */
struct TimedBusRig {
    fil::sim::EventLoop loop;
    fil::devices::VirtualCanBus bus;
    explicit TimedBusRig(const std::string_view name, const std::uint32_t bitrate = 500'000U,
                         const std::size_t capacity = 8U)
        : bus(std::string(name), bitrate,
              fil::devices::VirtualCanBus::DeliveryMode::timed, capacity) {
        bus.setEventLoop(&loop);
    }
};

TEST(CanBusTest, BroadcastsDeterministically) {
    fil::devices::VirtualCanBus bus("vehicle");
    std::vector<std::int32_t> deliveries;
    std::vector<fil::devices::CanTraceRecord> trace;
    bus.setTraceCallback([&](const auto& record) { trace.push_back(record); });
    const auto first = bus.attach("first", false, [&](const auto&, std::uint64_t) { deliveries.push_back(1); });
    const auto second = bus.attach("second", true, [&](const auto&, std::uint64_t) { deliveries.push_back(2); });
    EXPECT_TRUE(first && second) << "attaches virtual CAN nodes";
    if (!first || !second) return;

    auto frame = makeFrame(0x123U, 2U);
    frame.data[0] = 0xaaU;
    frame.data[1] = 0x55U;
    EXPECT_TRUE(bus.send(first.value(), frame, 100U).hasValue()) << "sends valid CAN frame";
    EXPECT_TRUE(deliveries == std::vector<std::int32_t>({2})) << "skips sender without loopback";
    EXPECT_TRUE(trace.size() == 2 && trace[0].sequence < trace[1].sequence)
        << "traces TX then RX in stable order";

    deliveries.clear();
    EXPECT_TRUE(bus.inject(frame, 200U).hasValue()) << "injects external CAN frame";
    EXPECT_TRUE(deliveries == std::vector<std::int32_t>({1, 2})) << "delivers injection in attachment order";
}

TEST(CanBusTest, DeliveryBarrierPrecedesObserversAndCanBeRestored) {
    fil::devices::VirtualCanBus bus("vehicle");
    std::vector<std::int32_t> order;
    const auto sender = bus.attach("sender", false, [](const auto&, std::uint64_t) {});
    const auto receiver = bus.attach("receiver", false,
        [&](const auto&, std::uint64_t) { order.push_back(3); });
    ASSERT_TRUE(sender);
    ASSERT_TRUE(receiver);
    bus.setTraceCallback([&](const auto&) { order.push_back(2); });
    auto original = bus.exchangeDeliveryBarrier([&](const auto time) {
        EXPECT_EQ(time, 100U);
        order.push_back(1);
    });
    EXPECT_FALSE(original);
    const auto frame = makeFrame(0x123U);
    EXPECT_FALSE(bus.send(999U, frame, 100U));
    EXPECT_TRUE(order.empty());
    ASSERT_TRUE(bus.send(sender.value(), frame, 100U));
    EXPECT_EQ(order, (std::vector<std::int32_t>{1, 2, 2, 3}));
    auto barrier = bus.exchangeDeliveryBarrier(std::move(original));
    EXPECT_TRUE(barrier);
    order.clear();
    ASSERT_TRUE(bus.inject(frame, 200U));
    EXPECT_EQ(order, (std::vector<std::int32_t>{2, 2, 2, 3}));
}

TEST(CanBusTest, CountsStuffedClassicFramesAndIncludesIntermission) {
    auto frame = makeFrame(0x123U, 7U);
    for (std::size_t i = 0; i < 7U; ++i) frame.data[i] = 0U;
    const auto standard = fil::devices::classicCanStuffedFrameBits(frame);
    ASSERT_TRUE(standard);
    // 90 stuffable bits (SOF..CRC) + 12 inserted stuff bits + 10 unstuffed tail
    // bits (CRC delimiter, ACK slot/delimiter, EOF). ISO 11898-1 §7.1.5.
    EXPECT_EQ(standard.value(), 112U);
    const auto duration = fil::devices::classicCanDurationNs(frame, 500'000U);
    ASSERT_TRUE(duration);
    EXPECT_EQ(duration.value(), 230'000U); // 112 frame bits + 3-bit intermission

    frame.extended = true;
    frame.id = 0x1234567U;
    const auto extended = fil::devices::classicCanStuffedFrameBits(frame);
    ASSERT_TRUE(extended);
    EXPECT_EQ(extended.value(), 132U);
    EXPECT_FALSE(fil::devices::classicCanDurationNs(frame, 0U));
    frame.fd = true;
    EXPECT_FALSE(fil::devices::classicCanStuffedFrameBits(frame));
}

TEST(CanBusTest, TimedBusArbitratesAndBoundsQueuedRequests) {
    TimedBusRig rig("timed", 500'000U, 2U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    std::vector<std::uint64_t> received;
    std::vector<fil::devices::CanTraceRecord> records;
    bus.setTraceCallback([&](const auto& record) { records.push_back(record); });
    const auto node = bus.attach("receiver", false,
        [&](const auto&, const auto time) { received.push_back(time); });
    ASSERT_TRUE(node);
    auto frame = makeFrame(0x123U, 7U);
    for (std::size_t i = 0; i < 7U; ++i) frame.data[i] = 0U;
    ASSERT_TRUE(bus.inject(frame, 0U));
    ASSERT_TRUE(bus.inject(frame, 0U));
    EXPECT_FALSE(bus.inject(frame, 0U));
    EXPECT_EQ(bus.queuedTransmissions(), 2U);
    EXPECT_TRUE(received.empty());
    static_cast<void>(loop.runDueEvents(223'999U));
    EXPECT_TRUE(received.empty());
    static_cast<void>(loop.runDueEvents(224'000U));
    ASSERT_EQ(received.size(), 1U);
    EXPECT_EQ(received[0], 224'000U);
    static_cast<void>(loop.runDueEvents(453'999U));
    ASSERT_EQ(received.size(), 1U);
    static_cast<void>(loop.runDueEvents(454'000U));
    ASSERT_EQ(received.size(), 2U);
    EXPECT_EQ(received[1], 454'000U);
    EXPECT_EQ(bus.queuedTransmissions(), 0U);
    ASSERT_EQ(records.size(), 5U); // rejected third request, two SOF and two EOF records.
    EXPECT_EQ(records[0].direction, fil::devices::CanTraceRecord::Direction::rejected);
    EXPECT_EQ(records[1].direction, fil::devices::CanTraceRecord::Direction::transmit);
    EXPECT_EQ(records[1].time_ns, 0U);
    EXPECT_EQ(records[2].direction, fil::devices::CanTraceRecord::Direction::receive);
    EXPECT_EQ(records[2].time_ns, 224'000U);
    EXPECT_EQ(records[3].direction, fil::devices::CanTraceRecord::Direction::transmit);
    EXPECT_EQ(records[3].time_ns, 230'000U);
}

TEST(CanBusTest, DetachingSenderCancelsItsInFlightFrame) {
    TimedBusRig rig("timed", 500'000U, 2U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    std::vector<std::uint64_t> received;
    const auto sender = bus.attach("sender", false, [](const auto&, const auto) {});
    ASSERT_TRUE(sender);
    ASSERT_TRUE(bus.attach("receiver", false,
        [&](const auto&, const auto at) { received.push_back(at); }));
    const auto frame = makeFrame(0x123U);
    ASSERT_TRUE(bus.send(sender.value(), frame, 0U));
    bus.detach(sender.value());
    static_cast<void>(loop.runDueEvents(1'000'000U));
    EXPECT_TRUE(received.empty());
    EXPECT_EQ(bus.queuedTransmissions(), 0U);
}

TEST(CanBusTest, SofCancellationCannotCompleteReplacementAtStaleEof) {
    for (const bool detach : {false, true}) {
        SCOPED_TRACE(detach);
        TimedBusRig rig("timed", 7U, 256U);
        auto& loop = rig.loop;
        auto& bus = rig.bus;
        const auto a = bus.attach("a", false, [](const auto&, auto) {});
        const auto b = bus.attach("b", false, [](const auto&, auto) {});
        ASSERT_TRUE(a && b);
        std::vector<std::uint64_t> received;
        ASSERT_TRUE(bus.attach("receiver", false,
            [&](const auto&, auto time) { received.push_back(time); }));
        const auto short_frame = makeFrame(0x123U);
        const auto long_frame = makeFrame(0x300U, 8U);
        const auto short_bits = fil::devices::classicCanStuffedFrameBits(short_frame);
        const auto long_bits = fil::devices::classicCanStuffedFrameBits(long_frame);
        ASSERT_TRUE(short_bits && long_bits);
        const auto stale_eof = short_bits.value() * 1'000'000'000ULL / 7U;
        const auto expected_eof = long_bits.value() * 1'000'000'000ULL / 7U;
        ASSERT_GT(expected_eof, stale_eof);
        std::uint32_t canceled_completions = 0U;
        std::vector<std::uint64_t> completions;
        bus.setTraceCallback([&](const auto& record) {
            if (record.direction == fil::devices::CanTraceRecord::Direction::transmit
                && record.node == "a") {
                if (detach) bus.detach(a.value());
                else bus.cancelSender(a.value());
                // Replacing the active sink must not destroy its callable mid-call.
                bus.setTraceCallback({});
                EXPECT_EQ(record.frame.id, short_frame.id);
            }
        });
        ASSERT_TRUE(bus.send(a.value(), short_frame, 0U,
            [&](auto, bool) { ++canceled_completions; }));
        ASSERT_TRUE(bus.send(b.value(), long_frame, 0U,
            [&](auto time, bool ok) { EXPECT_TRUE(ok); completions.push_back(time); }));
        static_cast<void>(loop.runDueEvents(stale_eof));
        EXPECT_TRUE(received.empty());
        EXPECT_TRUE(completions.empty());
        EXPECT_EQ(bus.queuedTransmissions(), 1U);
        EXPECT_EQ(loop.pending(), 1U);
        static_cast<void>(loop.runDueEvents(expected_eof));
        EXPECT_EQ(received, (std::vector<std::uint64_t>{expected_eof}));
        EXPECT_EQ(completions, (std::vector<std::uint64_t>{expected_eof}));
        EXPECT_EQ(canceled_completions, 0U);
        EXPECT_EQ(bus.queuedTransmissions(), 0U);
        EXPECT_EQ(loop.pending(), 0U);
    }
}

TEST(CanBusTest, ReceiveTraceMayDetachItsReceiver) {
    fil::devices::VirtualCanBus bus("immediate");
    std::uint32_t received = 0U;
    const auto receiver = bus.attach("receiver", false,
        [&](const auto&, auto) { ++received; });
    ASSERT_TRUE(receiver);
    bus.setTraceCallback([&](const auto& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::receive)
            bus.detach(receiver.value());
    });
    ASSERT_TRUE(bus.inject({}, 0U));
    EXPECT_EQ(received, 0U);
}

TEST(CanBusTest, TimedArbitrationOrdersSenderHeadsBeforeNextFrames) {
    struct ArbitrationCase {
        const char* label;
        bool external_injection;
    };
    const std::array<ArbitrationCase, 2> cases{{
        {"sender-heads", false},
        {"external-injection", true},
    }};
    for (const auto& arb_case : cases) {
        SCOPED_TRACE(arb_case.label);
        TimedBusRig rig("arb", 500'000U, 8U);
        auto& loop = rig.loop;
        auto& bus = rig.bus;
        std::vector<std::uint32_t> transmitted;
        bus.setTraceCallback([&](const auto& record) {
            if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
                transmitted.push_back(record.frame.id);
        });
        const auto head = makeFrame(0x300U);
        const auto next = makeFrame(0x001U);
        const auto first = makeFrame(0x200U);
        if (arb_case.external_injection) {
            const auto sender = attachSilent(bus, "firmware");
            ASSERT_TRUE(sender);
            ASSERT_TRUE(bus.inject(head, 0U));
            ASSERT_TRUE(bus.inject(next, 0U));
            ASSERT_TRUE(bus.send(sender.value(), first, 0U));
        } else {
            const auto a = attachSilent(bus, "a");
            const auto b = attachSilent(bus, "b");
            ASSERT_TRUE(a && b);
            ASSERT_TRUE(bus.send(a.value(), head, 0U));
            ASSERT_TRUE(bus.send(a.value(), next, 0U));
            ASSERT_TRUE(bus.send(b.value(), first, 0U));
        }
        static_cast<void>(loop.runDueEvents(10'000'000U));
        ASSERT_EQ(transmitted.size(), 3U);
        EXPECT_EQ(transmitted[0], 0x200U);
        EXPECT_EQ(transmitted[1], 0x300U); // second frame cannot overtake its head.
        EXPECT_EQ(transmitted[2], 0x001U);
    }
}

TEST(CanBusTest, TimedArbitrationPrefersStandardFormatOverExtended) {
    TimedBusRig rig("format", 500'000U, 4U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    std::vector<std::string> format_winners;
    const auto standard = attachSilent(bus, "standard");
    const auto extended = attachSilent(bus, "extended");
    ASSERT_TRUE(standard && extended);
    bus.setTraceCallback([&](const auto& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
            format_winners.push_back(record.node);
    });
    auto ext = makeFrame(0x123U << 18U);
    ext.extended = true;
    const auto std_frame = makeFrame(0x123U);
    ASSERT_TRUE(bus.send(extended.value(), ext, 0U));
    ASSERT_TRUE(bus.send(standard.value(), std_frame, 0U));
    static_cast<void>(loop.runDueEvents(2'000'000U));
    ASSERT_EQ(format_winners.size(), 2U);
    EXPECT_EQ(format_winners[0], "standard");
}

TEST(CanBusTest, TimedEqualIdTieUsesStableAdmissionOrder) {
    TimedBusRig rig("tie", 500'000U, 4U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    std::vector<std::string> winners;
    bus.setTraceCallback([&](const auto& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
            winners.push_back(record.node);
    });
    const auto later = bus.attach("first-admitted", false, [](const auto&, auto) {});
    const auto earlier_id = bus.attach("second-admitted", false, [](const auto&, auto) {});
    ASSERT_TRUE(later && earlier_id);
    const auto frame = makeFrame(0x321U);
    ASSERT_TRUE(bus.send(later.value(), frame, 0U));
    ASSERT_TRUE(bus.send(earlier_id.value(), frame, 0U));
    static_cast<void>(loop.runDueEvents(2'000'000U));
    ASSERT_EQ(winners.size(), 2U);
    EXPECT_EQ(winners[0], "first-admitted");
    EXPECT_EQ(winners[1], "second-admitted");
}

TEST(CanBusTest, CancellingFutureHeadReschedulesSurvivingRequestAndZeroBitrateRejects) {
    TimedBusRig rig("arb", 500'000U, 8U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    const auto canceled = bus.attach("canceled", false, [](const auto&, auto) {});
    const auto survivor = bus.attach("survivor", false, [](const auto&, auto) {});
    ASSERT_TRUE(canceled && survivor);
    std::vector<std::uint32_t> received;
    ASSERT_TRUE(bus.attach("receiver", false, [&](const auto& f, auto) { received.push_back(f.id); }));
    const auto future = makeFrame(0x100U);
    const auto now = makeFrame(0x200U);
    ASSERT_TRUE(bus.send(canceled.value(), future, 100'000U));
    ASSERT_TRUE(bus.send(survivor.value(), now, 0U));
    bus.cancelSender(canceled.value());
    static_cast<void>(loop.runDueEvents(1'000'000U));
    ASSERT_EQ(received.size(), 1U);
    EXPECT_EQ(received[0], 0x200U);

    fil::sim::EventLoop zero_loop;
    fil::devices::VirtualCanBus zero("zero", 0U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 2U);
    zero.setEventLoop(&zero_loop);
    EXPECT_FALSE(zero.inject(now, 0U));
    EXPECT_EQ(zero.queuedTransmissions(), 0U);

    fil::sim::EventLoop near_overflow;
    static_cast<void>(near_overflow.runDueEvents(std::numeric_limits<std::uint64_t>::max()));
    fil::devices::VirtualCanBus overflow("overflow", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 2U);
    overflow.setEventLoop(&near_overflow);
    bool completed = true;
    ASSERT_TRUE(overflow.inject(now, near_overflow.now(),
        [&](std::uint64_t, bool success) { completed = success; }));
    static_cast<void>(near_overflow.runDueEvents(std::numeric_limits<std::uint64_t>::max()));
    EXPECT_FALSE(completed);
    EXPECT_EQ(overflow.queuedTransmissions(), 0U);
}

TEST(CanBusTest, NewlyEligibleSenderAdvancesFutureArbitrationFrontier) {
    TimedBusRig rig("future", 500'000U, 4U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    const auto future_sender = bus.attach("future", false, [](const auto&, auto) {});
    const auto ready_sender = bus.attach("ready", false, [](const auto&, auto) {});
    ASSERT_TRUE(future_sender && ready_sender);
    std::vector<std::uint32_t> transmitted;
    bus.setTraceCallback([&](const auto& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
            transmitted.push_back(record.frame.id);
    });
    const auto future = makeFrame(1U);
    const auto ready = makeFrame(2U);
    ASSERT_TRUE(bus.send(future_sender.value(), future, 1'000'000U));
    ASSERT_TRUE(bus.send(ready_sender.value(), ready, 0U));
    static_cast<void>(loop.runDueEvents(0U));
    ASSERT_EQ(transmitted.size(), 1U);
    EXPECT_EQ(transmitted.front(), 2U);
}

TEST(CanBusTest, TimedQueueCarriesFractionalBitTimeRemainder) {
    TimedBusRig rig("timed", 7U, 16U);
    auto& loop = rig.loop;
    auto& bus = rig.bus;
    std::vector<std::uint64_t> times;
    ASSERT_TRUE(bus.attach("receiver", false,
        [&](const auto&, const auto time) { times.push_back(time); }));
    const auto frame = makeFrame(0x123U);
    constexpr std::uint64_t bits = 48U;
    constexpr std::uint64_t expected_second = (2U * bits - 3U) * 1'000'000'000ULL / 7U;
    ASSERT_TRUE(bus.inject(frame, 0U));
    ASSERT_TRUE(bus.inject(frame, 0U));
    static_cast<void>(loop.runDueEvents(expected_second));
    ASSERT_EQ(times.size(), 2U);
    EXPECT_EQ(times[1], expected_second);
}

TEST(CanBusTest, DeferredCommandsStageOnWorkersAndReplayInDeterministicOrder) {
  fil::sim::EventLoop clock;
  fil::devices::VirtualCanBus bus("deferred");
  std::vector<std::uint32_t> received;
  const auto a = bus.attach("a", false, [](const auto &, auto) {});
  const auto b = bus.attach("b", false, [](const auto &, auto) {});
  ASSERT_TRUE(a && b);
  ASSERT_TRUE(bus.attach("receiver", false, [&](const auto &f, auto) {
    received.push_back(f.id);
  }));
  fil::devices::DeferredCanOutbox outbox_a, outbox_b;
  std::thread first([&] {
    fil::devices::DeferredCanScope scope(outbox_b, 2U, clock, 2U);
    const auto f = makeFrame(0x200U);
    ASSERT_TRUE(bus.send(b.value(), f, 999U));
  });
  std::thread second([&] {
    fil::devices::DeferredCanScope scope(outbox_a, 1U, clock, 1U);
    const auto f = makeFrame(0x100U);
    ASSERT_TRUE(bus.send(a.value(), f, 999U));
  });
  first.join();
  second.join();
  EXPECT_TRUE(received.empty());
  fil::devices::DeferredCanOutbox outbox;
  outbox.insert(outbox.end(), std::make_move_iterator(outbox_a.begin()),
                std::make_move_iterator(outbox_a.end()));
  outbox.insert(outbox.end(), std::make_move_iterator(outbox_b.begin()),
                std::make_move_iterator(outbox_b.end()));
  ASSERT_EQ(outbox.size(), 2U);
  std::sort(outbox.begin(), outbox.end(), [](const auto &lhs, const auto &rhs) {
    return std::tie(lhs.timestamp, lhs.board_index, lhs.lane_sequence) <
           std::tie(rhs.timestamp, rhs.board_index, rhs.lane_sequence);
  });
  for (auto &command : outbox)
    ASSERT_TRUE(command.replay());
  EXPECT_EQ(received, (std::vector<std::uint32_t>{0x100U, 0x200U}));
}

TEST(CanBusTest, DeferredCancellationIsOrderedAndDoesNotMutateBusUntilReplay) {
  TimedBusRig rig("deferred-cancel", 500'000U, 4U);
  auto& clock = rig.loop;
  auto& bus = rig.bus;
  const auto sender = bus.attach("sender", false, [](const auto &, auto) {});
  ASSERT_TRUE(sender);
  const auto frame = makeFrame(0x123U);
  ASSERT_TRUE(bus.send(sender.value(), frame, 0U));
  ASSERT_EQ(bus.queuedTransmissions(), 1U);
  fil::devices::DeferredCanOutbox outbox;
  {
    fil::devices::DeferredCanScope scope(outbox, 0U, clock, 0U);
    bus.cancelSender(sender.value());
  }
  EXPECT_EQ(bus.queuedTransmissions(), 1U);
  ASSERT_EQ(outbox.size(), 1U);
  EXPECT_EQ(outbox.front().operation,
            fil::devices::DeferredCanCommand::Operation::cancel_sender);
  ASSERT_TRUE(outbox.front().replay());
  EXPECT_EQ(bus.queuedTransmissions(), 0U);
}

TEST(CanBusTest, DeferredCommandsKeepIssuingTimesRatherThanWindowStart) {
    fil::sim::EventLoop clock;
    fil::devices::VirtualCanBus bus("deferred-times");
    const auto sender = bus.attach("sender", false, [](const auto&, auto) {});
    ASSERT_TRUE(sender);
    fil::devices::DeferredCanOutbox outbox;
    const auto frame = makeFrame(1U);
    {
        fil::devices::DeferredCanScope scope(outbox, 0U, clock, 0U);
        ASSERT_TRUE(bus.send(sender.value(), frame, 17U));
        static_cast<void>(clock.runOwnedEvents(0U, 50U));
        ASSERT_TRUE(bus.inject(frame, 75U));
        static_cast<void>(clock.runOwnedEvents(0U, 100U));
        bus.cancelSender(sender.value());
    }
    ASSERT_EQ(outbox.size(), 3U);
    EXPECT_EQ(outbox[0].timestamp, 17U);
    EXPECT_EQ(outbox[1].timestamp, 75U);
    EXPECT_EQ(outbox[2].timestamp, 100U);
    EXPECT_EQ(outbox[0].lane_sequence, 0U);
    EXPECT_EQ(outbox[2].lane_sequence, 2U);
}

TEST(CanBusTest, DeferredQueueAdmissionFailureInvokesCompletion) {
  TimedBusRig rig("deferred-full", 500'000U, 0U);
  auto& clock = rig.loop;
  auto& bus = rig.bus;
  bool completed = false;
  fil::devices::DeferredCanOutbox outbox;
  const auto frame = makeFrame(1U);
  {
    fil::devices::DeferredCanScope scope(outbox, 0U, clock, 0U);
    ASSERT_TRUE(bus.inject(frame, 123U,
                           [&](auto, bool success) { completed = !success; }));
  }
  ASSERT_EQ(outbox.size(), 1U);
  EXPECT_FALSE(outbox.front().replay());
  EXPECT_TRUE(completed);
  EXPECT_EQ(bus.queuedTransmissions(), 0U);
}

TEST(CanBusTest, AccountsForRemoteAndFdWireTime) {
  auto classic = makeFrame(0x123U, 8U);
  for (std::size_t i = 0; i < 8U; ++i) classic.data[i] = 0x5aU;
  const auto classic_bits = fil::devices::canStuffedFrameBits(classic);
  const auto legacy_bits = fil::devices::classicCanStuffedFrameBits(classic);
  ASSERT_TRUE(classic_bits && legacy_bits);
  EXPECT_EQ(classic_bits.value(), legacy_bits.value())
      << "the generic helper preserves classic-CAN accounting";

  fil::devices::CanFrame remote = classic;
  remote.remote = true;
  const auto remote_bits = fil::devices::canStuffedFrameBits(remote);
  ASSERT_TRUE(remote_bits);
  EXPECT_LT(remote_bits.value(), classic_bits.value())
      << "a remote request carries no data field";

  fil::devices::CanFrame fd = classic;
  fd.fd = true;
  fd.brs = true;
  fd.dlc = 15U;
  const auto fd_bits = fil::devices::canStuffedFrameBits(fd);
  ASSERT_TRUE(fd_bits);
  EXPECT_GT(fd_bits.value(), classic_bits.value());
  const auto classic_ns = fil::devices::canDurationNs(classic, 500'000U);
  const auto fd_ns = fil::devices::canDurationNs(fd, 500'000U);
  ASSERT_TRUE(classic_ns && fd_ns);
  EXPECT_GT(fd_ns.value(), classic_ns.value());

  fd.remote = true;
  EXPECT_FALSE(fil::devices::validate(fd)) << "CAN-FD has no remote-frame format";
  remote.fd = true;
  EXPECT_FALSE(fil::devices::validate(remote));
}

TEST(CanBusTest, MissingAckRetriesUntilSenderReportsBusOff) {
  TimedBusRig rig("error", 500'000U, 4U);
  auto& loop = rig.loop;
  auto& bus = rig.bus;
  std::uint32_t attempts = 0U;
  std::uint32_t completions = 0U;
  const auto sender = bus.attach("sender", false, [](const auto&, auto) {});
  const auto silent = bus.attach("silent", false, [](const auto&, auto) {});
  ASSERT_TRUE(sender && silent);
  bus.setNodeStateProvider(sender.value(), [] {
    return fil::devices::VirtualCanBus::NodeState::active;
  });
  bus.setNodeErrorCallback(sender.value(), [&](auto error) {
    EXPECT_EQ(error, fil::devices::VirtualCanBus::BusError::no_acknowledgement);
    ++attempts;
    return attempts < 3U;
  });
  bus.setNodeStateProvider(silent.value(), [] {
    return fil::devices::VirtualCanBus::NodeState::bus_off;
  });
  const auto frame = makeFrame(0x123U);
  ASSERT_TRUE(bus.send(sender.value(), frame, 0U,
      [&](auto, bool success) {
        ++completions;
        EXPECT_FALSE(success);
      }));
  static_cast<void>(loop.runDueEvents(100'000'000U));
  EXPECT_EQ(attempts, 3U);
  EXPECT_EQ(completions, 1U);
  EXPECT_EQ(bus.queuedTransmissions(), 0U);
}

TEST(CanBusTest, ErrorPassiveNodesStillAcknowledgeFrames) {
  TimedBusRig rig("passive-ack", 500'000U, 4U);
  auto& loop = rig.loop;
  auto& bus = rig.bus;
  const auto sender = bus.attach("sender", false, [](const auto&, auto) {});
  const auto receiver = bus.attach("receiver", false, [](const auto&, auto) {});
  ASSERT_TRUE(sender && receiver);
  bus.setNodeStateProvider(sender.value(), [] {
    return fil::devices::VirtualCanBus::NodeState::active;
  });
  bus.setNodeStateProvider(receiver.value(), [] {
    return fil::devices::VirtualCanBus::NodeState::error_passive;
  });
  std::uint32_t failures = 0U;
  const auto frame = makeFrame(0x321U);
  ASSERT_TRUE(bus.send(sender.value(), frame, 0U,
      [&](auto, bool success) { if (!success) ++failures; }));
  static_cast<void>(loop.runDueEvents(1'000'000U));
  EXPECT_EQ(failures, 0U)
      << "ISO 11898-1 error-passive nodes acknowledge correctly received frames";
  EXPECT_EQ(bus.queuedTransmissions(), 0U);
}

TEST(CanBusTest, ClassicDlcNineToFifteenCarryEightDataBytes) {
  auto eight = makeFrame(0x123U, 8U);
  for (std::size_t i = 0; i < 8U; ++i) eight.data[i] = static_cast<std::uint8_t>(0x30U + i);
  fil::devices::CanFrame long_dlc = eight;
  long_dlc.dlc = 15U;

  EXPECT_TRUE(fil::devices::validate(long_dlc))
      << "ISO 11898-1 permits classic DLC 9..15";
  EXPECT_EQ(fil::devices::payloadLength(long_dlc), 8U);
  const auto eight_bits = fil::devices::classicCanStuffedFrameBits(eight);
  const auto long_bits = fil::devices::classicCanStuffedFrameBits(long_dlc);
  ASSERT_TRUE(eight_bits && long_bits);
  EXPECT_LE(long_bits.value(), eight_bits.value() + 8U)
      << "classic DLC 15 uses an eight-byte data field, not 64 bytes";
  EXPECT_GE(long_bits.value() + 8U, eight_bits.value())
      << "DLC nibble and CRC differences stay small";
  const auto eight_ns = fil::devices::classicCanDurationNs(eight, 500'000U);
  const auto long_ns = fil::devices::classicCanDurationNs(long_dlc, 500'000U);
  ASSERT_TRUE(eight_ns && long_ns);
  constexpr std::uint64_t tolerance_ns = 8U * 2'000U;
  EXPECT_LE(long_ns.value(), eight_ns.value() + tolerance_ns);
  EXPECT_GE(long_ns.value() + tolerance_ns, eight_ns.value());
}

TEST(CanBusTest, ValidatesFramesAndAttachments) {
  fil::devices::VirtualCanBus bus("vehicle");
  const auto node =
      bus.attach("node", false, [](const auto &, std::uint64_t) {});
  EXPECT_TRUE(node.hasValue()) << "attaches validation node";
  EXPECT_TRUE(!bus.attach("node", false, [](const auto &, std::uint64_t) {}))
      << "rejects duplicate CAN node";
  const auto invalid = makeFrame(0x800U);
  EXPECT_TRUE(node && !bus.send(node.value(), invalid, 0))
      << "rejects oversized standard CAN ID";
  EXPECT_TRUE(fil::devices::dlcToLength(15) == 64)
      << "maps CAN-FD DLC 15 to 64 bytes";
  EXPECT_TRUE(fil::devices::lengthToDlc(13) == 10)
      << "rounds payload length up to representable DLC";
}

} // namespace
