#include "fil/sim/trace.hpp"
#include "fil/debug/itm.hpp"

#include <cstdint>
#include <gtest/gtest.h>

#include <algorithm>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace {
/** @brief Observer input remains valid while streaming without retaining records. */
TEST(TraceRecorderTest, ObserverCanStreamWithoutRetainingHistory) {
    fil::sim::TraceRecorder trace;
    trace.setRetainRecords(false);
    trace.setTypeAllowlist({"can_tx"});
    std::vector<std::uint64_t> observed_sequences;
    trace.setObserver([&](const fil::sim::TraceRecord& record) {
        observed_sequences.push_back(record.sequence);
    });

    EXPECT_EQ(trace.record(1U, "bus", "can_tx"), 0U);
    EXPECT_EQ(trace.record(2U, "cpu", "instr"), 1U);
    EXPECT_EQ(trace.record(3U, "bus", "can_tx"), 2U);

    EXPECT_EQ(observed_sequences, (std::vector<std::uint64_t>{0U, 2U}));
    EXPECT_TRUE(trace.records().empty());
}

TEST(TraceRecorderTest, LaneCaptureMergesWorkerRecordsInTimeOrder) {
    fil::sim::TraceRecorder trace;
    trace.setTypeAllowlist({"lane"});
    std::vector<fil::sim::TraceRecord> observed;
    trace.setObserver([&](const fil::sim::TraceRecord& record) {
        observed.push_back(record);
    });
    trace.beginLaneCapture(3U);
    const auto emit = [&](const std::size_t lane) {
        fil::sim::TraceRecorder::setCurrentLane(lane);
        for (std::uint64_t index = 0U; index < 100U; ++index) {
            static_cast<void>(trace.record(1'000U - index, "lane" + std::to_string(lane), "lane"));
            // Filtered types must not consume the shared sequence counter while
            // worker threads are capturing.
            static_cast<void>(trace.record(1'000U - index, "hidden", "other"));
        }
        fil::sim::TraceRecorder::clearCurrentLane();
    };
    std::thread first(emit, 0U);
    std::thread third(emit, 2U);
    first.join();
    third.join();
    EXPECT_TRUE(observed.empty()) << "workers must not invoke the observer";

    trace.flushLaneCapture();
    ASSERT_EQ(trace.records().size(), 200U);
    ASSERT_EQ(observed.size(), trace.records().size());
    for (std::size_t index = 0U; index < trace.records().size(); ++index) {
        EXPECT_EQ(trace.records()[index].sequence, index);
        if (index != 0U) { EXPECT_LE(trace.records()[index - 1U].time_ns, trace.records()[index].time_ns); }
    }
    // Equal timestamps keep lane order (lane 0 before lane 2), deterministically.
    EXPECT_EQ(trace.records().front().source, "lane0");
    EXPECT_EQ(observed.front().source, "lane0");
    EXPECT_EQ(trace.jsonLines().find("\"source\":\"hidden\""), std::string::npos);

    // Reused buffers must not replay old records, including after lane shrink.
    trace.beginLaneCapture(1U);
    trace.flushLaneCapture();
    EXPECT_EQ(observed.size(), 200U);
    trace.beginLaneCapture(3U);
    fil::sim::TraceRecorder::setCurrentLane(2U);
    static_cast<void>(trace.record(2'000U, "new-window", "lane"));
    fil::sim::TraceRecorder::clearCurrentLane();
    trace.flushLaneCapture();
    ASSERT_EQ(observed.size(), 201U);
    EXPECT_EQ(observed.back().sequence, 200U);
    EXPECT_EQ(observed.back().source, "new-window");
}

TEST(TraceRecorderTest, LaneCaptureKeepsTieOrderAcrossAllLanes) {
    fil::sim::TraceRecorder trace;
    trace.setTypeAllowlist({"lane"});
    trace.beginLaneCapture(3U);
    for (std::size_t lane = 0U; lane < 3U; ++lane) {
        fil::sim::TraceRecorder::setCurrentLane(lane);
        for (const auto time : {500U, 500U, 700U}) {
            static_cast<void>(trace.record(time, "lane" + std::to_string(lane), "lane"));
        }
        fil::sim::TraceRecorder::clearCurrentLane();
    }
    trace.flushLaneCapture();
    ASSERT_EQ(trace.records().size(), 9U);
    // Equal timestamps merge in lane order; duplicate timestamps within one
    // lane keep emission order (stable sort on time only).
    const std::vector<std::string> expected_sources{
        "lane0", "lane0", "lane1", "lane1", "lane2", "lane2", "lane0", "lane1", "lane2",
    };
    for (std::size_t index = 0U; index < expected_sources.size(); ++index) {
        EXPECT_EQ(trace.records()[index].source, expected_sources[index]) << "record " << index;
        EXPECT_EQ(trace.records()[index].sequence, index);
    }
    for (std::size_t index = 0U; index < 6U; ++index) { EXPECT_EQ(trace.records()[index].time_ns, 500U); }
    for (std::size_t index = 6U; index < 9U; ++index) { EXPECT_EQ(trace.records()[index].time_ns, 700U); }
}

TEST(TraceRecorderTest, ObserverRecordSurvivesRecursiveAppend) {
    fil::sim::TraceRecorder trace;
    bool expanding = false;
    bool checked_outer_record = false;
    trace.setObserver([&](const fil::sim::TraceRecord& record) {
        if (expanding) return;
        expanding = true;
 for (std::int32_t index = 0; index < 1024; ++index) {
            static_cast<void>(trace.record( static_cast<fil::sim::SimTimeNs>(index + 1), "nested", "event"));
        }
 EXPECT_EQ(record.time_ns, 7U);
        EXPECT_EQ(record.sequence, 0U);
        EXPECT_EQ(record.source, "outer");
        EXPECT_EQ(record.type, "start");
        checked_outer_record = true;
    });

    static_cast<void>(trace.record(7, "outer", "start"));

    EXPECT_TRUE(checked_outer_record);
    ASSERT_EQ(trace.records().size(), 1025U);
    EXPECT_EQ(trace.records().front().source, "outer");
    EXPECT_EQ(trace.records().front().type, "start");
}

TEST(ItmTest, CoalescesStimulusRunsAndRecordsTimestampedTrace) {
    fil::sim::TraceRecorder trace;
    fil::debug::ItmStimulus itm("cpu.itm", &trace);
    const std::uint8_t continuation[]{0x42U, 0x43U};

    ASSERT_TRUE(itm.write(3U, 0x41U, 100U).hasValue());
    ASSERT_TRUE(itm.write(3U, std::span<const std::uint8_t>(continuation), 100U).hasValue());
    ASSERT_TRUE(itm.write(3U, 0x44U, 101U).hasValue());
    ASSERT_TRUE(itm.write(4U, 0x45U, 101U).hasValue());

    const auto runs = itm.takeItm();
    ASSERT_EQ(runs.size(), 3U);
    EXPECT_EQ(runs[0].port, 3U);
    EXPECT_EQ(runs[0].time_ns, 100U);
    EXPECT_EQ(runs[0].bytes, (std::vector<std::uint8_t>{0x41U, 0x42U, 0x43U}));
    EXPECT_EQ(runs[0].packet_count, 2U);
    EXPECT_DOUBLE_EQ(runs[0].seconds(), 100.0 / 1'000'000'000.0);
    EXPECT_EQ(runs[1].bytes, (std::vector<std::uint8_t>{0x44U}));
    EXPECT_EQ(runs[2].port, 4U);
    EXPECT_TRUE(itm.empty());

    ASSERT_EQ(trace.records().size(), 4U);
    EXPECT_EQ(trace.records()[0].type, "itm");
    EXPECT_EQ(trace.records()[0].source, "cpu.itm");
    EXPECT_EQ(trace.records()[0].time_ns, 100U);
    const auto data = std::find_if(trace.records()[0].fields.begin(),
        trace.records()[0].fields.end(), [](const auto& field) { return field.first == "data"; });
    ASSERT_NE(data, trace.records()[0].fields.end());
    EXPECT_EQ(data->second, "41");
}

TEST(ItmTest, EmptyWritesRecordNothingAndOutOfRangePortsFail) {
    fil::sim::TraceRecorder trace;
    fil::debug::ItmStimulus itm("cpu.itm", &trace);
    EXPECT_TRUE(itm.write(3U, std::span<const std::uint8_t>{}, 100U).hasValue());
    EXPECT_TRUE(itm.empty());
    EXPECT_TRUE(trace.records().empty());
    EXPECT_FALSE(itm.write(32U, 0x41U, 100U).hasValue());
    EXPECT_TRUE(itm.empty());
    EXPECT_TRUE(trace.records().empty());
}

TEST(ItmTest, EncodesAndDecodesContinuationPackets) {
    const std::vector<std::uint8_t> payload{1U, 2U, 3U, 4U, 5U};
    const auto framed = fil::debug::ItmStimulus::encode(7U, payload);
    ASSERT_TRUE(framed.hasValue());
    ASSERT_FALSE(framed.value().empty());
    // Five bytes become a four-byte packet plus a one-byte continuation.
    EXPECT_EQ(framed.value().front(), static_cast<std::uint8_t>((7U << 3U) | 0x03U));
    EXPECT_EQ(framed.value().back(), 5U);

    fil::debug::ItmStimulus itm;
    const auto consumed = itm.decode(framed.value(), 200U);
    ASSERT_TRUE(consumed.hasValue());
    EXPECT_EQ(consumed.value(), framed.value().size());
    ASSERT_EQ(itm.runs().size(), 1U);
    EXPECT_EQ(itm.runs()[0].port, 7U);
    EXPECT_EQ(itm.runs()[0].bytes, payload);
    EXPECT_EQ(itm.runs()[0].packet_count, 2U);

    const auto empty = fil::debug::ItmStimulus::encode(32U, payload);
    EXPECT_FALSE(empty.hasValue()) << "ports above 31 are explicit errors";
}

TEST(ItmTest, RejectsTruncatedAndMalformedSwoPackets) {
    fil::debug::ItmStimulus itm;
    const std::uint8_t truncated[]{0x0aU, 0x33U}; // 2-byte port 1 packet missing one byte
    const auto short_packet = itm.decode(truncated, 0U);
    EXPECT_FALSE(short_packet.hasValue());
    EXPECT_NE(short_packet.error().message.find("truncated"), std::string::npos);

    const std::uint8_t malformed[]{0x04U, 0x00U};
    const auto bad_header = itm.decode(malformed, 0U);
    EXPECT_FALSE(bad_header.hasValue());
    EXPECT_NE(bad_header.error().message.find("malformed"), std::string::npos);
}

TEST(ItmTest, SwoDecoderBuffersPacketsAcrossTransportChunks) {
    const std::vector<std::uint8_t> payload{0xaaU, 0xbbU, 0xccU};
    const auto framed = fil::debug::ItmStimulus::encode(2U, payload);
    ASSERT_TRUE(framed.hasValue());

    fil::debug::ItmStimulus itm;
    fil::debug::SwoDecoder decoder(itm);
    const auto first = decoder.push(
        std::span<const std::uint8_t>(framed.value().data(), 1U), 10U);
    ASSERT_TRUE(first.hasValue());
    EXPECT_EQ(decoder.pendingBytes(), 1U);
    EXPECT_TRUE(itm.empty());

    const auto second = decoder.push(
        std::span<const std::uint8_t>(framed.value().data() + 1U, framed.value().size() - 1U), 11U);
    ASSERT_TRUE(second.hasValue());
    EXPECT_EQ(decoder.pendingBytes(), 0U);
    ASSERT_EQ(itm.runs().size(), 1U);
    EXPECT_EQ(itm.runs()[0].time_ns, 11U);
    EXPECT_EQ(itm.runs()[0].bytes, payload);
}

TEST(ItmTest, MmioPortsEmitAccessWidthBytesAndFaultUnsupportedOffsets) {
    fil::sim::EventLoop loop;
    static_cast<void>(loop.advanceBy(123U));
    fil::debug::ItmStimulus itm;
    fil::debug::ItmStimulusPorts ports(itm, &loop);
    const fil::mem::AccessContext context{fil::mem::AccessType::data_write, 0U};

    ASSERT_TRUE(ports.write(0U, fil::mem::AccessSize::byte, 0x41U, context).hasValue());
    ASSERT_TRUE(ports.write(4U, fil::mem::AccessSize::halfword, 0x4241U, context).hasValue());
    ASSERT_TRUE(ports.write(8U, fil::mem::AccessSize::word, 0x44434241U, context).hasValue());
    EXPECT_TRUE(ports.read(0U, fil::mem::AccessSize::word, context).hasValue());

    const auto runs = itm.takeItm();
    ASSERT_EQ(runs.size(), 3U);
    EXPECT_EQ(runs[0].time_ns, 123U);
    EXPECT_EQ(runs[0].bytes, (std::vector<std::uint8_t>{0x41U}));
    EXPECT_EQ(runs[1].port, 1U);
    EXPECT_EQ(runs[1].bytes, (std::vector<std::uint8_t>{0x41U, 0x42U}));
    EXPECT_EQ(runs[2].port, 2U);
    EXPECT_EQ(runs[2].bytes, (std::vector<std::uint8_t>{0x41U, 0x42U, 0x43U, 0x44U}));

    EXPECT_FALSE(ports.write(0x80U, fil::mem::AccessSize::word, 1U, context).hasValue()) << "unsupported ITM registers fault explicitly";
    EXPECT_FALSE(ports.write(3U, fil::mem::AccessSize::halfword, 1U, context).hasValue()) << "an access may not cross a stimulus-port word";
    EXPECT_FALSE(ports.write(0U, fil::mem::AccessSize::doubleword, 1U, context).hasValue()) << "ITM ports accept at most one 32-bit word";
}
} // namespace
