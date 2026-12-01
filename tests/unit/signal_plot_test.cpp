#include "gui/signal_plot.hpp"

#include "fil/devices/dbc.hpp"
#include "gui/monitor.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace {

using fil::gui::CanSignalPlot;
using fil::gui::SignalHistory;

TEST(SignalPlotTest, PreservesPeaksAndSameTimeOrderingInEachBucket) {
    SignalHistory history;
    history.add({1, 10, 0});
    history.add({4, 0, 1});
    history.add({4, 20, 2});
    history.add({6, 14, 3});
    history.add({7, 13, 4});

    const auto points = history.slice(0, 7);
    ASSERT_EQ(points.size(), 4U);
    EXPECT_EQ(points[0].value, 10);
    EXPECT_EQ(points[1].value, 0);
    EXPECT_EQ(points[2].value, 20);
    EXPECT_EQ(points[3].value, 13);
    EXPECT_EQ(history.slice(4, 4).size(), 2U);
}

TEST(SignalPlotTest, ClipsWindowsAndIgnoresInvalidOrRegressingSamples) {
    SignalHistory history;
    history.add({8, 2, 0});
    history.add({SignalHistory::span_ns + 9, 4, 1});
    history.add({SignalHistory::span_ns + 8, 6, 2});
    history.add({SignalHistory::span_ns + 100, std::numeric_limits<double>::infinity(), 3});
    EXPECT_TRUE(history.slice(0, 8).empty());
    ASSERT_NE(history.latest(), nullptr);
    EXPECT_EQ(history.latest()->value, 4);
}

TEST(SignalPlotTest, UsesTheSelectedBusSourceDirectionAndDecodedValue) {
    const auto database = fil::devices::Dbc::load(
        std::filesystem::path(FIL_SOURCE_DIR) / "examples/sensor_node/sensor_node.dbc");
    const fil::gui::CanTraffic frame{
        true, false, 123, 7, "0x320", "6", "B8 0B 00 08 01 01", "sensors/example",
        fil::sim::CanTraceFrame{0x320, false, false, false, 6, {0xb8, 0x0b, 0, 0x08, 1, 1}},
        "sensors"
    };
    CanSignalPlot plot{{"sensors", "sensors/example", 0x320, false, true, "Sample"},
                       "SensorStatus", "count", {}};
    auto other = frame;
    other.bus = "other";
    plot.observe(other, database);
    other = frame;
    other.source = "sensors/different";
    plot.observe(other, database);
    other = frame;
    other.transmit = false;
    plot.observe(other, database);
    EXPECT_EQ(plot.history.latest(), nullptr);
    plot.observe(frame, database);
    ASSERT_NE(plot.history.latest(), nullptr);
    EXPECT_EQ(plot.history.latest()->value, 3000);
}

} // namespace
