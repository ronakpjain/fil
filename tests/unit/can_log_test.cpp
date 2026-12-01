#include "gui/can_log.hpp"

#include "fil/devices/dbc.hpp"

#include <gtest/gtest.h>

namespace {

using fil::gui::CanDirection;
using fil::gui::CanTraffic;

CanTraffic sensorFrame(bool tx, std::uint32_t id, const char* id_text) {
    return {tx, false, 123456, 7, id_text, "6", "B8 0B 00 08 01 01",
            "sensors/sensor_node.FDCAN1",
            fil::sim::CanTraceFrame{id, false, false, false, 6, {0xb8, 0x0b, 0, 0x08, 1, 1}}, "sensors"};
}

const auto fixture = std::filesystem::path(FIL_SOURCE_DIR) / "examples/sensor_node/sensor_node.dbc";

TEST(CanLogTest, FiltersByDirectionIdentifierDecodedNameAndSource) {
    const auto decoder = fil::devices::Dbc::load(fixture);
    const std::deque frames{sensorFrame(true, 0x320, "0x320"), sensorFrame(false, 0x1ff, "0x1ff")};
    EXPECT_EQ(fil::gui::filterCanLog(frames, CanDirection::all, "  0X0320 ", &decoder),
              (std::vector<const CanTraffic*>{&frames[0]}));
    EXPECT_EQ(fil::gui::filterCanLog(frames, CanDirection::all, "sensorSTATUS", &decoder),
              (std::vector<const CanTraffic*>{&frames[0]}));
    EXPECT_EQ(fil::gui::filterCanLog(frames, CanDirection::rx, "fdcan1", &decoder),
              (std::vector<const CanTraffic*>{&frames[1]}));
    EXPECT_TRUE(fil::gui::filterCanLog(frames, CanDirection::rx, "SensorStatus", &decoder).empty());
    EXPECT_TRUE(fil::gui::filterCanLog(frames, CanDirection::all, "SensorStatus", nullptr).empty());
    EXPECT_EQ(fil::gui::filterCanLog(frames, CanDirection::all, "   ", nullptr).size(), 2U);
}

TEST(CanLogTest, ExportsCsvWithRawAndDecodedDataAndEscapesFields) {
    const auto decoder = fil::devices::Dbc::load(fixture);
    auto frame = sensorFrame(true, 0x320, "0x320");
    frame.source = "node, \"primary\"";
    const std::array<const CanTraffic*, 1> rows{&frame};
    const auto csv = fil::gui::canLogCsv("sensors", rows, &decoder);
    EXPECT_EQ(csv, "time_ns,bus,direction,source,id,extended,fd,data,message,signals\r\n"
                   "123456,sensors,TX,\"node, \"\"primary\"\"\",0x320,false,false,B8 0B 00 08 01 01,"
                   "SensorStatus,Sample=3000 count; Threshold=2048 count; Enable=Enabled; Alarm=Active\r\n");
    EXPECT_TRUE(fil::gui::canLogCsv("sensors", rows, nullptr).ends_with("B8 0B 00 08 01 01,,\r\n"));
}

} // namespace
