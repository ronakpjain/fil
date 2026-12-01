#include "fil/devices/dbc.hpp"
#include "fil/sim/trace.hpp"
#include "fixture_support.hpp"

#include <gtest/gtest.h>

#include <array>

namespace {

using fil::devices::Dbc;

TEST(DbcTest, DecodesSensorTelemetryAndValueLabels) {
    const auto database = Dbc::load(
        std::filesystem::path(FIL_SOURCE_DIR) / "examples/sensor_node/sensor_node.dbc");
    const std::array<std::uint8_t, 6> bytes{0xb8U, 0x0bU, 0x00U, 0x08U, 1U, 1U};
    const auto decoded = database.decode(0x320U, false, bytes);
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->name, "SensorStatus");
    ASSERT_EQ(decoded->signals.size(), 4U);
    EXPECT_EQ(decoded->signals[0].value, "3000 count");
    EXPECT_EQ(decoded->signals[1].value, "2048 count");
    EXPECT_EQ(decoded->signals[2].value, "Enabled");
    EXPECT_EQ(decoded->signals[3].value, "Active");
    EXPECT_EQ(decoded->signals[0].unit, "count");
    EXPECT_DOUBLE_EQ(decoded->signals[0].physical_value, 3000);
    EXPECT_DOUBLE_EQ(decoded->signals[2].physical_value, 1);
    EXPECT_EQ(database.messageName(0x320U, false, bytes.size()), "SensorStatus");
    EXPECT_TRUE(database.messageName(0x320U, false, 5).empty());
    EXPECT_FALSE(database.decode(0x320U, true, bytes));
    EXPECT_FALSE(database.decode(0x320U, false, std::span(bytes).first(5)));
}

TEST(DbcTest, ExtractsSignedMotorolaCrossByteSignalsAndMultiplexesExtendedFrames) {
    fil::test::TemporaryDirectory directory{"fil-dbc"};
    const auto path = directory.write("multiple.dbc", R"dbc(
BO_ 2147483939 Multiplexed: 4 ECU
 SG_ Mode M : 0|8@1+ (1,0) [0|255] "" ECU
 SG_ Temperature m2 : 11|12@0- (0.5,10) [-100|100] "C" ECU
 SG_ Counter m3 : 24|8@1+ (2,-1) [0|255] "" ECU
)dbc");
    const auto database = Dbc::load(path);
    const std::array<std::uint8_t, 4> temperature_frame{2, 0x0f, 0xf6, 8};
    const auto temperature = database.decode(0x123U, true, temperature_frame);
    ASSERT_TRUE(temperature);
    ASSERT_EQ(temperature->signals.size(), 2U);
    EXPECT_EQ(temperature->signals[1].name, "Temperature");
    EXPECT_EQ(temperature->signals[1].value, "5 C");
    EXPECT_EQ(database.physicalValue(0x123U, true, temperature_frame, "Temperature"), 5.0);
    EXPECT_FALSE(database.physicalValue(0x123U, true, temperature_frame, "Counter"));
    const auto counter = database.decode(0x123U, true, std::array<std::uint8_t, 4>{3, 0, 0, 8});
    ASSERT_TRUE(counter);
    ASSERT_EQ(counter->signals.size(), 2U);
    EXPECT_EQ(counter->signals[1].name, "Counter");
    EXPECT_EQ(counter->signals[1].value, "15");
    EXPECT_FALSE(database.decode(0x80000123U, false, std::array<std::uint8_t, 4>{3, 0, 0, 8}));
}

TEST(DbcTest, RejectsSignalsOutsideThePayload) {
    fil::test::TemporaryDirectory directory{"fil-dbc"};
    const auto path = directory.write("broken.dbc", R"dbc(BO_ 1 Broken: 1 ECU
 SG_ Outside : 7|2@1+ (1,0) [0|3] "" ECU
)dbc");
    EXPECT_THROW(static_cast<void>(Dbc::load(path)), std::runtime_error);
}

TEST(DbcTest, ValidatesBusTracePayloadsBeforeDecoding) {
    using fil::sim::TraceField;
    const std::array fields{TraceField{"id", "0x320"}, TraceField{"dlc", "2"},
                            TraceField{"extended", "false"}, TraceField{"data", "b80b"}};
    const auto frame = fil::sim::parseCanTraceFrame(fields);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->id, 0x320U);
    EXPECT_EQ(frame->data, (std::vector<std::uint8_t>{0xb8, 0x0b}));
    auto invalid = fields;
    invalid[3].second = "b80g";
    EXPECT_FALSE(fil::sim::parseCanTraceFrame(invalid));
}

} // namespace
