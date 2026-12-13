#include "gui/trace_search.hpp"

#include <array>
#include <string_view>

#include <gtest/gtest.h>

namespace {
using fil::gui::TraceText;

constexpr TraceText sample{"sensor_node.FDCAN1", "can_rx", "Wheel speed", "id=0x320  data=DE AD BE EF"};

TEST(TraceSearchTest, MatchesEverySearchableColumnCaseInsensitively) {
    constexpr std::array<std::string_view, 5> queries{"sensor_NODE", "FDcan", "CAN_RX", "wheel SPEED", "de Ad Be Ef"};
    for (const auto query : queries) EXPECT_TRUE(fil::gui::traceMatchesText(sample, query)) << query;
    EXPECT_FALSE(fil::gui::traceMatchesText(sample, "gpio"));
    EXPECT_FALSE(fil::gui::traceMatchesText(TraceText{"source", "event", "", "key=value"}, "0x320"));
}

TEST(TraceSearchTest, TrimsWhitespaceAndTreatsBlankQueriesAsNoFilter) {
    EXPECT_TRUE(fil::gui::traceMatchesText(sample, ""));
    EXPECT_TRUE(fil::gui::traceMatchesText(sample, " \t "));
    EXPECT_TRUE(fil::gui::traceMatchesText(sample, "  sensor_node  "));
    EXPECT_FALSE(fil::gui::traceMatchesText(TraceText{}, "anything"));
    EXPECT_TRUE(fil::gui::traceMatchesText(TraceText{}, "  "));
}

TEST(TraceSearchTest, ComposesCategoryPrefixWithTextSearch) {
    EXPECT_TRUE(fil::gui::traceMatches(sample, "can_", "wheel"));
    EXPECT_TRUE(fil::gui::traceMatches(sample, "", "0x320"));
    EXPECT_TRUE(fil::gui::traceMatches(sample, "can_", " \t "));
    EXPECT_FALSE(fil::gui::traceMatches(sample, "adc_", "wheel"));
    EXPECT_FALSE(fil::gui::traceMatches(sample, "adc_", ""));
    EXPECT_FALSE(fil::gui::traceMatches(sample, "can_", "gpio"));
}
} // namespace
