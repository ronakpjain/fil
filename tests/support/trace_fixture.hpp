#pragma once

#include "fil/sim/trace.hpp"

#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <string_view>

namespace fil::test {

inline void expectTraceFixture(const sim::TraceRecorder& trace, std::string_view fixture) {
    std::ifstream expected(FIL_SOURCE_DIR "/tests/fixtures/trace/" + std::string(fixture));
    ASSERT_TRUE(expected.is_open()) << "could not open trace fixture " << fixture;
    std::istringstream actual(trace.jsonLines());
    std::string expected_line;
    std::string actual_line;
    for (unsigned line = 1; std::getline(expected, expected_line); ++line) {
        ASSERT_TRUE(std::getline(actual, actual_line)) << fixture << ':' << line << ": missing event";
        ASSERT_EQ(actual_line, expected_line) << fixture << ':' << line;
    }
    ASSERT_FALSE(expected.bad()) << "could not read trace fixture " << fixture;
    EXPECT_FALSE(std::getline(actual, actual_line)) << fixture << ": extra event: " << actual_line;
}

} // namespace fil::test
