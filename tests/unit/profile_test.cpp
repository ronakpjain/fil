#include "fil/sim/profile.hpp"

#include <gtest/gtest.h>

namespace fil::sim {
namespace {
TEST(ProfileTest, AccumulatesWeightsAndSortsDeterministically) {
    ProfileSampler sampler;
    EXPECT_TRUE(sampler.empty());
    sampler.record(0x2000U, 10U);
    sampler.record(0x1000U, 10U);
    sampler.record(0x1800U, 30U);
    sampler.record(0x1000U, 0U);
    EXPECT_FALSE(sampler.empty());
    EXPECT_EQ(sampler.totalInstructions(), 50U);
    const auto summary = sampler.summary(2U);
    EXPECT_EQ(summary.total_instructions, 50U);
    EXPECT_EQ(summary.unique_pcs, 3U);
    ASSERT_EQ(summary.top.size(), 2U);
    EXPECT_EQ(summary.top[0].pc, 0x1800U);
    EXPECT_EQ(summary.top[0].instructions, 30U);
    EXPECT_EQ(summary.top[1].pc, 0x1000U);
    EXPECT_EQ(summary.top[1].instructions, 10U);

    sampler.clear();
    EXPECT_TRUE(sampler.empty());
    EXPECT_EQ(sampler.summary().unique_pcs, 0U);
}
} // namespace
} // namespace fil::sim
