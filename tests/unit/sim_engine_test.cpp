#include "gui/sim_engine.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <vector>

namespace {

std::filesystem::path repoPath(const char* relative) {
    return std::filesystem::path(FIL_SOURCE_DIR) / relative;
}

TEST(SimEngineTest, LoadsMultiCpuNetworkCapturesInternalsStepsAndResets) {
    fil::gui::SimEngine engine;
    std::vector<std::string> trace_types;
    const auto loaded = engine.load(
        repoPath("configs/networks/sensor_network.json"), false,
        [&](const fil::sim::TraceRecord& rec) { trace_types.push_back(rec.type); });
    ASSERT_TRUE(loaded) << fil::formatError(loaded.error());

    EXPECT_EQ(engine.networkName(), "sensor_network");
    ASSERT_EQ(engine.boards().size(), 2U);
    EXPECT_EQ(engine.boards()[0], "sensor_node");
    EXPECT_EQ(engine.boards()[1], "sensor_node_peer");
    ASSERT_EQ(engine.buses().size(), 1U);
    EXPECT_EQ(engine.buses()[0], "sensors");

    const auto* initial0 = engine.latestCpu(0U);
    ASSERT_NE(initial0, nullptr);
    EXPECT_EQ(initial0->instructions, 0U);
    EXPECT_EQ(initial0->symbol, "Reset_Handler");
    EXPECT_FALSE(initial0->disasm.empty());
    EXPECT_FALSE(initial0->stack.empty());

    // Step exact instructions on CPU 0 and verify PC/retired count advance.
    engine.stepInstructions(5U, 0U);
    EXPECT_TRUE(engine.paused());
    const auto* stepped0 = engine.latestCpu(0U);
    ASSERT_NE(stepped0, nullptr);
    EXPECT_EQ(stepped0->instructions, 5U);
    EXPECT_GT(stepped0->time_ns, 0U);

    // Advance 120 ms so SysTick fires, ADC samples, and CAN frames flow across boards.
    engine.stepTimeNs(120'000'000ULL);
    const auto* after0 = engine.latestCpu(0U);
    const auto* after1 = engine.latestCpu(1U);
    ASSERT_NE(after0, nullptr);
    ASSERT_NE(after1, nullptr);
    EXPECT_GT(after0->instructions, 100'000U);
    EXPECT_GT(after1->instructions, 100'000U);
    EXPECT_EQ(after0->clock_hz, 16'000'000U);
    EXPECT_NE(after0->sys.systick_ctrl & 1U, 0U);
    EXPECT_GT(after0->sys.systick_load, 0U);
    EXPECT_FALSE(trace_types.empty());

    // Direct non-invasive GPIO and peripheral reads + input injections succeed.
    EXPECT_TRUE(engine.readGpio(0U, 0U).has_value());
    EXPECT_FALSE(engine.readPeripheral(0U, 0U).empty());
    EXPECT_TRUE(engine.setAdc(0U, 0U, 1U, 3200U));
    EXPECT_TRUE(engine.setGpio(0U, 0U, 1U, 0U));

    // Reset restores time and retirement count to 0 cleanly.
    ASSERT_TRUE(engine.reset());
    EXPECT_EQ(engine.simTimeNs(), 0U);
    ASSERT_NE(engine.latestCpu(0U), nullptr);
    EXPECT_EQ(engine.latestCpu(0U)->instructions, 0U);
}

} // namespace
