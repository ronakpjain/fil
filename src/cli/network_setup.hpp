#pragma once

#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/sim/stimulus.hpp"
#include "fil/sim/trace.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace fil::cli::detail {

class ScopedTraceObserverReset {
public:
    explicit ScopedTraceObserverReset(sim::TraceRecorder& trace) : trace_(&trace) {}
    ~ScopedTraceObserverReset() { trace_->setObserver({}); }
    ScopedTraceObserverReset(const ScopedTraceObserverReset&) = delete;
    ScopedTraceObserverReset& operator=(const ScopedTraceObserverReset&) = delete;

private:
    sim::TraceRecorder* trace_;
};

/** @brief Types that must be recorded to evaluate the given expectation checks. */
std::vector<std::string> expectationRecordTypes(
    const std::vector<sim::ExpectationCheck>& expectations
);

Result<void> scheduleConfiguredStimuli(
    const config::NetworkConfig& network,
    sim::World& world,
    std::vector<sim::ExpectationCheck>& expectations
);

/**
 * @brief Loads a network configuration, accepting one board as a one-board network.
 *
 * `watch` and `serve` operate on a network. Passing a board config wraps it in
 * an anonymous network that reuses that board's declared CAN buses.
 *
 * @param path Network or board configuration path.
 * @return Loaded network configuration, or a source-aware error.
 */
Result<config::NetworkConfig> loadNetworkView(const std::filesystem::path& path);

} // namespace fil::cli::detail
