#pragma once

#include "fil/cli/cli.hpp"
#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/sim/stimulus.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/world.hpp"

#include <filesystem>
#include <iosfwd>
#include <memory>
#include <optional>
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
 * @brief A ready-to-run network world and the expectations it will evaluate.
 *
 * Shared by `run`, `watch`, and `serve` so they construct worlds and schedule
 * stimuli identically.
 */
struct NetworkSession {
    std::unique_ptr<sim::World> world;
    std::vector<sim::ExpectationCheck> expectations;
};

/**
 * @brief Result of constructing a network session.
 *
 * `session` is empty on failure; `exit_code` then carries the matching process
 * status for the diagnostic already written to the error stream.
 */
struct NetworkSessionLoad {
    std::optional<NetworkSession> session;
    ExitCode exit_code{ExitCode::success};
};

/**
 * @brief Builds a world and schedules its configured stimulus scripts.
 *
 * Writes any diagnostic to @p err. World initialization failures are reported
 * as configuration errors when the underlying error is a configuration problem
 * and as runtime errors otherwise; stimulus failures are always configuration
 * errors.
 *
 * @param network Validated network configuration.
 * @param strict_mmio Whether unknown MMIO accesses are fatal.
 * @param err Stream for diagnostics.
 * @return The session on success, or an empty session with the exit status.
 */
NetworkSessionLoad loadNetworkSession(
    const config::NetworkConfig& network,
    bool strict_mmio,
    std::ostream& err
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
