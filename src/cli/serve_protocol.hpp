#pragma once

#include "fil/cli/cli.hpp"

#include <cstdint>
#include <iosfwd>
#include <string_view>

namespace fil::cli::network_protocol {
struct Frame;
}

namespace fil::sim {
struct TraceRecord;
class World;
}

namespace fil::cli::detail {
// These values are part of the wire format in docs/serve_network.md.
enum class ProtocolEndReason : std::uint8_t {
    stop_request = 0U,
    input_eof = 1U,
    duration_reached = 2U,
    all_boards_stopped = 3U,
    runtime_error = 4U,
};

[[nodiscard]] bool writeProtocolHello(
    std::ostream& out, std::string_view network_name, const sim::World& world );
[[nodiscard]] bool writeProtocolTrace(std::ostream& out, const sim::TraceRecord& record);
[[nodiscard]] bool writeProtocolEnd(
    std::ostream& out, std::uint64_t time_ns, ProtocolEndReason reason, ExitCode exit_code, std::string_view message );

enum class ProtocolRequestOutcome {
    continue_session,
    stop_session,
    output_failed,
    // Park every board at the boundary where the request was applied and keep
    // servicing protocol requests without advancing simulation time.
    pause_session,
    // Leave a paused session; pacing resumes from the resume point rather than
    // catching up to the wall clock.
    resume_session,
};

// Request handling can emit traces synchronously. Read trace_output_failed
// after applying the request, before attempting to write its reply.
// Pause and resume are applied by the live loop at the slice boundary where
// the reply was written, so the request handler never advances simulation time.
[[nodiscard]] ProtocolRequestOutcome handleProtocolRequest(
    const network_protocol::Frame& request, sim::World& world, std::ostream& out, std::ostream& err, const bool& trace_output_failed );
} // namespace fil::cli::detail
