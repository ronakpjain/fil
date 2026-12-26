#pragma once

#include "fil/aarch64/machine.hpp"
#include "fil/sim/execution.hpp"

namespace fil::sim {
// AArch64 execution uses a 64-bit virtual PC, including for breakpoints and traces.
class Aarch64Board {
public:
    explicit Aarch64Board(std::span<std::uint8_t> memory)
        : cpu(memory) {}

    aarch64::Machine cpu;
    EventLoop events;
    TraceRecorder trace;
    aarch64::Stop run(const ExecutionOptions<std::uint64_t>& options);

private:
    CycleClock clock_;
};
} // namespace fil::sim
