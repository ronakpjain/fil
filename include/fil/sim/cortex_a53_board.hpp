#pragma once

#include "fil/cpu/cortex_a53.hpp"
#include "fil/sim/execution.hpp"

namespace fil::sim {
// AArch64 execution uses a 64-bit virtual PC, including for breakpoints and traces.
class CortexA53Board {
public:
    explicit CortexA53Board(std::span<std::uint8_t> memory)
        : cpu(memory) {}

    cpu::CortexA53 cpu;
    EventLoop events;
    TraceRecorder trace;
    cpu::A64Stop run(const ExecutionOptions<std::uint64_t>& options);

private:
    CycleClock clock_;
};
} // namespace fil::sim
