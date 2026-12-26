#pragma once

#include "fil/cpu/cortex_a53.hpp"
#include "fil/sim/execution.hpp"
#include "fil/sim/profile.hpp"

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
    [[nodiscard]] ProfileSummary profileSummary(std::size_t top = 8U) const { return profile_.summary(top); }

private:
    CycleClock clock_;
    ProfileSampler profile_;
};
} // namespace fil::sim
