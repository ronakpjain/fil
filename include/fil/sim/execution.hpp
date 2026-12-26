#pragma once

#include "fil/common/format.hpp"
#include "fil/common/numeric.hpp"
#include "fil/sim/trace.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace fil::sim {
inline void advanceEvents(EventLoop& events, SimTimeNs elapsed, bool owned = false) {
    const auto summary = owned ? events.runOwnedEvents(events.activeOwner(), saturatingAdd(events.now(), elapsed))
                               : events.advanceBy(elapsed);
    if (summary.same_time_limit_hit) { throw std::runtime_error("event loop exceeded same-time callback limit"); }
}

// The ISA supplies the PC width and the next CPU-local interrupt boundary.
// Both board types use the same time conversion, including fractional cycles.
class CycleClock {
public:
    SimTimeNs account(std::uint64_t cycles, std::uint64_t frequency) noexcept;
    SimTimeNs elapsed(std::uint64_t cycles, std::uint64_t frequency) const noexcept {
        auto copy = *this;
        return copy.account(cycles, frequency);
    }
    std::uint64_t before(std::uint64_t frequency, SimTimeNs now, std::optional<SimTimeNs> horizon,
                         std::optional<std::uint64_t> interrupt = {}) const noexcept;

private:
    std::uint64_t time_fraction_{};
};

template <typename Address> struct ExecutionOptions {
    std::uint64_t max_instructions{50'000'000};
    SimTimeNs duration_ns{1'000'000'000};
    std::optional<Address> stop_address;
    std::span<const Address> breakpoints;
    bool trace_instructions{};
    bool enable_jit{true};
    bool profile{};

    bool canBatch() const { return enable_jit && !trace_instructions && !stop_address && breakpoints.empty(); }

    std::optional<std::string> debugStop(Address pc, Address ignored_bits = 0) const {
        if (stop_address && pc == (*stop_address & ~ignored_bits)) {
            return "target address reached at " + hexValue(pc, 2 * sizeof(Address));
        }
        if (std::find(breakpoints.begin(), breakpoints.end(), pc) != breakpoints.end()) {
            return "breakpoint address reached at " + hexValue(pc, 2 * sizeof(Address));
        }
        return {};
    }
};

class ExecutionWindow {
public:
    template <typename Address>
    ExecutionWindow(EventLoop& loop, const ExecutionOptions<Address>& options, bool owned = false)
        : loop_(loop),
          owned_(owned),
          budget_(options.max_instructions),
          deadline_(options.duration_ns ? saturatingAdd(loop.now(), options.duration_ns) : 0) {}

    std::uint64_t remaining(std::uint64_t retired) const { return retired < budget_ ? budget_ - retired : 0; }
    bool expired() const { return deadline_ && loop_.now() >= deadline_; }
    std::optional<SimTimeNs> horizon() const {
        auto next = owned_ ? loop_.nextScheduledTime(loop_.activeOwner()) : loop_.nextScheduledTime();
        if (deadline_ && (!next || deadline_ < *next)) { return deadline_; }
        return next;
    }

    template <typename Address>
    void instruction(TraceRecorder& trace, std::string_view source, Address pc, std::uint32_t raw) const {
        trace.record(loop_.now(), std::string(source), "instr",
                     {{"pc", hexValue(pc, 2 * sizeof(Address))}, {"raw", hex32(raw)}});
    }

private:
    EventLoop& loop_;
    bool owned_;
    std::uint64_t budget_;
    SimTimeNs deadline_;
};
} // namespace fil::sim
