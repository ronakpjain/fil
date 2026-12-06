#pragma once

/** @file watchpoints.hpp
 *  @brief Rich data watchpoints, trigger records, and stop/resume policy.
 *
 * The board's legacy Watchpoint is a coarse address/range/access filter. This
 * layer adds value predicates and complete trigger records for debuggers and
 * validation tests, and converts representable specifications back to the
 * board form for existing execution paths.
 */

#include "fil/sim/board.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace fil::debug {

/** @brief Bit-masked comparison applied to a watchpoint access value. */
struct WatchpointValuePredicate {
    std::uint64_t value{0};                              ///< Expected masked value.
    std::uint64_t mask{std::numeric_limits<std::uint64_t>::max()}; ///< Bits compared.

    /** @brief Tests one access value against this predicate. */
    [[nodiscard]] bool matches(const std::uint64_t candidate) const noexcept {
        return (candidate & mask) == (value & mask);
    }
};

/** @brief One rich watchpoint specification. */
struct WatchpointSpec {
    std::uint32_t address{0};                 ///< First watched byte.
    std::uint32_t width{1};                   ///< Watched byte count; zero is ignored.
    sim::Watchpoint::Access access{sim::Watchpoint::Access::write}; ///< Access kind.
    std::optional<WatchpointValuePredicate> value; ///< Optional value filter.
    bool stop{true};                          ///< Whether a hit halts the target.
    std::uint32_t maximum_triggers{0};        ///< Zero means unlimited triggers.
    std::optional<std::uint8_t> access_width{}; ///< Exact data access size when set.
};

/** @brief One observed guest data access supplied by the execution engine. */
struct WatchpointAccess {
    sim::SimTimeNs time_ns{0};  ///< Instruction completion time.
    std::uint32_t pc{0};        ///< Address of the instruction that accessed data.
    std::uint32_t address{0};   ///< First accessed byte.
    std::uint8_t width{0};      ///< Access width in bytes.
    bool write{false};          ///< True for stores, false for loads.
    std::optional<std::uint64_t> old_value; ///< Unavailable for side-effecting MMIO stores.
    std::uint64_t new_value{0}; ///< Stored or loaded value, zero-padded to 64 bits.
};

/** @brief Complete record emitted for one matched watchpoint access. */
struct WatchpointTrigger {
    sim::SimTimeNs time_ns{0};  ///< Instruction completion time.
    std::uint32_t pc{0};        ///< Accessing instruction address.
    std::uint32_t address{0};   ///< First accessed byte.
    std::optional<std::uint64_t> old_value; ///< Value before the access, if observable.
    std::uint64_t new_value{0}; ///< Value after the access.
    bool write{false};          ///< True for stores.
    std::size_t watchpoint{0};  ///< Index of the matching specification.
    bool stopped{false};        ///< Whether this trigger latched the stopped state.
};

namespace detail {

[[nodiscard]] inline std::string watchpointHex(const std::uint64_t value, const unsigned digits) {
    static constexpr char hexadecimal[] = "0123456789abcdef";
    std::string text(digits, '0');
    std::uint64_t remaining = value;
    for (unsigned index = 0U; index < digits; ++index) {
        text[digits - index - 1U] = hexadecimal[remaining & 0x0fU];
        remaining >>= 4U;
    }
    return text;
}

} // namespace detail

/** @brief Stable trace fields for one watchpoint trigger record. */
[[nodiscard]] inline std::vector<sim::TraceField> watchpointTraceFields(
    const WatchpointTrigger& trigger
) {
    return {
        {"pc", "0x" + detail::watchpointHex(trigger.pc, 8U)},
        {"address", "0x" + detail::watchpointHex(trigger.address, 8U)},
        {"access", trigger.write ? "write" : "read"},
        {"old", trigger.old_value ? "0x" + detail::watchpointHex(*trigger.old_value, 16U) : "unavailable"},
        {"new", "0x" + detail::watchpointHex(trigger.new_value, 16U)},
        {"watchpoint", std::to_string(trigger.watchpoint)},
        {"stopped", trigger.stopped ? "true" : "false"},
    };
}

/** @brief Appends a timestamped watchpoint trigger record to a trace sink. */
inline void recordWatchpoint(
    sim::TraceRecorder& trace,
    std::string source,
    const WatchpointTrigger& trigger
) {
    static_cast<void>(trace.record(
        trigger.time_ns, std::move(source), "watchpoint", watchpointTraceFields(trigger)));
}

/**
 * @brief Evaluates rich watchpoints and latches the stop/resume policy.
 *
 * Once a spec with `stop` set matches, stopped() becomes true and subsequent
 * accesses are ignored until resume(). Specs with `stop` false still produce
 * trigger records but leave execution running. Each spec can cap its trigger
 * count, which is useful for deterministic test diagnostics.
 */
class WatchpointController {
public:
    /** @brief Adds a specification and returns its stable index. */
    std::size_t add(WatchpointSpec spec) {
        specs_.push_back(SpecState{std::move(spec), 0U});
        return specs_.size() - 1U;
    }

    /** @brief Removes every specification and clears the stopped state. */
    void clear() noexcept {
        specs_.clear();
        stopped_ = false;
    }

    /** @brief Whether no watchpoints are installed. */
    [[nodiscard]] bool empty() const noexcept { return specs_.empty(); }

    /** @brief Number of installed specifications. */
    [[nodiscard]] std::size_t size() const noexcept { return specs_.size(); }

    /** @brief Reads one installed specification. */
    [[nodiscard]] const WatchpointSpec& spec(const std::size_t index) const {
        return specs_.at(index).spec;
    }

    /** @brief Whether a stop condition is currently latched. */
    [[nodiscard]] bool stopped() const noexcept { return stopped_; }

    /** @brief Clears a latched stop so execution may observe further hits. */
    void resume() noexcept { stopped_ = false; }

    /**
     * @brief Evaluates one guest access.
     * @return The trigger when a specification matches and is still enabled.
     */
    [[nodiscard]] std::optional<WatchpointTrigger> observe(const WatchpointAccess& access) {
        if (stopped_ || access.width == 0U) return std::nullopt;
        const std::uint64_t access_end =
            static_cast<std::uint64_t>(access.address) + access.width;
        for (std::size_t index = 0U; index < specs_.size(); ++index) {
            SpecState& state = specs_[index];
            const WatchpointSpec& spec = state.spec;
            if (spec.width == 0U) continue;
            if (spec.maximum_triggers != 0U
                && state.triggers >= spec.maximum_triggers) continue;
            if (spec.access == sim::Watchpoint::Access::write && !access.write) continue;
            if (spec.access == sim::Watchpoint::Access::read && access.write) continue;
            if (spec.access_width && access.width != *spec.access_width) continue;
            const std::uint64_t watch_end =
                static_cast<std::uint64_t>(spec.address) + spec.width;
            if (access.address >= watch_end || spec.address >= access_end) continue;
            if (spec.value && !spec.value->matches(access.new_value)) continue;

            ++state.triggers;
            const bool latch = spec.stop;
            if (latch) stopped_ = true;
            return WatchpointTrigger{
                access.time_ns,
                access.pc,
                access.address,
                access.old_value,
                access.new_value,
                access.write,
                index,
                latch,
            };
        }
        return std::nullopt;
    }

    /**
     * @brief Converts representable specs to the board's coarse watchpoint form.
     *
     * Omit predicates, access size filters, trigger limits, and non-stopping
     * specs. Pass this controller in BoardRunOptions to use those features.
     */
    [[nodiscard]] std::vector<sim::Watchpoint> boardWatchpoints() const {
        std::vector<sim::Watchpoint> watchpoints;
        watchpoints.reserve(specs_.size());
        for (const SpecState& state : specs_) {
            if (!state.spec.stop || state.spec.value || state.spec.access_width
                || state.spec.maximum_triggers != 0U) continue;
            watchpoints.push_back(sim::Watchpoint{
                state.spec.address, state.spec.width, state.spec.access,
            });
        }
        return watchpoints;
    }

private:
    struct SpecState {
        WatchpointSpec spec;
        std::uint32_t triggers{0};
    };

    std::vector<SpecState> specs_;
    bool stopped_{false};
};

} // namespace fil::debug
