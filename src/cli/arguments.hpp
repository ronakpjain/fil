#pragma once

#include "fil/common/error.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/sim/world.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace fil::cli::detail {
std::optional<std::string_view> nextOptionValue(
    const std::span<const std::string_view> args, std::size_t& index );

/**
 * @brief Parses a simulated-time limit into nanoseconds.
 *
 * A bare number is seconds; `ms`, `us`, `s`, and `m` suffixes select the unit.
 * Zero means unlimited. The value is independent of the emulated clock.
 *
 * @param option Option name used in diagnostics.
 * @param text User-supplied value.
 * @return Nanoseconds, or an invalid-argument error.
 */
Result<std::uint64_t> parseDurationNs(
    const std::string_view option, const std::string_view text );

Result<std::string_view> requireOptionValue(std::span<const std::string_view> args,
                                          std::size_t& index);
Result<std::uint64_t> parseUnsignedOption(std::string_view option, std::string_view value);

enum class RunMode { board, network, live, aarch64 };

struct RunArguments {
    sim::WorldRunOptions world;
    std::optional<std::uint64_t> duration_ns;
    std::optional<std::uint64_t> instruction_budget;
    std::optional<std::filesystem::path> trace_path;
    bool strict_mmio{};
    bool show_jit_stats{};
    bool show_cpu_state{};
    bool profile{};
    std::size_t profile_top{8U};
    bool show_jit_spans{};
    std::size_t jit_span_limit{8U};
    bool allow_breakpoint{};

    // False means the caller should try its command-specific options.
    Result<bool> consume(std::span<const std::string_view> args, std::size_t& index, RunMode mode);
    [[nodiscard]] sim::WorldRunOptions worldOptions() const;
};

struct PendingCanInjection {
    std::string bus;
    std::uint64_t at_ms{0};
    devices::CanFrame frame;
};

struct PendingAdcInjection {
    std::string board;
    std::string instance;
    std::uint8_t channel{0};
    std::uint16_t value{0};
};

struct PendingGpioInjection {
    std::string board;
    std::string port;
    std::uint8_t pin{0};
    std::optional<bool> level; ///< nullopt releases the externally driven pin.
};

Result<PendingCanInjection> parseCanInjection(std::string_view text);
Result<PendingAdcInjection> parseAdcInjection(std::string_view text);
Result<PendingGpioInjection> parseGpioInjection(std::string_view text);
} // namespace fil::cli::detail
