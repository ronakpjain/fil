#include "arguments.hpp"

#include "fil/config/config.hpp"

#include <limits>
#include <sstream>
#include <vector>

namespace fil::cli::detail {
namespace {
std::optional<std::uint8_t> hexNibble(const char value) noexcept {
    if (value >= '0' && value <= '9') return static_cast<std::uint8_t>(value - '0');
    if (value >= 'a' && value <= 'f') return static_cast<std::uint8_t>(value - 'a' + 10);
    if (value >= 'A' && value <= 'F') return static_cast<std::uint8_t>(value - 'A' + 10);
    return std::nullopt;
}

std::vector<std::string> splitTokens(const std::string_view text) {
    std::istringstream stream{std::string(text)};
    std::vector<std::string> tokens;
    std::string token;
    while (stream >> token) tokens.push_back(token);
    return tokens;
}
} // namespace

std::optional<std::string_view> nextOptionValue(
    const std::span<const std::string_view> args, std::size_t& index ) {
    if (index + 1U >= args.size()) return std::nullopt;
    return args[++index];
}

Result<std::string_view> requireOptionValue(const std::span<const std::string_view> args,
                                           std::size_t& index) {
    const std::string_view option = args[index];
    if (const auto value = nextOptionValue(args, index)) return *value;
    return argumentError(std::string(option) + " requires a value");
}

Result<std::uint64_t> parseUnsignedOption(const std::string_view option, const std::string_view value) {
    auto parsed = config::parseUnsigned(value);
    if (parsed) return parsed.value();
    return argumentError("invalid value for " + std::string(option) + ": " + parsed.error().message);
}

Result<bool> RunArguments::consume(const std::span<const std::string_view> args,
                                   std::size_t& index, const RunMode mode) {
    const std::string_view option = args[index];
    const bool live = mode == RunMode::live;
    const bool network = mode == RunMode::network || live;
    if (mode == RunMode::aarch64 && option != "--duration" && option != "--instruction-budget" &&
        option != "--trace" && option != "--trace-instr" && option != "--jit-stats" &&
        option != "--cpu-state" && option != "--profile" && option != "--profile-top" &&
        option != "--jit-spans") return false;
    if (option == "--duration") {
        const auto value = requireOptionValue(args, index);
        if (!value) return value.error();
        const auto parsed = parseDurationNs(option, value.value());
        if (!parsed) return parsed.error();
        duration_ns = parsed.value();
    } else if (option == "--instruction-budget" || option == "--adc-decimation"
               || (network && (option == "--quantum" || option == "--cross-board-window-ns"))) {
        const auto value = requireOptionValue(args, index);
        if (!value) return value.error();
        const auto parsed = parseUnsignedOption(option, value.value());
        if (!parsed) return parsed.error();
        const auto number = parsed.value();
        if (option == "--instruction-budget") instruction_budget = number;
        else if (option == "--quantum") world.instruction_quantum = number;
        else if (option == "--cross-board-window-ns") world.cross_board_window_ns = number;
        else {
            if (number == 0U || number > 1024U) return argumentError("--adc-decimation requires a factor in [1, 1024]");
            world.adc_decimation = static_cast<std::uint32_t>(number);
        }
    } else if (!live && option == "--trace") {
        const auto value = requireOptionValue(args, index);
        if (!value) return value.error();
        trace_path.emplace(value.value());
    } else if (option == "--strict-mmio") strict_mmio = true;
    else if (option == "--lenient-mmio") strict_mmio = false;
    else if (option == "--trace-instr") world.trace_instructions = true;
    else if (option == "--detect-spin") world.detect_spin = true;
    else if (!live && option == "--no-detect-spin") world.detect_spin = false;
    else if (!live && option == "--jit-stats") show_jit_stats = true;
    else if (!live && option == "--cpu-state") show_cpu_state = true;
    else if (!live && option == "--profile") profile = true;
    else if (!live && option == "--jit-spans") {
        const auto value = requireOptionValue(args, index);
        if (!value) return value.error();
        const auto parsed = parseUnsignedOption(option, value.value());
        if (!parsed) return parsed.error();
        if (parsed.value() == 0U || parsed.value() > 64U) {
            return argumentError("--jit-spans requires a count in [1, 64]");
        }
        show_jit_spans = true;
        jit_span_limit = static_cast<std::size_t>(parsed.value());
    }
    else if (!live && option == "--profile-top") {
        const auto value = requireOptionValue(args, index);
        if (!value) return value.error();
        const auto parsed = parseUnsignedOption(option, value.value());
        if (!parsed) return parsed.error();
        if (parsed.value() == 0U || parsed.value() > 128U) {
            return argumentError("--profile-top requires a count in [1, 128]");
        }
        profile = true;
        profile_top = static_cast<std::size_t>(parsed.value());
    }
    else if (!live && option == "--allow-breakpoint") allow_breakpoint = true;
    else if (network && option == "--parallel-lanes") world.enable_parallel_lanes = true;
    else if (network && option == "--no-parallel-lanes") world.enable_parallel_lanes = false;
    else return false;
    return true;
}

sim::WorldRunOptions RunArguments::worldOptions() const {
    auto options = world;
    options.duration_ns = duration_ns.value_or(0U);
    const auto budget = instruction_budget.value_or(0U);
    options.max_instructions_per_board = budget == 0U ? std::numeric_limits<std::uint64_t>::max() : budget;
    options.profile = profile;
    return options;
}

Result<std::uint64_t> parseDurationNs(
    const std::string_view option, const std::string_view text ) {
    std::string_view number = text;
    std::uint64_t multiplier = 1'000'000'000ULL; // Bare numbers are seconds.
    if (text.size() >= 2U && text.ends_with("ms")) {
        number = text.substr(0U, text.size() - 2U);
        multiplier = 1'000'000ULL;
    } else if (text.size() >= 2U && text.ends_with("us")) {
        number = text.substr(0U, text.size() - 2U);
        multiplier = 1'000ULL;
    } else if (text.size() >= 1U && text.ends_with('s')) {
        number = text.substr(0U, text.size() - 1U);
        multiplier = 1'000'000'000ULL;
    } else if (text.size() >= 1U && text.ends_with('m')) { number = text.substr(0U, text.size() - 1U); multiplier = 60'000'000'000ULL; }
    const auto parsed = config::parseUnsigned(number);
    if (!parsed) {
        return argumentError(std::string(option) + " requires a number with an optional us, ms, s, or m suffix");
    }
    if (parsed.value() != 0U && parsed.value() > std::numeric_limits<std::uint64_t>::max() / multiplier) {
        return argumentError(std::string(option) + " is too large");
    }
    return parsed.value() * multiplier;
}

Result<PendingCanInjection> parseCanInjection(const std::string_view text) {
    const std::size_t first_colon = text.find(':');
    const std::size_t second_colon = first_colon == std::string_view::npos ? std::string_view::npos : text.find(':', first_colon + 1U);
    if (first_colon == 0U || first_colon == std::string_view::npos || second_colon == std::string_view::npos) {
        return argumentError("CAN injection must be BUS[@TIME_MS]:ID:HEXDATA");
    }
    PendingCanInjection injection;
    std::string_view endpoint = text.substr(0U, first_colon);
    const std::size_t at = endpoint.find('@');
    if (at != std::string_view::npos) {
        if (at == 0U || at + 1U == endpoint.size()) { return argumentError("invalid CAN injection time"); }
        auto parsed_time = config::parseUnsigned(endpoint.substr(at + 1U));
        if (!parsed_time) return parsed_time.error();
        injection.at_ms = parsed_time.value();
        endpoint = endpoint.substr(0U, at);
    }
    injection.bus = std::string(endpoint);

    auto parsed_id = config::parseUnsigned(
        text.substr(first_colon + 1U, second_colon - first_colon - 1U) );
    if (!parsed_id || parsed_id.value() > 0x1fffffffU) { return argumentError("invalid CAN injection identifier"); }
    injection.frame.id = static_cast<std::uint32_t>(parsed_id.value());
    injection.frame.extended = injection.frame.id > 0x7ffU;

    const std::string_view payload = text.substr(second_colon + 1U);
    if ((payload.size() & 1U) != 0U || payload.size() > injection.frame.data.size() * 2U) {
        return argumentError("CAN injection payload must contain 0..64 complete hex bytes");
    }
    const std::size_t byte_count = payload.size() / 2U;
    const auto dlc = devices::lengthToDlc(byte_count);
    if (!dlc || devices::dlcToLength(*dlc) != byte_count) {
        return argumentError("CAN-FD payload length must be 0..8, 12, 16, 20, 24, 32, 48, or 64");
    }
    for (std::size_t index = 0; index < byte_count; ++index) {
        const auto high = hexNibble(payload[index * 2U]);
        const auto low = hexNibble(payload[index * 2U + 1U]);
        if (!high || !low) { return argumentError("CAN injection payload is not hexadecimal"); }
        injection.frame.data[index] = static_cast<std::uint8_t>((*high << 4U) | *low);
    }
    injection.frame.dlc = *dlc;
    injection.frame.fd = byte_count > 8U;
    return injection;
}

Result<PendingAdcInjection> parseAdcInjection(const std::string_view text) {
    const auto tokens = splitTokens(text);
    if (tokens.size() != 5U) { return argumentError("ADC injection must be adc BOARD INSTANCE CHANNEL VALUE"); }
    PendingAdcInjection injection;
    injection.board = tokens[1];
    injection.instance = tokens[2];
    const auto channel = config::parseUnsigned(tokens[3]);
    if (!channel || channel.value() > 19U) {
        return argumentError("ADC injection channel must be an integer from 0 through 19");
    }
    const auto value = config::parseUnsigned(tokens[4]);
    if (!value || value.value() > 0x0fffU) {
        return argumentError("ADC injection value must be an integer from 0 through 4095");
    }
    injection.channel = static_cast<std::uint8_t>(channel.value());
    injection.value = static_cast<std::uint16_t>(value.value());
    return injection;
}

Result<PendingGpioInjection> parseGpioInjection(const std::string_view text) {
    const auto tokens = splitTokens(text);
    if (tokens.size() != 5U) { return argumentError("GPIO injection must be gpio BOARD PORT PIN VALUE"); }
    PendingGpioInjection injection;
    injection.board = tokens[1];
    injection.port = tokens[2];
    const auto pin = config::parseUnsigned(tokens[3]);
    if (!pin || pin.value() > 15U) { return argumentError("GPIO injection pin must be an integer from 0 through 15"); }
    if (tokens[4] == "release") {
        injection.level = std::nullopt;
    } else if (tokens[4] == "0") {
        injection.level = false;
    } else if (tokens[4] == "1") {
        injection.level = true;
    } else {
        return argumentError("GPIO injection value must be 0, 1, or release");
    }
    injection.pin = static_cast<std::uint8_t>(pin.value());
    return injection;
}
} // namespace fil::cli::detail
