#include "commands.hpp"

#include "arguments.hpp"
#include "network_setup.hpp"

#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/debug/gdb_server.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/stimulus.hpp"
#include "fil/sim/world.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

namespace fil::cli::detail {

ExitCode debugBoardCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
    if (args.size() < 2U) {
        err << "fil: debug requires a board config or network config path\n";
        return ExitCode::usage_error;
    }
    debug::GdbServerOptions options;
    std::optional<std::string> debug_board_name;
    bool strict_mmio = false;
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option == "--cross-board-window-ns") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: --cross-board-window-ns requires a value\n";
                return ExitCode::usage_error;
            }
            const auto parsed = config::parseUnsigned(*value);
            if (!parsed) {
                err << "fil: --cross-board-window-ns requires a non-negative nanosecond value\n";
                return ExitCode::usage_error;
            }
            options.cross_board_window_ns = parsed.value();
        } else if (option == "--board") {
            const auto value = nextOptionValue(args, index);
            if (!value || value->empty()) {
                err << "fil: --board requires a board name\n";
                return ExitCode::usage_error;
            }
            debug_board_name = std::string(*value);
        } else if (option == "--gdb-port" || option == "--gdb-address" || option == "--telnet-port") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            if (option == "--gdb-address") {
                if (value->empty()) {
                    err << "fil: --gdb-address requires a non-empty address\n";
                    return ExitCode::usage_error;
                }
                options.bind_address = std::string(*value);
                continue;
            }
            const auto parsed = config::parseUnsigned(*value);
            if (!parsed || parsed.value() > 65535U) {
                err << "fil: " << option << " requires a TCP port in [0, 65535]\n";
                return ExitCode::usage_error;
            }
            if (option == "--telnet-port") options.telnet_port = static_cast<std::uint16_t>(parsed.value());
            else options.port = static_cast<std::uint16_t>(parsed.value());
        } else if (option == "--no-telnet") options.telnet_enabled = false;
        else if (option == "--once") options.once = true;
        else if (option == "--strict-mmio") strict_mmio = true;
        else if (option == "--lenient-mmio") strict_mmio = false;
        else {
            err << "fil: unknown debug option: " << option << '\n';
            return ExitCode::usage_error;
        }
    }

    auto board_config = config::loadBoardConfig(args[1]);
    if (!board_config) {
        if (auto network_config = config::loadNetworkConfig(args[1]); network_config) {
            if (!debug_board_name) {
                err << "fil: network debug requires --board NAME\n";
                return ExitCode::usage_error;
            }
            auto world = sim::World::load(network_config.value(), strict_mmio);
            if (!world) {
                err << "fil: " << formatError(world.error()) << '\n';
                return ExitCode::runtime_error;
            }
            auto* selected = world.value()->board(*debug_board_name);
            if (!selected) {
                err << "fil: unknown debug board: " << *debug_board_name << '\n';
                return ExitCode::usage_error;
            }
            world.value()->setDiagnosticsEnabled(false);
            std::vector<sim::ExpectationCheck> expectations;
            auto scheduled = scheduleConfiguredStimuli(network_config.value(), *world.value(), expectations);
            if (!scheduled) {
                err << "fil: " << formatError(scheduled.error()) << '\n';
                return ExitCode::config_error;
            }
            sim::ExpectationEvaluator evaluator(world.value()->trace(), expectations);
            options.world = world.value().get();
            auto served = debug::serveGdb(*selected, options, out);
            if (!served) {
                err << "fil: " << formatError(served.error()) << '\n';
                return ExitCode::runtime_error;
            }
            return ExitCode::success;
        }
        err << "fil: " << formatError(board_config.error()) << '\n';
        return ExitCode::config_error;
    }
    auto board = sim::Board::load(board_config.value(), strict_mmio);
    if (!board) {
        err << "fil: " << formatError(board.error()) << '\n';
        return board.error().category == ErrorCategory::config
            ? ExitCode::config_error : ExitCode::runtime_error;
    }

    if (debug_board_name && *debug_board_name != board.value()->config().name) {
        err << "fil: --board does not match board config\n";
        return ExitCode::usage_error;
    }
    auto served = debug::serveGdb(*board.value(), options, out);
    if (!served) {
        err << "fil: " << formatError(served.error()) << '\n';
        return ExitCode::runtime_error;
    }
    return ExitCode::success;
}

} // namespace fil::cli::detail
