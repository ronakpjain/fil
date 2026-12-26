#pragma once

#include "fil/cli/cli.hpp"

#include <iosfwd>
#include <span>
#include <string_view>

namespace fil::cli::detail {
// Internal command handlers: args[0] is the command name.
ExitCode linuxCommand(std::span<const std::string_view> args, std::ostream& out, std::ostream& err);

ExitCode inspectElfCommand(
    std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode inspectConfigCommand(
    std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode inspectCpuCommand(
    std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode tuiCommand(
    std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode disassembleWindowCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode runBoardCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode debugBoardCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode compareStlinkCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode runNetworkCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode watchNetworkCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );

ExitCode serveNetworkCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err );
} // namespace fil::cli::detail
