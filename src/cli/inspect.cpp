#include "commands.hpp"

#include "../cpu/instruction_info.hpp"
#include "network_setup.hpp"
#include "fil/common/error.hpp"
#include "fil/common/format.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/cpu/decoder.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/stimulus.hpp"
#include "fil/sim/world.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <ostream>
#include <utility>
#include <vector>

namespace fil::cli::detail {
ExitCode inspectElfCommand(const std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() != 2) {
        err << "fil: inspect-elf requires exactly one firmware path\n";
        return ExitCode::usage_error;
    }
    auto image = elf::load(args[1]);
    if (!image) {
        err << "fil: " << formatError(image.error()) << '\n';
        return ExitCode::runtime_error;
    }
    out << elf::inspect(image.value(), args[1]);
    return ExitCode::success;
}

ExitCode inspectConfigCommand(const std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() != 2) {
        err << "fil: inspect-config requires exactly one config path\n";
        return ExitCode::usage_error;
    }

    auto board = config::loadBoardConfig(args[1]);
    if (board) {
        out << config::normalize(board.value());
        return ExitCode::success;
    }

    auto mcu = config::loadMcuConfig(args[1]);
    if (mcu) {
        out << config::normalize(mcu.value());
        return ExitCode::success;
    }

    auto network = config::loadNetworkConfig(args[1]);
    if (network) {
        out << config::normalize(network.value());
        return ExitCode::success;
    }

    auto stimulus = sim::loadStimulusScript(args[1]);
    if (stimulus) {
        out << sim::normalizeStimulusScript(stimulus.value());
        return ExitCode::success;
    }

    err << "fil: input is not a valid board, MCU, network, or stimulus script\n"
        << "  board: " << formatError(board.error()) << '\n'
        << "  mcu: " << formatError(mcu.error()) << '\n'
        << "  network: " << formatError(network.error()) << '\n'
        << "  stimulus: " << formatError(stimulus.error()) << '\n';
    return ExitCode::config_error;
}

ExitCode inspectCpuCommand(std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() < 2U) {
        err << "fil: inspect-cpu requires a board or network config path\n";
        return ExitCode::usage_error;
    }
    std::optional<std::string_view> board_name;
    std::optional<std::string_view> register_name;
    std::string_view core_name = "cpu";
    bool json = false;
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const auto option = args[index];
        if (option == "--json") {
            json = true;
            continue;
        }
        if (option != "--board" && option != "--core" && option != "--register") {
            err << "fil: unknown inspect-cpu option: " << option << '\n';
            return ExitCode::usage_error;
        }
        if (++index >= args.size()) {
            err << "fil: " << option << " requires a value\n";
            return ExitCode::usage_error;
        }
        if (option == "--board")
            board_name = args[index];
        else if (option == "--core")
            core_name = args[index];
        else
            register_name = args[index];
    }
    const auto network = loadNetworkView(args[1]);
    if (!network) {
        err << "fil: " << formatError(network.error()) << '\n';
        return network.error().category == ErrorCategory::config ? ExitCode::config_error : ExitCode::runtime_error;
    }
    auto world = sim::World::load(network.value(), false);
    if (!world) {
        err << "fil: " << formatError(world.error()) << '\n';
        return world.error().category == ErrorCategory::config ? ExitCode::config_error : ExitCode::runtime_error;
    }
    const auto names = world.value()->boardNames();
    if (board_name && std::find(names.begin(), names.end(), *board_name) == names.end()) {
        err << "fil: unknown board: " << *board_name << '\n';
        return ExitCode::usage_error;
    }
    if (core_name != "cpu") {
        err << "fil: unknown core '" << core_name << "' (available: cpu)\n";
        return ExitCode::usage_error;
    }
    std::vector<std::pair<std::string_view, cpu::CpuStateSnapshot>> snapshots;
    for (const auto name : names) {
        if (board_name && name != *board_name) continue;
        const sim::Board* board = world.value()->board(name);
        if (board == nullptr) continue;
        auto snapshot = cpu::snapshotCortexM(board->cpu());
        if (register_name && snapshot.find(*register_name) == nullptr) {
            err << "fil: register not found on " << name << ": " << *register_name << '\n';
            return ExitCode::usage_error;
        }
        snapshots.emplace_back(name, std::move(snapshot));
    }
    if (snapshots.empty()) {
        err << "fil: no matching boards\n";
        return ExitCode::usage_error;
    }
    if (json) {
        out << "{\"boards\":[";
        for (std::size_t i = 0; i < snapshots.size(); ++i) {
            if (i != 0U) out << ',';
            out << "{\"name\":\"";
            writeJsonEscaped(out, snapshots[i].first);
            out << '"';
            if (register_name) {
                const auto& reg = *snapshots[i].second.find(*register_name);
                out << ",\"register\":\"";
                writeJsonEscaped(out, reg.name);
                out << "\",\"value\":\"" << cpu::formatRegisterValue(reg) << '"';
            } else {
                out << ",\"cpu\":" << cpu::formatCpuStateJson(snapshots[i].second);
            }
            out << '}';
        }
        out << "]}\n";
        return ExitCode::success;
    }
    for (const auto& [name, snapshot] : snapshots) {
        out << "board: " << name << '\n';
        if (register_name) {
            const auto& reg = *snapshot.find(*register_name);
            out << reg.name << " = " << cpu::formatRegisterValue(reg) << '\n';
        } else {
            out << cpu::formatCpuState(snapshot);
        }
    }
    return ExitCode::success;
}

ExitCode disassembleWindowCommand(const std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() < 2U) {
        err << "fil: disasm-window requires a firmware path\n";
        return ExitCode::usage_error;
    }
    std::optional<std::uint32_t> address;
    std::uint64_t count = 32U;
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option != "--addr" && option != "--count") {
            err << "fil: unknown disasm-window option: " << option << '\n';
            return ExitCode::usage_error;
        }
        if (++index >= args.size()) {
            err << "fil: " << option << " requires a value\n";
            return ExitCode::usage_error;
        }
        auto parsed = config::parseUnsigned(args[index]);
        if (!parsed) {
            err << "fil: invalid value for " << option << ": " << parsed.error().message << '\n';
            return ExitCode::usage_error;
        }
        if (option == "--addr") {
            if (parsed.value() > std::numeric_limits<std::uint32_t>::max()) {
                err << "fil: disassembly address exceeds target address space\n";
                return ExitCode::usage_error;
            }
            address = static_cast<std::uint32_t>(parsed.value());
        } else {
            count = parsed.value();
        }
    }
    auto image = elf::load(args[1]);
    if (!image) {
        err << "fil: " << formatError(image.error()) << '\n';
        return ExitCode::runtime_error;
    }
    std::uint32_t pc = address.value_or(image.value().entryPoint() & ~1U);
    if ((pc & 1U) != 0U) {
        err << "fil: disassembly address must be halfword aligned\n";
        return ExitCode::usage_error;
    }
    for (std::uint64_t index = 0U; index < count; ++index) {
        auto first_bytes = image.value().readLoadImage(pc, 2U);
        if (!first_bytes) {
            err << "fil: " << formatError(first_bytes.error()) << '\n';
            return ExitCode::runtime_error;
        }
        const std::uint16_t first =
            static_cast<std::uint16_t>(first_bytes.value()[0]) |
            static_cast<std::uint16_t>(static_cast<std::uint16_t>(first_bytes.value()[1]) << 8U);
        const bool wide = cpu::is32BitThumbPrefix(first);
        std::uint16_t second = 0U;
        if (wide) {
            if (pc > std::numeric_limits<std::uint32_t>::max() - 2U) {
                err << "fil: wide instruction wraps the target address space\n";
                return ExitCode::runtime_error;
            }
            auto second_bytes = image.value().readLoadImage(pc + 2U, 2U);
            if (!second_bytes) {
                err << "fil: " << formatError(second_bytes.error()) << '\n';
                return ExitCode::runtime_error;
            }
            second = static_cast<std::uint16_t>(second_bytes.value()[0]) |
                     static_cast<std::uint16_t>(static_cast<std::uint16_t>(second_bytes.value()[1]) << 8U);
        }
        const auto decoded = wide ? cpu::decode32(first, second) : cpu::decode16(first);
        out << "0x" << std::hex << std::setfill('0') << std::setw(8) << pc << ": " << std::setw(4) << first;
        if (wide)
            out << ' ' << std::setw(4) << second;
        else
            out << "     ";
        out << "  " << (decoded ? cpu::detail::instructionName(decoded->kind) : "unsupported");
        if (const elf::ElfSymbol* symbol = image.value().symbolAtOrBefore(pc)) {
            out << "  ; " << symbol->name << "+0x" << (pc - symbol->address);
        }
        out << std::dec << '\n';
        const std::uint32_t width = wide ? 4U : 2U;
        if (pc > std::numeric_limits<std::uint32_t>::max() - width) break;
        pc += width;
    }
    return ExitCode::success;
}
} // namespace fil::cli::detail
