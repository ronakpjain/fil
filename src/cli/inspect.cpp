#include "commands.hpp"

#include "../cpu/instruction_info.hpp"
#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/decoder.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/stimulus.hpp"

#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <ostream>

namespace fil::cli::detail {

ExitCode inspectElfCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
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

ExitCode inspectConfigCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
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

ExitCode disassembleWindowCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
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
        const std::uint16_t first = static_cast<std::uint16_t>(first_bytes.value()[0])
            | static_cast<std::uint16_t>(static_cast<std::uint16_t>(first_bytes.value()[1]) << 8U);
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
            second = static_cast<std::uint16_t>(second_bytes.value()[0])
                | static_cast<std::uint16_t>(static_cast<std::uint16_t>(second_bytes.value()[1]) << 8U);
        }
        const auto decoded = wide ? cpu::decode32(first, second) : cpu::decode16(first);
        out << "0x" << std::hex << std::setfill('0') << std::setw(8) << pc << ": "
            << std::setw(4) << first;
        if (wide) out << ' ' << std::setw(4) << second;
        else out << "     ";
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
