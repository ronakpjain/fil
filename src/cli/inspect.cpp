#include "commands.hpp"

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

namespace {

std::string_view instructionName(const cpu::InstrKind kind) noexcept {
    using cpu::InstrKind;
    switch (kind) {
    case InstrKind::undefined: return "undefined";
    case InstrKind::mov: return "mov";
    case InstrKind::movw: return "movw";
    case InstrKind::movt: return "movt";
    case InstrKind::add: return "add";
    case InstrKind::adc: return "adc";
    case InstrKind::sub: return "sub";
    case InstrKind::sbc: return "sbc";
    case InstrKind::rsb: return "rsb";
    case InstrKind::cmp: return "cmp";
    case InstrKind::cmn: return "cmn";
    case InstrKind::tst: return "tst";
    case InstrKind::and_: return "and";
    case InstrKind::orr: return "orr";
    case InstrKind::eor: return "eor";
    case InstrKind::bic: return "bic";
    case InstrKind::mvn: return "mvn";
    case InstrKind::orn: return "orn";
    case InstrKind::mul: return "mul";
    case InstrKind::mla: return "mla";
    case InstrKind::mls: return "mls";
    case InstrKind::umull: return "umull";
    case InstrKind::udiv: return "udiv";
    case InstrKind::clz: return "clz";
    case InstrKind::bfc: return "bfc";
    case InstrKind::ubfx: return "ubfx";
    case InstrKind::sxtb: return "sxtb";
    case InstrKind::sxth: return "sxth";
    case InstrKind::uxtb: return "uxtb";
    case InstrKind::uxth: return "uxth";
    case InstrKind::rev: return "rev";
    case InstrKind::rev16: return "rev16";
    case InstrKind::revsh: return "revsh";
    case InstrKind::sdiv: return "sdiv";
    case InstrKind::smull: return "smull";
    case InstrKind::uadd8: return "uadd8";
    case InstrKind::sel: return "sel";
    case InstrKind::lsl: return "lsl";
    case InstrKind::lsr: return "lsr";
    case InstrKind::asr: return "asr";
    case InstrKind::ror: return "ror";
    case InstrKind::rrx: return "rrx";
    case InstrKind::ldr: return "ldr";
    case InstrKind::str: return "str";
    case InstrKind::ldrb: return "ldrb";
    case InstrKind::strb: return "strb";
    case InstrKind::ldrh: return "ldrh";
    case InstrKind::strh: return "strh";
    case InstrKind::ldrsb: return "ldrsb";
    case InstrKind::ldrsh: return "ldrsh";
    case InstrKind::ldrd: return "ldrd";
    case InstrKind::strd: return "strd";
    case InstrKind::ldm: return "ldm";
    case InstrKind::stm: return "stm";
    case InstrKind::push: return "push";
    case InstrKind::pop: return "pop";
    case InstrKind::b: return "b";
    case InstrKind::bl: return "bl";
    case InstrKind::bx: return "bx";
    case InstrKind::blx: return "blx";
    case InstrKind::tbb: return "tbb";
    case InstrKind::tbh: return "tbh";
    case InstrKind::cbz: return "cbz";
    case InstrKind::cbnz: return "cbnz";
    case InstrKind::it: return "it";
    case InstrKind::nop: return "nop";
    case InstrKind::dmb: return "dmb";
    case InstrKind::dsb: return "dsb";
    case InstrKind::isb: return "isb";
    case InstrKind::svc: return "svc";
    case InstrKind::mrs: return "mrs";
    case InstrKind::msr: return "msr";
    case InstrKind::cps: return "cps";
    case InstrKind::wfi: return "wfi";
    case InstrKind::wfe: return "wfe";
    case InstrKind::sev: return "sev";
    case InstrKind::vstm: return "vstm";
    case InstrKind::vldm: return "vldm";
    case InstrKind::vldr: return "vldr";
    case InstrKind::vstr: return "vstr";
    case InstrKind::vmov_core_to_single:
    case InstrKind::vmov_single_to_core:
    case InstrKind::vmov_single:
    case InstrKind::vmov_immediate: return "vmov";
    case InstrKind::vcvt_f32_s32: return "vcvt.f32.s32";
    case InstrKind::vcvt_f32_u32: return "vcvt.f32.u32";
    case InstrKind::vcvt_s32_f32: return "vcvt.s32.f32";
    case InstrKind::vcvt_u32_f32: return "vcvt.u32.f32";
    case InstrKind::vadd: return "vadd.f32";
    case InstrKind::vsub: return "vsub.f32";
    case InstrKind::vmul: return "vmul.f32";
    case InstrKind::vnmul: return "vnmul.f32";
    case InstrKind::vdiv: return "vdiv.f32";
    case InstrKind::vfma: return "vfma.f32";
    case InstrKind::vfms: return "vfms.f32";
    case InstrKind::vfnms: return "vfnms.f32";
    case InstrKind::vcmp: return "vcmp.f32";
    case InstrKind::vneg: return "vneg.f32";
    case InstrKind::vabs: return "vabs.f32";
    case InstrKind::vsqrt: return "vsqrt.f32";
    case InstrKind::vmrs: return "vmrs";
    case InstrKind::bkpt: return "bkpt";
    }
    return "unknown";
}

} // namespace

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
        out << "  " << (decoded ? instructionName(decoded->kind) : "unsupported");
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
