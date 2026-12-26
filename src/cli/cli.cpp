#include "fil/cli/cli.hpp"

#include "commands.hpp"

#include "fil/config/config.hpp"

#include <fstream>
#include <ostream>

namespace fil::cli {
namespace {
constexpr std::string_view version = "0.1.0";

ExitCode runCommand(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err ) {
    if (args.size() < 2U) { err << "fil: run requires a config path\n"; return ExitCode::usage_error; }
    // Probe the arm64 Image magic before attempting JSON parsing on a kernel.
    std::ifstream image{std::string(args[1]), std::ios::binary};
    char magic[4];
    if (image.seekg(56).read(magic, 4) && std::string_view(magic, 4) == "ARMd") {
        return detail::linuxCommand(args, out, err);
    }
    if (config::loadBoardConfig(args[1])) { return detail::runBoardCommand(args, out, err); }
    if (config::loadNetworkConfig(args[1])) { return detail::runNetworkCommand(args, out, err); }
    // Neither kind loads. Route through the board parser so option errors keep
    // precedence over the configuration diagnostic.
    return detail::runBoardCommand(args, out, err);
}
} // namespace

void printHelp(std::ostream& out) {
    out << "fil - deterministic multi-target ARM emulator and simulation toolkit\n\n" << "Usage:\n" << "  fil --help\n" << "  fil --version\n\n" << "Commands:\n"
        << "  inspect-config <config.json>  Validate and normalize an MCU, board, network, or stimulus input\n"
        << "  inspect-cpu <config.json> [--board NAME] [--core NAME] [--register NAME] [--json]\n"
        << "  inspect-elf <firmware.elf>     Inspect an ELF32 ARM firmware image\n"
        << "  disasm-window <firmware.elf>   Decode a bounded Thumb instruction window\n"
        << "  tui <config.json> [--board NAME] [--frames N] [--refresh-ms N]\n"
        << "                               Live terminal dashboard for CPU state and hotspots\n"
        << "  run <config.json> [options]    Execute a board or network deterministically\n"
        << "  run <Image> [options]          Boot an AArch64 Linux Image (alias: linux; see linux --help)\n"
        << "  watch <config.json> [options]  Run a human-facing live network monitor\n"
        << "  serve <config.json> [options]  Serve binary control and traces over stdio or TCP\n"
        << "  debug <config.json> [options]  Serve GDB; networks require --board NAME\n"
        << "  compare-stlink <board.json>    Compare emulator state with STM32G4 hardware\n\n"
        << "Defaults: unlimited simulated time and instruction budget (runs to completion),\n" << "JIT on, ADC decimation 1.\n"
        << "A bare --duration number is seconds; us, ms, s, and m suffixes select other units.\n"
        << "ADC decimation above 1 trades fidelity for speed; diagnostics retain safe fallbacks.\n\n"
        << "Run options:\n" << "  --duration D --instruction-budget N --trace FILE --trace-instr\n"
        << "  --strict-mmio --stop-address ADDR --stop-at-symbol NAME --allow-breakpoint\n"
        << "  --detect-spin --adc-decimation N --jit-stats --cpu-state\n"
        << "  --profile [--profile-top N]    Weighted PC hotspots (default top 8)\n"
        << "  --jit-spans N                 Print the N most recent native JIT spans\n\n" << "ST-Link comparison options:\n"
        << "  --flash --memory ADDR:LENGTH --register NAME --ignore-register NAME\n" << "  --stop-address ADDR --stop-at-symbol NAME --max-instructions N\n"
        << "  --serial ID --openocd PATH --timeout-ms N --artifacts DIRECTORY\n\n" << "Network options:\n"
        << "  --duration D --instruction-budget N --quantum N --trace FILE\n" << "  --cross-board-window-ns N (network commands: default 100000; 0 = exact)\n"
        << "  --parallel-lanes (default) | --no-parallel-lanes (validation reference)\n" << "  --strict-mmio --trace-instr --detect-spin --allow-breakpoint\n"
        << "  --adc-decimation N (keep 1 of N continuous ADC scans) --jit-stats\n" << "  --inject-can BUS[@TIME_MS]:ID:HEXDATA\n\n" << "Watch options:\n"
        << "  --duration D --refresh-ms N --refresh-us N --instruction-budget N --quantum N\n" << "  --adc-decimation N (keep 1 of N continuous ADC scans)\n"
        << "  --trace-type TYPE (alias: --live-filter; repeatable) --strict-mmio --trace-instr --detect-spin\n"
        << "  --dbc BUS=FILE (repeatable; add decoded CAN signals to the live trace)\n" << "  --control-stdin\n"
        << "  --no-wall-pacing (watch runs slices back-to-back instead of real time)\n"
        << "  watch also stops early when all boards reach terminal CPU boundaries\n" << "  stdin: BUS:ID:HEXDATA, adc BOARD INSTANCE CHANNEL VALUE,\n"
        << "  gpio BOARD PORT PIN 0|1|release, quit, or exit\n" << "\nDebug options:\n"
        << "  Networks require --board NAME; peers and peripherals continue while it stops.\n"
        << "  --cross-board-window-ns N keeps peers on parallel lanes (default 100000;\n" << "  0 selects exact serial single-instruction debugging).\n"
        << "  Unlimited execution while debugging; --gdb-port N (default 3333; 0 = ephemeral),\n"
        << "  --gdb-address ADDR (default 127.0.0.1), --strict-mmio | --lenient-mmio.\n"
        << "  Connect with 'target remote HOST:PORT'; breakpoints, stepping, registers,\n" << "  and memory access are supported.\n"
        << "  --telnet-port N (default 4444; 0 = ephemeral) | --no-telnet enables a\n"
        << "  telnet monitor: mdw/mdh/mdb, regs, info; reads never halt the target,\n" << "  and only RAM/ROM/flash is readable while it runs.\n"
        << "  The server keeps accepting GDB connections after detach; --once exits\n" << "  after the first session.\n"
        << "\nServe options:\n" << "  --transport stdio|tcp (default stdio)\n"
        << "  TCP: --bind ADDR (default 127.0.0.1), --port N (default 5555; 0 = ephemeral)\n"
        << "  --duration D --refresh-ms N --refresh-us N --instruction-budget N --quantum N\n"
        << "  --live-filter TYPE (repeatable), --trace-instr, --no-wall-pacing\n" << "  --adc-decimation N --strict-mmio --lenient-mmio --detect-spin\n"
        << "  See docs/serve_network.md for the versioned binary protocol.\n";
}

ExitCode run(
    const std::span<const std::string_view> args, std::ostream& out, std::ostream& err ) {
    if (args.empty() || args.front() == "--help" || args.front() == "-h") { printHelp(out); return ExitCode::success; }

    if (args.front() == "--version") { out << "fil " << version << '\n'; return ExitCode::success; }

    if (args.front() == "inspect-elf") { return detail::inspectElfCommand(args, out, err); }

    if (args.front() == "disasm-window") { return detail::disassembleWindowCommand(args, out, err); }

    if (args.front() == "inspect-config") { return detail::inspectConfigCommand(args, out, err); }

    if (args.front() == "inspect-cpu") { return detail::inspectCpuCommand(args, out, err); }

    if (args.front() == "tui") { return detail::tuiCommand(args, out, err); }

    if (args.front() == "run") { return runCommand(args, out, err); }
    if (args.front() == "linux") { return detail::linuxCommand(args, out, err); }

    if (args.front() == "watch") { return detail::watchNetworkCommand(args, out, err); }

    if (args.front() == "serve") { return detail::serveNetworkCommand(args, out, err); }

    if (args.front() == "debug") { return detail::debugBoardCommand(args, out, err); }

    if (args.front() == "compare-stlink") { return detail::compareStlinkCommand(args, out, err); }

    err << "fil: unknown command or option: " << args.front() << '\n' << "Try 'fil --help' for usage.\n";
    return ExitCode::usage_error;
}
} // namespace fil::cli
