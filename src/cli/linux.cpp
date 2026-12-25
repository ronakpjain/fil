#include "arguments.hpp"
#include "commands.hpp"
#include "fil/arm/fdt.hpp"
#include "fil/arm/image.hpp"
#include "fil/sim/aarch64_board.hpp"
#include "run_report.hpp"

#include <algorithm>
#include <fstream>
#include <iomanip>

namespace fil::cli::detail {
ExitCode linuxCommand(std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() == 1 || args[1] == "--help" || args[1] == "-h") {
        (args.size() == 1 ? err : out)
            << "Usage: fil linux <Image> [--cpu cortex-a53|cortex-a57|cortex-a72] [--memory MiB]\n"
            << "  [--initrd FILE] [--append CMDLINE] [--instruction-budget N] [--stop-address PC]\n"
            << "  [--duration D] [--no-jit] [--jit-stats] [--trace FILE] [--trace-instr]\n"
            << "Defaults: Cortex-A53, 512 MiB, unlimited instructions. Serial output goes to stdout.\n";
        return args.size() == 1 ? ExitCode::usage_error : ExitCode::success;
    }
    std::string_view cpu = "cortex-a53", initrd;
    std::string_view bootargs = "earlycon=pl011,0x9000000 console=ttyAMA0 nokaslr";
    std::uint64_t mib = 512;
    RunArguments run;
    sim::ExecutionOptions<std::uint64_t> options;
    for (std::size_t i = 2; i < args.size(); ++i) {
        const auto opt = args[i];
        const auto consumed = run.consume(args, i, RunMode::aarch64);
        if (!consumed) {
            err << "fil: " << consumed.error().message << '\n';
            return ExitCode::usage_error;
        }
        if (consumed.value()) { continue; }
        if (opt == "--no-jit") {
            options.enable_jit = false;
            continue;
        }
        const auto value = requireOptionValue(args, i);
        if (!value) {
            err << "fil: " << value.error().message << '\n';
            return ExitCode::usage_error;
        }
        if (opt == "--cpu") {
            cpu = value.value();
        } else if (opt == "--initrd") {
            initrd = value.value();
        } else if (opt == "--append") {
            bootargs = value.value();
        } else if (opt == "--memory" || opt == "--stop-address") {
            const auto n = parseUnsignedOption(opt, value.value());
            if (!n) {
                err << "fil: " << n.error().message << '\n';
                return ExitCode::usage_error;
            }
            if (opt == "--memory") {
                mib = n.value();
            } else {
                options.stop_address = n.value();
            }
        } else {
            err << "fil: unknown linux option: " << opt << '\n';
            return ExitCode::usage_error;
        }
    }
    const unsigned part = cpu == "cortex-a53" ? 0xd03 : cpu == "cortex-a57" ? 0xd07 : cpu == "cortex-a72" ? 0xd08 : 0;
    if (!part || mib < 64 || mib > 2048 || bootargs.size() >= 2048) {
        err << "fil: expected cortex-a53/a57/a72, 64..2048 MiB and at most 2047 command line bytes\n";
        return ExitCode::usage_error;
    }
    std::ifstream kernel{std::string(args[1]), std::ios::binary};
    std::ifstream archive;
    if (!initrd.empty()) { archive.open(std::string(initrd), std::ios::binary); }
    if (!kernel || (!initrd.empty() && !archive)) {
        err << "fil: cannot open " << (!kernel ? args[1] : initrd) << '\n';
        return ExitCode::runtime_error;
    }
    std::vector<std::uint8_t> ram(mib << 20);
    arm::BootLayout layout;
    if (!arm::loadImage(kernel, initrd.empty() ? nullptr : &archive, ram, layout)) {
        err << "fil: expected an uncompressed little-endian arm64 Image (4 KiB pages) and inputs that fit RAM\n";
        return ExitCode::runtime_error;
    }
    const auto dt =
        arm::deviceTree(ram.size(), bootargs, layout.initrd_start, layout.initrd_end, "arm," + std::string(cpu));
    if (dt.empty() || dt.size() > (2U << 20)) {
        err << "fil: invalid device tree\n";
        return ExitCode::runtime_error;
    }
    std::copy(dt.begin(), dt.end(), ram.data() + (layout.dtb - arm::ram_base));
    sim::Aarch64Board board(ram);
    auto& machine = board.cpu;
    machine.regs.pc = layout.entry;
    machine.regs.x[0] = layout.dtb;
    machine.system.part = part;
    machine.devices.output = [&](char ch) {
        out.put(ch);
        if (ch == '\n') { out.flush(); }
    };
    options.max_instructions = run.instruction_budget.value_or(0);
    if (!options.max_instructions) { options.max_instructions = std::numeric_limits<std::uint64_t>::max(); }
    options.duration_ns = run.duration_ns.value_or(0);
    options.trace_instructions = run.world.trace_instructions;
    std::ofstream log;
    if (run.trace_path) {
        log.open(*run.trace_path);
        if (!log) {
            err << "fil: cannot open trace file\n";
            return ExitCode::runtime_error;
        }
    }
    board.trace.setRetainRecords(false);
    board.trace.setObserver(
        [&](const sim::TraceRecord& rec) { sim::TraceRecorder::writeJsonLine(run.trace_path ? log : err, rec); });
    const auto state = board.run(options);
    if (run.trace_path && !log.flush()) {
        err << "fil: cannot write trace file\n";
        return ExitCode::runtime_error;
    }
    if (run.show_jit_stats || state == arm::Stop::running) {
        err << "instructions=" << machine.instructions << " jit=" << machine.jitStats().native_instructions << " pc=0x"
            << std::hex << machine.regs.pc << std::dec << " time_ns=" << board.events.now() << '\n';
    }
    if (run.show_jit_stats) {
        const auto style = detectReportStyle(err);
        printReportLines(err, 2U, jitReportLines(machine.jitStats(), style), style);
    }
    if (state == arm::Stop::unsupported || state == arm::Stop::unhandled_fault) {
        err << "fil: " << (state == arm::Stop::unsupported ? "unsupported instruction" : "unhandled abort")
            << " at pc=0x" << std::hex << (state == arm::Stop::unhandled_fault ? machine.system.elr : machine.regs.pc)
            << " opcode=0x" << machine.opcode << " esr=0x" << machine.system.esr << " far=0x" << machine.system.far
            << std::dec << '\n';
        return ExitCode::runtime_error;
    }
    return ExitCode::success;
}
} // namespace fil::cli::detail
