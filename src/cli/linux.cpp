#include "arguments.hpp"
#include "commands.hpp"
#include "fil/cortexa/fdt.hpp"
#include "fil/cortexa/image.hpp"
#include "fil/cortexa/virtio_block.hpp"
#include "fil/cpu/cpu_profiles.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/sim/cortex_a53_board.hpp"
#include "run_report.hpp"

#include <algorithm>
#include <cerrno>
#include <fstream>
#include <iomanip>
#include <poll.h>
#include <unistd.h>

namespace fil::cli::detail {
namespace {
// Sample host input at 1 ms guest-time boundaries. Wait for the Linux tty
// driver to open the port, so early console setup cannot discard piped input.
class SerialInput {
public:
    explicit SerialInput(sim::CortexA53Board& board)
        : board_(board) {}
    bool open(std::string_view path) {
        if (path != "-") {
            file_.open(std::string(path), std::ios::binary);
            if (!file_) return false;
        }
        schedule();
        return true;
    }
    bool failed() const { return failed_; }

private:
    void schedule() {
        static_cast<void>(board_.events.scheduleAfter(1'000'000, [this] { pump(); }));
    }

    void pump() {
        auto& uart = board_.cpu.devices;
        while (uart.listening() && uart.canReceive()) {
            std::uint8_t byte{};
            if (file_.is_open()) {
                const int ch = file_.get();
                if (ch == EOF) {
                    failed_ = file_.bad();
                    return;
                }
                byte = static_cast<std::uint8_t>(ch);
            } else {
                pollfd input{STDIN_FILENO, POLLIN, 0};
                const int ready = ::poll(&input, 1, 0);
                if (!ready || (ready < 0 && errno == EINTR)) break;
                if (ready < 0 || (input.revents & (POLLERR | POLLNVAL))) {
                    failed_ = true;
                    return;
                }
                const auto count = ::read(STDIN_FILENO, &byte, 1);
                if (count < 0 && (errno == EINTR || errno == EAGAIN)) break;
                if (count <= 0) {
                    failed_ = count < 0;
                    return;
                }
            }
            uart.receive(byte);
        }
        schedule();
    }

    sim::CortexA53Board& board_;
    std::ifstream file_;
    bool failed_{};
};
} // namespace

ExitCode linuxCommand(std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() == 1 || args[1] == "--help" || args[1] == "-h") {
        (args.size() == 1 ? err : out)
            << "Usage: fil linux <Image> [--cpu cortex-a35|cortex-a53|cortex-a55|cortex-a57|cortex-a72|cortex-a76]"
               " [--memory MiB]\n"
            << "  [--initrd FILE] [--disk RAW] [--append CMDLINE] [--instruction-budget N] [--stop-address PC]\n"
            << "  [--serial-in FILE|-] [--duration D] [--no-jit] [--jit-stats] [--trace FILE] [--trace-instr]\n"
            << "Defaults: Cortex-A53, 512 MiB, unlimited instructions. Serial output goes to stdout.\n";
        return args.size() == 1 ? ExitCode::usage_error : ExitCode::success;
    }
    std::string_view cpu = "cortex-a53", initrd, serial, disk_path;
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
        } else if (opt == "--serial-in") {
            serial = value.value();
        } else if (opt == "--disk") {
            disk_path = value.value();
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
    const auto profile = cpu::parseAProfile(cpu);
    if (!profile || mib < 64 || mib > 2048 || bootargs.size() >= 2048) {
        err << "fil: expected cortex-a35/a53/a55/a57/a72/a76, 64..2048 MiB and at most 2047 command line bytes\n";
        return ExitCode::usage_error;
    }
    const auto& info = cpu::aProfile(*profile);
    std::ifstream kernel{std::string(args[1]), std::ios::binary};
    std::ifstream archive;
    if (!initrd.empty()) { archive.open(std::string(initrd), std::ios::binary); }
    if (!kernel || (!initrd.empty() && !archive)) {
        err << "fil: cannot open " << (!kernel ? args[1] : initrd) << '\n';
        return ExitCode::runtime_error;
    }
    std::ifstream disk;
    std::streamoff disk_bytes{};
    if (!disk_path.empty()) {
        disk.open(std::string(disk_path), std::ios::binary | std::ios::ate);
        disk_bytes = disk.tellg();
        if (disk_bytes <= 0 || disk_bytes % 512) {
            err << "fil: expected a readable raw disk with a positive multiple of 512 bytes: " << disk_path << '\n';
            return ExitCode::runtime_error;
        }
    }
    if (run.trace_path) {
        for (const auto path : {args[1], initrd, serial, disk_path}) {
            std::error_code ec;
            if (!path.empty() && std::filesystem::equivalent(*run.trace_path, path, ec)) {
                err << "fil: trace file would overwrite an input: " << path << '\n';
                return ExitCode::usage_error;
            }
        }
    }
    std::vector<std::uint8_t> ram(mib << 20);
    cortexa::BootLayout layout;
    if (!cortexa::loadImage(kernel, initrd.empty() ? nullptr : &archive, ram, layout)) {
        err << "fil: expected an uncompressed little-endian arm64 Image (4 KiB pages) and inputs that fit RAM\n";
        return ExitCode::runtime_error;
    }
    const auto dt = cortexa::deviceTree(ram.size(), bootargs, layout.initrd_start, layout.initrd_end,
                                        info.fdt_compatible, disk.is_open());
    if (dt.empty() || dt.size() > (2U << 20)) {
        err << "fil: invalid device tree\n";
        return ExitCode::runtime_error;
    }
    std::copy(dt.begin(), dt.end(), ram.data() + (layout.dtb - cortexa::ram_base));
    sim::CortexA53Board board(ram);
    SerialInput input(board);
    if (!serial.empty() && !input.open(serial)) {
        err << "fil: cannot open serial input " << serial << '\n';
        return ExitCode::runtime_error;
    }
    auto& machine = board.cpu;
    std::optional<cortexa::VirtioBlock> block;
    if (disk.is_open()) {
        block.emplace(ram, disk, static_cast<std::uint64_t>(disk_bytes),
                      [&](bool asserted) { machine.devices.setSpi(cortexa::VirtioBlock::spi, asserted); });
        const auto mapped = machine.mapPeripheral(cortexa::VirtioBlock::base, *block);
        if (!mapped) {
            err << "fil: " << mapped.error().message << '\n';
            return ExitCode::runtime_error;
        }
    }
    machine.regs.pc = layout.entry;
    machine.regs.x[0] = layout.dtb;
    machine.system.profile = *profile;
    machine.devices.output = [&](char ch) {
        out.put(ch);
        if (ch == '\n' || serial == "-") { out.flush(); }
    };
    options.max_instructions = run.instruction_budget.value_or(0);
    if (!options.max_instructions) { options.max_instructions = std::numeric_limits<std::uint64_t>::max(); }
    options.duration_ns = run.duration_ns.value_or(0);
    options.trace_instructions = run.world.trace_instructions;
    options.profile = run.profile;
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
    if (input.failed()) {
        err << "fil: serial input failed\n";
        return ExitCode::runtime_error;
    }
    if (run.trace_path && !log.flush()) {
        err << "fil: cannot write trace file\n";
        return ExitCode::runtime_error;
    }
    if (run.show_jit_stats || state == cpu::A64Stop::running) {
        err << "instructions=" << machine.instructions << " jit=" << machine.jitStats().native_instructions << " pc=0x"
            << std::hex << machine.regs.pc << std::dec << " time_ns=" << board.events.now() << '\n';
    }
    if (run.show_jit_stats) {
        const auto style = detectReportStyle(err);
        printReportLines(err, 2U, jitReportLines(machine.jitStats(), style), style);
    }
    if (run.show_cpu_state) {
        err << cpu::formatCpuState(cpu::snapshotCortexA(machine, "cpu", state != cpu::A64Stop::running));
    }
    if (run.profile) {
        const auto style = detectReportStyle(err);
        printReportLines(err, 2U, profileReportLines(board.profileSummary(run.profile_top), nullptr, 16U, style), style);
    }
    if (run.show_jit_spans) {
        const auto style = detectReportStyle(err);
        const auto spans = machine.recentJitSpans();
        printReportLines(err, 2U, jitSpanReportLines(spans, run.jit_span_limit, 16U, style), style);
    }
    if (state == cpu::A64Stop::unsupported || state == cpu::A64Stop::unhandled_fault) {
        err << "fil: " << (state == cpu::A64Stop::unsupported ? "unsupported instruction" : "unhandled abort")
            << " at pc=0x" << std::hex
            << (state == cpu::A64Stop::unhandled_fault ? machine.system.elr : machine.regs.pc) << " opcode=0x"
            << machine.opcode << " esr=0x" << machine.system.esr << " far=0x" << machine.system.far << std::dec << '\n';
        return ExitCode::runtime_error;
    }
    return ExitCode::success;
}
} // namespace fil::cli::detail
