#include "commands.hpp"

#include "network_setup.hpp"

#include "fil/common/error.hpp"
#include "fil/common/format.hpp"
#include "fil/config/config.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/cpu/jit_stats.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/profile.hpp"
#include "fil/sim/world.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <ostream>
#include <poll.h>
#include <sstream>
#include <string>
#include <string_view>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace fil::cli::detail {
namespace {
std::atomic<bool> interrupted{false};

void onInterrupt(int) { interrupted.store(true); }

class RawTerminal {
public:
    RawTerminal() {
        if (::isatty(STDIN_FILENO) == 0 || ::tcgetattr(STDIN_FILENO, &original_) != 0) return;
        auto raw = original_;
        raw.c_lflag &= static_cast<tcflag_t>(~ICANON);
        raw.c_lflag &= static_cast<tcflag_t>(~ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        active_ = ::tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
    }
    ~RawTerminal() {
        if (active_) ::tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    }
    RawTerminal(const RawTerminal&) = delete;
    RawTerminal& operator=(const RawTerminal&) = delete;

private:
    termios original_{};
    bool active_{false};
};

std::string percentText(const std::uint64_t part, const std::uint64_t total) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(1)
        << (total == 0U ? 0.0 : 100.0 * static_cast<double>(part) / static_cast<double>(total)) << '%';
    return out.str();
}

void renderTui(std::ostream& out, const sim::Board& board, const std::uint64_t now_ns, const std::uint64_t frame,
               const std::uint64_t frames, const bool paused, const double mips) {
    const auto& image = board.image();
    const auto& cpu = board.cpu();
    const auto snapshot = cpu::snapshotCortexM(cpu, "cpu");
    const auto profile = board.profileSummary(8U);
    const auto jit = cpu.jitStats();
    out << "FIL TUI  board: " << board.config().name << "  frame " << frame;
    if (frames != 0U) out << '/' << frames;
    out << "  time: " << now_ns << " ns  " << (paused ? "[paused]" : "[running]") << "  rate: " << std::fixed
        << std::setprecision(2) << mips << " MIPS\n";
    out << cpu::formatCpuState(snapshot);
    out << "symbol: " << ([&] {
        const auto* symbol = image.symbolAtOrBefore(static_cast<std::uint32_t>(snapshot.pc));
        return symbol == nullptr ? std::string("—") : symbol->name;
    })() << '\n';
    out << "jit: compilations=" << jit.native_compilations << " executions=" << jit.native_executions
        << " native=" << jit.native_instructions << " folded_idle=" << jit.folded_idle_instructions
        << " generic=" << jit.single_generic << '\n';
    out << "hotspots (" << profile.unique_pcs << " PCs, " << profile.total_instructions << " instr):\n";
    for (const auto& bucket : profile.top) {
        std::string location = hexValue(bucket.pc, 8U);
        if (const auto* symbol = image.symbolAtOrBefore(static_cast<std::uint32_t>(bucket.pc))) {
            location += " " + symbol->name + "+" + hexValue(bucket.pc - symbol->address);
        }
        out << "  " << percentText(bucket.instructions, profile.total_instructions) << "  " << location
            << "  instructions=" << bucket.instructions << '\n';
    }
    if (profile.top.empty()) out << "  (no samples yet)\n";
    const auto spans = board.recentJitSpans();
    out << "recent jit spans:\n";
    const auto start = spans.size() > 5U ? spans.size() - 5U : 0U;
    for (std::size_t i = start; i < spans.size(); ++i) {
        const auto& span = spans[i];
        out << "  " << hexValue(span.entry_pc, 8U) << " -> " << hexValue(span.exit_pc, 8U)
            << "  instructions=" << span.instructions << " cycles=" << span.cycles
            << " reason=" << cpu::jitSpanReasonName(span.reason);
        if (span.folded_idle) out << " folded_idle";
        out << '\n';
    }
    if (spans.empty()) out << "  (no native spans yet)\n";
    out << "keys: q quit, space pause\n";
    out.flush();
}
} // namespace

ExitCode tuiCommand(const std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
    if (args.size() < 2U) {
        err << "fil: tui requires a board or network config path\n";
        return ExitCode::usage_error;
    }
    std::optional<std::string_view> board_name;
    std::uint64_t frames = 0U;
    std::uint64_t refresh_ms = 100U;
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const auto option = args[index];
        if (option != "--board" && option != "--frames" && option != "--refresh-ms") {
            err << "fil: unknown tui option: " << option << '\n';
            return ExitCode::usage_error;
        }
        if (++index >= args.size()) {
            err << "fil: " << option << " requires a value\n";
            return ExitCode::usage_error;
        }
        if (option == "--board") {
            board_name = args[index];
        } else {
            const auto parsed = config::parseUnsigned(args[index]);
            if (!parsed || parsed.value() == 0U) {
                err << "fil: " << option << " requires a positive integer\n";
                return ExitCode::usage_error;
            }
            if (option == "--frames") frames = parsed.value();
            else {
                if (parsed.value() > 60'000U) {
                    err << "fil: --refresh-ms is too large\n";
                    return ExitCode::usage_error;
                }
                refresh_ms = parsed.value();
            }
        }
    }
    const auto network = loadNetworkView(args[1]);
    if (!network) {
        err << "fil: " << formatError(network.error()) << '\n';
        return network.error().category == ErrorCategory::config ? ExitCode::config_error : ExitCode::runtime_error;
    }
    auto session_load = loadNetworkSession(network.value(), false, err);
    if (!session_load.session) return session_load.exit_code;
    auto& world = *session_load.session->world;
    const auto names = world.boardNames();
    if (names.empty()) {
        err << "fil: no boards configured\n";
        return ExitCode::config_error;
    }
    std::string_view selected = names.front();
    if (board_name) {
        if (std::find(names.begin(), names.end(), *board_name) == names.end()) {
            err << "fil: unknown board: " << *board_name << '\n';
            return ExitCode::usage_error;
        }
        selected = *board_name;
    }
    sim::Board* board = world.board(selected);
    if (board == nullptr) {
        err << "fil: unknown board: " << selected << '\n';
        return ExitCode::usage_error;
    }
    const bool interactive = &out == &std::cout && ::isatty(STDOUT_FILENO) != 0;
    RawTerminal raw;
    std::signal(SIGINT, onInterrupt);
    bool paused = false;
    std::uint64_t frame = 0U;
    std::uint64_t last_instructions = board->retiredInstructions();
    std::uint64_t last_ns = world.eventLoop().now();
    double mips = 0.0;
    while (!interrupted.load() && (frames == 0U || frame < frames)) {
        if (interactive) out << "\x1b[2J\x1b[H";
        renderTui(out, *board, world.eventLoop().now(), frame + 1U, frames, paused, mips);
        ++frame;
        if (frames != 0U && frame >= frames) break;
        if (interactive) {
            pollfd input{STDIN_FILENO, POLLIN, 0};
            const int ready = ::poll(&input, 1, static_cast<int>(refresh_ms));
            if (ready > 0 && (input.revents & POLLIN) != 0) {
                char ch = 0;
                if (::read(STDIN_FILENO, &ch, 1) == 1) {
                    if (ch == 'q' || ch == 'Q') break;
                    if (ch == ' ') paused = !paused;
                }
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(refresh_ms));
        }
        if (paused) continue;
        sim::WorldRunOptions options;
        options.duration_ns = refresh_ms * 1'000'000ULL;
        options.max_instructions_per_board = 50'000'000ULL;
        options.enable_jit = true;
        options.profile = true;
        options.enable_parallel_lanes = true;
        options.cross_board_window_ns = std::min<std::uint64_t>(100'000ULL, options.duration_ns);
        const auto result = world.run(options);
        if (!result) {
            err << "fil: " << formatError(result.error()) << '\n';
            return ExitCode::runtime_error;
        }
        const auto now = world.eventLoop().now();
        const auto retired = board->retiredInstructions();
        if (now > last_ns) {
            const double seconds = static_cast<double>(now - last_ns) / 1'000'000'000.0;
            const auto delta = retired >= last_instructions ? retired - last_instructions : 0U;
            mips = static_cast<double>(delta) / seconds / 1'000'000.0;
        }
        last_ns = now;
        last_instructions = retired;
    }
    return ExitCode::success;
}
} // namespace fil::cli::detail
