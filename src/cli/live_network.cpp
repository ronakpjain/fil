#include "commands.hpp"

#include "arguments.hpp"
#include "network_setup.hpp"
#include "serve_protocol.hpp"
#include "net/tcp_listener.hpp"

#include "fil/cli/network_protocol.hpp"
#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/devices/dbc.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/stimulus.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/world.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <streambuf>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <poll.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

namespace fil::cli::detail {
namespace {
struct ServeEndpoint {
    std::string address{"127.0.0.1"};
    std::uint16_t port{5555U};
};

Result<int> acceptServeClient(const ServeEndpoint& endpoint, std::ostream& err) {
    std::uint16_t bound_port = 0U;
    auto listener = net::openTcpListener(endpoint.address, endpoint.port, bound_port);
    if (!listener) return listener.error();
    err << "fil: serve listening on [" << endpoint.address << "]:" << bound_port << '\n' << std::flush;

    pollfd pending{listener.value().descriptor(), POLLIN, 0};
    for (;;) {
        if (::poll(&pending, 1, -1) < 0) { if (errno == EINTR) continue; break; }
        if ((pending.revents & POLLIN) == 0) { return Error{ErrorCategory::io, "TCP listener is no longer readable", std::nullopt}; }
        const int client = ::accept(pending.fd, nullptr, nullptr);
        if (client >= 0) {
            if (net::setBlocking(client)) {
                net::setNoSigPipe(client);
                const int enabled = 1;
                static_cast<void>(::setsockopt(client, IPPROTO_TCP, TCP_NODELAY,
                                               &enabled, sizeof(enabled)));
                return client;
            }
            const int error = errno;
            static_cast<void>(::close(client));
            return Error{ErrorCategory::io, std::strerror(error), std::nullopt};
        }
        if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) break;
    }
    return Error{ErrorCategory::io, std::strerror(errno), std::nullopt};
}

class ServeSocketOutput final : public std::streambuf {
public:
    explicit ServeSocketOutput(const int descriptor) : descriptor_(descriptor) {}
    ~ServeSocketOutput() override { static_cast<void>(::close(descriptor_)); }

private:
    std::streamsize xsputn(const char* text, const std::streamsize size) override {
        // writeFrame flushes after the header and payload, so send them together.
        frame_.append(text, static_cast<std::size_t>(size));
        return size;
    }

    int sync() override { const bool written = net::writeSocket(descriptor_, frame_); frame_.clear(); return written ? 0 : -1; }

    int descriptor_;
    std::string frame_;
};

using BusDecoders = std::map<std::string, devices::Dbc, std::less<>>;

void printLiveTraceRecord(std::ostream& out, const sim::TraceRecord& record,
                          const BusDecoders& decoders) {
    out << '[' << std::fixed << std::setprecision(3) << static_cast<double>(record.time_ns) / 1'000'000.0 << " ms] " << record.source << ' ' << record.type;
    for (const auto& [key, value] : record.fields) { out << ' ' << key << '=' << value; }
    if (!decoders.empty() && (record.type == "can_tx" || record.type == "can_rx")) {
        const auto bus = std::ranges::find(record.fields, "bus", &sim::TraceField::first);
        if (bus != record.fields.end()) {
            if (const auto decoder = decoders.find(bus->second); decoder != decoders.end()) {
                if (const auto frame = sim::parseCanTraceFrame(record.fields)) {
                    if (const auto decoded = decoder->second.decode(frame->id, frame->extended, frame->data)) {
                        out << "  |  " << decoded->name;
                        for (const auto& signal : decoded->signals) { out << ' ' << signal.name << '=' << std::quoted(signal.value); }
                    }
                }
            }
        }
    }
    out << '\n' << std::flush;
}
 ExitCode networkMonitorCommand( const std::span<const std::string_view> args, std::ostream& default_out,
    std::ostream& err, const bool binary_protocol, const ServeEndpoint* endpoint = nullptr ) {
    const std::string_view command_name = binary_protocol ? "serve" : "watch";
    if (args.size() < 2U) { err << "fil: " << command_name << " requires a network config path\n"; return ExitCode::usage_error; }
 RunArguments run;
    sim::SimTimeNs refresh_ns = 100'000U;
    bool wall_pacing = true;
    bool custom_live_filters = false;
    std::vector<std::string> live_filters{"can_tx"};
    std::map<std::string, std::string, std::less<>> dbc_paths;
 for (std::size_t index = 2U; index < args.size(); ++index) {
        const std::string_view option = args[index];
        const auto consumed = run.consume(args, index, RunMode::live);
        if (!consumed) { err << "fil: " << consumed.error().message << '\n'; return ExitCode::usage_error; }
        if (consumed.value()) continue;
        if (option == "--refresh-ms" || option == "--refresh-us") {
            const auto value = requireOptionValue(args, index);
            if (!value) { err << "fil: " << value.error().message << '\n'; return ExitCode::usage_error; }
            const auto parsed = parseUnsignedOption(option, value.value());
            if (!parsed) { err << "fil: " << parsed.error().message << '\n'; return ExitCode::usage_error; }
            if (parsed.value() == 0U || parsed.value() > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max())) {
                err << "fil: " << option << " must be between 1 and " << std::numeric_limits<std::int32_t>::max() << '\n';
                return ExitCode::usage_error;
            }
            refresh_ns = parsed.value() * (option == "--refresh-us" ? 1'000ULL : 1'000'000ULL);
        } else if (option == "--live-filter" || option == "--trace-type") {
            const auto value = nextOptionValue(args, index);
            if (!value || value->empty()) { err << "fil: --live-filter requires a value\n"; return ExitCode::usage_error; }
            if (!custom_live_filters) { live_filters.clear(); custom_live_filters = true; }
            live_filters.emplace_back(*value);
        } else if (option == "--dbc" && !binary_protocol) {
            const auto value = nextOptionValue(args, index);
            const auto separator = value ? value->find('=') : std::string_view::npos;
            if (separator == std::string_view::npos || separator == 0U || separator + 1U == value->size()) {
                err << "fil: --dbc requires BUS=FILE\n";
                return ExitCode::usage_error;
            }
            if (!dbc_paths.try_emplace(std::string(value->substr(0, separator)), value->substr(separator + 1U)).second) {
                err << "fil: duplicate --dbc for bus " << value->substr(0, separator) << '\n';
                return ExitCode::usage_error;
            }
        } else if (option == "--no-wall-pacing") wall_pacing = false;
        else if (option != "--control-stdin") {
            err << "fil: unknown " << command_name << " option: " << option << '\n';
            return ExitCode::usage_error;
        }
    }
    const auto run_options = run.worldOptions();
    const auto duration_ns = run_options.duration_ns == 0U ? std::nullopt : run.duration_ns;
 auto network_config = loadNetworkView(args[1]);
    if (!network_config) { err << "fil: " << formatError(network_config.error()) << '\n'; return ExitCode::config_error; }
    BusDecoders decoders;
    for (const auto& [bus, path] : dbc_paths) {
        if (std::ranges::find(network_config.value().buses, bus, &config::CanBusConfig::name) == network_config.value().buses.end()) {
            err << "fil: --dbc names an unknown CAN bus: " << bus << '\n';
            return ExitCode::config_error;
        }
        try {
            decoders.emplace(bus, devices::Dbc::load(path));
        } catch (const std::exception& error) {
            err << "fil: --dbc " << bus << ": " << error.what() << '\n';
            return ExitCode::config_error;
        }
    }
    auto loaded = loadNetworkSession(network_config.value(), run.strict_mmio, err);
    if (!loaded.session) return loaded.exit_code;
    auto& world = loaded.session->world;
    auto& expectations = loaded.session->expectations;
    int input_fd = STDIN_FILENO;
    std::optional<ServeSocketOutput> socket_output;
    if (endpoint != nullptr) {
        const auto client = acceptServeClient(*endpoint, err);
        if (!client) { err << "fil: serve TCP: " << formatError(client.error()) << '\n'; return ExitCode::runtime_error; }
        input_fd = client.value();
        socket_output.emplace(input_fd);
    }
    std::ostream socket_stream(socket_output ? &*socket_output : nullptr);
    std::ostream& out = endpoint != nullptr ? socket_stream : default_out;
 world->enableStreamingDiagnostics();
    sim::ExpectationEvaluator expectation_evaluator(world->trace(), expectations);
    ScopedTraceObserverReset observer_reset(world->trace());
    std::vector<std::string> recorded_types = live_filters;
    if (!expectations.empty()) {
        // Expectation input records are always recorded even when the live
        // display filter excludes them; lifecycle records stay selectable.
        for (const std::string& type : expectationRecordTypes(expectations)) {
            if (std::find(recorded_types.begin(), recorded_types.end(), type) == recorded_types.end()) { recorded_types.push_back(type); }
        }
    }
    world->trace().setTypeAllowlist(std::move(recorded_types));
    bool protocol_output_failed = false;
    world->trace().setObserver([&out, &live_filters, &expectation_evaluator, &decoders,
                                         binary_protocol, &protocol_output_failed]( const sim::TraceRecord& record) {
        if (std::find(live_filters.begin(), live_filters.end(), record.type) != live_filters.end()) {
            if (binary_protocol) protocol_output_failed |= !writeProtocolTrace(out, record);
            else printLiveTraceRecord(out, record, decoders);
        }
        expectation_evaluator.observe(record);
    });
    if (binary_protocol) {
        if (!writeProtocolHello(out, network_config.value().name, *world)) {
            err << "fil: serve failed to write protocol hello\n";
            return ExitCode::runtime_error;
        }
        if (!expectations.empty()) expectation_evaluator.begin( world->eventLoop().now(), world->eventLoop() );
    } else {
        if (!expectations.empty()) expectation_evaluator.begin( world->eventLoop().now(), world->eventLoop() );
        out << "watching network " << network_config.value().name << '\n' << std::flush;
    }
 const sim::SimTimeNs started_at = world->eventLoop().now();
    const auto wall_start = std::chrono::steady_clock::now();
    const std::uint64_t slice_ns = refresh_ns;
    bool stdin_eof = false;
    bool stop_requested = false;
    bool paused = false;
    std::uint64_t wall_paused_ns = 0U;
    std::optional<std::chrono::steady_clock::time_point> pause_started_at;
    const auto enterPause = [&]() {
        if (paused) return;
        paused = true;
        pause_started_at = std::chrono::steady_clock::now();
    };
    const auto leavePause = [&]() {
        if (!paused) return;
        paused = false;
        if (pause_started_at) {
            wall_paused_ns += static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - *pause_started_at).count());
            pause_started_at.reset();
        }
    };
    auto wall_elapsed_ns = [&]() -> std::uint64_t {
        // Paused time is excluded so resuming never fast-forwards to catch up
        // with the wall clock.
        const auto elapsed = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - wall_start ).count());
        return elapsed > wall_paused_ns ? elapsed - wall_paused_ns : 0U;
    };
    bool duration_reached = false;
    ProtocolEndReason end_reason = ProtocolEndReason::stop_request;
    network_protocol::FrameDecoder protocol_decoder;
    const auto finishProtocol = [&](const ProtocolEndReason reason, const ExitCode code, const std::string_view message = {}) {
        if (!binary_protocol) return code;
        if (!writeProtocolEnd(out, world->eventLoop().now(), reason, code, message)) {
            err << "fil: serve failed to write protocol END\n";
            return ExitCode::runtime_error;
        }
        return code;
    };
    const auto closeProtocolInput = [&]() -> bool {
        const auto complete = protocol_decoder.finish();
        if (!complete) { err << "fil: " << complete.error().message << '\n'; return false; }
        stdin_eof = true;
        if (!duration_ns) { end_reason = ProtocolEndReason::input_eof; stop_requested = true; }
        return true;
    };
    const auto readProtocolInput = [&]() -> bool {
        std::array<std::uint8_t, 4096U> input_bytes{};
        ssize_t count = -1;
        do {
            count = ::read(input_fd, input_bytes.data(), input_bytes.size());
        } while (count < 0 && errno == EINTR);
        if (count < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return true;
            err << "fil: failed to read serve protocol input\n";
            return false;
        }
        if (count == 0) return closeProtocolInput();
        const auto appended = protocol_decoder.append(std::span<const std::uint8_t>{
            input_bytes.data(), static_cast<std::size_t>(count)
        });
        if (!appended) { err << "fil: " << appended.error().message << '\n'; return false; }
        while (!stop_requested) {
            auto frame = protocol_decoder.next();
            if (!frame) { err << "fil: " << frame.error().message << '\n'; return false; }
            if (!frame.value()) break;
            switch (handleProtocolRequest(*frame.value(), *world, out, err, protocol_output_failed)) {
            case ProtocolRequestOutcome::continue_session: break;
            case ProtocolRequestOutcome::stop_session: stop_requested = true;
                end_reason = ProtocolEndReason::stop_request;
                break;
            case ProtocolRequestOutcome::output_failed: err << "fil: serve failed to write protocol reply\n";
                return false;
            case ProtocolRequestOutcome::pause_session: enterPause(); break;
            case ProtocolRequestOutcome::resume_session: leavePause(); break;
            }
        }
        return true;
    };
    if (binary_protocol) {
        pollfd input{input_fd, POLLIN, 0};
        const std::int32_t ready = ::poll(&input, 1, 0);
        if (ready < 0 && errno != EINTR) { err << "fil: failed to poll serve protocol input\n"; return ExitCode::runtime_error; }
        if (ready > 0 && (input.revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) != 0) {
            if (!readProtocolInput()) return ExitCode::runtime_error;
        }
    }
    const auto cross_board_window_ns = run_options.cross_board_window_ns;
    const bool window_controls = binary_protocol && !wall_pacing && cross_board_window_ns != 0U && !run_options.trace_instructions && !run_options.detect_spin
        && run_options.max_instructions_per_board >= 50'000'000U && (slice_ns % cross_board_window_ns == 0U || cross_board_window_ns % slice_ns == 0U);
    bool window_controls_ok = true;
    auto next_control_at = started_at + slice_ns;
    const auto pollWindowControls = [&](const sim::SimTimeNs now) {
        if (protocol_output_failed) return false;
        if (now < next_control_at) return true;
        next_control_at = now + slice_ns;
        if (stdin_eof) return !stop_requested;
        pollfd input{input_fd, POLLIN, 0};
        const auto ready = ::poll(&input, 1, 0);
        if (ready < 0) {
            if (errno == EINTR) return true;
            err << "fil: failed to poll serve protocol input\n";
            window_controls_ok = false;
        } else if (ready > 0) {
            if ((input.revents & (POLLERR | POLLNVAL)) != 0 && (input.revents & (POLLIN | POLLHUP)) == 0) {
                window_controls_ok = closeProtocolInput();
            } else if ((input.revents & (POLLIN | POLLHUP)) != 0) { window_controls_ok = readProtocolInput(); }
        }
        // A pause request also yields this run; every lane is parked at the
        // control boundary and the loop services requests without advancing.
        return window_controls_ok && !stop_requested && !paused;
    };
    while (!stop_requested) {
        const sim::SimTimeNs elapsed = world->eventLoop().now() - started_at;
        if (duration_ns && elapsed >= *duration_ns) { duration_reached = true; break; }
        if (paused) {
            // Every board is parked at the boundary where the pause request was
            // applied. Keep servicing protocol requests, but block on the
            // control channel so a paused session neither advances nor spins.
            pollfd control{input_fd, POLLIN, 0};
            const std::int32_t ready = ::poll(&control, 1, -1);
            if (ready < 0) {
                if (errno == EINTR) continue;
                if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
                err << "fil: failed to poll serve protocol input\n";
                return ExitCode::runtime_error;
            }
            if ((control.revents & (POLLERR | POLLNVAL)) != 0 && (control.revents & (POLLIN | POLLHUP)) == 0) {
                if (!closeProtocolInput()) {
                    if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
                    return ExitCode::runtime_error;
                }
            } else if ((control.revents & (POLLIN | POLLHUP)) != 0 && !readProtocolInput()) {
                if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
                return ExitCode::runtime_error;
            }
            if (protocol_output_failed) {
                if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
                err << "fil: serve failed to write protocol trace\n";
                return ExitCode::runtime_error;
            }
            // A paused session cannot be resumed once its control channel
            // closes, so clean EOF ends it even when --duration is set.
            if (stdin_eof) {
                end_reason = ProtocolEndReason::input_eof;
                stop_requested = true;
            }
            continue;
        }
 auto options = run_options;
        // Control checks stay at refresh boundaries inside the independent
        // scheduler, amortizing domain setup over a longer host invocation.
        const auto invocation_ns = window_controls ? std::max<sim::SimTimeNs>(slice_ns, 10'000'000U) : slice_ns;
        options.duration_ns = duration_ns ? std::min(invocation_ns, *duration_ns - elapsed) : invocation_ns;
        if (window_controls) {
            options.cross_board_window_ns = std::min(cross_board_window_ns, slice_ns);
            options.window_control = pollWindowControls;
        }
        auto result = world->run(options);
        if (!window_controls_ok) {
            if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
            return ExitCode::runtime_error;
        }
        if (protocol_output_failed) {
            if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
            err << "fil: serve failed to write protocol trace\n";
            return ExitCode::runtime_error;
        }
        if (!result || !result.value().succeeded()) {
            if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
            const std::string failure = !result ? formatError(result.error())
                : "network stopped with " + std::string(sim::worldStopReasonName(result.value().reason));
            err << "fil: " << command_name << " stopped: " << failure << '\n';
            if (protocol_output_failed) return ExitCode::runtime_error;
            return finishProtocol(ProtocolEndReason::runtime_error, ExitCode::runtime_error, failure);
        }
        if (result.value().reason == sim::WorldStopReason::all_boards_stopped) {
            end_reason = ProtocolEndReason::all_boards_stopped;
            break;
        }
        // A pause request found inside a cross-board control window yielded the
        // run at that boundary; the next iteration parks and services input.
        if (paused) continue;

        // Pace simulation time to wall-clock time so live consumers observe
        // real rates. Each iteration re-syncs to the absolute sim-vs-wall
        // delta, so the poll below never accumulates drift. When the model
        // runs slower than real time there is nothing to wait for; slices
        // run back-to-back and trace order is unchanged either way.
        if (wall_pacing) {
            const sim::SimTimeNs sim_elapsed = world->eventLoop().now() - started_at;
            const std::uint64_t wall_elapsed = wall_elapsed_ns();
            if (sim_elapsed > wall_elapsed) { std::this_thread::sleep_for( std::chrono::nanoseconds(sim_elapsed - wall_elapsed) ); }
        }
 if (stdin_eof) continue;
        pollfd input{input_fd, POLLIN, 0};
        const bool buffered = !binary_protocol && std::cin.rdbuf()->in_avail() > 0;
        // Pacing is handled above. Input polling must never add a wait to
        // either paced or back-to-back slices.
        const std::int32_t ready = buffered ? 1 : ::poll(&input, 1, 0);
        if (ready < 0) {
            if (binary_protocol && errno == EINTR) continue;
            if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
            err << "fil: failed to poll stdin\n";
            return ExitCode::runtime_error;
        }
        if (ready == 0) continue;
        if (binary_protocol) {
            if ((input.revents & (POLLERR | POLLNVAL)) != 0 && (input.revents & (POLLIN | POLLHUP)) == 0) {
                if (!closeProtocolInput()) return ExitCode::runtime_error;
            } else if ((input.revents & (POLLIN | POLLHUP)) != 0 && !readProtocolInput()) {
                if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
                return ExitCode::runtime_error;
            }
            continue;
        }
        if (!buffered && (input.revents & (POLLERR | POLLNVAL)) != 0) {
            // An unusable control channel behaves like end-of-input.
            stdin_eof = true;
            if (!duration_ns) break;
            continue;
        }
 std::string line;
        if (!std::getline(std::cin, line)) { stdin_eof = true; if (!duration_ns) break; continue; }
        if (line == "quit" || line == "exit") { stop_requested = true; continue; }
 const std::size_t command_end = line.find_first_of(" \t");
        const std::string_view command = std::string_view{line}.substr(0U, command_end);
        if (command == "adc") {
            auto injection = parseAdcInjection(line);
            if (!injection) { err << "fil: ignored stdin ADC command: " << injection.error().message << '\n'; continue; }
            sim::Board* board = world->board(injection.value().board);
            if (board == nullptr) {
                err << "fil: ignored stdin ADC command for unknown board: " << injection.value().board << '\n';
                continue;
            }
            stm32g4::AdcPeripheral* adc = board->peripherals().adc(injection.value().instance);
            if (adc == nullptr) {
                err << "fil: ignored stdin ADC command for unknown ADC instance: " << injection.value().instance << '\n';
                continue;
            }
            adc->setChannelValue(injection.value().channel, injection.value().value);
        } else if (command == "gpio") {
            auto injection = parseGpioInjection(line);
            if (!injection) { err << "fil: ignored stdin GPIO command: " << injection.error().message << '\n'; continue; }
            sim::Board* board = world->board(injection.value().board);
            if (board == nullptr) {
                err << "fil: ignored stdin GPIO command for unknown board: " << injection.value().board << '\n';
                continue;
            }
            stm32g4::GpioPeripheral* port = board->peripherals().gpio(injection.value().port);
            if (port == nullptr) {
                err << "fil: ignored stdin GPIO command for unknown port: " << injection.value().port << '\n';
                continue;
            }
            if (injection.value().level.has_value()) {
                port->setInput(injection.value().pin, injection.value().level.value());
            } else { port->releaseInput(injection.value().pin); }
        } else {
            auto injection = parseCanInjection(line);
            if (!injection) { err << "fil: ignored stdin CAN command: " << injection.error().message << '\n'; continue; }
            devices::VirtualCanBus* bus = world->canBus(injection.value().bus);
            if (bus == nullptr) { err << "fil: ignored stdin CAN command for undeclared bus: " << injection.value().bus << '\n'; continue; }
            static_cast<void>( bus->inject(injection.value().frame, world->eventLoop().now()) );
        }
    }
    leavePause();
    if (!expectations.empty()) expectation_evaluator.finish(world->eventLoop().now());
    if (duration_reached) end_reason = ProtocolEndReason::duration_reached;
    else if (stdin_eof && !stop_requested) end_reason = ProtocolEndReason::input_eof;
    if (protocol_output_failed) { err << "fil: serve failed to write protocol trace\n"; return ExitCode::runtime_error; }
    // Total-duration exactness: the per-slice sleeps keep phase within a
    // fraction of a slice, but the last sleep's wake jitter is never
    // corrected inside the loop. Sync once to the absolute deadline so the
    // run's wall time equals its simulated time plus any time spent paused.
    // Early exits (quit, halted boards, EOF without a duration) return
    // immediately.
    if (wall_pacing && duration_reached && !stop_requested) {
        std::this_thread::sleep_until(wall_start + std::chrono::nanoseconds(*duration_ns + wall_paused_ns));
    }
    return finishProtocol(end_reason, ExitCode::success);
}
 class ScopedSigpipeIgnore {
public: ScopedSigpipeIgnore() : previous_(std::signal(SIGPIPE, SIG_IGN)) {}
    ~ScopedSigpipeIgnore() { if (previous_ != SIG_ERR) static_cast<void>(std::signal(SIGPIPE, previous_)); }
    ScopedSigpipeIgnore(const ScopedSigpipeIgnore&) = delete;
    ScopedSigpipeIgnore& operator=(const ScopedSigpipeIgnore&) = delete;
 private: using SignalHandler = void (*)(std::int32_t);
    SignalHandler previous_{SIG_ERR};
};
} // namespace
 ExitCode watchNetworkCommand( const std::span<const std::string_view> args, std::ostream& out, std::ostream& err ) {
    return networkMonitorCommand(args, out, err, false);
}
 ExitCode serveNetworkCommand( const std::span<const std::string_view> args, std::ostream& out, std::ostream& err ) {
    if (args.size() < 2U) { err << "fil: serve requires a network config path\n"; return ExitCode::usage_error; }
 std::vector<std::string_view> monitor_args{"serve", args[1]};
    ServeEndpoint endpoint;
    bool use_tcp = false;
    bool endpoint_options = false;
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option == "--control-stdin") {
            err << "fil: serve uses binary protocol controls; --control-stdin is not applicable\n";
            return ExitCode::usage_error;
        }
        if (option == "--transport" || option == "--bind" || option == "--port") {
            const auto value = nextOptionValue(args, index);
            if (!value || value->empty()) { err << "fil: " << option << " requires a value\n"; return ExitCode::usage_error; }
            if (option == "--transport") {
                if (*value != "tcp" && *value != "stdio") {
                    err << "fil: --transport must be stdio or tcp\n";
                    return ExitCode::usage_error;
                }
                use_tcp = *value == "tcp";
            } else if (option == "--bind") {
                endpoint_options = true;
                endpoint.address = *value;
            } else {
                const auto port = config::parseUnsigned(*value);
                if (!port || port.value() > 65535U) {
                    err << "fil: --port requires a TCP port in [0, 65535]\n";
                    return ExitCode::usage_error;
                }
                endpoint_options = true;
                endpoint.port = static_cast<std::uint16_t>(port.value());
            }
            continue;
        }
        monitor_args.push_back(option);
    }
 if (endpoint_options && !use_tcp) {
        err << "fil: --bind and --port require --transport tcp\n";
        return ExitCode::usage_error;
    }
    if (!use_tcp && &out == &std::cout && ::isatty(STDOUT_FILENO)) {
        err << "fil: serve cannot write binary protocol frames to a terminal; "
               "pipe stdout to a protocol client or redirect it to a file. " "Use watch for terminal output.\n";
        return ExitCode::usage_error;
    }
 ScopedSigpipeIgnore ignore_sigpipe;
    return networkMonitorCommand(monitor_args, out, err, true, use_tcp ? &endpoint : nullptr);
}
} // namespace fil::cli::detail
