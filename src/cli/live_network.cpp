#include "commands.hpp"

#include "arguments.hpp"
#include "network_setup.hpp"

#include "fil/cli/network_protocol.hpp"
#include "fil/common/error.hpp"
#include "fil/config/config.hpp"
#include "fil/devices/can_bus.hpp"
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
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <poll.h>
#include <unistd.h>

namespace fil::cli::detail {

namespace {

bool validUtf8(const std::string_view text) noexcept {
    std::size_t index = 0U;
    while (index < text.size()) {
        const auto first = static_cast<std::uint8_t>(text[index]);
        if (first <= 0x7fU) {
            ++index;
            continue;
        }
        if (first >= 0xc2U && first <= 0xdfU) {
            if (index + 1U >= text.size()) return false;
            const auto second = static_cast<std::uint8_t>(text[index + 1U]);
            if (second < 0x80U || second > 0xbfU) return false;
            index += 2U;
            continue;
        }
        if (first >= 0xe0U && first <= 0xefU) {
            if (index + 2U >= text.size()) return false;
            const auto second = static_cast<std::uint8_t>(text[index + 1U]);
            const auto third = static_cast<std::uint8_t>(text[index + 2U]);
            if (third < 0x80U || third > 0xbfU) return false;
            if ((first == 0xe0U && (second < 0xa0U || second > 0xbfU))
                || (first == 0xedU && (second < 0x80U || second > 0x9fU))
                || (first != 0xe0U && first != 0xedU
                    && (second < 0x80U || second > 0xbfU))) return false;
            index += 3U;
            continue;
        }
        if (first >= 0xf0U && first <= 0xf4U) {
            if (index + 3U >= text.size()) return false;
            const auto second = static_cast<std::uint8_t>(text[index + 1U]);
            const auto third = static_cast<std::uint8_t>(text[index + 2U]);
            const auto fourth = static_cast<std::uint8_t>(text[index + 3U]);
            if (third < 0x80U || third > 0xbfU || fourth < 0x80U || fourth > 0xbfU) return false;
            if ((first == 0xf0U && (second < 0x90U || second > 0xbfU))
                || (first == 0xf4U && (second < 0x80U || second > 0x8fU))
                || (first != 0xf0U && first != 0xf4U
                    && (second < 0x80U || second > 0xbfU))) return false;
            index += 4U;
            continue;
        }
        return false;
    }
    return true;
}

class BinaryPayloadWriter {
public:
    void u8(const std::uint8_t value) { bytes_.push_back(value); }

    void u16(const std::uint16_t value) {
        u8(static_cast<std::uint8_t>(value & 0xffU));
        u8(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
    }

    void u32(const std::uint32_t value) {
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            u8(static_cast<std::uint8_t>((value >> (index * 8U)) & 0xffU));
        }
    }

    void u64(const std::uint64_t value) {
        for (std::uint32_t index = 0U; index < 8U; ++index) {
            u8(static_cast<std::uint8_t>((value >> (index * 8U)) & 0xffU));
        }
    }

    void string(const std::string_view value) {
        if (value.size() > std::numeric_limits<std::uint16_t>::max() || !validUtf8(value)) {
            valid_ = false;
            return;
        }
        u16(static_cast<std::uint16_t>(value.size()));
        bytes_.insert(bytes_.end(), value.begin(), value.end());
    }

    void raw(const std::span<const std::uint8_t> value) {
        bytes_.insert(bytes_.end(), value.begin(), value.end());
    }

    [[nodiscard]] bool valid() const noexcept {
        return valid_ && bytes_.size() <= network_protocol::maximum_payload_size;
    }

    [[nodiscard]] std::vector<std::uint8_t> take() && { return std::move(bytes_); }

private:
    bool valid_{true};
    std::vector<std::uint8_t> bytes_;
};

class BinaryPayloadReader {
public:
    explicit BinaryPayloadReader(const std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

    bool u8(std::uint8_t& value) {
        if (remaining() < 1U) return false;
        value = bytes_[position_++];
        return true;
    }

    bool u16(std::uint16_t& value) {
        std::uint8_t low = 0U;
        std::uint8_t high = 0U;
        if (!u8(low) || !u8(high)) return false;
        value = static_cast<std::uint16_t>(low)
            | static_cast<std::uint16_t>(static_cast<std::uint16_t>(high) << 8U);
        return true;
    }

    bool u32(std::uint32_t& value) {
        if (remaining() < 4U) return false;
        value = 0U;
        for (std::uint32_t index = 0U; index < 4U; ++index) {
            value |= static_cast<std::uint32_t>(bytes_[position_++]) << (index * 8U);
        }
        return true;
    }

    bool u64(std::uint64_t& value) {
        if (remaining() < 8U) return false;
        value = 0U;
        for (std::uint32_t index = 0U; index < 8U; ++index) {
            value |= static_cast<std::uint64_t>(bytes_[position_++]) << (index * 8U);
        }
        return true;
    }

    bool string(std::string& value) {
        std::uint16_t length = 0U;
        if (!u16(length) || remaining() < length) return false;
        const auto* const data = reinterpret_cast<const char*>(bytes_.data() + position_);
        value.assign(data, length);
        position_ += length;
        return validUtf8(value);
    }

    bool raw(const std::size_t length, std::span<const std::uint8_t>& value) {
        if (remaining() < length) return false;
        value = bytes_.subspan(position_, length);
        position_ += length;
        return true;
    }

    [[nodiscard]] bool finished() const noexcept { return position_ == bytes_.size(); }

private:
    [[nodiscard]] std::size_t remaining() const noexcept { return bytes_.size() - position_; }

    std::span<const std::uint8_t> bytes_;
    std::size_t position_{0U};
};

enum class ProtocolReplyStatus : std::uint16_t {
    ok = 0U,
    invalid_request = 1U,
    unknown_target = 2U,
    unsupported_message = 3U,
    queue_full = 4U,
};

enum class ProtocolEndReason : std::uint8_t {
    stop_request = 0U,
    input_eof = 1U,
    duration_reached = 2U,
    all_boards_stopped = 3U,
    runtime_error = 4U,
};

bool writeProtocolFrame(
    std::ostream& out,
    const network_protocol::MessageKind kind,
    const std::uint32_t request_id,
    BinaryPayloadWriter payload
) {
    if (!payload.valid()) return false;
    const network_protocol::Frame frame{kind, request_id, std::move(payload).take()};
    return network_protocol::writeFrame(out, frame).hasValue();
}

bool writeProtocolReply(
    std::ostream& out,
    const std::uint32_t request_id,
    const ProtocolReplyStatus status,
    const std::uint64_t time_ns,
    const std::string_view message
) {
    BinaryPayloadWriter payload;
    payload.u16(static_cast<std::uint16_t>(status));
    payload.u64(time_ns);
    payload.string(message);
    return writeProtocolFrame(out, network_protocol::MessageKind::reply, request_id,
                              std::move(payload));
}

bool writeProtocolTrace(std::ostream& out, const sim::TraceRecord& record) {
    if (record.fields.size() > std::numeric_limits<std::uint16_t>::max()) return false;
    BinaryPayloadWriter payload;
    payload.u64(record.time_ns);
    payload.u64(record.sequence);
    payload.string(record.source);
    payload.string(record.type);
    payload.u16(static_cast<std::uint16_t>(record.fields.size()));
    for (const auto& [key, value] : record.fields) {
        payload.string(key);
        payload.string(value);
    }
    return writeProtocolFrame(out, network_protocol::MessageKind::trace, 0U,
                              std::move(payload));
}

bool writeProtocolEnd(
    std::ostream& out,
    const std::uint64_t time_ns,
    const ProtocolEndReason reason,
    const ExitCode exit_code,
    const std::string_view message = {}
) {
    BinaryPayloadWriter payload;
    payload.u64(time_ns);
    payload.u8(static_cast<std::uint8_t>(reason));
    payload.u8(static_cast<std::uint8_t>(exit_code));
    payload.string(message);
    return writeProtocolFrame(out, network_protocol::MessageKind::end, 0U,
                              std::move(payload));
}

void printLiveTraceRecord(std::ostream& out, const sim::TraceRecord& record) {
    out << '[' << std::fixed << std::setprecision(3)
        << static_cast<double>(record.time_ns) / 1'000'000.0
        << " ms] " << record.source << ' ' << record.type;
    for (const auto& [key, value] : record.fields) {
        out << ' ' << key << '=' << value;
    }
    out << '\n' << std::flush;
}

ExitCode networkMonitorCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err,
    const bool binary_protocol
) {
    const std::string_view command_name = binary_protocol ? "serve" : "watch";
    if (args.size() < 2U) {
        err << "fil: " << command_name << " requires a network config path\n";
        return ExitCode::usage_error;
    }

    std::uint64_t max_instructions = std::numeric_limits<std::uint64_t>::max();
    std::uint64_t quantum = 1'024U;
    sim::SimTimeNs cross_board_window_ns = sim::WorldRunOptions{}.cross_board_window_ns;
    bool enable_parallel_lanes = sim::WorldRunOptions{}.enable_parallel_lanes;
    std::optional<std::uint64_t> duration_ns;
    sim::SimTimeNs refresh_ns = 100'000U;
    std::uint32_t adc_decimation = 1U;
    bool strict_mmio = false;
    bool enable_jit = true;
    bool enable_ram_capsules = true;
    bool trace_instructions = false;
    bool detect_spin = false;
    bool wall_pacing = true;
    bool custom_live_filters = false;
    std::vector<std::string> live_filters{"can_tx"};

    for (std::size_t index = 2U; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option == "--duration") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            auto parsed = parseDurationNs(option, *value);
            if (!parsed) {
                err << "fil: " << parsed.error().message << '\n';
                return ExitCode::usage_error;
            }
            // Zero selects an unlimited simulated-time run.
            duration_ns = parsed.value() == 0U
                ? std::nullopt
                : std::optional<std::uint64_t>{parsed.value()};
        } else if (option == "--instruction-budget" || option == "--quantum"
            || option == "--refresh-ms" || option == "--refresh-us"
            || option == "--adc-decimation" || option == "--cross-board-window-ns") {
            const auto value = nextOptionValue(args, index);
            if (!value) {
                err << "fil: " << option << " requires a value\n";
                return ExitCode::usage_error;
            }
            const auto parsed = config::parseUnsigned(*value);
            if (!parsed) {
                err << "fil: invalid value for " << option << ": "
                    << parsed.error().message << '\n';
                return ExitCode::usage_error;
            }
            if (option == "--instruction-budget") max_instructions = parsed.value();
            else if (option == "--quantum") quantum = parsed.value();
            else if (option == "--cross-board-window-ns") cross_board_window_ns = parsed.value();
            else if (option == "--adc-decimation") {
                if (parsed.value() < 1U || parsed.value() > 1024U) {
                    err << "fil: --adc-decimation requires a factor in [1, 1024]\n";
                    return ExitCode::usage_error;
                }
                adc_decimation = static_cast<std::uint32_t>(parsed.value());
            } else {
                if (parsed.value() == 0U
                    || parsed.value() > static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max())) {
                    err << "fil: " << option << " must be between 1 and "
                        << std::numeric_limits<std::int32_t>::max() << '\n';
                    return ExitCode::usage_error;
                }
                refresh_ns = parsed.value() * (option == "--refresh-us" ? 1'000ULL : 1'000'000ULL);
            }
        } else if (option == "--live-filter" || option == "--trace-type") {
            const auto value = nextOptionValue(args, index);
            if (!value || value->empty()) {
                err << "fil: --live-filter requires a value\n";
                return ExitCode::usage_error;
            }
            if (!custom_live_filters) {
                live_filters.clear();
                custom_live_filters = true;
            }
            live_filters.emplace_back(*value);
        } else if (option == "--strict-mmio") strict_mmio = true;
        else if (option == "--lenient-mmio") strict_mmio = false;
        else if (option == "--no-wall-pacing") wall_pacing = false;
        else if (option == "--parallel-lanes") enable_parallel_lanes = true;
        else if (option == "--no-parallel-lanes") enable_parallel_lanes = false;
        else if (option == "--trace-instr") trace_instructions = true;
        else if (option == "--detect-spin") detect_spin = true;
        else if (option != "--control-stdin") {
            err << "fil: unknown " << command_name << " option: " << option << '\n';
            return ExitCode::usage_error;
        }
    }
    if (max_instructions == 0U) {
        max_instructions = std::numeric_limits<std::uint64_t>::max();
    }

    auto network_config = loadNetworkView(args[1]);
    if (!network_config) {
        err << "fil: " << formatError(network_config.error()) << '\n';
        return ExitCode::config_error;
    }
    auto world = sim::World::load(network_config.value(), strict_mmio);
    if (!world) {
        err << "fil: " << formatError(world.error()) << '\n';
        return world.error().category == ErrorCategory::config
            ? ExitCode::config_error : ExitCode::runtime_error;
    }

    std::vector<sim::ExpectationCheck> expectations;
    auto scheduled_stimuli = scheduleConfiguredStimuli(
        network_config.value(), *world.value(), expectations
    );
    if (!scheduled_stimuli) {
        err << "fil: " << formatError(scheduled_stimuli.error()) << '\n';
        return ExitCode::config_error;
    }
    world.value()->setDiagnosticsEnabled(true);
    world.value()->trace().setRetainRecords(!binary_protocol);
    sim::ExpectationEvaluator expectation_evaluator(world.value()->trace(), expectations);
    ScopedTraceObserverReset observer_reset(world.value()->trace());
    std::vector<std::string> recorded_types = live_filters;
    if (!expectations.empty()) {
        // Expectation input records are always recorded even when the live
        // display filter excludes them; lifecycle records stay selectable.
        for (const std::string& type : expectationRecordTypes(expectations)) {
            if (std::find(recorded_types.begin(), recorded_types.end(), type) == recorded_types.end()) {
                recorded_types.push_back(type);
            }
        }
    }
    world.value()->trace().setTypeAllowlist(std::move(recorded_types));
    bool protocol_output_failed = false;
    world.value()->trace().setObserver([&out, &live_filters, &expectation_evaluator,
                                         binary_protocol, &protocol_output_failed](
                                            const sim::TraceRecord& record) {
        if (std::find(live_filters.begin(), live_filters.end(), record.type) != live_filters.end()) {
            if (binary_protocol) protocol_output_failed |= !writeProtocolTrace(out, record);
            else printLiveTraceRecord(out, record);
        }
        expectation_evaluator.observe(record);
    });
    if (binary_protocol) {
        BinaryPayloadWriter hello;
        hello.string(network_config.value().name);
        hello.u32(static_cast<std::uint32_t>(world.value()->boardCount()));
        hello.u32(static_cast<std::uint32_t>(world.value()->canBusCount()));
        if (!writeProtocolFrame(out, network_protocol::MessageKind::hello, 0U,
                                std::move(hello))) {
            err << "fil: serve failed to write protocol hello\n";
            return ExitCode::runtime_error;
        }
        if (!expectations.empty()) expectation_evaluator.begin(
            world.value()->eventLoop().now(), world.value()->eventLoop()
        );
    } else {
        if (!expectations.empty()) expectation_evaluator.begin(
            world.value()->eventLoop().now(), world.value()->eventLoop()
        );
        out << "watching network " << network_config.value().name << '\n' << std::flush;
    }

    const sim::SimTimeNs started_at = world.value()->eventLoop().now();
    const auto wall_start = std::chrono::steady_clock::now();
    const std::uint64_t slice_ns = refresh_ns;
    bool stdin_eof = false;
    bool stop_requested = false;
    auto wall_elapsed_ns = [&]() -> std::uint64_t {
        return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - wall_start
        ).count());
    };
    bool duration_reached = false;
    ProtocolEndReason end_reason = ProtocolEndReason::stop_request;
    network_protocol::FrameDecoder protocol_decoder;
    const auto handleProtocolRequest = [&](const network_protocol::Frame& request) -> bool {
        ProtocolReplyStatus status = ProtocolReplyStatus::ok;
        std::string message;
        bool stop_after_reply = false;
        BinaryPayloadReader payload(request.payload);

        if (request.request_id == 0U) {
            status = ProtocolReplyStatus::invalid_request;
            message = "request ID zero is reserved for server messages";
        } else if (request.kind == network_protocol::MessageKind::can_inject) {
            std::string bus_name;
            std::uint32_t id = 0U;
            std::uint8_t flags = 0U;
            std::uint8_t data_length = 0U;
            std::span<const std::uint8_t> data;
            if (!payload.string(bus_name) || !payload.u32(id) || !payload.u8(flags)
                || !payload.u8(data_length) || !payload.raw(data_length, data)
                || !payload.finished() || (flags & 0xf8U) != 0U) {
                status = ProtocolReplyStatus::invalid_request;
                message = "malformed CAN_INJECT payload";
            } else {
                const auto dlc = devices::lengthToDlc(data_length);
                if (!dlc || devices::dlcToLength(*dlc) != data_length) {
                    status = ProtocolReplyStatus::invalid_request;
                    message = "CAN data length must be 0..8, 12, 16, 20, 24, 32, 48, or 64";
                } else {
                    devices::CanFrame frame;
                    frame.id = id;
                    frame.extended = (flags & 0x01U) != 0U;
                    frame.fd = (flags & 0x02U) != 0U;
                    frame.brs = (flags & 0x04U) != 0U;
                    frame.dlc = *dlc;
                    std::copy(data.begin(), data.end(), frame.data.begin());
                    const auto valid = devices::validate(frame);
                    if (!valid) {
                        status = ProtocolReplyStatus::invalid_request;
                        message = valid.error().message;
                    } else if (devices::VirtualCanBus* bus = world.value()->canBus(bus_name);
                               bus == nullptr) {
                        status = ProtocolReplyStatus::unknown_target;
                        message = "CAN_INJECT names an undeclared bus";
                    } else {
                        const auto injected = bus->inject(frame, world.value()->eventLoop().now());
                        if (!injected) {
                            status = injected.error().message == "CAN transmit queue full"
                                ? ProtocolReplyStatus::queue_full
                                : ProtocolReplyStatus::invalid_request;
                            message = injected.error().message;
                        }
                    }
                }
            }
        } else if (request.kind == network_protocol::MessageKind::adc_set) {
            std::string board_name;
            std::string instance_name;
            std::uint8_t channel = 0U;
            std::uint16_t value = 0U;
            if (!payload.string(board_name) || !payload.string(instance_name)
                || !payload.u8(channel) || !payload.u16(value) || !payload.finished()
                || channel > 19U || value > 4095U) {
                status = ProtocolReplyStatus::invalid_request;
                message = "malformed ADC_SET payload or value out of range";
            } else if (sim::Board* board = world.value()->board(board_name); board == nullptr) {
                status = ProtocolReplyStatus::unknown_target;
                message = "ADC_SET names an unknown board";
            } else if (stm32g4::AdcPeripheral* adc = board->peripherals().adc(instance_name);
                       adc == nullptr) {
                status = ProtocolReplyStatus::unknown_target;
                message = "ADC_SET names an unknown ADC instance";
            } else {
                adc->setChannelValue(channel, value);
            }
        } else if (request.kind == network_protocol::MessageKind::gpio_set) {
            std::string board_name;
            std::string port_name;
            std::uint8_t pin = 0U;
            std::uint8_t action = 0U;
            if (!payload.string(board_name) || !payload.string(port_name)
                || !payload.u8(pin) || !payload.u8(action) || !payload.finished()
                || pin > 15U || action > 2U) {
                status = ProtocolReplyStatus::invalid_request;
                message = "malformed GPIO_SET payload or value out of range";
            } else if (sim::Board* board = world.value()->board(board_name); board == nullptr) {
                status = ProtocolReplyStatus::unknown_target;
                message = "GPIO_SET names an unknown board";
            } else if (stm32g4::GpioPeripheral* port = board->peripherals().gpio(port_name);
                       port == nullptr) {
                status = ProtocolReplyStatus::unknown_target;
                message = "GPIO_SET names an unknown GPIO port";
            } else if (action == 2U) {
                port->releaseInput(pin);
            } else {
                port->setInput(pin, action == 1U);
            }
        } else if (request.kind == network_protocol::MessageKind::stop) {
            if (!payload.finished()) {
                status = ProtocolReplyStatus::invalid_request;
                message = "STOP payload must be empty";
            } else {
                stop_after_reply = true;
            }
        } else {
            status = ProtocolReplyStatus::unsupported_message;
            message = "unsupported client message kind";
        }

        if (status != ProtocolReplyStatus::ok) {
            err << "fil: serve request " << request.request_id << ": " << message << '\n';
        }
        if (protocol_output_failed || !writeProtocolReply(
                out, request.request_id, status, world.value()->eventLoop().now(), message)) {
            return false;
        }
        if (stop_after_reply) {
            stop_requested = true;
            end_reason = ProtocolEndReason::stop_request;
        }
        return true;
    };
    const auto finishProtocol = [&](const ProtocolEndReason reason, const ExitCode code,
                                    const std::string_view message = {}) {
        if (!binary_protocol) return code;
        if (!writeProtocolEnd(out, world.value()->eventLoop().now(), reason, code, message)) {
            err << "fil: serve failed to write protocol END\n";
            return ExitCode::runtime_error;
        }
        return code;
    };
    const auto closeProtocolInput = [&]() -> bool {
        const auto complete = protocol_decoder.finish();
        if (!complete) {
            err << "fil: " << complete.error().message << '\n';
            return false;
        }
        stdin_eof = true;
        if (!duration_ns) {
            end_reason = ProtocolEndReason::input_eof;
            stop_requested = true;
        }
        return true;
    };
    const auto readProtocolInput = [&]() -> bool {
        std::array<std::uint8_t, 4096U> input_bytes{};
        ssize_t count = -1;
        do {
            count = ::read(STDIN_FILENO, input_bytes.data(), input_bytes.size());
        } while (count < 0 && errno == EINTR);
        if (count < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return true;
            err << "fil: failed to read serve stdio input\n";
            return false;
        }
        if (count == 0) return closeProtocolInput();
        const auto appended = protocol_decoder.append(std::span<const std::uint8_t>{
            input_bytes.data(), static_cast<std::size_t>(count)
        });
        if (!appended) {
            err << "fil: " << appended.error().message << '\n';
            return false;
        }
        while (!stop_requested) {
            auto frame = protocol_decoder.next();
            if (!frame) {
                err << "fil: " << frame.error().message << '\n';
                return false;
            }
            if (!frame.value()) break;
            if (!handleProtocolRequest(*frame.value())) {
                err << "fil: serve failed to write protocol reply\n";
                return false;
            }
        }
        return true;
    };
    if (binary_protocol) {
        pollfd input{STDIN_FILENO, POLLIN, 0};
        const std::int32_t ready = ::poll(&input, 1, 0);
        if (ready < 0 && errno != EINTR) {
            err << "fil: failed to poll serve stdio input\n";
            return ExitCode::runtime_error;
        }
        if (ready > 0 && (input.revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) != 0) {
            if (!readProtocolInput()) return ExitCode::runtime_error;
        }
    }
    const bool window_controls = binary_protocol && !wall_pacing
        && cross_board_window_ns != 0U && !trace_instructions && !detect_spin
        && max_instructions >= 50'000'000U
        && (slice_ns % cross_board_window_ns == 0U || cross_board_window_ns % slice_ns == 0U);
    bool window_controls_ok = true;
    auto next_control_at = started_at + slice_ns;
    const auto pollWindowControls = [&](const sim::SimTimeNs now) {
        if (protocol_output_failed) return false;
        if (now < next_control_at) return true;
        next_control_at = now + slice_ns;
        if (stdin_eof) return !stop_requested;
        pollfd input{STDIN_FILENO, POLLIN, 0};
        const auto ready = ::poll(&input, 1, 0);
        if (ready < 0) {
            if (errno == EINTR) return true;
            err << "fil: failed to poll serve stdio input\n";
            window_controls_ok = false;
        } else if (ready > 0) {
            if ((input.revents & (POLLERR | POLLNVAL)) != 0
                && (input.revents & (POLLIN | POLLHUP)) == 0) {
                window_controls_ok = closeProtocolInput();
            } else if ((input.revents & (POLLIN | POLLHUP)) != 0) {
                window_controls_ok = readProtocolInput();
            }
        }
        return window_controls_ok && !stop_requested;
    };
    while (!stop_requested) {
        const sim::SimTimeNs elapsed = world.value()->eventLoop().now() - started_at;
        if (duration_ns && elapsed >= *duration_ns) {
            duration_reached = true;
            break;
        }

        sim::WorldRunOptions options;
        // Control checks stay at refresh boundaries inside the independent
        // scheduler, amortizing domain setup over a longer host invocation.
        const auto invocation_ns = window_controls ? std::max<sim::SimTimeNs>(slice_ns, 10'000'000U) : slice_ns;
        options.duration_ns = duration_ns ? std::min(invocation_ns, *duration_ns - elapsed) : invocation_ns;
        options.max_instructions_per_board = max_instructions;
        options.instruction_quantum = quantum;
        options.cross_board_window_ns = cross_board_window_ns;
        options.enable_parallel_lanes = enable_parallel_lanes;
            options.enable_jit = enable_jit;
        options.enable_ram_capsules = enable_ram_capsules;
        options.adc_decimation = adc_decimation;
        options.trace_instructions = trace_instructions;
        options.detect_spin = detect_spin;
        if (window_controls) {
            options.cross_board_window_ns = std::min(cross_board_window_ns, slice_ns);
            options.window_control = pollWindowControls;
        }
        auto result = world.value()->run(options);
        if (!window_controls_ok) {
            if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
            return ExitCode::runtime_error;
        }
        if (protocol_output_failed) {
            if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
            err << "fil: serve failed to write protocol trace\n";
            return ExitCode::runtime_error;
        }
        if (!result || !result.value().succeeded()) {
            if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
            const std::string failure = !result
                ? formatError(result.error())
                : "network stopped with " + std::string(sim::worldStopReasonName(result.value().reason));
            err << "fil: " << command_name << " stopped: " << failure << '\n';
            if (protocol_output_failed) return ExitCode::runtime_error;
            return finishProtocol(ProtocolEndReason::runtime_error, ExitCode::runtime_error, failure);
        }
        if (result.value().reason == sim::WorldStopReason::all_boards_stopped) {
            end_reason = ProtocolEndReason::all_boards_stopped;
            break;
        }

        // Pace simulation time to wall-clock time so live consumers observe
        // real rates. Each iteration re-syncs to the absolute sim-vs-wall
        // delta, so the poll below never accumulates drift. When the model
        // runs slower than real time there is nothing to wait for; slices
        // run back-to-back and trace order is unchanged either way.
        if (wall_pacing) {
            const sim::SimTimeNs sim_elapsed = world.value()->eventLoop().now() - started_at;
            const std::uint64_t wall_elapsed = wall_elapsed_ns();
            if (sim_elapsed > wall_elapsed) {
                std::this_thread::sleep_for(
                    std::chrono::nanoseconds(sim_elapsed - wall_elapsed)
                );
            }
        }

        if (stdin_eof) continue;
        pollfd input{STDIN_FILENO, POLLIN, 0};
        const bool buffered = !binary_protocol && std::cin.rdbuf()->in_avail() > 0;
        // Pacing is handled above. Input polling must never add a wait to
        // either paced or back-to-back slices.
        const std::int32_t ready = buffered
            ? 1
            : ::poll(&input, 1, 0);
        if (ready < 0) {
            if (binary_protocol && errno == EINTR) continue;
            if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
            err << "fil: failed to poll stdin\n";
            return ExitCode::runtime_error;
        }
        if (ready == 0) continue;
        if (binary_protocol) {
            if ((input.revents & (POLLERR | POLLNVAL)) != 0
                && (input.revents & (POLLIN | POLLHUP)) == 0) {
                if (!closeProtocolInput()) return ExitCode::runtime_error;
            } else if ((input.revents & (POLLIN | POLLHUP)) != 0
                       && !readProtocolInput()) {
                if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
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
        if (!std::getline(std::cin, line)) {
            stdin_eof = true;
            if (!duration_ns) break;
            continue;
        }
        if (line == "quit" || line == "exit") {
            stop_requested = true;
            continue;
        }

        const std::size_t command_end = line.find_first_of(" \t");
        const std::string_view command = std::string_view{line}.substr(0U, command_end);
        if (command == "adc") {
            auto injection = parseAdcInjection(line);
            if (!injection) {
                err << "fil: ignored stdin ADC command: " << injection.error().message << '\n';
                continue;
            }
            sim::Board* board = world.value()->board(injection.value().board);
            if (board == nullptr) {
                err << "fil: ignored stdin ADC command for unknown board: "
                    << injection.value().board << '\n';
                continue;
            }
            stm32g4::AdcPeripheral* adc = board->peripherals().adc(injection.value().instance);
            if (adc == nullptr) {
                err << "fil: ignored stdin ADC command for unknown ADC instance: "
                    << injection.value().instance << '\n';
                continue;
            }
            adc->setChannelValue(injection.value().channel, injection.value().value);
        } else if (command == "gpio") {
            auto injection = parseGpioInjection(line);
            if (!injection) {
                err << "fil: ignored stdin GPIO command: " << injection.error().message << '\n';
                continue;
            }
            sim::Board* board = world.value()->board(injection.value().board);
            if (board == nullptr) {
                err << "fil: ignored stdin GPIO command for unknown board: "
                    << injection.value().board << '\n';
                continue;
            }
            stm32g4::GpioPeripheral* port = board->peripherals().gpio(injection.value().port);
            if (port == nullptr) {
                err << "fil: ignored stdin GPIO command for unknown port: "
                    << injection.value().port << '\n';
                continue;
            }
            if (injection.value().level.has_value()) {
                port->setInput(injection.value().pin, injection.value().level.value());
            } else {
                port->releaseInput(injection.value().pin);
            }
        } else {
            auto injection = parseCanInjection(line);
            if (!injection) {
                err << "fil: ignored stdin CAN command: " << injection.error().message << '\n';
                continue;
            }
            devices::VirtualCanBus* bus = world.value()->canBus(injection.value().bus);
            if (bus == nullptr) {
                err << "fil: ignored stdin CAN command for undeclared bus: "
                    << injection.value().bus << '\n';
                continue;
            }
            static_cast<void>(
                bus->inject(injection.value().frame, world.value()->eventLoop().now())
            );
        }
    }
    if (!expectations.empty()) expectation_evaluator.finish(world.value()->eventLoop().now());
    if (duration_reached) end_reason = ProtocolEndReason::duration_reached;
    else if (stdin_eof && !stop_requested) end_reason = ProtocolEndReason::input_eof;
    if (protocol_output_failed) {
        err << "fil: serve failed to write protocol trace\n";
        return ExitCode::runtime_error;
    }
    // Total-duration exactness: the per-slice sleeps keep phase within a
    // fraction of a slice, but the last sleep's wake jitter is never
    // corrected inside the loop. Sync once to the absolute deadline so the
    // run's wall time equals its simulated time. Early exits (quit, halted
    // boards, EOF without a duration) return immediately.
    if (wall_pacing && duration_reached && !stop_requested) {
        std::this_thread::sleep_until(wall_start + std::chrono::nanoseconds(*duration_ns));
    }
    return finishProtocol(end_reason, ExitCode::success);
}

class ScopedSigpipeIgnore {
public:
    ScopedSigpipeIgnore() : previous_(std::signal(SIGPIPE, SIG_IGN)) {}
    ~ScopedSigpipeIgnore() {
        if (previous_ != SIG_ERR) static_cast<void>(std::signal(SIGPIPE, previous_));
    }
    ScopedSigpipeIgnore(const ScopedSigpipeIgnore&) = delete;
    ScopedSigpipeIgnore& operator=(const ScopedSigpipeIgnore&) = delete;

private:
    using SignalHandler = void (*)(std::int32_t);
    SignalHandler previous_{SIG_ERR};
};

} // namespace

ExitCode watchNetworkCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
    return networkMonitorCommand(args, out, err, false);
}

ExitCode serveNetworkCommand(
    const std::span<const std::string_view> args,
    std::ostream& out,
    std::ostream& err
) {
    if (args.size() < 2U) {
        err << "fil: serve requires a network config path\n";
        return ExitCode::usage_error;
    }

    std::vector<std::string_view> monitor_args{"serve", args[1]};
    for (std::size_t index = 2U; index < args.size(); ++index) {
        const std::string_view option = args[index];
        if (option == "--control-stdin") {
            err << "fil: serve uses stdio protocol controls; --control-stdin is not applicable\n";
            return ExitCode::usage_error;
        }
        if (option == "--transport") {
            err << "fil: serve always uses the stdio transport; --transport is not needed\n";
            return ExitCode::usage_error;
        }
        monitor_args.push_back(option);
    }

    if (&out == &std::cout && ::isatty(STDOUT_FILENO)) {
        err << "fil: serve cannot write binary protocol frames to a terminal; "
               "pipe stdout to a protocol client or redirect it to a file. "
               "Use watch for terminal output.\n";
        return ExitCode::usage_error;
    }

    ScopedSigpipeIgnore ignore_sigpipe;
    return networkMonitorCommand(monitor_args, out, err, true);
}

} // namespace fil::cli::detail
