#include "serve_protocol.hpp"
#include "fil/common/little_endian.hpp"

#include "fil/cli/network_protocol.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/sim/board.hpp"
#include "fil/sim/trace.hpp"
#include "fil/sim/world.hpp"
#include "fil/stm32g4/stm32g4.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <ostream>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace fil::cli::detail {
namespace {
bool validUtf8(const std::string_view text) noexcept {
    std::size_t index = 0U;
    while (index < text.size()) {
        const auto first = static_cast<std::uint8_t>(text[index]);
        if (first <= 0x7fU) { ++index; continue; }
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
                || (first == 0xedU && (second < 0x80U || second > 0x9fU)) || (first != 0xe0U && first != 0xedU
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
                || (first == 0xf4U && (second < 0x80U || second > 0x8fU)) || (first != 0xf0U && first != 0xf4U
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
    template <std::unsigned_integral T> void number(T value) {
        const auto offset = bytes_.size();
        bytes_.resize(offset + sizeof(T));
        writeLittle(bytes_, offset, value);
    }

    void string(const std::string_view value) {
        if (value.size() > std::numeric_limits<std::uint16_t>::max() || !validUtf8(value)) { valid_ = false; return; }
        number(static_cast<std::uint16_t>(value.size()));
        bytes_.insert(bytes_.end(), value.begin(), value.end());
    }

    void raw(const std::span<const std::uint8_t> value) { bytes_.insert(bytes_.end(), value.begin(), value.end()); }

    [[nodiscard]] bool valid() const noexcept { return valid_ && bytes_.size() <= network_protocol::maximum_payload_size; }

    [[nodiscard]] std::vector<std::uint8_t> take() && { return std::move(bytes_); }

private:
    bool valid_{true};
    std::vector<std::uint8_t> bytes_;
};

class BinaryPayloadReader {
public:
    explicit BinaryPayloadReader(const std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

    template <std::unsigned_integral T> bool number(T& value) {
        if (remaining() < sizeof(T)) return false;
        value = readLittle<T>(bytes_, position_);
        position_ += sizeof(T);
        return true;
    }

    bool string(std::string& value) {
        std::uint16_t length = 0U;
        if (!number(length) || remaining() < length) return false;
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

bool writeProtocolFrame(
    std::ostream& out, const network_protocol::MessageKind kind, const std::uint32_t request_id, BinaryPayloadWriter payload ) {
    if (!payload.valid()) return false;
    const network_protocol::Frame frame{kind, request_id, std::move(payload).take()};
    return network_protocol::writeFrame(out, frame).hasValue();
}

bool writeProtocolReply(
    std::ostream& out, const std::uint32_t request_id, const ProtocolReplyStatus status, const std::uint64_t time_ns, const std::string_view message ) {
    BinaryPayloadWriter payload;
    payload.number(static_cast<std::uint16_t>(status));
    payload.number<std::uint64_t>(time_ns);
    payload.string(message);
    return writeProtocolFrame(out, network_protocol::MessageKind::reply, request_id,
                              std::move(payload));
}
} // namespace

bool writeProtocolHello(
    std::ostream& out, const std::string_view network_name, const sim::World& world ) {
    BinaryPayloadWriter hello;
    hello.string(network_name);
    hello.number(static_cast<std::uint32_t>(world.boardCount()));
    hello.number(static_cast<std::uint32_t>(world.canBusCount()));
    return writeProtocolFrame(out, network_protocol::MessageKind::hello, 0U, std::move(hello));
}

bool writeProtocolTrace(std::ostream& out, const sim::TraceRecord& record) {
    if (record.fields.size() > std::numeric_limits<std::uint16_t>::max()) return false;
    BinaryPayloadWriter payload;
    payload.number<std::uint64_t>(record.time_ns);
    payload.number<std::uint64_t>(record.sequence);
    payload.string(record.source);
    payload.string(record.type);
    payload.number(static_cast<std::uint16_t>(record.fields.size()));
    for (const auto& [key, value] : record.fields) { payload.string(key); payload.string(value); }
    return writeProtocolFrame(out, network_protocol::MessageKind::trace, 0U,
                              std::move(payload));
}

bool writeProtocolEnd(
    std::ostream& out, const std::uint64_t time_ns, const ProtocolEndReason reason, const ExitCode exit_code, const std::string_view message ) {
    BinaryPayloadWriter payload;
    payload.number<std::uint64_t>(time_ns);
    payload.number(static_cast<std::uint8_t>(reason));
    payload.number(static_cast<std::uint8_t>(exit_code));
    payload.string(message);
    return writeProtocolFrame(out, network_protocol::MessageKind::end, 0U,
                              std::move(payload));
}

ProtocolRequestOutcome handleProtocolRequest(const network_protocol::Frame& request, sim::World& world,
                                             std::ostream& out, std::ostream& err, const bool& trace_output_failed) {
    using Kind = network_protocol::MessageKind;
    using Status = ProtocolReplyStatus;
    using Outcome = ProtocolRequestOutcome;
    const auto reply = [&](Status status = Status::ok, std::string_view message = {}) {
        if (status != Status::ok) err << "fil: serve request " << request.request_id << ": " << message << '\n';
        if (trace_output_failed ||
            !writeProtocolReply(out, request.request_id, status, world.eventLoop().now(), message))
            return Outcome::output_failed;
        return status == Status::ok && request.kind == Kind::stop ? Outcome::stop_session : Outcome::continue_session;
    };
    const auto send = [&](Kind kind, BinaryPayloadWriter payload) {
        return !trace_output_failed && writeProtocolFrame(out, kind, request.request_id, std::move(payload))
                   ? Outcome::continue_session : Outcome::output_failed;
    };

    if (request.request_id == 0U)
        return reply(Status::invalid_request, "request ID zero is reserved for server messages");
    BinaryPayloadReader payload(request.payload);
    switch (request.kind) {
    case Kind::can_inject: {
        std::string bus_name;
        devices::CanFrame frame;
        std::uint8_t flags, length;
        std::span<const std::uint8_t> data;
        if (!payload.string(bus_name) || !payload.number(frame.id) || !payload.number(flags) ||
            !payload.number(length) || !payload.raw(length, data) || !payload.finished() || (flags & 0xf8U) != 0U)
            return reply(Status::invalid_request, "malformed CAN_INJECT payload");
        const auto dlc = devices::lengthToDlc(length);
        if (!dlc || devices::dlcToLength(*dlc) != length)
            return reply(Status::invalid_request, "CAN data length must be 0..8, 12, 16, 20, 24, 32, 48, or 64");
        frame.extended = (flags & 0x01U) != 0U;
        frame.fd = (flags & 0x02U) != 0U;
        frame.brs = (flags & 0x04U) != 0U;
        frame.dlc = *dlc;
        std::copy(data.begin(), data.end(), frame.data.begin());
        if (const auto valid = devices::validate(frame); !valid)
            return reply(Status::invalid_request, valid.error().message);
        auto* bus = world.canBus(bus_name);
        if (!bus) return reply(Status::unknown_target, "CAN_INJECT names an undeclared bus");
        const auto injected = bus->inject(frame, world.eventLoop().now());
        if (injected) return reply();
        const auto& message = injected.error().message;
        return reply(message == "CAN transmit queue full" ? Status::queue_full : Status::invalid_request, message);
    }
    case Kind::adc_set:
    case Kind::gpio_set:
    case Kind::gpio_read: {
        const bool adc = request.kind == Kind::adc_set;
        const bool read = request.kind == Kind::gpio_read;
        const std::string command = adc ? "ADC_SET" : read ? "GPIO_READ" : "GPIO_SET";
        std::string board_name, device_name;
        std::uint8_t index = 0, action = 0;
        std::uint16_t value = 0;
        bool valid = payload.string(board_name) && payload.string(device_name);
        if (valid && adc) valid = payload.number(index) && payload.number(value) && index <= 19U && value <= 4095U;
        if (valid && request.kind == Kind::gpio_set)
            valid = payload.number(index) && payload.number(action) && index <= 15U && action <= 2U;
        if (!valid || !payload.finished()) {
            const auto suffix = read ? " payload" : " payload or value out of range";
            return reply(Status::invalid_request, "malformed " + command + suffix);
        }
        auto* board = world.board(board_name);
        if (!board) return reply(Status::unknown_target, command + " names an unknown board");
        if (adc) {
            auto* instance = board->peripherals().adc(device_name);
            if (!instance) return reply(Status::unknown_target, "ADC_SET names an unknown ADC instance");
            instance->setChannelValue(index, value);
            return reply();
        }
        auto* port = board->peripherals().gpio(device_name);
        if (!port) return reply(Status::unknown_target, command + " names an unknown GPIO port");
        if (!read) {
            if (action == 2U) port->releaseInput(index);
            else port->setInput(index, action == 1U);
            return reply();
        }
        const auto state = port->pinState();
        BinaryPayloadWriter snapshot;
        snapshot.number<std::uint64_t>(world.eventLoop().now());
        snapshot.number<std::uint32_t>(state.modes);
        snapshot.number<std::uint16_t>(state.input_levels);
        snapshot.number<std::uint16_t>(state.output_latch);
        snapshot.number<std::uint16_t>(state.external_mask);
        return send(Kind::gpio_state, std::move(snapshot));
    }
    case Kind::stop:
        if (!payload.finished()) return reply(Status::invalid_request, "STOP payload must be empty");
        return reply();
    case Kind::describe: {
        if (!payload.finished()) return reply(Status::invalid_request, "DESCRIBE payload must be empty");
        BinaryPayloadWriter targets;
        targets.number(static_cast<std::uint32_t>(world.boardCount()));
        for (const auto name : world.boardNames()) targets.string(name);
        targets.number(static_cast<std::uint32_t>(world.canBusCount()));
        for (const auto& bus : world.config().buses) targets.string(bus.name);
        if (!targets.valid()) return reply(Status::invalid_request, "target list cannot fit in one frame");
        return send(Kind::targets, std::move(targets));
    }
    default: return reply(Status::unsupported_message, "unsupported client message kind");
    }
}
} // namespace fil::cli::detail
