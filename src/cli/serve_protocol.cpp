#include "serve_protocol.hpp"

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

} // namespace

bool writeProtocolHello(
    std::ostream& out, const std::string_view network_name, const sim::World& world
) {
    BinaryPayloadWriter hello;
    hello.string(network_name);
    hello.u32(static_cast<std::uint32_t>(world.boardCount()));
    hello.u32(static_cast<std::uint32_t>(world.canBusCount()));
    return writeProtocolFrame(out, network_protocol::MessageKind::hello, 0U, std::move(hello));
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
    const std::string_view message
) {
    BinaryPayloadWriter payload;
    payload.u64(time_ns);
    payload.u8(static_cast<std::uint8_t>(reason));
    payload.u8(static_cast<std::uint8_t>(exit_code));
    payload.string(message);
    return writeProtocolFrame(out, network_protocol::MessageKind::end, 0U,
                              std::move(payload));
}

ProtocolRequestOutcome handleProtocolRequest(
    const network_protocol::Frame& request, sim::World& world,
    std::ostream& out, std::ostream& err, const bool& trace_output_failed
) {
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
                } else if (devices::VirtualCanBus* bus = world.canBus(bus_name);
                           bus == nullptr) {
                    status = ProtocolReplyStatus::unknown_target;
                    message = "CAN_INJECT names an undeclared bus";
                } else {
                    const auto injected = bus->inject(frame, world.eventLoop().now());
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
        } else if (sim::Board* board = world.board(board_name); board == nullptr) {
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
        } else if (sim::Board* board = world.board(board_name); board == nullptr) {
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
    } else if (request.kind == network_protocol::MessageKind::gpio_read) {
        std::string board_name;
        std::string port_name;
        if (!payload.string(board_name) || !payload.string(port_name) || !payload.finished()) {
            status = ProtocolReplyStatus::invalid_request;
            message = "malformed GPIO_READ payload";
        } else if (sim::Board* board = world.board(board_name); board == nullptr) {
            status = ProtocolReplyStatus::unknown_target;
            message = "GPIO_READ names an unknown board";
        } else if (const auto* port = board->peripherals().gpio(port_name); port == nullptr) {
            status = ProtocolReplyStatus::unknown_target;
            message = "GPIO_READ names an unknown GPIO port";
        } else {
            const auto state = port->pinState();
            BinaryPayloadWriter reply;
            reply.u64(world.eventLoop().now());
            reply.u32(state.modes);
            reply.u16(state.input_levels);
            reply.u16(state.output_latch);
            reply.u16(state.external_mask);
            return !trace_output_failed && writeProtocolFrame(
                out, network_protocol::MessageKind::gpio_state, request.request_id, std::move(reply))
                ? ProtocolRequestOutcome::continue_session
                : ProtocolRequestOutcome::output_failed;
        }
    } else if (request.kind == network_protocol::MessageKind::stop) {
        if (!payload.finished()) {
            status = ProtocolReplyStatus::invalid_request;
            message = "STOP payload must be empty";
        } else {
            stop_after_reply = true;
        }
    } else if (request.kind == network_protocol::MessageKind::describe) {
        if (!payload.finished()) {
            status = ProtocolReplyStatus::invalid_request;
            message = "DESCRIBE payload must be empty";
        } else {
            BinaryPayloadWriter targets;
            targets.u32(static_cast<std::uint32_t>(world.boardCount()));
            for (const auto name : world.boardNames()) targets.string(name);
            targets.u32(static_cast<std::uint32_t>(world.canBusCount()));
            for (const auto& bus : world.config().buses) targets.string(bus.name);
            if (targets.valid()) {
                return !trace_output_failed && writeProtocolFrame(
                    out, network_protocol::MessageKind::targets, request.request_id,
                    std::move(targets))
                    ? ProtocolRequestOutcome::continue_session
                    : ProtocolRequestOutcome::output_failed;
            }
            status = ProtocolReplyStatus::invalid_request;
            message = "target list cannot fit in one frame";
        }
    } else {
        status = ProtocolReplyStatus::unsupported_message;
        message = "unsupported client message kind";
    }

    if (status != ProtocolReplyStatus::ok) {
        err << "fil: serve request " << request.request_id << ": " << message << '\n';
    }
    if (trace_output_failed || !writeProtocolReply(
            out, request.request_id, status, world.eventLoop().now(), message)) {
        return ProtocolRequestOutcome::output_failed;
    }
    return stop_after_reply ? ProtocolRequestOutcome::stop_session
                            : ProtocolRequestOutcome::continue_session;
}

} // namespace fil::cli::detail
