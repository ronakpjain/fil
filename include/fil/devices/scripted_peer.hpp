#pragma once

/** @file scripted_peer.hpp
 *  @brief Deterministic scripted UART, SPI, I2C, and CAN peers for tests.
 *
 * Peers model the remote side of a link: they queue bytes or frames toward the
 * device, consume device output, and answer deterministic request scripts.
 * Every malformed or unsupported operation returns a structured Result so a
 * test fails loudly instead of silently dropping data.
 */

#include "fil/common/result.hpp"
#include "fil/devices/can_bus.hpp"
#include "fil/sim/event_loop.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fil::devices {

namespace detail {

[[nodiscard]] inline bool byteRangesEqual(
    const std::span<const std::uint8_t> left,
    const std::span<const std::uint8_t> right
) noexcept {
    return left.size() == right.size()
        && std::equal(left.begin(), left.end(), right.begin());
}

[[nodiscard]] inline bool framesEqual(const CanFrame& left, const CanFrame& right) noexcept {
    if (left.id != right.id || left.extended != right.extended || left.fd != right.fd
        || left.brs != right.brs || left.dlc != right.dlc) return false;
    const auto length = dlcToLength(left.dlc);
    return std::equal(left.data.begin(), left.data.begin() + length, right.data.begin());
}

[[nodiscard]] inline std::vector<std::uint8_t> copyBytes(
    const std::span<const std::uint8_t> bytes
) {
    return {bytes.begin(), bytes.end()};
}

} // namespace detail

/** @brief Deterministic UART peer with queued input and delayed responses. */
class ScriptedUartPeer {
public:
    explicit ScriptedUartPeer(std::string name, std::size_t capacity = 65'536U)
        : name_(std::move(name)), capacity_(capacity) {}

    /** @brief Gets the peer name used in diagnostics. */
    [[nodiscard]] const std::string& name() const noexcept { return name_; }

    /** @brief Queues bytes for the emulated UART to receive. */
    [[nodiscard]] Result<void> queueReceive(const std::span<const std::uint8_t> bytes) {
        if (bytes.size() > capacity_ - receive_.size()) {
            return Error{ErrorCategory::runtime,
                "scripted UART peer '" + name_ + "' receive queue overflow", std::nullopt};
        }
        receive_.insert(receive_.end(), bytes.begin(), bytes.end());
        return {};
    }

    /** @brief Returns and clears every byte queued toward the device. */
    [[nodiscard]] std::vector<std::uint8_t> takeReceive() {
        std::vector<std::uint8_t> taken;
        taken.swap(receive_);
        return taken;
    }

    /** @brief Installs an exact device-output request and its response script. */
    [[nodiscard]] Result<void> addResponse(
        const std::span<const std::uint8_t> request,
        const std::span<const std::uint8_t> response,
        const sim::SimTimeNs delay_ns = 0U,
        const std::uint32_t repeat = 1U
    ) {
        if (request.empty()) {
            return Error{ErrorCategory::invalid_argument,
                "scripted UART request must not be empty", std::nullopt};
        }
        responses_.push_back(Response{detail::copyBytes(request), detail::copyBytes(response),
            delay_ns, repeat, 0U});
        return {};
    }

    /** @brief Consumes device output and schedules the first matching response. */
    [[nodiscard]] Result<void> receive(
        const std::span<const std::uint8_t> device_output,
        const sim::SimTimeNs now_ns
    ) {
        transmitted_.insert(transmitted_.end(), device_output.begin(), device_output.end());
        for (Response& response : responses_) {
            if (!available(response) || !detail::byteRangesEqual(response.request, device_output)) {
                continue;
            }
            ++response.uses;
            pending_.push_back(Pending{now_ns + response.delay_ns, response.response});
            return {};
        }
        return {};
    }

    /** @brief Releases every response whose delay has elapsed. */
    [[nodiscard]] Result<void> advance(const sim::SimTimeNs now_ns) {
        for (auto iterator = pending_.begin(); iterator != pending_.end();) {
            if (iterator->due_ns > now_ns) {
                ++iterator;
                continue;
            }
            auto queued = queueReceive(iterator->bytes);
            if (!queued) return queued.error();
            iterator = pending_.erase(iterator);
        }
        return {};
    }

    /** @brief Whether a delayed response has not been released yet. */
    [[nodiscard]] bool responsePending() const noexcept { return !pending_.empty(); }

    /** @brief Bytes currently queued toward the device. */
    [[nodiscard]] std::size_t receiveAvailable() const noexcept { return receive_.size(); }

    /** @brief Complete device output observed by this peer. */
    [[nodiscard]] const std::vector<std::uint8_t>& transmitted() const noexcept {
        return transmitted_;
    }

private:
    struct Response {
        std::vector<std::uint8_t> request;
        std::vector<std::uint8_t> response;
        sim::SimTimeNs delay_ns{0};
        std::uint32_t repeat{1U};
        std::uint32_t uses{0};
    };
    struct Pending {
        sim::SimTimeNs due_ns{0};
        std::vector<std::uint8_t> bytes;
    };

    [[nodiscard]] static bool available(const Response& response) noexcept {
        return response.repeat == 0U || response.uses < response.repeat;
    }

    std::string name_;
    std::size_t capacity_;
    std::vector<std::uint8_t> receive_;
    std::vector<std::uint8_t> transmitted_;
    std::vector<Response> responses_;
    std::deque<Pending> pending_;
};

/** @brief Deterministic SPI slave with queued MISO bytes and request scripts. */
class ScriptedSpiPeer {
public:
    explicit ScriptedSpiPeer(std::string name, std::size_t maximum_transfer = 4'096U)
        : name_(std::move(name)), maximum_transfer_(maximum_transfer) {}

    [[nodiscard]] const std::string& name() const noexcept { return name_; }

    /** @brief Queues MISO bytes returned by later transfers. */
    [[nodiscard]] Result<void> queueMiso(const std::span<const std::uint8_t> bytes) {
        miso_.insert(miso_.end(), bytes.begin(), bytes.end());
        return {};
    }

    /** @brief Installs an exact full-duplex script for one MOSI frame. */
    [[nodiscard]] Result<void> addResponse(
        const std::span<const std::uint8_t> mosi,
        const std::span<const std::uint8_t> miso,
        const std::uint32_t repeat = 1U
    ) {
        if (mosi.size() != miso.size()) {
            return Error{ErrorCategory::invalid_argument,
                "scripted SPI response length must equal request length", std::nullopt};
        }
        if (mosi.size() > maximum_transfer_) {
            return Error{ErrorCategory::invalid_argument,
                "scripted SPI transfer exceeds maximum length", std::nullopt};
        }
        responses_.push_back(Response{detail::copyBytes(mosi), detail::copyBytes(miso),
            repeat, 0U});
        return {};
    }

    /** @brief Transfers one MOSI frame and returns the deterministic MISO frame. */
    [[nodiscard]] Result<std::vector<std::uint8_t>> transfer(
        const std::span<const std::uint8_t> mosi
    ) {
        if (mosi.size() > maximum_transfer_) {
            return Error{ErrorCategory::invalid_argument,
                "scripted SPI transfer exceeds maximum length", std::nullopt};
        }
        transmitted_.assign(mosi.begin(), mosi.end());
        for (Response& response : responses_) {
            if (!available(response) || !detail::byteRangesEqual(response.mosi, mosi)) continue;
            ++response.uses;
            return response.miso;
        }
        if (miso_.size() < mosi.size()) {
            return Error{ErrorCategory::runtime,
                "scripted SPI peer '" + name_ + "' has insufficient queued MISO bytes",
                std::nullopt};
        }
        std::vector<std::uint8_t> received(miso_.begin(),
            miso_.begin() + static_cast<std::ptrdiff_t>(mosi.size()));
        miso_.erase(miso_.begin(),
            miso_.begin() + static_cast<std::ptrdiff_t>(mosi.size()));
        return received;
    }

    /** @brief Last MOSI frame presented to the peer. */
    [[nodiscard]] const std::vector<std::uint8_t>& transmitted() const noexcept {
        return transmitted_;
    }

private:
    struct Response {
        std::vector<std::uint8_t> mosi;
        std::vector<std::uint8_t> miso;
        std::uint32_t repeat{1U};
        std::uint32_t uses{0};
    };

    [[nodiscard]] static bool available(const Response& response) noexcept {
        return response.repeat == 0U || response.uses < response.repeat;
    }

    std::string name_;
    std::size_t maximum_transfer_;
    std::vector<std::uint8_t> miso_;
    std::vector<std::uint8_t> transmitted_;
    std::vector<Response> responses_;
};

/** @brief Deterministic I2C slave with a register file and transaction scripts. */
class ScriptedI2cPeer {
public:
    explicit ScriptedI2cPeer(
        const std::uint8_t address,
        std::string name = {},
        const std::size_t maximum_transfer = 4'096U
    ) : address_(address), name_(std::move(name)), maximum_transfer_(maximum_transfer) {}

    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    [[nodiscard]] std::uint8_t address() const noexcept { return address_; }

    /** @brief Starts a transfer and rejects an address that this slave does not own. */
    [[nodiscard]] Result<void> select(const std::uint8_t address) const {
        if (address != address_) {
            return Error{ErrorCategory::runtime,
                "scripted I2C peer '" + name_ + "' NACKs address 0x"
                    + hexAddress(address), std::nullopt};
        }
        return {};
    }

    /** @brief Installs an exact master-write then master-read response script. */
    [[nodiscard]] Result<void> addResponse(
        const std::span<const std::uint8_t> write,
        const std::span<const std::uint8_t> read,
        const std::uint32_t repeat = 1U
    ) {
        if (write.empty()) {
            return Error{ErrorCategory::invalid_argument,
                "scripted I2C write script must not be empty", std::nullopt};
        }
        if (write.size() > maximum_transfer_ || read.size() > maximum_transfer_) {
            return Error{ErrorCategory::invalid_argument,
                "scripted I2C transfer exceeds maximum length", std::nullopt};
        }
        responses_.push_back(Response{detail::copyBytes(write), detail::copyBytes(read),
            repeat, 0U});
        return {};
    }

    /**
     * @brief Applies one master write.
     *
     * The first byte selects the register pointer; later bytes store data. An
     * exact script match replaces that behavior and arms the next read.
     */
    [[nodiscard]] Result<void> write(const std::span<const std::uint8_t> bytes) {
        if (bytes.size() > maximum_transfer_) {
            return Error{ErrorCategory::invalid_argument,
                "scripted I2C write exceeds maximum length", std::nullopt};
        }
        if (bytes.empty()) return {};
        for (Response& response : responses_) {
            if (!available(response) || !detail::byteRangesEqual(response.write, bytes)) continue;
            ++response.uses;
            pending_read_ = response.read;
            return {};
        }
        pointer_ = bytes[0];
        for (std::size_t index = 1U; index < bytes.size(); ++index) {
            registers_[pointer_] = bytes[index];
            pointer_ = static_cast<std::uint8_t>(pointer_ + 1U);
        }
        return {};
    }

    /** @brief Returns register-file or scripted read bytes and advances the pointer. */
    [[nodiscard]] Result<std::vector<std::uint8_t>> read(const std::size_t count) {
        if (count > maximum_transfer_) {
            return Error{ErrorCategory::invalid_argument,
                "scripted I2C read exceeds maximum length", std::nullopt};
        }
        if (!pending_read_.empty()) {
            if (pending_read_.size() < count) {
                return Error{ErrorCategory::runtime,
                    "scripted I2C peer '" + name_ + "' has insufficient scripted read bytes",
                    std::nullopt};
            }
            std::vector<std::uint8_t> result(pending_read_.begin(),
                pending_read_.begin() + static_cast<std::ptrdiff_t>(count));
            pending_read_.erase(pending_read_.begin(),
                pending_read_.begin() + static_cast<std::ptrdiff_t>(count));
            return result;
        }
        std::vector<std::uint8_t> result;
        result.reserve(count);
        for (std::size_t index = 0U; index < count; ++index) {
            result.push_back(registers_[pointer_]);
            pointer_ = static_cast<std::uint8_t>(pointer_ + 1U);
        }
        return result;
    }

    /** @brief Sets one register byte directly. */
    void setRegister(const std::uint8_t address, const std::uint8_t value) noexcept {
        registers_[address] = value;
    }

    /** @brief Reads one register byte directly. */
    [[nodiscard]] std::uint8_t registerValue(const std::uint8_t address) const noexcept {
        const auto found = registers_.find(address);
        return found == registers_.end() ? 0U : found->second;
    }

    /** @brief Current register pointer. */
    [[nodiscard]] std::uint8_t pointer() const noexcept { return pointer_; }

private:
    struct Response {
        std::vector<std::uint8_t> write;
        std::vector<std::uint8_t> read;
        std::uint32_t repeat{1U};
        std::uint32_t uses{0};
    };

    [[nodiscard]] static bool available(const Response& response) noexcept {
        return response.repeat == 0U || response.uses < response.repeat;
    }

    [[nodiscard]] static std::string hexAddress(const std::uint8_t address) {
        static constexpr char hexadecimal[] = "0123456789abcdef";
        std::string text{"00"};
        text[0] = hexadecimal[(address >> 4U) & 0x0fU];
        text[1] = hexadecimal[address & 0x0fU];
        return text;
    }

    std::uint8_t address_{0};
    std::string name_;
    std::size_t maximum_transfer_;
    std::uint8_t pointer_{0};
    std::map<std::uint8_t, std::uint8_t> registers_;
    std::vector<Response> responses_;
    std::vector<std::uint8_t> pending_read_;
};

/** @brief Deterministic CAN peer attached as a virtual-bus node. */
class ScriptedCanPeer {
public:
    /** @brief Attaches a new peer node to a declared virtual CAN bus. */
    [[nodiscard]] static Result<std::unique_ptr<ScriptedCanPeer>> attach(
        VirtualCanBus& bus,
        std::string node,
        const bool loopback = false
    ) {
        auto peer = std::unique_ptr<ScriptedCanPeer>(new ScriptedCanPeer(bus, std::move(node)));
        auto attached = bus.attach(peer->node_, loopback,
            [raw = peer.get()](const CanFrame& frame, const std::uint64_t time_ns) {
                raw->received(frame, time_ns);
            });
        if (!attached) return attached.error();
        peer->node_id_ = attached.value();
        return peer;
    }

    ~ScriptedCanPeer() {
        if (bus_ != nullptr && node_id_ != 0U) bus_->detach(node_id_);
    }
    ScriptedCanPeer(const ScriptedCanPeer&) = delete;
    ScriptedCanPeer& operator=(const ScriptedCanPeer&) = delete;
    ScriptedCanPeer(ScriptedCanPeer&&) = delete;
    ScriptedCanPeer& operator=(ScriptedCanPeer&&) = delete;

    [[nodiscard]] const std::string& node() const noexcept { return node_; }
    [[nodiscard]] VirtualCanBus::NodeId nodeId() const noexcept { return node_id_; }

    /** @brief Frames received from the bus. */
    [[nodiscard]] const std::vector<CanFrame>& received() const noexcept { return received_; }

    /** @brief Frames successfully sent by this peer. */
    [[nodiscard]] const std::vector<CanFrame>& sent() const noexcept { return sent_; }

    /** @brief Frames waiting for the next flush(). */
    [[nodiscard]] std::size_t pendingFrames() const noexcept { return queued_.size(); }

    /** @brief Validates and queues one frame toward the bus. */
    [[nodiscard]] Result<void> queueFrame(const CanFrame& frame) {
        auto valid = validate(frame);
        if (!valid) return valid.error();
        queued_.push_back(frame);
        return {};
    }

    /** @brief Installs exact request-frame response scripts. */
    [[nodiscard]] Result<void> addResponse(
        const CanFrame& request,
        const std::span<const CanFrame> responses,
        const std::uint32_t repeat = 1U
    ) {
        auto valid_request = validate(request);
        if (!valid_request) return valid_request.error();
        for (const CanFrame& response : responses) {
            auto valid_response = validate(response);
            if (!valid_response) return valid_response.error();
        }
        responses_.push_back(Response{request,
            std::vector<CanFrame>(responses.begin(), responses.end()), repeat, 0U});
        return {};
    }

    /** @brief Sends every queued frame at the supplied deterministic time. */
    [[nodiscard]] Result<void> flush(const sim::SimTimeNs now_ns) {
        std::vector<CanFrame> sending;
        sending.swap(queued_);
        for (std::size_t index = 0U; index < sending.size(); ++index) {
            auto transmitted = bus_->send(node_id_, sending[index], now_ns);
            if (!transmitted) {
                // Preserve unsent work so a later flush can retry deterministically.
                queued_.insert(queued_.begin(),
                    sending.begin() + static_cast<std::ptrdiff_t>(index), sending.end());
                return transmitted.error();
            }
            sent_.push_back(sending[index]);
        }
        return {};
    }

private:
    ScriptedCanPeer(VirtualCanBus& bus, std::string node)
        : bus_(&bus), node_(std::move(node)) {}

    void received(const CanFrame& frame, const std::uint64_t time_ns) {
        static_cast<void>(time_ns);
        received_.push_back(frame);
        for (Response& response : responses_) {
            if (!available(response) || !detail::framesEqual(response.request, frame)) continue;
            ++response.uses;
            for (const CanFrame& reply : response.responses) queued_.push_back(reply);
            return;
        }
    }

    struct Response {
        CanFrame request;
        std::vector<CanFrame> responses;
        std::uint32_t repeat{1U};
        std::uint32_t uses{0};
    };

    [[nodiscard]] static bool available(const Response& response) noexcept {
        return response.repeat == 0U || response.uses < response.repeat;
    }

    VirtualCanBus* bus_{nullptr};
    std::string node_;
    VirtualCanBus::NodeId node_id_{0};
    std::vector<CanFrame> received_;
    std::vector<CanFrame> sent_;
    std::vector<CanFrame> queued_;
    std::vector<Response> responses_;
};

} // namespace fil::devices
