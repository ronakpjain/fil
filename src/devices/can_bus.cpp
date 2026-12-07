#include "fil/devices/can_bus.hpp"
#include "fil/sim/event_loop.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace fil::devices {

namespace { thread_local DeferredCanScope::State* active_can_scope = nullptr; }
DeferredCanScope::DeferredCanScope(DeferredCanOutbox& outbox, const std::uint32_t board,
                                   sim::EventLoop& clock, const std::uint32_t owner)
    : previous_(active_can_scope), state_{&outbox, board, &clock, owner, 0U} {
    active_can_scope = &state_;
}
DeferredCanScope::~DeferredCanScope() { active_can_scope = previous_; }
bool DeferredCanScope::active() noexcept { return active_can_scope != nullptr; }
std::uint64_t DeferredCanScope::timestamp() noexcept {
    return active_can_scope ? active_can_scope->clock->now(active_can_scope->owner) : 0U;
}
std::uint32_t DeferredCanScope::boardIndex() noexcept { return active_can_scope ? active_can_scope->board : 0; }
std::uint64_t DeferredCanScope::nextSequence() noexcept {
    return active_can_scope ? active_can_scope->sequence++ : 0;
}

std::uint8_t dlcToLength(const std::uint8_t dlc) noexcept {
    constexpr std::array<std::uint8_t, 16> lengths{
        0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64,
    };
    return lengths[dlc & 0x0fU];
}

std::optional<std::uint8_t> lengthToDlc(const std::size_t length) noexcept {
    for (std::uint8_t dlc = 0; dlc < 16U; ++dlc) {
        if (length <= dlcToLength(dlc)) return dlc;
    }
    return std::nullopt;
}

std::uint8_t payloadLength(const CanFrame& frame) noexcept {
    const std::uint8_t decoded = dlcToLength(frame.dlc);
    // ISO 11898-1: classic DLC 9..15 all denote eight data bytes.
    return frame.fd ? decoded : std::min<std::uint8_t>(decoded, 8U);
}

Result<void> validate(const CanFrame& frame) {
    if (frame.dlc > 15U) {
        return Error{ErrorCategory::invalid_argument, "CAN DLC exceeds 15", std::nullopt};
    }
    if (frame.extended ? frame.id > 0x1fffffffU : frame.id > 0x7ffU) {
        return Error{ErrorCategory::invalid_argument, "CAN identifier exceeds selected format", std::nullopt};
    }
    if (frame.remote && frame.fd) {
        return Error{ErrorCategory::invalid_argument,
                     "CAN-FD does not support remote request frames", std::nullopt};
    }
    if (frame.remote && frame.brs) {
        return Error{ErrorCategory::invalid_argument,
                     "remote request cannot enable bit-rate switching", std::nullopt};
    }
    if (!frame.fd && frame.brs) {
        return Error{ErrorCategory::invalid_argument, "classic CAN frame cannot enable bit-rate switching", std::nullopt};
    }
    return {};
}

namespace {

constexpr std::uint16_t classic_crc_polynomial = 0x4599U;
constexpr std::uint16_t classic_crc_mask = 0x7fffU;

void appendBits(std::vector<bool>& bits, const std::uint32_t value, const unsigned width) {
    for (unsigned shift = width; shift > 0; --shift) {
        bits.push_back(((value >> (shift - 1U)) & 1U) != 0U);
    }
}

} // namespace

Result<std::uint32_t> classicCanStuffedFrameBits(const CanFrame& frame) {
    auto valid = validate(frame);
    if (!valid) return valid.error();
    if (frame.fd) {
        return Error{ErrorCategory::invalid_argument,
                     "classic CAN duration is undefined for CAN-FD frames", std::nullopt};
    }

    std::vector<bool> bits;
    bits.reserve(frame.extended ? 100U : 80U);
    bits.push_back(false); // SOF
    if (frame.extended) {
        appendBits(bits, (frame.id >> 18U) & 0x7ffU, 11U);
        bits.push_back(true); // SRR
        bits.push_back(true); // IDE
        appendBits(bits, frame.id & 0x3ffffU, 18U);
        bits.push_back(frame.remote); // RTR
        bits.push_back(false); // r1
        bits.push_back(false); // r0
    } else {
        appendBits(bits, frame.id, 11U);
        bits.push_back(frame.remote); // RTR
        bits.push_back(false); // IDE
        bits.push_back(false); // r0
    }
    appendBits(bits, frame.dlc, 4U);
    if (!frame.remote) {
        const std::uint8_t length = payloadLength(frame);
        for (std::uint32_t byte = 0; byte < length; ++byte) {
            appendBits(bits, frame.data[byte], 8U);
        }
    }

    std::uint16_t crc = 0;
    for (const bool bit : bits) {
        const bool feedback = bit != ((crc >> 14U) & 1U);
        crc = static_cast<std::uint16_t>((crc << 1U) & classic_crc_mask);
        if (feedback) crc ^= classic_crc_polynomial;
    }
    appendBits(bits, crc, 15U);

    std::uint32_t stuffed = static_cast<std::uint32_t>(bits.size());
    bool previous = bits.front();
    unsigned run = 1U;
    for (std::size_t index = 1; index < bits.size(); ++index) {
        if (bits[index] == previous) {
            ++run;
        } else {
            previous = bits[index];
            run = 1U;
        }
        if (run == 5U) {
            ++stuffed;
            previous = !previous;
            run = 1U;
        }
    }
    // CRC delimiter, ACK slot, ACK delimiter and EOF are not bit-stuffed.
    return stuffed + 10U;
}

Result<std::uint64_t> classicCanDurationNs(const CanFrame& frame,
                                            const std::uint32_t bitrate) {
    if (bitrate == 0U) {
        return Error{ErrorCategory::invalid_argument, "CAN bitrate must be nonzero", std::nullopt};
    }
    auto bits = classicCanStuffedFrameBits(frame);
    if (!bits) return bits.error();
    const std::uint64_t occupancy_bits = static_cast<std::uint64_t>(bits.value()) + 3U;
    if (occupancy_bits > std::numeric_limits<std::uint64_t>::max() / 1'000'000'000ULL) {
        return Error{ErrorCategory::invalid_argument, "CAN frame duration overflows nanoseconds", std::nullopt};
    }
    const std::uint64_t numerator = occupancy_bits * 1'000'000'000ULL;
    return numerator / bitrate + (numerator % bitrate != 0U ? 1U : 0U);
}

namespace {

std::uint32_t stuffedSize(const std::vector<bool>& bits) {
    if (bits.empty()) return 0U;
    std::uint32_t stuffed = static_cast<std::uint32_t>(bits.size());
    bool previous = bits.front();
    unsigned run = 1U;
    for (std::size_t index = 1; index < bits.size(); ++index) {
        if (bits[index] == previous) {
            ++run;
        } else {
            previous = bits[index];
            run = 1U;
        }
        if (run == 5U) {
            ++stuffed;
            previous = !previous;
            run = 1U;
        }
    }
    return stuffed;
}

struct FdBitCounts {
    std::uint32_t total{0};
    std::uint32_t before_data{0};
};

Result<FdBitCounts> fdBitCounts(const CanFrame& frame) {
    auto valid = validate(frame);
    if (!valid) return valid.error();
    if (!frame.fd) {
        return Error{ErrorCategory::invalid_argument,
                     "CAN-FD duration requires a CAN-FD frame", std::nullopt};
    }

    std::vector<bool> bits;
    bits.reserve(frame.extended ? 160U : 140U);
    bits.push_back(false); // SOF
    if (frame.extended) {
        appendBits(bits, (frame.id >> 18U) & 0x7ffU, 11U);
        bits.push_back(true); // SRR
        bits.push_back(true); // IDE
        appendBits(bits, frame.id & 0x3ffffU, 18U);
        bits.push_back(false); // RTR: FD data frame
    } else {
        appendBits(bits, frame.id, 11U);
        bits.push_back(false); // RTR: FD data frame
        bits.push_back(false); // IDE
    }
    bits.push_back(true); // FDF
    bits.push_back(false); // res
    bits.push_back(frame.brs); // BRS
    bits.push_back(frame.esi); // ESI
    appendBits(bits, frame.dlc, 4U);
    const std::uint32_t before_data = stuffedSize(bits);

    const std::uint8_t length = dlcToLength(frame.dlc);
    for (std::uint32_t byte = 0; byte < length; ++byte) {
        appendBits(bits, frame.data[byte], 8U);
    }
    appendBits(bits, 0x0U, 17U); // CRC-17 placeholder: stuffing is data-dependent only by position.
    return FdBitCounts{stuffedSize(bits), before_data};
}

} // namespace

Result<std::uint32_t> canStuffedFrameBits(const CanFrame& frame) {
    if (!frame.fd) return classicCanStuffedFrameBits(frame);
    auto counts = fdBitCounts(frame);
    if (!counts) return counts.error();
    return counts.value().total;
}

Result<std::uint64_t> canDurationNs(const CanFrame& frame, const std::uint32_t bitrate,
                                    const std::uint32_t data_bitrate) {
    if (bitrate == 0U) {
        return Error{ErrorCategory::invalid_argument, "CAN bitrate must be nonzero", std::nullopt};
    }
    if (!frame.fd) return classicCanDurationNs(frame, bitrate);
    auto counts = fdBitCounts(frame);
    if (!counts) return counts.error();
    const std::uint32_t data_rate =
        frame.brs && data_bitrate != 0U ? data_bitrate : bitrate;
    const std::uint64_t nominal_bits =
        static_cast<std::uint64_t>(counts.value().before_data) + 13U; // Tail + intermission.
    const std::uint64_t data_bits =
        static_cast<std::uint64_t>(counts.value().total - counts.value().before_data);
    constexpr std::uint64_t scale = 1'000'000'000ULL;
    if (nominal_bits > std::numeric_limits<std::uint64_t>::max() / scale
        || data_bits > std::numeric_limits<std::uint64_t>::max() / scale) {
        return Error{ErrorCategory::invalid_argument,
                     "CAN frame duration overflows nanoseconds", std::nullopt};
    }
    const std::uint64_t nominal_ns = (nominal_bits * scale + bitrate - 1U) / bitrate;
    const std::uint64_t data_ns = (data_bits * scale + data_rate - 1U) / data_rate;
    if (nominal_ns > std::numeric_limits<std::uint64_t>::max() - data_ns) {
        return Error{ErrorCategory::invalid_argument,
                     "CAN frame duration overflows nanoseconds", std::nullopt};
    }
    return nominal_ns + data_ns;
}

VirtualCanBus::VirtualCanBus(std::string name, const std::uint32_t bitrate,
                             const DeliveryMode mode, const std::size_t queue_capacity)
    : name_(std::move(name)), bitrate_(bitrate), mode_(mode), queue_capacity_(queue_capacity) {}

VirtualCanBus::~VirtualCanBus() {
    if (event_loop_ != nullptr && timed_event_id_ != 0U) {
        static_cast<void>(event_loop_->cancel(timed_event_id_));
    }
}

void VirtualCanBus::cancelSender(const NodeId sender) noexcept {
    if (DeferredCanScope::active()) {
        const auto time = DeferredCanScope::timestamp();
        auto* outbox = active_can_scope->outbox;
        outbox->push_back({time, DeferredCanScope::boardIndex(), DeferredCanScope::nextSequence(),
            DeferredCanCommand::Operation::cancel_sender, [this, sender]() -> Result<void> {
                cancelSender(sender); return {};
            }});
        return;
    }
    pending_.erase(std::remove_if(pending_.begin(), pending_.end(), [sender](const auto& tx) {
        return tx.sender && *tx.sender == sender;
    }), pending_.end());
    switch (timed_state_) {
    case TimedState::in_flight: {
        const bool owned_by_sender = in_flight_ && in_flight_->sender
            && *in_flight_->sender == sender;
        if (!owned_by_sender) break;
        if (event_loop_ != nullptr && timed_event_id_ != 0U)
            static_cast<void>(event_loop_->cancel(timed_event_id_));
        timed_event_id_ = 0U;
        in_flight_.reset();
        fractional_numerator_ = in_flight_fraction_before_start_;
        if (event_loop_ != nullptr) next_start_ns_ = event_loop_->now();
        timed_state_ = TimedState::idle;
        break;
    }
    case TimedState::arbitrating:
        // The deferred arbitration event may target a canceled head. Recompute
        // its deadline from the surviving sender heads.
        if (event_loop_ != nullptr) static_cast<void>(event_loop_->cancel(timed_event_id_));
        timed_event_id_ = 0U;
        timed_state_ = TimedState::idle;
        break;
    case TimedState::idle:
        break;
    }
    scheduleArbitration();
}

Result<VirtualCanBus::NodeId> VirtualCanBus::attach(
    std::string node,
    const bool loopback,
    ReceiveCallback callback
) {
    if (DeferredCanScope::active()) {
        return Error{ErrorCategory::runtime, "CAN attachment mutation is unsupported during deferred staging", std::nullopt};
    }
    if (node.empty()) {
        return Error{ErrorCategory::invalid_argument, "CAN node name is empty", std::nullopt};
    }
    if (!callback) {
        return Error{ErrorCategory::invalid_argument, "CAN node receive callback is empty", std::nullopt};
    }
    const auto duplicate = std::find_if(nodes_.begin(), nodes_.end(), [&](const Node& existing) {
        return existing.name == node;
    });
    if (duplicate != nodes_.end()) {
        return Error{ErrorCategory::invalid_argument, "duplicate CAN node name '" + node + "'", std::nullopt};
    }
    const NodeId id = next_node_id_++;
    nodes_.push_back(Node{id, std::move(node), loopback, std::move(callback), {}, {}});
    return id;
}

void VirtualCanBus::detach(const NodeId id) noexcept {
    // Attachment changes are coordinator-only; in particular, never mutate the
    // shared node table from a worker staging scope.
    if (DeferredCanScope::active()) return;
    cancelSender(id);
    nodes_.erase(std::remove_if(nodes_.begin(), nodes_.end(), [=](const Node& node) {
        return node.id == id;
    }), nodes_.end());
}

void VirtualCanBus::setNodeStateProvider(const NodeId id, NodeStateProvider provider) {
    if (DeferredCanScope::active()) return;
    if (Node* node = find(id); node != nullptr) node->state = std::move(provider);
}

void VirtualCanBus::setNodeErrorCallback(const NodeId id, ErrorCallback callback) {
    if (DeferredCanScope::active()) return;
    if (Node* node = find(id); node != nullptr) node->error = std::move(callback);
}

VirtualCanBus::Node* VirtualCanBus::find(const NodeId id) noexcept {
    const auto found = std::find_if(nodes_.begin(), nodes_.end(), [=](const Node& node) {
        return node.id == id;
    });
    return found == nodes_.end() ? nullptr : &*found;
}

bool VirtualCanBus::acknowledged(const Transmission& transmission) const {
    if (!transmission.sender) return true;
    const Node* sender = nullptr;
    for (const Node& node : nodes_) {
        if (node.id == *transmission.sender) {
            sender = &node;
            break;
        }
    }
    // Legacy endpoints have no modelled protocol layer: preserve optimistic ACK.
    if (sender == nullptr || !sender->state) return true;
    bool any_other = false;
    for (const Node& node : nodes_) {
        if (node.id == *transmission.sender) continue;
        any_other = true;
        // ISO 11898-1 error management: an error-passive node still
        // acknowledges correctly received frames. Only a bus-off node has
        // removed itself from bus activity.
        if (!node.state || node.state() == NodeState::active
            || node.state() == NodeState::error_passive) {
            return true;
        }
    }
    // An isolated controller has no peer to acknowledge it; retain the legacy
    // optimistic result instead of forcing every single-node bus into bus-off.
    return !any_other;
}

bool VirtualCanBus::nodeReceives(const Node& node) const {
    return !node.state || node.state() != NodeState::bus_off;
}

void VirtualCanBus::failSender(const NodeId sender, const std::uint64_t time_ns) {
    std::vector<CompletionCallback> failures;
    pending_.erase(
        std::remove_if(pending_.begin(), pending_.end(), [&](Transmission& transmission) {
            if (!transmission.sender || *transmission.sender != sender) return false;
            if (transmission.completion) failures.push_back(std::move(transmission.completion));
            return true;
        }),
        pending_.end()
    );
    for (CompletionCallback& completion : failures) completion(time_ns, false);
}

void VirtualCanBus::trace(
    const CanTraceRecord::Direction direction,
    const std::uint64_t time_ns,
    const std::string& node,
    const CanFrame& frame
) {
    if (trace_callback_) {
        // Keep the active sink alive if it replaces itself reentrantly.
        const auto callback = trace_callback_;
        callback(CanTraceRecord{direction, time_ns, next_sequence_++, node, frame});
    } else {
        ++next_sequence_;
    }
}

void VirtualCanBus::deliver(
    const CanFrame& frame,
    const std::uint64_t time_ns,
    const std::optional<NodeId> sender
) {
    struct Delivery {
        NodeId id;
        std::string name;
        ReceiveCallback receive;
    };
    std::vector<Delivery> deliveries;
    deliveries.reserve(nodes_.size());
    for (const Node& node : nodes_) {
        if (sender && node.id == *sender && !node.loopback) continue;
        if (!nodeReceives(node)) continue;
        deliveries.push_back(Delivery{node.id, node.name, node.receive});
    }
    for (const Delivery& delivery : deliveries) {
        // A previous callback may have detached and destroyed this receiver.
        if (find(delivery.id) == nullptr) continue;
        trace(CanTraceRecord::Direction::receive, time_ns, delivery.name, frame);
        // The receive trace is also user code and may detach this receiver.
        if (find(delivery.id) != nullptr) delivery.receive(frame, time_ns);
    }
}

Result<void> VirtualCanBus::submit(Transmission transmission) {
    if (mode_ == DeliveryMode::immediate) {
        if (delivery_barrier_) delivery_barrier_(transmission.requested_ns);
        if (transmission.start) transmission.start(transmission.requested_ns);
        trace(CanTraceRecord::Direction::transmit, transmission.requested_ns,
              transmission.sender_name, transmission.frame);
        deliver(transmission.frame, transmission.requested_ns, transmission.sender);
        if (transmission.completion
            && (!transmission.sender || find(*transmission.sender) != nullptr))
            transmission.completion(transmission.requested_ns, true);
        return {};
    }
    if (event_loop_ == nullptr)
        return Error{ErrorCategory::runtime, "timed CAN bus has no event loop", std::nullopt};
    if (bitrate_ == 0U) {
        trace(CanTraceRecord::Direction::rejected, transmission.requested_ns,
              transmission.sender_name, transmission.frame);
        return Error{ErrorCategory::invalid_argument, "CAN bitrate must be nonzero", std::nullopt};
    }
    if (queue_capacity_ == 0U || queuedTransmissions() >= queue_capacity_) {
        trace(CanTraceRecord::Direction::rejected, transmission.requested_ns,
              transmission.sender_name, transmission.frame);
        return Error{ErrorCategory::runtime, "CAN transmit queue full", std::nullopt};
    }
    transmission.sequence = next_transmission_sequence_++;
    pending_.push_back(std::move(transmission));
    // An idle bus may be waiting for a future sender head. A newly admitted
    // sender can become eligible earlier, so recompute the arbitration frontier.
    if (timed_state_ == TimedState::arbitrating) {
        static_cast<void>(event_loop_->cancel(timed_event_id_));
        timed_event_id_ = 0U;
        timed_state_ = TimedState::idle;
    }
    scheduleArbitration();
    return {};
}

namespace {
std::vector<bool> arbitrationKey(const CanFrame& frame) {
    std::vector<bool> key;
    const auto append = [&key](const std::uint32_t value, const unsigned width) {
        for (unsigned shift = width; shift > 0; --shift)
            key.push_back(((value >> (shift - 1U)) & 1U) != 0U);
    };
    if (!frame.extended) {
        append(frame.id, 11U);
        key.push_back(frame.remote); // RTR: data frames dominate remote requests.
        key.push_back(false);        // IDE: standard format wins.
    } else {
        append((frame.id >> 18U) & 0x7ffU, 11U);
        key.push_back(true); // SRR
        key.push_back(true); // IDE
        append(frame.id & 0x3ffffU, 18U);
        key.push_back(frame.remote); // RTR
    }
    key.push_back(frame.fd); // FDF: classic frames dominate the same identifier.
    return key;
}
} // namespace

void VirtualCanBus::arbitrationEvent(void* context) {
    auto* bus = static_cast<VirtualCanBus*>(context);
    bus->timed_event_id_ = 0U;
    bus->timed_state_ = TimedState::idle;
    bus->arbitrate();
}

void VirtualCanBus::completionEvent(void* context) {
    auto* bus = static_cast<VirtualCanBus*>(context);
    bus->timed_event_id_ = 0U;
    bus->completeInFlight();
}

void VirtualCanBus::scheduleArbitration() {
    switch (timed_state_) {
    case TimedState::in_flight:
    case TimedState::arbitrating:
        return;
    case TimedState::idle:
        break;
    }
    if (mode_ != DeliveryMode::timed || pending_.empty() || event_loop_ == nullptr) return;
    std::uint64_t earliest = std::numeric_limits<std::uint64_t>::max();
    for (std::size_t i = 0; i < pending_.size(); ++i) {
        bool has_earlier_from_sender = false;
        for (std::size_t j = 0; j < i; ++j) {
            if (pending_[j].sender == pending_[i].sender) {
                has_earlier_from_sender = true;
                break;
            }
        }
        if (!has_earlier_from_sender)
            earliest = std::min(earliest, pending_[i].requested_ns);
    }
    const std::uint64_t at = std::max({next_start_ns_, earliest, event_loop_->now()});
    auto owner = event_loop_->useOwner(sim::shared_event_owner);
    timed_event_id_ = event_loop_->scheduleBuiltinAt(
        at, {&VirtualCanBus::arbitrationEvent, this});
    timed_state_ = TimedState::arbitrating;
}

void VirtualCanBus::arbitrate() {
    switch (timed_state_) {
    case TimedState::in_flight:
        return;
    case TimedState::idle:
    case TimedState::arbitrating:
        break;
    }
    if (mode_ != DeliveryMode::timed || pending_.empty() || event_loop_ == nullptr) return;
    const std::uint64_t start = std::max(next_start_ns_, event_loop_->now());
    std::optional<std::size_t> winner;
    std::vector<bool> winner_key;
    for (std::size_t i = 0; i < pending_.size(); ++i) {
        bool has_earlier_from_sender = false;
        for (std::size_t j = 0; j < i; ++j) {
            if (pending_[j].sender == pending_[i].sender) {
                has_earlier_from_sender = true;
                break;
            }
        }
        if (has_earlier_from_sender || pending_[i].requested_ns > start) continue;
        const std::vector<bool> key = arbitrationKey(pending_[i].frame);
        if (!winner || std::lexicographical_compare(key.begin(), key.end(),
                                                     winner_key.begin(), winner_key.end())
            || (key == winner_key && pending_[i].sequence < pending_[*winner].sequence)) {
            winner = i;
            winner_key = key;
        }
    }
    if (!winner) {
        scheduleArbitration();
        return;
    }
    in_flight_ = std::move(pending_[*winner]);
    pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(*winner));
    auto bits = canStuffedFrameBits(in_flight_->frame);
    if (!bits || bitrate_ == 0U) {
        Transmission failed = std::move(*in_flight_);
        in_flight_.reset();
        if (failed.completion) failed.completion(start, false);
        scheduleArbitration();
        return;
    }
    const std::uint64_t prior_fraction = fractional_numerator_;
    const std::uint64_t frame_numerator = static_cast<std::uint64_t>(bits.value())
        * 1'000'000'000ULL + fractional_numerator_;
    const std::uint64_t frame_duration = frame_numerator / bitrate_;
    fractional_numerator_ = frame_numerator % bitrate_;
    const std::uint64_t intermission_numerator = 3'000'000'000ULL + fractional_numerator_;
    const std::uint64_t intermission = intermission_numerator / bitrate_;
    fractional_numerator_ = intermission_numerator % bitrate_;
    if (start > std::numeric_limits<std::uint64_t>::max() - frame_duration
        || start + frame_duration > std::numeric_limits<std::uint64_t>::max() - intermission) {
        fractional_numerator_ = prior_fraction;
        Transmission failed = std::move(*in_flight_);
        in_flight_.reset();
        if (failed.completion) failed.completion(start, false);
        scheduleArbitration();
        return;
    }
    in_flight_fraction_before_start_ = prior_fraction;
    next_start_ns_ = start + frame_duration + intermission;
    // Publish the EOF event before invoking user code: a SOF observer may
    // cancel this sender and schedule a different arbitration event. Nothing
    // after the trace may overwrite that replacement event.
    auto owner = event_loop_->useOwner(sim::shared_event_owner);
    timed_event_id_ = event_loop_->scheduleBuiltinAt(
        start + frame_duration, {&VirtualCanBus::completionEvent, this});
    timed_state_ = TimedState::in_flight;
    trace(CanTraceRecord::Direction::transmit, start, in_flight_->sender_name, in_flight_->frame);
    if (in_flight_ && in_flight_->start) {
        // Copy before invoking: the callback may cancel this sender and clear
        // the in-flight transmission slot.
        const StartCallback start_callback = in_flight_->start;
        start_callback(start);
    }
}

void VirtualCanBus::completeInFlight() {
    timed_event_id_ = 0U;
    if (!in_flight_) return;
    Transmission completed = std::move(*in_flight_);
    in_flight_.reset();
    timed_state_ = TimedState::idle;
    const std::uint64_t at = event_loop_ != nullptr ? event_loop_->now() : next_start_ns_;
    if (!acknowledged(completed)) {
        Node* sender = completed.sender ? find(*completed.sender) : nullptr;
        bool retry = sender != nullptr && sender->error
            ? sender->error(BusError::no_acknowledgement)
            : false;
        const bool sender_bus_off = sender != nullptr && sender->state
            && sender->state() == NodeState::bus_off;
        if (sender_bus_off) {
            retry = false;
        }
        if (retry) {
            completed.requested_ns = at;
            pending_.insert(pending_.begin(), std::move(completed));
            scheduleArbitration();
            return;
        }
        if (sender_bus_off) {
            // A bus-off controller drops its queued requests as well.
            failSender(*completed.sender, at);
        }
        // DAR (one-shot) drops only this request; later buffers stay queued.
        if (completed.completion
            && (!completed.sender || find(*completed.sender) != nullptr)) {
            completed.completion(at, false);
        }
        scheduleArbitration();
        return;
    }
    if (delivery_barrier_) delivery_barrier_(at);
    deliver(completed.frame, at, completed.sender);
    if (completed.completion
        && (!completed.sender || find(*completed.sender) != nullptr)) {
        completed.completion(at, true);
    }
    scheduleArbitration();
}

Result<void> VirtualCanBus::send(
    const NodeId sender,
    const CanFrame& frame,
    const std::uint64_t time_ns,
    CompletionCallback completion,
    StartCallback start
) {
    auto valid = validate(frame);
    if (!valid) return valid.error();
    Node* node = find(sender);
    if (node == nullptr) {
        return Error{ErrorCategory::invalid_argument, "CAN sender is not attached", std::nullopt};
    }
    if (DeferredCanScope::active()) {
        const auto staged_time = time_ns;
        const std::string sender_name = node->name;
        auto* outbox = active_can_scope->outbox;
        outbox->push_back({staged_time, DeferredCanScope::boardIndex(), DeferredCanScope::nextSequence(),
            DeferredCanCommand::Operation::send, [this, sender, frame, staged_time, sender_name, completion = std::move(completion), start = std::move(start)]() mutable {
                if (find(sender) == nullptr) {
                    if (completion) completion(staged_time, false);
                    return Result<void>{Error{ErrorCategory::invalid_argument, "CAN sender detached before replay", std::nullopt}};
                }
                auto result = submit(Transmission{frame, sender, sender_name, staged_time, 0U,
                                                  completion, start});
                if (!result && completion) completion(staged_time, false);
                return result;
            }});
        return {};
    }
    return submit(Transmission{frame, sender, node->name, time_ns, 0U, std::move(completion),
                               std::move(start)});
}

Result<void> VirtualCanBus::inject(const CanFrame& frame, const std::uint64_t time_ns,
                                   CompletionCallback completion) {
    auto valid = validate(frame);
    if (!valid) return valid.error();
    if (DeferredCanScope::active()) {
        const auto staged_time = time_ns;
        auto* outbox = active_can_scope->outbox;
        outbox->push_back({staged_time, DeferredCanScope::boardIndex(), DeferredCanScope::nextSequence(),
            DeferredCanCommand::Operation::inject, [this, frame, staged_time, completion = std::move(completion)]() mutable {
                auto result = submit(Transmission{frame, std::nullopt, "external", staged_time, 0U,
                                                  completion, {}});
                if (!result && completion) completion(staged_time, false);
                return result;
            }});
        return {};
    }
    return submit(Transmission{frame, std::nullopt, "external", time_ns, 0U,
                              std::move(completion), {}});
}

} // namespace fil::devices
