#include "fil/soc/rpmsg.hpp"

#include "fil/common/little_endian.hpp"
#include "fil/mem/reservation.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace fil::soc {
namespace {
constexpr std::array<std::uint8_t, 8> carveout_magic{'F', 'I', 'L', 'R', 'P', 'M', 'S', '0'};
constexpr std::uint32_t carveout_version = 1U;
constexpr std::uint32_t ns_flag_create = 0U;
constexpr std::uint32_t ns_flag_destroy = 1U;

void write32(std::span<std::uint8_t> bytes, const std::size_t offset, const std::uint32_t value) {
    writeLittle(bytes, offset, value);
    mem::notifyWrite(bytes.subspan(offset, 4));
}

std::uint32_t read32(const std::span<const std::uint8_t> bytes, const std::size_t offset) {
    return readLittle<std::uint32_t>(bytes, offset);
}

std::uint16_t read16(const std::span<const std::uint8_t> bytes, const std::size_t offset) {
    return readLittle<std::uint16_t>(bytes, offset);
}
} // namespace

SharedMemoryRpmsg::SharedMemoryRpmsg(const std::span<std::uint8_t> carveout, const std::size_t capacity,
                                     const RpmsgSide side)
    : region_(carveout),
      ring_capacity_(capacity),
      side_a_(side == RpmsgSide::a_side) {
    if (capacity == 0U || capacity > 65536U) { throw std::invalid_argument("invalid RPMsg ring capacity"); }
    if (carveout.size() < carveoutBytes(capacity)) {
        throw std::invalid_argument("RPMsg carveout is too small for the requested ring capacity");
    }
    a_to_m_offset_ = layout_header_size;
    m_to_a_offset_ = layout_header_size + ring_header_size + capacity * rpmsg_buffer_size;
    const auto has_magic = std::equal(carveout_magic.begin(), carveout_magic.end(), region_.begin());
    if (!has_magic) {
        if (std::any_of(region_.begin(), region_.end(), [](const std::uint8_t byte) { return byte != 0U; })) {
            throw std::invalid_argument("RPMsg carveout has invalid magic in non-empty memory");
        }
        std::copy(carveout_magic.begin(), carveout_magic.end(), region_.begin());
        mem::notifyWrite(region_.first(carveout_magic.size()));
        write32(region_, 8U, carveout_version);
        write32(region_, 12U, static_cast<std::uint32_t>(a_to_m_offset_));
        write32(region_, 16U, static_cast<std::uint32_t>(m_to_a_offset_));
        write32(region_, 20U, static_cast<std::uint32_t>(capacity));
        write32(region_, 24U, 0U);
        for (const auto offset : {a_to_m_offset_, m_to_a_offset_}) {
            write32(region_, offset, 0U);
            write32(region_, offset + 4U, 0U);
            write32(region_, offset + 8U, static_cast<std::uint32_t>(capacity));
            write32(region_, offset + 12U, 0U);
        }
        return;
    }
    if (read32(region_, 8U) != carveout_version || read32(region_, 12U) != a_to_m_offset_ ||
        read32(region_, 16U) != m_to_a_offset_ || read32(region_, 20U) != capacity) {
        throw std::invalid_argument("RPMsg carveout header does not match requested layout");
    }
}

std::uint32_t SharedMemoryRpmsg::load32(const std::size_t offset) const noexcept { return read32(region_, offset); }

void SharedMemoryRpmsg::store32(const std::size_t offset, const std::uint32_t value) noexcept {
    write32(region_, offset, value);
}

std::size_t SharedMemoryRpmsg::capacity() const noexcept { return ring_capacity_; }

std::size_t SharedMemoryRpmsg::ringOffset(const bool transmit) const noexcept {
    // Each side sends on its own ring and receives on the peer's ring.
    return (side_a_ == transmit) ? a_to_m_offset_ : m_to_a_offset_;
}

std::size_t SharedMemoryRpmsg::pending() const noexcept {
    const auto ring = ringOffset(false);
    return load32(ring) - load32(ring + 4U);
}

bool SharedMemoryRpmsg::enqueue(const std::size_t ring, const RpmsgMessage& message) {
    if (message.payload.size() > rpmsg_max_payload) return false;
    const auto producer = load32(ring);
    const auto consumer = load32(ring + 4U);
    if (producer - consumer >= ring_capacity_) return false;
    const auto slot = static_cast<std::size_t>(producer % ring_capacity_);
    const auto base = ring + ring_header_size + slot * rpmsg_buffer_size;
    write32(region_, base, message.src);
    write32(region_, base + 4U, message.dst);
    write32(region_, base + 8U, 0U);
    writeLittle(region_, base + 12U, static_cast<std::uint16_t>(message.payload.size()));
    writeLittle(region_, base + 14U, message.flags);
    if (!message.payload.empty()) {
        std::copy(message.payload.begin(), message.payload.end(),
                  region_.begin() + static_cast<std::ptrdiff_t>(base + 16U));
    }
    mem::notifyWrite(region_.subspan(base + 12U, 4U + message.payload.size()));
    store32(ring, producer + 1U);
    return true;
}

bool SharedMemoryRpmsg::dequeue(const std::size_t ring, RpmsgMessage& message) {
    const auto producer = load32(ring);
    const auto consumer = load32(ring + 4U);
    if (producer == consumer) return false;
    const auto slot = static_cast<std::size_t>(consumer % ring_capacity_);
    const auto base = ring + ring_header_size + slot * rpmsg_buffer_size;
    message.src = load32(base);
    message.dst = load32(base + 4U);
    const auto length = static_cast<std::size_t>(read16(region_, base + 12U));
    message.flags = read16(region_, base + 14U);
    if (length > rpmsg_max_payload) {
        store32(ring + 4U, consumer + 1U);
        return false;
    }
    message.payload.resize(length);
    if (length != 0U) {
        std::copy_n(region_.begin() + static_cast<std::ptrdiff_t>(base + 16U), length, message.payload.begin());
    }
    store32(ring + 4U, consumer + 1U);
    return true;
}

bool SharedMemoryRpmsg::send(const RpmsgMessage& message) { return enqueue(ringOffset(true), message); }

bool SharedMemoryRpmsg::receive(RpmsgMessage& message) { return dequeue(ringOffset(false), message); }

RpmsgBus::RpmsgBus(SharedMemoryRpmsg& transport, const std::uint32_t address_base)
    : transport_(transport),
      next_address_(std::max(address_base, rpmsg_first_dynamic_address)) {}

bool RpmsgBus::announce(const std::uint32_t address, const std::string_view name, const std::uint32_t flags) {
    if (name.empty() || name.size() >= rpmsg_name_size) return false;
    RpmsgMessage message;
    message.src = address;
    message.dst = rpmsg_name_service;
    message.payload.assign(rpmsg_ns_message_size, 0U);
    std::copy(name.begin(), name.end(), message.payload.begin());
    writeLittle(message.payload, rpmsg_name_size, address);
    writeLittle(message.payload, rpmsg_name_size + 4U, flags);
    return transport_.send(message);
}

std::uint32_t RpmsgBus::createEndpoint(std::string name, RpmsgReceiveCallback callback) {
    if (name.empty() || name.size() >= rpmsg_name_size || findLocalEndpoint(name).has_value()) return 0U;
    while (next_address_ != std::numeric_limits<std::uint32_t>::max() &&
           (local_.find(next_address_) != local_.end() ||
            remote_endpoints_.find(next_address_) != remote_endpoints_.end())) {
        ++next_address_;
    }
    if (next_address_ == std::numeric_limits<std::uint32_t>::max()) return 0U;
    const auto address = next_address_++;
    local_.emplace(address, LocalEndpoint{std::move(name), std::move(callback)});
    static_cast<void>(announce(address, local_.at(address).name, ns_flag_create));
    return address;
}

bool RpmsgBus::destroyEndpoint(const std::uint32_t address) {
    const auto found = local_.find(address);
    if (found == local_.end()) return false;
    const bool announced = announce(address, found->second.name, ns_flag_destroy);
    local_.erase(found);
    return announced;
}

bool RpmsgBus::send(const std::uint32_t src, const std::uint32_t dst, const std::span<const std::uint8_t> payload) {
    if (local_.find(src) == local_.end() || dst == 0U || payload.size() > rpmsg_max_payload) return false;
    return transport_.send(RpmsgMessage{src, dst, 0U, std::vector<std::uint8_t>(payload.begin(), payload.end())});
}

void RpmsgBus::handleNameService(const RpmsgMessage& message) {
    if (message.payload.size() != rpmsg_ns_message_size) return;
    const auto end = std::find(message.payload.begin(), message.payload.begin() + rpmsg_name_size, 0U);
    const std::string name(message.payload.begin(), end);
    const auto address = readLittle<std::uint32_t>(message.payload, rpmsg_name_size);
    const auto flags = readLittle<std::uint32_t>(message.payload, rpmsg_name_size + 4U);
    if (address < rpmsg_first_dynamic_address || local_.find(address) != local_.end()) return;
    if (flags == ns_flag_create) {
        if (!name.empty()) remote_endpoints_[address] = name;
    } else if (flags == ns_flag_destroy) {
        remote_endpoints_.erase(address);
    }
}

void RpmsgBus::poll() {
    RpmsgMessage message;
    while (transport_.receive(message)) {
        if (message.dst == rpmsg_name_service) {
            handleNameService(message);
            continue;
        }
        const auto found = local_.find(message.dst);
        if (found != local_.end() && found->second.callback) found->second.callback(message);
    }
}

std::optional<std::uint32_t> RpmsgBus::findRemoteEndpoint(const std::string_view name) const {
    for (const auto& [address, endpoint_name] : remote_endpoints_) {
        if (endpoint_name == name) return address;
    }
    return std::nullopt;
}

std::optional<std::uint32_t> RpmsgBus::findLocalEndpoint(const std::string_view name) const {
    for (const auto& [address, endpoint] : local_) {
        if (endpoint.name == name) return address;
    }
    return std::nullopt;
}
} // namespace fil::soc
