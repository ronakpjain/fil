#include "fil/cortexa/virtio_rpmsg.hpp"

#include "fil/common/little_endian.hpp"
#include "fil/cortexa/image.hpp"
#include "fil/mem/reservation.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <vector>

namespace fil::cortexa {
namespace {
constexpr std::uint32_t device_magic = 0x74726976U;
constexpr std::uint32_t device_version = 2U;
constexpr std::uint32_t device_id = 7U; // Virtio RPMsg device.
constexpr std::uint32_t vendor_id = 0x004c4946U;
constexpr std::uint64_t feature_nameservice = 1ULL << 0U;
constexpr std::uint64_t feature_version_1 = 1ULL << 32U;
constexpr std::uint64_t supported_features = feature_nameservice | feature_version_1;
constexpr std::uint16_t descriptor_next = 1U;
constexpr std::uint16_t descriptor_write = 2U;
constexpr std::uint16_t descriptor_indirect = 4U;
constexpr std::size_t rpmsg_buffer_limit = 512U;

mem::MemoryResult<std::uint64_t> mmioFault(const std::uint32_t offset, const mem::AccessSize size,
                                           const mem::AccessContext& context) {
    return mem::BusFault{mem::BusFaultReason::device_error,     offset, size, context, "virtio-rpmsg",
                         "virtio-mmio requires 32-bit accesses"};
}

void writeUsedEntry(std::span<std::uint8_t> used, const std::uint32_t slot, const std::uint16_t head,
                    const std::uint32_t length) {
    const auto offset = 4U + static_cast<std::size_t>(slot) * 8U;
    writeLittle(used, offset, static_cast<std::uint32_t>(head));
    writeLittle(used, offset + 4U, length);
    mem::notifyWrite(used.subspan(offset, 8));
}
} // namespace

VirtioRpmsg::VirtioRpmsg(std::span<std::uint8_t> ram)
    : ram_(ram) {}

std::span<std::uint8_t> VirtioRpmsg::dma(const std::uint64_t address, const std::size_t bytes) const {
    if (address < ram_base) return {};
    const auto offset = address - ram_base;
    if (offset > ram_.size() || bytes > ram_.size() - offset) return {};
    return ram_.subspan(static_cast<std::size_t>(offset), bytes);
}

std::span<std::uint8_t> VirtioRpmsg::descriptor(const std::size_t queue_index, const std::uint16_t head) const {
    if (queue_index >= queue_count) return {};
    const auto& q = queues_[queue_index];
    if (head >= q.num || (q.desc & 15U) != 0U) return {};
    return dma(q.desc + static_cast<std::uint64_t>(head) * 16U, 16U);
}

std::uint16_t VirtioRpmsg::descriptorFlags(const std::span<const std::uint8_t> desc) const {
    return readLittle<std::uint16_t>(desc, 12U);
}

std::uint64_t VirtioRpmsg::descriptorAddress(const std::span<const std::uint8_t> desc) const {
    return readLittle<std::uint64_t>(desc, 0U);
}

std::uint32_t VirtioRpmsg::descriptorLength(const std::span<const std::uint8_t> desc) const {
    return readLittle<std::uint32_t>(desc, 8U);
}

std::uint16_t VirtioRpmsg::descriptorNext(const std::span<const std::uint8_t> desc) const {
    return readLittle<std::uint16_t>(desc, 14U);
}

bool VirtioRpmsg::queueReady(const std::size_t index) const {
    if (index >= queue_count) return false;
    const auto& q = queues_[index];
    if (q.ready == 0U || q.num == 0U || q.num > queue_max || (q.num & (q.num - 1U)) != 0U) return false;
    if ((status_ & (status_acknowledge | status_driver | status_driver_ok | status_features_ok)) !=
        (status_acknowledge | status_driver | status_driver_ok | status_features_ok)) {
        return false;
    }
    if ((driver_features_ & feature_version_1) == 0U) return false;
    if ((q.desc & 15U) != 0U || (q.avail & 1U) != 0U || (q.used & 3U) != 0U) return false;
    return true;
}

bool VirtioRpmsg::gatherBytes(const std::size_t queue_index, const std::uint16_t head,
                              std::vector<std::uint8_t>& out) const {
    const auto& q = queues_[queue_index];
    std::array<bool, queue_max> visited{};
    auto index = head;
    for (std::uint32_t count = 0; count < q.num; ++count) {
        if (index >= q.num || visited[index]) return false;
        visited[index] = true;
        const auto desc = descriptor(queue_index, index);
        if (desc.empty()) return false;
        const auto flags = descriptorFlags(desc);
        if ((flags & descriptor_indirect) != 0U || (flags & descriptor_write) != 0U) return false;
        const auto length = descriptorLength(desc);
        if (length == 0U || length > rpmsg_buffer_limit - out.size()) return false;
        const auto data = dma(descriptorAddress(desc), length);
        if (data.empty()) return false;
        out.insert(out.end(), data.begin(), data.end());
        if ((flags & descriptor_next) == 0U) return true;
        index = descriptorNext(desc);
    }
    return false;
}

void VirtioRpmsg::completeUsed(Queue& queue, const std::uint16_t head, const std::uint32_t length) {
    const auto used = dma(queue.used, 4U + static_cast<std::size_t>(queue.num) * 8U);
    if (used.empty()) return;
    const auto used_index = readLittle<std::uint16_t>(used, 2U);
    const auto slot = static_cast<std::uint32_t>(used_index % queue.num);
    writeUsedEntry(used, slot, head, length);
    writeLittle(used, 2U, static_cast<std::uint16_t>(used_index + 1U));
    mem::notifyWrite(used.subspan(2, 2));
}

void VirtioRpmsg::raiseInterrupt(const bool asserted) {
    if (irq_) irq_(asserted);
}

bool VirtioRpmsg::processTransmit() {
    Queue& q = queues_[tx_queue];
    if (!queueReady(tx_queue)) return false;
    const auto avail = dma(q.avail, 4U + static_cast<std::size_t>(q.num) * 2U);
    const auto used = dma(q.used, 4U + static_cast<std::size_t>(q.num) * 8U);
    if (avail.empty() || used.empty()) return false;
    const auto available = readLittle<std::uint16_t>(avail, 2U);
    if (static_cast<std::uint16_t>(available - q.last_avail) > q.num) return false;
    bool completed = false;
    while (q.last_avail != available) {
        const auto head = readLittle<std::uint16_t>(avail, 4U + (q.last_avail % q.num) * 2U);
        std::vector<std::uint8_t> packet;
        const bool valid = gatherBytes(tx_queue, head, packet);
        if (valid && transmit_) transmit_(packet);
        completeUsed(q, head, 0U);
        ++q.last_avail;
        completed = true;
    }
    if (completed) {
        interrupt_status_ |= interrupt_used_buffer;
        raiseInterrupt(true);
    }
    return completed;
}

bool VirtioRpmsg::receiveInto(Queue& q, const std::span<const std::uint8_t> packet) {
    if (packet.empty() || packet.size() > rpmsg_buffer_limit) return false;
    const auto avail = dma(q.avail, 4U + static_cast<std::size_t>(q.num) * 2U);
    const auto used = dma(q.used, 4U + static_cast<std::size_t>(q.num) * 8U);
    if (avail.empty() || used.empty()) return false;
    const auto available = readLittle<std::uint16_t>(avail, 2U);
    if (static_cast<std::uint16_t>(available - q.last_avail) > q.num) return false;
    if (available == q.last_avail) return false;
    const auto head = readLittle<std::uint16_t>(avail, 4U + (q.last_avail % q.num) * 2U);
    if (head >= q.num) return false;

    struct Piece {
        std::size_t offset;
        std::uint32_t length;
    };
    std::vector<Piece> pieces;
    pieces.reserve(4U);
    std::array<bool, queue_max> visited{};
    auto index = head;
    std::size_t total = 0U;
    for (std::uint32_t count = 0; count < q.num; ++count) {
        if (index >= q.num || visited[index]) return false;
        visited[index] = true;
        const auto desc = descriptor(rx_queue, index);
        if (desc.empty()) return false;
        const auto flags = descriptorFlags(desc);
        if ((flags & descriptor_indirect) != 0U || (flags & descriptor_write) == 0U) return false;
        const auto length = descriptorLength(desc);
        if (length == 0U || length > ram_.size()) return false;
        const auto data = dma(descriptorAddress(desc), length);
        if (data.empty()) return false;
        pieces.push_back(Piece{static_cast<std::size_t>(data.data() - ram_.data()), length});
        total += length;
        if ((flags & descriptor_next) == 0U) break;
        index = descriptorNext(desc);
        if (count + 1U == q.num) return false;
    }
    if (total < packet.size()) return false;

    std::size_t copied = 0U;
    for (const auto& piece : pieces) {
        const auto take = std::min<std::size_t>(piece.length, packet.size() - copied);
        if (take == 0U) break;
        std::memcpy(ram_.data() + piece.offset, packet.data() + copied, take);
        mem::notifyWrite(ram_.subspan(piece.offset, take));
        copied += take;
    }
    completeUsed(q, head, static_cast<std::uint32_t>(packet.size()));
    ++q.last_avail;
    interrupt_status_ |= interrupt_used_buffer;
    raiseInterrupt(true);
    return true;
}

bool VirtioRpmsg::receive(const std::span<const std::uint8_t> packet) {
    if (!queueReady(rx_queue)) return false;
    return receiveInto(queues_[rx_queue], packet);
}

mem::MemoryResult<std::uint64_t> VirtioRpmsg::read(const std::uint32_t offset, const mem::AccessSize size,
                                                   const mem::AccessContext& context) {
    if (size != mem::AccessSize::word) return mmioFault(offset, size, context);
    const auto selected = queue_sel_ < queue_count ? &queues_[queue_sel_] : nullptr;
    std::uint32_t value = 0U;
    switch (offset) {
    case 0x000: value = device_magic; break;
    case 0x004: value = device_version; break;
    case 0x008: value = device_id; break;
    case 0x00c: value = vendor_id; break;
    case 0x010:
        if (device_features_sel_ == 0U) value = static_cast<std::uint32_t>(feature_nameservice);
        if (device_features_sel_ == 1U) value = static_cast<std::uint32_t>(feature_version_1 >> 32U);
        break;
    case 0x014: value = device_features_sel_; break;
    case 0x020:
        if (driver_features_sel_ < 2U) {
            value = static_cast<std::uint32_t>(driver_features_ >> (driver_features_sel_ * 32U));
        }
        break;
    case 0x024: value = driver_features_sel_; break;
    case 0x030: value = queue_sel_; break;
    case 0x034: value = queue_sel_ < queue_count ? queue_max : 0U; break;
    case 0x038: value = selected ? selected->num : 0U; break;
    case 0x044: value = selected ? selected->ready : 0U; break;
    case 0x060: value = interrupt_status_; break;
    case 0x070: value = status_; break;
    case 0x080: value = selected ? static_cast<std::uint32_t>(selected->desc) : 0U; break;
    case 0x084: value = selected ? static_cast<std::uint32_t>(selected->desc >> 32U) : 0U; break;
    case 0x090: value = selected ? static_cast<std::uint32_t>(selected->avail) : 0U; break;
    case 0x094: value = selected ? static_cast<std::uint32_t>(selected->avail >> 32U) : 0U; break;
    case 0x0a0: value = selected ? static_cast<std::uint32_t>(selected->used) : 0U; break;
    case 0x0a4: value = selected ? static_cast<std::uint32_t>(selected->used >> 32U) : 0U; break;
    default: break;
    }
    return static_cast<std::uint64_t>(value);
}

mem::MemoryResult<std::uint64_t> VirtioRpmsg::write(const std::uint32_t offset, const mem::AccessSize size,
                                                    const std::uint64_t raw, const mem::AccessContext& context) {
    if (size != mem::AccessSize::word) return mmioFault(offset, size, context);
    const auto value = static_cast<std::uint32_t>(raw);
    const auto setHalf = [](std::uint64_t& field, const std::uint32_t half, const bool high) {
        const auto shift = high ? 32U : 0U;
        field = (field & ~(0xffffffffULL << shift)) | (static_cast<std::uint64_t>(half) << shift);
    };
    auto* selected = queue_sel_ < queue_count ? &queues_[queue_sel_] : nullptr;
    switch (offset) {
    case 0x014: device_features_sel_ = value; break;
    case 0x020:
        if (driver_features_sel_ < 2U) setHalf(driver_features_, value, driver_features_sel_ == 1U);
        break;
    case 0x024: driver_features_sel_ = value; break;
    case 0x030: queue_sel_ = value; break;
    case 0x038:
        if (selected != nullptr && selected->ready == 0U) selected->num = value <= queue_max ? value : 0U;
        break;
    case 0x044:
        if (selected != nullptr) {
            if (value == 0U) {
                selected->ready = 0U;
                selected->last_avail = 0U;
            } else if (value == 1U && selected->num != 0U && (selected->num & (selected->num - 1U)) == 0U) {
                selected->ready = 1U;
            }
        }
        break;
    case 0x050:
        if (value == tx_queue) { static_cast<void>(processTransmit()); }
        break;
    case 0x064:
        interrupt_status_ &= ~value;
        raiseInterrupt(interrupt_status_ != 0U);
        break;
    case 0x070:
        if (value == 0U) {
            for (auto& queue : queues_) queue = Queue{};
            device_features_sel_ = driver_features_sel_ = 0U;
            driver_features_ = 0U;
            queue_sel_ = interrupt_status_ = status_ = 0U;
            raiseInterrupt(false);
        } else {
            status_ = value;
            if ((status_ & status_features_ok) != 0U && (driver_features_ & ~supported_features) != 0U) {
                status_ &= ~status_features_ok;
            }
        }
        break;
    case 0x080:
        if (selected) setHalf(selected->desc, value, false);
        break;
    case 0x084:
        if (selected) setHalf(selected->desc, value, true);
        break;
    case 0x090:
        if (selected) setHalf(selected->avail, value, false);
        break;
    case 0x094:
        if (selected) setHalf(selected->avail, value, true);
        break;
    case 0x0a0:
        if (selected) setHalf(selected->used, value, false);
        break;
    case 0x0a4:
        if (selected) setHalf(selected->used, value, true);
        break;
    default: break;
    }
    return std::uint64_t{0};
}
} // namespace fil::cortexa
