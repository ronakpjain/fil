#include "fil/cortexa/virtio_block.hpp"

#include "fil/cortexa/image.hpp"
#include "fil/common/little_endian.hpp"
#include "fil/mem/reservation.hpp"

#include <array>
#include <bit>

namespace fil::cortexa {
namespace {
constexpr unsigned queue_max = 256;
constexpr std::uint64_t version_1 = 1ULL << 32;
constexpr std::uint64_t features = version_1 | (1U << 5); // VIRTIO_BLK_F_RO
constexpr unsigned sector_size = 512;
constexpr unsigned next = 1, writable = 2;

void setHalf(std::uint64_t& field, std::uint32_t value, bool high) {
    const unsigned shift = high ? 32 : 0;
    field = (field & ~(0xffffffffULL << shift)) | (std::uint64_t{value} << shift);
}
} // namespace

VirtioBlock::VirtioBlock(std::span<std::uint8_t> ram, std::istream& disk, std::uint64_t bytes,
                         std::function<void(bool)> irq)
    : ram_(ram),
      disk_(disk),
      disk_bytes_(bytes),
      irq_(std::move(irq)) {}

mem::MemoryResult<std::uint64_t> VirtioBlock::read(std::uint32_t offset, mem::AccessSize size,
                                                   const mem::AccessContext& context) {
    if (offset >= 0x100 && offset < 0x108 && mem::byteCount(size) <= 0x108 - offset) {
        return ((disk_bytes_ / sector_size) >> ((offset - 0x100) * 8)) & mem::accessWidthMask(size);
    }
    if (size != mem::AccessSize::word) {
        return mem::BusFault{mem::BusFaultReason::device_error,   base + offset, size, context, "virtio-block",
                             "virtio-mmio requires word accesses"};
    }
    std::uint32_t value{};
    switch (offset) {
    case 0x000: value = 0x74726976; break;
    case 0x004: value = 2; break; // modern MMIO
    case 0x008: value = 2; break; // block device
    case 0x00c: value = 0x004c4946; break;
    case 0x010:
        if (device_features_sel_ < 2) value = static_cast<std::uint32_t>(features >> (device_features_sel_ * 32));
        break;
    case 0x034: value = queue_sel_ == 0 ? queue_max : 0; break;
    case 0x044: value = queue_sel_ == 0 ? queue_ready_ : 0; break;
    case 0x060: value = interrupt_status_; break;
    case 0x070: value = status_; break;
    default: break; // ConfigGeneration and unimplemented fields are zero.
    }
    return std::uint64_t{value};
}

mem::MemoryResult<std::uint64_t> VirtioBlock::write(std::uint32_t offset, mem::AccessSize size, std::uint64_t raw,
                                                    const mem::AccessContext& context) {
    if (size != mem::AccessSize::word) {
        return mem::BusFault{mem::BusFaultReason::device_error,   base + offset, size, context, "virtio-block",
                             "virtio-mmio requires word accesses"};
    }
    const auto value = static_cast<std::uint32_t>(raw);
    switch (offset) {
    case 0x014: device_features_sel_ = value; break;
    case 0x020:
        if (driver_features_sel_ < 2 && !(status_ & 8)) setHalf(driver_features_, value, driver_features_sel_ == 1);
        break;
    case 0x024: driver_features_sel_ = value; break;
    case 0x030: queue_sel_ = value; break;
    case 0x044:
        if (!queue_sel_ && !value) { queue_ready_ = last_avail_ = 0; }
        if (!queue_sel_ && value == 1 && queue_num_ <= queue_max && std::has_single_bit(queue_num_)) queue_ready_ = 1;
        break;
    case 0x050:
        if (!value && queue_ready_ && (status_ & 0xcf) == 15) notify();
        break;
    case 0x064:
        interrupt_status_ &= ~value;
        if (irq_) irq_(interrupt_status_ != 0);
        break;
    case 0x070:
        status_ = value;
        if (!value) {
            device_features_sel_ = driver_features_sel_ = queue_sel_ = 0;
            driver_features_ = desc_ = avail_ = used_ = 0;
            queue_num_ = queue_ready_ = interrupt_status_ = last_avail_ = 0;
            if (irq_) irq_(false);
        } else if (!(driver_features_ & version_1) || (driver_features_ & ~features)) {
            status_ &= ~8U; // Reject unsupported FEATURES_OK.
        }
        break;
    default:
        if (queue_sel_ || queue_ready_) break;
        switch (offset) {
        case 0x038: queue_num_ = value; break;
        case 0x080:
        case 0x084: setHalf(desc_, value, offset == 0x084); break;
        case 0x090:
        case 0x094: setHalf(avail_, value, offset == 0x094); break;
        case 0x0a0:
        case 0x0a4: setHalf(used_, value, offset == 0x0a4); break;
        default: break;
        }
    }
    return std::uint64_t{0};
}

std::span<std::uint8_t> VirtioBlock::dma(std::uint64_t address, std::size_t bytes) const {
    const auto offset = address - ram_base;
    if (offset > ram_.size() || bytes > ram_.size() - offset) return {};
    return ram_.subspan(offset, bytes);
}

// Resolve the full chain before changing guest memory. No indirect descriptors
// are advertised. One header, zero or more scatter buffers, one status byte.
std::uint32_t VirtioBlock::request(std::span<const std::uint8_t> table, std::uint16_t head) {
    std::array<std::span<std::uint8_t>, queue_max> data;
    std::uint32_t type{};
    std::uint64_t sector{}, total{};
    unsigned count{};
    for (unsigned visited = 0; visited < queue_num_; ++visited) {
        if (head >= queue_num_) return 0;
        const auto descriptor = table.subspan(head * 16U, 16);
        const auto bytes = readLittle<std::uint32_t>(descriptor, 8);
        const auto flags = readLittle<std::uint16_t>(descriptor, 12);
        auto buffer = dma(readLittle<std::uint64_t>(descriptor), bytes);
        if (buffer.empty() || (flags & ~(next | writable))) return 0;
        if (!visited) {
            if (flags != next || bytes != 16) return 0;
            type = readLittle<std::uint32_t>(buffer);
            sector = readLittle<std::uint64_t>(buffer, 8);
        } else if (flags & next) {
            if (!type && !(flags & writable)) return 0;
            data[count++] = buffer;
            total += bytes;
        } else {
            if (flags != writable || bytes != 1) return 0;
            buffer[0] = type > 1 ? 2 : 1; // UNSUPP or IOERR; writes are always rejected.
            mem::notifyWrite(buffer);
            if (type || !total || total % sector_size || total > ram_.size() || sector > disk_bytes_ / sector_size ||
                total > disk_bytes_ - sector * sector_size)
                return 1;
            disk_.clear();
            disk_.seekg(static_cast<std::streamoff>(sector * sector_size));
            for (unsigned i = 0; i < count; ++i) {
                disk_.read(reinterpret_cast<char*>(data[i].data()), static_cast<std::streamsize>(data[i].size()));
                mem::notifyWrite(data[i].first(static_cast<std::size_t>(disk_.gcount())));
                if (!disk_) {
                    buffer[0] = 1;
                    return 1;
                }
            }
            buffer[0] = 0;
            return static_cast<std::uint32_t>(total + 1);
        }
        head = readLittle<std::uint16_t>(descriptor, 14);
    }
    return 0;
}

void VirtioBlock::notify() {
    const auto table = dma(desc_, queue_num_ * 16);
    const auto available = dma(avail_, 4 + queue_num_ * 2);
    auto used = dma(used_, 4 + queue_num_ * 8);
    if (table.empty() || available.empty() || used.empty() || (desc_ & 15) || (avail_ & 1) || (used_ & 3)) return;
    const auto end = readLittle<std::uint16_t>(available, 2);
    if (static_cast<std::uint16_t>(end - last_avail_) > queue_num_) return;
    while (last_avail_ != end) {
        const auto head = readLittle<std::uint16_t>(available, 4 + (last_avail_ % queue_num_) * 2);
        const auto length = request(table, head);
        if (!length) {
            status_ |= 64;
            break;
        } // Malformed chain: DEVICE_NEEDS_RESET.
        const auto slot = 4 + (last_avail_ % queue_num_) * 8;
        writeLittle<std::uint32_t>(used, slot, head);
        writeLittle(used, slot + 4, length);
        writeLittle(used, 2, ++last_avail_);
        mem::notifyWrite(used.subspan(slot, 8));
        mem::notifyWrite(used.subspan(2, 2));
        if (!(readLittle<std::uint16_t>(available) & 1)) interrupt_status_ |= 1;
    }
    if (irq_) irq_(interrupt_status_ != 0);
}
} // namespace fil::cortexa
