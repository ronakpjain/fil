#include "fil/mem/memory_bus.hpp"
#include "fil/mem/reservation.hpp"

#include "fil/elf/elf_loader.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <limits>
#include <mutex>

namespace fil::mem {
namespace {
constexpr std::uint32_t maximum_alias_depth = 8U;

// Writers sharing RAM execute serially. Independent simulations can run concurrently.
struct Reservation {
    std::uintptr_t begin, end;
    bool* valid;
};
std::mutex reservation_mutex;
std::vector<Reservation> reservations;
std::atomic_size_t reservation_count{};

bool validRange(const std::uint32_t base, const std::uint32_t size) noexcept {
    return size != 0U && base <= std::numeric_limits<std::uint32_t>::max() - (size - 1U);
}

BusFault makeFault(
    const BusFaultReason reason, const std::uint32_t address, const AccessSize size, const AccessContext& context, std::string region, std::string message ) {
    return BusFault{reason, address, size, context, std::move(region), std::move(message)};
}
} // namespace

void reserve(std::span<const std::uint8_t> bytes, bool& valid) {
    const std::lock_guard lock(reservation_mutex);
    const auto start = reinterpret_cast<std::uintptr_t>(bytes.data());
    reservations.push_back({start, start + bytes.size(), &valid});
    reservation_count = reservations.size();
}

void unreserve(bool& valid) {
    const std::lock_guard lock(reservation_mutex);
    std::erase_if(reservations, [&](const Reservation& r) { return r.valid == &valid; });
    reservation_count = reservations.size();
}

void notifyWrite(std::span<const std::uint8_t> bytes) noexcept {
    if (!reservation_count || bytes.empty()) return;
    const auto start = reinterpret_cast<std::uintptr_t>(bytes.data());
    const std::lock_guard lock(reservation_mutex);
    for (const auto& r : reservations) {
        if (r.begin < start + bytes.size() && start < r.end) *r.valid = false;
    }
}

struct MemoryBus::Region {
    MemoryRegionInfo info;
    std::vector<std::uint8_t> bytes;
    std::span<std::uint8_t> external;
    std::uint32_t alias_target{0};
    MmioDevice* device{nullptr};

    [[nodiscard]] std::uint64_t end() const noexcept { return static_cast<std::uint64_t>(info.base) + info.size; }
    [[nodiscard]] bool contains(const std::uint32_t address) const noexcept {
        return address >= info.base && static_cast<std::uint64_t>(address) < end();
    }
    [[nodiscard]] bool containsRange(const std::uint32_t address, const std::uint32_t size) const noexcept {
        return address >= info.base && static_cast<std::uint64_t>(address) + size <= end();
    }
    [[nodiscard]] bool backed() const noexcept {
        return info.kind == RegionKind::ram || info.kind == RegionKind::rom || info.kind == RegionKind::flash;
    }
    [[nodiscard]] bool nonExecutableRam() const noexcept { return info.kind == RegionKind::ram && !info.executable; }
    [[nodiscard]] std::uint8_t* data() noexcept { return external.empty() ? bytes.data() : external.data(); }
    [[nodiscard]] const std::uint8_t* data() const noexcept { return external.empty() ? bytes.data() : external.data(); }
    [[nodiscard]] bool canReadBacked(
        const std::uint32_t address, const std::uint32_t width, const bool fetch = false ) const noexcept {
        return backed() && info.readable && containsRange(address, width) && (!fetch || info.executable);
    }
    [[nodiscard]] bool canWriteBacked(const std::uint32_t address, const std::uint32_t width) const noexcept {
        return backed() && info.writable && containsRange(address, width);
    }
};

MemoryBus::MemoryBus() = default;
MemoryBus::~MemoryBus() = default;
MemoryBus::MemoryBus(MemoryBus&&) noexcept = default;
MemoryBus& MemoryBus::operator=(MemoryBus&&) noexcept = default;

void MemoryBus::setAccessWatchLog(const bool enabled) noexcept { access_watch_log_enabled_ = enabled; access_watch_log_.clear(); }

void MemoryBus::storeBackedBytes(
    Region& region, const std::uint32_t address, const std::uint32_t width, const std::uint64_t value ) noexcept {
    const std::size_t offset = address - region.info.base;
    notifyWrite({region.data() + offset, width});
    bool changed = false;
    for (std::uint32_t i = 0U; i < width; ++i) {
        const auto byte = static_cast<std::uint8_t>((value >> (i * 8U)) & 0xffU);
        if (region.data()[offset + i] != byte) { region.data()[offset + i] = byte; changed = true; }
    }
    if (changed) ++side_effect_generation_;
}

Result<void> MemoryBus::addRegion(std::unique_ptr<Region> region) {
    if (!validRange(region->info.base, region->info.size)) {
        return argumentError("memory region '" + region->info.name + "' has an empty or wrapping range");
    }
    const std::uint64_t begin = region->info.base;
    const std::uint64_t end = region->end();
    for (const auto& existing : regions_) {
        if (std::max(begin, static_cast<std::uint64_t>(existing->info.base))
            < std::min(end, existing->end())) {
            return argumentError("memory region '" + region->info.name + "' overlaps region '" + existing->info.name +
                                 "'");
        }
    }
    regions_.push_back(std::move(region));
    std::sort(regions_.begin(), regions_.end(), [](const auto& a, const auto& b) {
        return a->info.base < b->info.base;
    });
    ++execution_generation_;
    return {};
}

Result<void> MemoryBus::mapRam(
    const std::uint32_t base, const std::uint32_t size, std::string name, const bool executable ) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::ram, std::move(name), true, true, executable};
    if (validRange(base, size)) region->bytes.assign(size, 0U);
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapRam(
    const std::uint32_t base, const std::span<std::uint8_t> bytes, std::string name, const bool executable ) {
    if (bytes.size() > std::numeric_limits<std::uint32_t>::max()) {
        return argumentError("memory region '" + name + "' is too large");
    }
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{
        base, static_cast<std::uint32_t>(bytes.size()), RegionKind::ram, std::move(name), true, true, executable};
    region->external = bytes;
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapRom(
    const std::uint32_t base, const std::uint32_t size, std::string name, const bool executable ) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::rom, std::move(name), true, false, executable};
    if (validRange(base, size)) region->bytes.assign(size, 0xffU);
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapFlash(
    const std::uint32_t base, const std::uint32_t size, std::string name, const bool executable ) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::flash, std::move(name), true, true, executable};
    if (validRange(base, size)) region->bytes.assign(size, 0xffU);
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapAlias(
    const std::uint32_t alias_base, const std::uint32_t target_base, const std::uint32_t size, std::string name ) {
    if (!validRange(target_base, size)) {
        return argumentError("alias '" + name + "' has an empty or wrapping target range");
    }
    const Region* target = find(target_base);
    if (target == nullptr || !target->containsRange(target_base, size)) {
        return argumentError("alias '" + name + "' target range is not contained in one mapped region");
    }
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{
        alias_base, size, RegionKind::alias, std::move(name),
        target->info.readable, target->info.writable, target->info.executable,
    };
    region->alias_target = target_base;
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapMmio(
    const std::uint32_t base, const std::uint32_t size, MmioDevice& device, std::string name ) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::mmio, std::move(name), true, true, false};
    region->device = &device;
    return addRegion(std::move(region));
}

const MemoryBus::Region* MemoryBus::find(const std::uint32_t address) const {
    const auto next = std::upper_bound(regions_.begin(), regions_.end(), address,
        [](const std::uint32_t value, const auto& region) { return value < region->info.base; });
    if (next == regions_.begin()) return nullptr;
    const auto* region = std::prev(next)->get();
    return region->contains(address) ? region : nullptr;
}

MemoryBus::Region* MemoryBus::find(const std::uint32_t address) { return const_cast<Region*>(std::as_const(*this).find(address)); }

Result<void> MemoryBus::loadBytes(
    const std::uint32_t address, const std::span<const std::uint8_t> bytes ) {
    if (bytes.empty()) return {};
    if (bytes.size() > std::numeric_limits<std::uint32_t>::max() || !validRange(address, static_cast<std::uint32_t>(bytes.size()))) {
        return argumentError("load byte range wraps target address space");
    }
    Region* region = find(address);
    if (region == nullptr || !region->containsRange(address, static_cast<std::uint32_t>(bytes.size()))) {
        return argumentError("load byte range is not contained in one mapped region");
    }
    if (!region->backed()) {
        return argumentError("load bytes require directly backed RAM, ROM, or flash, not region '" + region->info.name +
                             "'");
    }
    const std::size_t offset = address - region->info.base;
    notifyWrite({region->data() + offset, bytes.size()});
    if (std::memcmp(region->data() + offset, bytes.data(), bytes.size()) != 0) {
        std::memcpy(region->data() + offset, bytes.data(), bytes.size());
        ++side_effect_generation_;
    }
    if (region->info.executable) ++execution_generation_;
    return {};
}

Result<void> MemoryBus::materialize(const elf::ElfImage& image) {
    for (const elf::ElfLoadSegment& segment : image.segments()) {
        if (segment.memory_size != 0U) {
            const Region* runtime = find(segment.virtual_address);
            if (runtime == nullptr || !runtime->containsRange(segment.virtual_address, segment.memory_size)) {
                return argumentError("ELF runtime segment is not contained in one mapped memory region");
            }
        }
        if (segment.file_size == 0U) continue;
        auto bytes = image.readLoadImage(segment.physical_address, segment.file_size);
        if (!bytes) return bytes.error();
        if (auto loaded = loadBytes(segment.physical_address, bytes.value()); !loaded) { return loaded.error(); }
    }
    return {};
}

AccessCost MemoryBus::accessCost(
    std::uint32_t address, const AccessSize size, const AccessType type, const Master master ) const {
    if (!validAccessSize(size) || (type != AccessType::data_read && type != AccessType::data_write)) { return {}; }
    const auto width = byteCount(size);
    const Region* region = find(address);
    for (std::uint32_t depth = 0U; region != nullptr && region->info.kind == RegionKind::alias; ++depth) {
        if (depth == maximum_alias_depth || !region->containsRange(address, width)) return {};
        address = region->alias_target + (address - region->info.base);
        region = find(address);
    }
    if (region == nullptr || !region->containsRange(address, width)) return {};
    const auto beats = ((address & 3U) + width + 3U) / 4U;
    AccessCost cost{beats - 1U};
    if (region->info.kind == RegionKind::flash) {
        cost.wait_states += beats * flash_data_latency_;
    } else if (region->info.kind == RegionKind::mmio && address >= 0x40000000U && address < 0x40020000U) {
        cost.bridge_cycles = beats;
        cost.posted = master == Master::cpu && type == AccessType::data_write;
    }
    return cost;
}

MemoryBus::DataTimingScope::DataTimingScope(MemoryBus& bus) noexcept : bus_(bus), previous_(std::exchange(bus_.cpu_data_cycles_, &cycles_)) {}

MemoryBus::DataTimingScope::~DataTimingScope() { bus_.cpu_data_cycles_ = previous_; }

void MemoryBus::chargeCpuData(
    const std::uint32_t address, const AccessSize size, const AccessContext& context ) const noexcept {
    if (cpu_data_cycles_ == nullptr || !context.cpu_data_access) return;
    const auto cost = accessCost(address, size, context.type, Master::cpu);
    if (!cost.posted) *cpu_data_cycles_ += cost.wait_states + cost.bridge_cycles;
}

bool MemoryBus::interceptsFlashStore(const Region& region, const AccessContext& context) const noexcept {
    return flash_program_hook_ && region.info.kind == RegionKind::flash
        && context.type == AccessType::data_write && (context.cpu_data_access || context.pc != 0U);
}

void MemoryBus::recordBackedWatchWrite(
    const Region& region, const std::uint32_t address, const std::uint32_t width, const std::uint64_t value, const AccessContext& context ) noexcept {
    const std::size_t offset = address - region.info.base;
    const auto old_value = detail::decodeLittleEndianBytes(region.data() + offset, width);
    const std::uint64_t mask = width >= 8U ? ~std::uint64_t{0} : (std::uint64_t{1} << (width * 8U)) - 1U;
    access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), true,
        context.pc, old_value, value & mask});
}

MemoryResult<std::uint64_t> MemoryBus::read(
    const std::uint32_t address, const AccessSize size, const AccessContext& context, const std::uint32_t alias_depth ) const {
    const std::uint32_t width = byteCount(size);
    if (!validRange(address, width)) {
        return makeFault(BusFaultReason::address_overflow, address, size, context, {},
            "memory read wraps target address space");
    }
    const Region* region = find(address);
    if (region == nullptr) { return makeFault(BusFaultReason::unmapped, address, size, context, {}, "read from unmapped memory"); }
    if (!region->containsRange(address, width)) {
        return makeFault(BusFaultReason::cross_region, address, size, context, region->info.name,
            "memory read crosses a region boundary");
    }
    if (!region->info.readable) {
        return makeFault(BusFaultReason::read_protected, address, size, context, region->info.name,
            "memory region is not readable");
    }
    if (context.type == AccessType::instruction_fetch && !region->info.executable) {
        return makeFault(BusFaultReason::execute_protected, address, size, context, region->info.name,
            "memory region is not executable");
    }
    if (region->info.kind == RegionKind::alias) {
        if (alias_depth >= maximum_alias_depth) {
            return makeFault(BusFaultReason::alias_cycle, address, size, context, region->info.name,
                "alias translation exceeded its recursion limit");
        }
        return read(region->alias_target + (address - region->info.base), size, context, alias_depth + 1U);
    }
    if (region->info.kind == RegionKind::mmio) {
        const std::uint32_t offset = address - region->info.base;
        if (trap_shared_mmio_ && region->device->domain(offset, size) == MmioDomain::shared) {
            return makeFault(BusFaultReason::synchronization_required, address, size, context,
                region->info.name, "MMIO access requires coordinator synchronization");
        }
        ++side_effect_generation_;
        ++mmio_generation_;
        auto result = region->device->read(offset, size, context);
        if (!result && result.fault().region.empty()) result.fault().region = region->info.name;
        if (result) {
            result.value() &= accessWidthMask(size);
            chargeCpuData(address, size, context);
            if (watchingGuest(context) && context.type == AccessType::data_read) {
                access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), false,
                    context.pc, result.value(), result.value()});
            }
        }
        return result;
    }

    chargeCpuData(address, size, context);
    const std::size_t offset = address - region->info.base;
    const std::uint64_t value = detail::decodeLittleEndianBytes(region->data() + offset, width);
    if (watchingGuest(context) && context.type == AccessType::data_read) {
        access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), false, context.pc, value, value});
    }
    return value;
}

MemoryResult<std::uint64_t> MemoryBus::write(
    const std::uint32_t address, const AccessSize size, const std::uint64_t value, const AccessContext& context, const std::uint32_t alias_depth ) {
    const std::uint32_t width = byteCount(size);
    if (!validRange(address, width)) {
        return makeFault(BusFaultReason::address_overflow, address, size, context, {},
            "memory write wraps target address space");
    }
    Region* region = find(address);
    if (region == nullptr) { return makeFault(BusFaultReason::unmapped, address, size, context, {}, "write to unmapped memory"); }
    if (!region->containsRange(address, width)) {
        return makeFault(BusFaultReason::cross_region, address, size, context, region->info.name,
            "memory write crosses a region boundary");
    }
    if (region->info.kind == RegionKind::alias) {
        if (alias_depth >= maximum_alias_depth) {
            return makeFault(BusFaultReason::alias_cycle, address, size, context, region->info.name,
                "alias translation exceeded its recursion limit");
        }
        return write(region->alias_target + (address - region->info.base), size, value, context, alias_depth + 1U);
    }
    if (!region->info.writable) {
        return makeFault(BusFaultReason::write_protected, address, size, context, region->info.name,
            "memory region is not writable");
    }
    if (region->info.kind == RegionKind::mmio) {
        const std::uint32_t offset = address - region->info.base;
        if (trap_shared_mmio_ && region->device->domain(offset, size) == MmioDomain::shared) {
            return makeFault(BusFaultReason::synchronization_required, address, size, context,
                region->info.name, "MMIO access requires coordinator synchronization");
        }
        ++side_effect_generation_;
        ++mmio_generation_;
        auto result = region->device->write(offset, size, value & accessWidthMask(size), context);
        if (!result && result.fault().region.empty()) result.fault().region = region->info.name;
        if (result) {
            chargeCpuData(address, size, context);
            if (watchingGuest(context)) {
                access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), true,
                    context.pc, std::nullopt, value & accessWidthMask(size)});
            }
        }
        return result;
    }

    chargeCpuData(address, size, context);
    if (watchingGuest(context)) recordBackedWatchWrite(*region, address, width, value, context);
    if (interceptsFlashStore(*region, context)) {
        ++side_effect_generation_;
        flash_program_hook_(address, size, value & accessWidthMask(size));
        return std::uint64_t{0};
    }
    storeBackedBytes(*region, address, width, value);
    if (region->info.executable) ++execution_generation_;
    return std::uint64_t{0};
}

MemoryResult<std::uint8_t> MemoryBus::read8(const std::uint32_t address, const AccessContext context) const {
    auto r = read(address, AccessSize::byte, context, 0U);
    return r ? MemoryResult<std::uint8_t>{static_cast<std::uint8_t>(r.value())} : MemoryResult<std::uint8_t>{r.fault()};
}
MemoryResult<std::uint16_t> MemoryBus::read16(const std::uint32_t address, const AccessContext context) const {
    auto r = read(address, AccessSize::halfword, context, 0U);
    return r ? MemoryResult<std::uint16_t>{static_cast<std::uint16_t>(r.value())} : MemoryResult<std::uint16_t>{r.fault()};
}
MemoryResult<std::uint32_t> MemoryBus::read32(const std::uint32_t address, const AccessContext context) const {
    auto r = read(address, AccessSize::word, context, 0U);
    return r ? MemoryResult<std::uint32_t>{static_cast<std::uint32_t>(r.value())} : MemoryResult<std::uint32_t>{r.fault()};
}
MemoryResult<std::uint64_t> MemoryBus::read64(const std::uint32_t address, const AccessContext context) const {
    return read(address, AccessSize::doubleword, context, 0U);
}
MemoryResult<std::uint64_t> MemoryBus::write8(const std::uint32_t address, const std::uint8_t value, const AccessContext context) {
    return write(address, AccessSize::byte, value, context, 0U);
}
MemoryResult<std::uint64_t> MemoryBus::write16(const std::uint32_t address, const std::uint16_t value, const AccessContext context) {
    return write(address, AccessSize::halfword, value, context, 0U);
}
MemoryResult<std::uint64_t> MemoryBus::write32(const std::uint32_t address, const std::uint32_t value, const AccessContext context) {
    return write(address, AccessSize::word, value, context, 0U);
}
MemoryResult<std::uint64_t> MemoryBus::write64(const std::uint32_t address, const std::uint64_t value, const AccessContext context) {
    return write(address, AccessSize::doubleword, value, context, 0U);
}

bool MemoryBus::tryFastRead(
    const std::uint32_t address, const AccessSize size, std::uint64_t& value_out, const AccessContext context ) const noexcept {
    const std::uint32_t width = byteCount(size);
    if (!validRange(address, width)) return false;
    const Region* region = find(address);
    if (region == nullptr || !region->canReadBacked(address, width, context.type == AccessType::instruction_fetch)) { return false; }
    chargeCpuData(address, size, context);
    const std::size_t offset = address - region->info.base;
    value_out = detail::decodeLittleEndianBytes(region->data() + offset, width);
    if (watchingGuest(context) && context.type == AccessType::data_read) {
        access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), false, context.pc, value_out, value_out});
    }
    return true;
}

bool MemoryBus::tryFastRead32(
    const std::uint32_t address, std::uint32_t& value_out, const AccessContext context ) const noexcept {
    std::uint64_t wide = 0U;
    if (!tryFastRead(address, AccessSize::word, wide, context)) return false;
    value_out = static_cast<std::uint32_t>(wide);
    return true;
}

bool MemoryBus::tryFastWrite(
    const std::uint32_t address, const AccessSize size, const std::uint64_t value, const AccessContext context ) noexcept {
    const std::uint32_t width = byteCount(size);
    if (!validRange(address, width)) return false;
    Region* region = find(address);
    if (region == nullptr || !region->canWriteBacked(address, width) || interceptsFlashStore(*region, context)) { return false; }
    chargeCpuData(address, size, context);
    if (watchingGuest(context)) recordBackedWatchWrite(*region, address, width, value, context);
    storeBackedBytes(*region, address, width, value);
    if (region->info.executable) ++execution_generation_;
    return true;
}

bool MemoryBus::tryFastWrite32(
    const std::uint32_t address, const std::uint32_t value, const AccessContext context ) noexcept {
    return tryFastWrite(address, AccessSize::word, value, context);
}

bool MemoryBus::isBackedRange(
    const std::uint32_t address, const std::uint32_t size, const bool is_store ) const noexcept {
    if (!validRange(address, size)) return false;
    const Region* region = find(address);
    if (region == nullptr) return false;
    return is_store ? region->canWriteBacked(address, size) : region->canReadBacked(address, size);
}

bool MemoryBus::directReadWindow(const std::uint32_t probe, DirectReadWindow& out) const noexcept {
    return borrowReadWindow(probe, out, false);
}

bool MemoryBus::directFetchWindow(const std::uint32_t probe, DirectReadWindow& out) const noexcept {
    return borrowReadWindow(probe, out, true);
}

bool MemoryBus::borrowReadWindow(
    const std::uint32_t probe, DirectReadWindow& out, const bool fetch ) const noexcept {
    if (access_watch_log_enabled_) return false;
    const Region* const region = find(probe);
    if (region == nullptr || !region->canReadBacked(probe, fetch ? 2U : 1U, fetch)) return false;
    out = {region->data(), region->info.base, region->info.size};
    return true;
}

bool MemoryBus::directWriteWindow(const std::uint32_t probe, DirectWriteWindow& out) noexcept {
    if constexpr (std::endian::native != std::endian::little) return false;
    if (access_watch_log_enabled_) return false;
    auto* const region = find(probe);
    if (region == nullptr || !region->nonExecutableRam() || !region->info.writable) return false;
    out = {region->data(), region->info.base, region->info.size};
    return true;
}

std::vector<MemoryRegionInfo> MemoryBus::regions() const {
    std::vector<MemoryRegionInfo> result;
    result.reserve(regions_.size());
    for (const auto& region : regions_) result.push_back(region->info);
    return result;
}

bool MemoryBus::containsWritableRange(const std::uint32_t address, const std::uint64_t size) const noexcept {
    if (size == 0U || size > std::numeric_limits<std::uint32_t>::max()) return false;
    const auto width = static_cast<std::uint32_t>(size);
    if (!validRange(address, width)) return false;
    const Region* region = find(address);
    for (std::uint32_t depth = 0U; region != nullptr && region->info.kind == RegionKind::alias; ++depth) {
        if (depth == maximum_alias_depth || !region->containsRange(address, width)) return false;
        region = find(region->alias_target + (address - region->info.base));
    }
    return region != nullptr && region->info.kind != RegionKind::mmio && region->info.writable && region->containsRange(address, width);
}

bool MemoryBus::containsWritableRamRange(const std::uint32_t address, const std::uint64_t size) const noexcept {
    if (size == 0U || size > std::numeric_limits<std::uint32_t>::max()) return false;
    const auto width = static_cast<std::uint32_t>(size);
    if (!validRange(address, width)) return false;
    const Region* region = find(address);
    return region != nullptr && region->info.kind == RegionKind::ram && region->info.writable && region->containsRange(address, width);
}

bool MemoryBus::isMmioRange(const std::uint32_t address, const std::uint32_t size) const noexcept {
    if (!validRange(address, size)) return false;
    const Region* region = find(address);
    return region != nullptr && region->info.kind == RegionKind::mmio && region->containsRange(address, size);
}

bool MemoryBus::isMmioDeviceRange(
    const std::uint32_t address, const std::uint32_t size, const MmioDevice& device, const std::uint32_t expected_offset ) const noexcept {
    if (!validRange(address, size)) return false;
    const Region* region = find(address);
    return region != nullptr && region->info.kind == RegionKind::mmio && region->device == &device && region->containsRange(address, size)
        && address - region->info.base == expected_offset;
}
} // namespace fil::mem
