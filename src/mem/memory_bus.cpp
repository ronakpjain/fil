#include "fil/mem/memory_bus.hpp"

#include "fil/elf/elf_loader.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <limits>

namespace fil::mem {
namespace {

constexpr std::uint32_t maximum_alias_depth = 8;

constexpr std::array<std::uint8_t, 2> footprintBitIndices(const std::uint32_t address) noexcept {
    const std::uint32_t word = address >> 2U;
    // Multiplicative hashing uses the high bits: selecting low bits creates
    // deterministic aliases for every 1 KiB of SRAM. Keep collection cheap
    // enough for every guest memory access, rather than fully avalanching twice.
    const auto first = word * 0x9e3779b1U;
    const auto second = (word ^ (word >> 16U)) * 0x85ebca6bU;
    return {static_cast<std::uint8_t>(first >> 24U),
        static_cast<std::uint8_t>(second >> 24U)};
}

/** @brief Checks a nonempty target range without 32-bit wraparound. */
bool validRange(const std::uint32_t base, const std::uint32_t size) {
    return size != 0 && base <= std::numeric_limits<std::uint32_t>::max() - (size - 1U);
}

/** @brief Creates a map-construction error. */
Error mapError(std::string message) {
    return Error{ErrorCategory::invalid_argument, std::move(message), std::nullopt};
}

/** @brief Creates a structured bus fault for one access. */
BusFault makeFault(
    const BusFaultReason reason,
    const std::uint32_t address,
    const AccessSize size,
    const AccessContext& context,
    std::string region,
    std::string message
) {
    return BusFault{reason, address, size, context, std::move(region), std::move(message)};
}

std::uint32_t loadBackedWord(const std::uint8_t* bytes) noexcept {
    if constexpr (std::endian::native == std::endian::big) {
        return static_cast<std::uint32_t>(detail::decodeLittleEndianBytes(bytes, sizeof(std::uint32_t)));
    }
    std::uint32_t value;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

} // namespace

struct MemoryBus::Region {
    MemoryRegionInfo info;
    std::vector<std::uint8_t> bytes;
    std::uint32_t alias_target{0};
    MmioDevice* device{nullptr};

    /** @brief Gets the first address after this region in widened arithmetic. */
    [[nodiscard]] std::uint64_t end() const {
        return static_cast<std::uint64_t>(info.base) + info.size;
    }

    /** @brief Tests whether one address lies in this region. */
    [[nodiscard]] bool contains(const std::uint32_t address) const {
        return address >= info.base && static_cast<std::uint64_t>(address) < end();
    }

    /** @brief Tests whether an entire non-wrapping range lies in this region. */
    [[nodiscard]] bool containsRange(const std::uint32_t address, const std::uint32_t size) const {
        return address >= info.base
            && static_cast<std::uint64_t>(address) + size <= end();
    }

    [[nodiscard]] bool backed() const noexcept {
        return info.kind == RegionKind::ram || info.kind == RegionKind::rom || info.kind == RegionKind::flash;
    }

    [[nodiscard]] bool nonExecutableRam() const noexcept {
        return info.kind == RegionKind::ram && !info.executable;
    }

    [[nodiscard]] bool canReadBacked(const std::uint32_t address, const std::uint32_t width,
                                     const bool fetch = false) const noexcept {
        return backed() && info.readable && containsRange(address, width) && (!fetch || info.executable);
    }

    [[nodiscard]] bool canWriteBacked(const std::uint32_t address, const std::uint32_t width,
                                      const bool restrict_to_ram) const noexcept {
        return backed() && info.writable && containsRange(address, width)
            && (!restrict_to_ram || nonExecutableRam());
    }
};

MemoryBus::MemoryBus() = default;
MemoryBus::~MemoryBus() = default;
MemoryBus::MemoryBus(MemoryBus&&) noexcept = default;
MemoryBus& MemoryBus::operator=(MemoryBus&&) noexcept = default;

MemoryBus::TrackingScope::TrackingScope(
    MemoryBus& bus, const bool read_footprints, const bool write_journal
) noexcept
    : bus_(bus), previous_read_footprints_(bus.readFootprintTracking()),
      previous_write_journal_(bus.writeJournalTracking()) {
    bus_.setReadFootprintTracking(read_footprints);
    bus_.setWriteJournalTracking(write_journal);
}

MemoryBus::TrackingScope::~TrackingScope() {
    bus_.setWriteJournalTracking(previous_write_journal_);
    bus_.setReadFootprintTracking(previous_read_footprints_);
}

MemoryBus::StoreFootprintScope::StoreFootprintScope(MemoryBus& bus) noexcept
    : bus_(bus), previous_(bus.store_footprint_tracking_) {
    bus_.store_footprint_tracking_ = true;
}

MemoryBus::StoreFootprintScope::~StoreFootprintScope() {
    bus_.store_footprint_tracking_ = previous_;
}

void MemoryBus::setReadFootprintTracking(const bool enabled) noexcept {
    if (read_footprint_tracking_ == enabled) return;
    read_footprint_tracking_ = enabled;
    read_footprint_ = ReadFootprint{};
    read_footprint_.complete = enabled;
}

void MemoryBus::setAccessWatchLog(const bool enabled) noexcept {
    access_watch_log_enabled_ = enabled;
    access_watch_log_.clear();
}

void MemoryBus::setWriteJournalTracking(const bool enabled) noexcept {
    if (write_journal_tracking_ == enabled) return;
    write_journal_tracking_ = enabled;
    ++journal_generation_;
}

void MemoryBus::recordMutation(
    const std::uint32_t address, const std::uint8_t old_value, const bool external
) noexcept {
    ++mutation_sequence_;
    if (write_journal_tracking_) {
        mutation_journal_[(mutation_sequence_ - 1U) % mutation_journal_capacity] =
            BackedMutation{address, old_value, external};
    }
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((always_inline))
#endif
inline void MemoryBus::storeBackedBytes(Region& region, const std::uint32_t address,
    const std::uint32_t width, const std::uint64_t value, const bool external) noexcept {
    const std::size_t offset = address - region.info.base;
    for (std::uint32_t index = 0; index < width; ++index) {
        const auto byte = static_cast<std::uint8_t>(value >> (index * 8U));
        auto& stored = region.bytes[offset + index];
        if (stored == byte) continue;
        recordMutation(address + index, stored, external);
        ++side_effect_generation_;
        stored = byte;
    }
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((always_inline))
#endif
inline bool MemoryBus::storeBackedWord(
    Region& region, const std::size_t offset, const std::uint32_t value,
    const bool external
) noexcept {
    if constexpr (std::endian::native == std::endian::little) {
        std::uint32_t old_value = 0U;
        std::memcpy(&old_value, region.bytes.data() + offset, sizeof(old_value));
        if (old_value == value) return true;
        const auto difference = old_value ^ value;
        std::uint64_t changed_bytes;
        if (write_journal_tracking_) {
            // Fixed lane positions avoid bit propagation, CTZ and variable
            // shifts in the journaled path. Byte order and partial rollback
            // checkpoints remain identical to four checked byte stores.
            auto sequence = mutation_sequence_;
            const auto address = region.info.base + static_cast<std::uint32_t>(offset);
            const auto record_lane = [&](const std::uint32_t shift) {
                if ((difference & (0xffU << shift)) == 0U) return;
                mutation_journal_[sequence % mutation_journal_capacity] = BackedMutation{
                    address + shift / 8U, static_cast<std::uint8_t>(old_value >> shift), external};
                ++sequence;
            };
            record_lane(0U); record_lane(8U); record_lane(16U); record_lane(24U);
            changed_bytes = sequence - mutation_sequence_;
            mutation_sequence_ = sequence;
        } else {
            auto changed = difference;
            changed |= changed >> 4U;
            changed |= changed >> 2U;
            changed |= changed >> 1U;
            changed &= 0x01010101U;
            changed_bytes = (changed * 0x01010101U) >> 24U;
            mutation_sequence_ += changed_bytes;
        }
        std::memcpy(region.bytes.data() + offset, &value, sizeof(value));
        side_effect_generation_ += changed_bytes;
        return true;
    }
    return false;
}

Result<void> MemoryBus::addRegion(std::unique_ptr<Region> region) {
    if (!validRange(region->info.base, region->info.size)) {
        return mapError("memory region '" + region->info.name + "' has an empty or wrapping range");
    }

    const std::uint64_t candidate_begin = region->info.base;
    const std::uint64_t candidate_end = region->end();
    for (const auto& existing : regions_) {
        const std::uint64_t overlap_begin = std::max(candidate_begin, static_cast<std::uint64_t>(existing->info.base));
        const std::uint64_t overlap_end = std::min(candidate_end, existing->end());
        if (overlap_begin < overlap_end) {
            return mapError(
                "memory region '" + region->info.name + "' overlaps region '" + existing->info.name + "'"
            );
        }
    }

    regions_.push_back(std::move(region));
    std::sort(regions_.begin(), regions_.end(), [](const auto& left, const auto& right) {
        return left->info.base < right->info.base;
    });
    ++execution_generation_;
    return {};
}

Result<void> MemoryBus::mapRam(
    const std::uint32_t base,
    const std::uint32_t size,
    std::string name,
    const bool executable
) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::ram, std::move(name), true, true, executable};
    if (validRange(base, size)) {
        region->bytes.assign(size, 0);
    }
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapRom(
    const std::uint32_t base,
    const std::uint32_t size,
    std::string name,
    const bool executable
) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::rom, std::move(name), true, false, executable};
    if (validRange(base, size)) {
        region->bytes.assign(size, 0xffU);
    }
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapFlash(
    const std::uint32_t base,
    const std::uint32_t size,
    std::string name,
    const bool executable
) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::flash, std::move(name), true, true, executable};
    if (validRange(base, size)) {
        region->bytes.assign(size, 0xffU);
    }
    return addRegion(std::move(region));
}

Result<void> MemoryBus::mapAlias(
    const std::uint32_t alias_base,
    const std::uint32_t target_base,
    const std::uint32_t size,
    std::string name
) {
    if (!validRange(target_base, size)) {
        return mapError("alias '" + name + "' has an empty or wrapping target range");
    }
    const Region* target = find(target_base);
    if (target == nullptr || !target->containsRange(target_base, size)) {
        return mapError("alias '" + name + "' target range is not contained in one mapped region");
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
    const std::uint32_t base,
    const std::uint32_t size,
    MmioDevice& device,
    std::string name
) {
    auto region = std::make_unique<Region>();
    region->info = MemoryRegionInfo{base, size, RegionKind::mmio, std::move(name), true, true, false};
    region->device = &device;
    return addRegion(std::move(region));
}

const MemoryBus::Region* MemoryBus::find(const std::uint32_t address) const {
    const auto next = std::upper_bound(regions_.begin(), regions_.end(), address,
        [](std::uint32_t value, const auto& region) { return value < region->info.base; });
    if (next == regions_.begin()) return nullptr;
    const auto* region = std::prev(next)->get();
    return region->contains(address) ? region : nullptr;
}

MemoryBus::Region* MemoryBus::find(const std::uint32_t address) {
    return const_cast<Region*>(std::as_const(*this).find(address));
}

Result<void> MemoryBus::loadBytes(
    const std::uint32_t address,
    const std::span<const std::uint8_t> bytes
) {
    if (bytes.empty()) {
        return {};
    }
    if (bytes.size() > std::numeric_limits<std::uint32_t>::max()
        || !validRange(address, static_cast<std::uint32_t>(bytes.size()))) {
        return mapError("load byte range wraps target address space");
    }
    Region* region = find(address);
    if (region == nullptr || !region->containsRange(address, static_cast<std::uint32_t>(bytes.size()))) {
        return mapError("load byte range is not contained in one mapped region");
    }
    if (!region->backed()) {
        return mapError("load bytes require directly backed RAM, ROM, or flash, not region '" + region->info.name + "'");
    }
    const std::size_t offset = address - region->info.base;
    for (std::size_t index = 0; index < bytes.size(); ++index) {
        if (region->bytes[offset + index] != bytes[index]) {
            recordMutation(address + static_cast<std::uint32_t>(index),
                region->bytes[offset + index], true);
            ++side_effect_generation_;
        }
    }
    std::copy(bytes.begin(), bytes.end(), region->bytes.begin() + static_cast<std::ptrdiff_t>(offset));
    if (region->info.executable) {
        ++execution_generation_;
    }
    return {};
}

Result<void> MemoryBus::materialize(const elf::ElfImage& image) {
    for (const elf::ElfLoadSegment& segment : image.segments()) {
        if (segment.memory_size != 0) {
            const Region* runtime = find(segment.virtual_address);
            if (runtime == nullptr || !runtime->containsRange(segment.virtual_address, segment.memory_size)) {
                return mapError("ELF runtime segment is not contained in one mapped memory region");
            }
        }
        if (segment.file_size == 0) {
            continue;
        }
        auto bytes = image.readLoadImage(segment.physical_address, segment.file_size);
        if (!bytes) {
            return bytes.error();
        }
        auto loaded = loadBytes(segment.physical_address, bytes.value());
        if (!loaded) {
            return loaded.error();
        }
    }
    return {};
}

bool MemoryBus::directMmioReadWord(const std::uint32_t address, DirectMmioReadWord& out,
    DirectMmioEffects& effects) noexcept {
    if ((address & 3U) != 0U || !validRange(address, 4U) || mmioTrapping()) return false;
    const auto* region = find(address);
    if (region == nullptr || region->info.kind != RegionKind::mmio || !region->info.readable
        || !region->containsRange(address, 4U)) return false;
    const auto* value = region->device->directReadWord(address - region->info.base);
    if (value == nullptr || (reinterpret_cast<std::uintptr_t>(value) >> (sizeof(std::uintptr_t) * 8U - 1U)) != 0U)
        return false;
    out = {value, address};
    effects = {&mmio_generation_, &side_effect_generation_};
    return true;
}

bool MemoryBus::directMmioWriteWord(const std::uint32_t address, DirectMmioWriteWord& out,
    DirectMmioEffects& effects) noexcept {
    if ((address & 3U) != 0U || !validRange(address, 4U) || mmioTrapping() || reversible_ram_only_) return false;
    const auto* region = find(address);
    if (region == nullptr || region->info.kind != RegionKind::mmio || !region->info.writable
        || !region->containsRange(address, 4U)) return false;
    const auto operation = region->device->directWriteWord(address - region->info.base);
    if (operation.execute == nullptr) return false;
    out = {operation, address}; effects = {&mmio_generation_, &side_effect_generation_};
    return true;
}

AccessCost MemoryBus::accessCost(
    std::uint32_t address, const AccessSize size, const AccessType type, const Master master
) const {
    // Fetch costs are accounted separately by the instruction-side timing model.
    if (!validAccessSize(size) || (type != AccessType::data_read && type != AccessType::data_write)) {
        return {};
    }

    const auto width = byteCount(size);
    const Region* region = find(address);
    for (std::uint32_t depth = 0; region != nullptr && region->info.kind == RegionKind::alias; ++depth) {
        if (depth == maximum_alias_depth || !region->containsRange(address, width)) return {};
        address = region->alias_target + (address - region->info.base);
        region = find(address);
    }
    if (region == nullptr || !region->containsRange(address, width)) return {};

    const auto beats = ((address & 3U) + width + 3U) / 4U;
    AccessCost cost{beats - 1U};
    if (region->info.kind == RegionKind::flash) {
        cost.wait_states += beats * flash_data_latency_;
    } else if (region->info.kind == RegionKind::mmio
               && address >= 0x40000000U && address < 0x40020000U) {
        // STM32G4 APB1/APB2 window. AHB peripherals start at 0x40020000.
        cost.bridge_cycles = beats;
        cost.posted = master == Master::cpu && type == AccessType::data_write;
    }
    return cost;
}

MemoryBus::DataTimingScope::DataTimingScope(MemoryBus& bus) noexcept
    : bus_(bus), previous_(std::exchange(bus_.cpu_data_cycles_, &cycles_)) {}

MemoryBus::DataTimingScope::~DataTimingScope() {
    bus_.cpu_data_cycles_ = previous_;
}

void MemoryBus::chargeCpuData(
    const std::uint32_t address, const AccessSize size, const AccessContext& context
) const noexcept {
    if (cpu_data_cycles_ == nullptr || !context.cpu_data_access) return;
    const auto cost = accessCost(address, size, context.type, Master::cpu);
    if (!cost.posted) *cpu_data_cycles_ += cost.wait_states + cost.bridge_cycles;
}

bool MemoryBus::interceptsFlashStore(const Region& region, const AccessContext& context) const noexcept {
    return flash_program_hook_ && region.info.kind == RegionKind::flash
        && context.type == AccessType::data_write && (context.cpu_data_access || context.pc != 0U);
}

MemoryResult<std::uint64_t> MemoryBus::read(
    const std::uint32_t address,
    const AccessSize size,
    const AccessContext& context,
    const std::uint32_t alias_depth
) const {
    const std::uint32_t width = byteCount(size);
    if (!validRange(address, width)) {
        return makeFault(
            BusFaultReason::address_overflow, address, size, context, {},
            "memory read wraps target address space"
        );
    }
    const Region* region = find(address);
    if (region == nullptr) {
        return makeFault(BusFaultReason::unmapped, address, size, context, {}, "read from unmapped memory");
    }
    if (!region->containsRange(address, width)) {
        return makeFault(
            BusFaultReason::cross_region, address, size, context, region->info.name,
            "memory read crosses a region boundary"
        );
    }
    if (!region->info.readable) {
        return makeFault(
            BusFaultReason::read_protected, address, size, context, region->info.name,
            "memory region is not readable"
        );
    }
    if (context.type == AccessType::instruction_fetch && !region->info.executable) {
        return makeFault(
            BusFaultReason::execute_protected, address, size, context, region->info.name,
            "memory region is not executable"
        );
    }

    if (region->info.kind == RegionKind::alias) {
        if (alias_depth >= maximum_alias_depth) {
            return makeFault(
                BusFaultReason::alias_cycle, address, size, context, region->info.name,
                "alias translation exceeded its recursion limit"
            );
        }
        const std::uint32_t translated = region->alias_target + (address - region->info.base);
        return read(translated, size, context, alias_depth + 1U);
    }
    if (region->info.kind == RegionKind::mmio) {
        const std::uint32_t offset = address - region->info.base;
        if (trap_all_mmio_ || (trap_shared_mmio_
            && region->device->domain(offset, size) == MmioDomain::shared)) {
            return makeFault(
                BusFaultReason::synchronization_required, address, size, context,
                region->info.name, "MMIO access requires coordinator synchronization"
            );
        }
        ++side_effect_generation_;
        ++mmio_generation_;
        auto result = region->device->read(offset, size, context);
        if (!result && result.fault().region.empty()) {
            result.fault().region = region->info.name;
        }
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

    if (context.type == AccessType::data_read && context.pc != 0U) {
        addAccessFootprint(address, width);
    }
    chargeCpuData(address, size, context);
    const std::size_t offset = address - region->info.base;
    std::uint64_t value = 0;
    for (std::uint32_t index = 0; index < width; ++index) {
        value |= static_cast<std::uint64_t>(region->bytes[offset + index]) << (index * 8U);
    }
    if (watchingGuest(context) && context.type == AccessType::data_read) {
        access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), false, context.pc, value, value});
    }
    return value;
}

MemoryResult<std::uint64_t> MemoryBus::write(
    const std::uint32_t address,
    const AccessSize size,
    const std::uint64_t value,
    const AccessContext& context,
    const std::uint32_t alias_depth
) {
    const std::uint32_t width = byteCount(size);
    if (!validRange(address, width)) {
        return makeFault(
            BusFaultReason::address_overflow, address, size, context, {},
            "memory write wraps target address space"
        );
    }
    Region* region = find(address);
    if (region == nullptr) {
        return makeFault(BusFaultReason::unmapped, address, size, context, {}, "write to unmapped memory");
    }
    if (!region->containsRange(address, width)) {
        return makeFault(
            BusFaultReason::cross_region, address, size, context, region->info.name,
            "memory write crosses a region boundary"
        );
    }
    if (region->info.kind == RegionKind::alias) {
        if (alias_depth >= maximum_alias_depth) {
            return makeFault(
                BusFaultReason::alias_cycle, address, size, context, region->info.name,
                "alias translation exceeded its recursion limit"
            );
        }
        const std::uint32_t translated = region->alias_target + (address - region->info.base);
        return write(translated, size, value, context, alias_depth + 1U);
    }
    if (!region->info.writable) {
        return makeFault(
            BusFaultReason::write_protected, address, size, context, region->info.name,
            "memory region is not writable"
        );
    }
    if (reversible_ram_only_ && !region->nonExecutableRam()) {
        return makeFault(
            BusFaultReason::synchronization_required, address, size, context,
            region->info.name, "store requires coordinator synchronization outside reversible RAM"
        );
    }
    if (region->info.kind == RegionKind::mmio) {
        const std::uint32_t offset = address - region->info.base;
        if (trap_all_mmio_ || (trap_shared_mmio_
            && region->device->domain(offset, size) == MmioDomain::shared)) {
            return makeFault(
                BusFaultReason::synchronization_required, address, size, context,
                region->info.name, "MMIO access requires coordinator synchronization"
            );
        }
        const bool watch = watchingGuest(context);
        std::optional<std::uint64_t> old_value;
        if (watch && width <= 4U && (offset & 3U) + width <= 4U) {
            if (const auto* word = region->device->directReadWord(offset & ~3U)) {
                old_value = (*word >> ((offset & 3U) * 8U)) & accessWidthMask(size);
            }
        }
        ++side_effect_generation_;
        ++mmio_generation_;
        auto result = region->device->write(
            offset, size, value & accessWidthMask(size), context
        );
        if (!result && result.fault().region.empty()) {
            result.fault().region = region->info.name;
        }
        if (result) chargeCpuData(address, size, context);
        if (result && watch) {
            access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), true,
                context.pc, old_value, value & accessWidthMask(size)});
        }
        return result;
    }

    addStoreFootprint(address, width, context);
    chargeCpuData(address, size, context);
    if (watchingGuest(context)) recordBackedWatchWrite(*region, address, width, value, context);
    if (interceptsFlashStore(*region, context)) {
        ++side_effect_generation_;
        flash_program_hook_(address, size, value & accessWidthMask(size));
        return std::uint64_t{0};
    }
    storeBackedBytes(*region, address, width, value, context.pc == 0U);
    if (region->info.executable) {
        ++execution_generation_;
    }
    return std::uint64_t{0};
}

MemoryResult<std::uint8_t> MemoryBus::read8(
    const std::uint32_t address,
    const AccessContext context
) const {
    std::uint64_t value = 0U;
    if (tryFastRead(address, AccessSize::byte, value, context)) {
        return static_cast<std::uint8_t>(value);
    }
    auto result = read(address, AccessSize::byte, context, 0);
    if (!result) return result.fault();
    return static_cast<std::uint8_t>(result.value());
}

MemoryResult<std::uint16_t> MemoryBus::read16(
    const std::uint32_t address,
    const AccessContext context
) const {
    std::uint64_t value = 0U;
    if (tryFastRead(address, AccessSize::halfword, value, context)) {
        return static_cast<std::uint16_t>(value);
    }
    auto result = read(address, AccessSize::halfword, context, 0);
    if (!result) return result.fault();
    return static_cast<std::uint16_t>(result.value());
}

MemoryResult<std::uint32_t> MemoryBus::read32(
    const std::uint32_t address,
    const AccessContext context
) const {
    std::uint32_t value = 0U;
    if (tryFastRead32(address, value, context)) return value;

    auto result = read(address, AccessSize::word, context, 0);
    if (!result) return result.fault();
    return static_cast<std::uint32_t>(result.value());
}

bool MemoryBus::isMmioRange(
    const std::uint32_t address, const std::uint32_t size
) const noexcept {
    if (size == 0U) return false;
    const Region* region = find(address);
    return region != nullptr && region->info.kind == RegionKind::mmio
        && region->containsRange(address, size);
}

MemoryResult<std::uint64_t> MemoryBus::readMmioChecked(
    const std::uint32_t address, const AccessSize size, const AccessContext& context
) {
    // The reversible-span flags keep speculative RAM kernels off peripherals.
    // A committed span calls this only after establishing the exact guest time,
    // so the real access must proceed.
    const bool trap = trap_all_mmio_;
    const bool reversible = reversible_ram_only_;
    trap_all_mmio_ = false;
    reversible_ram_only_ = false;
    auto result = read(address, size, context, 0U);
    trap_all_mmio_ = trap;
    reversible_ram_only_ = reversible;
    return result;
}

MemoryResult<std::uint64_t> MemoryBus::writeMmioChecked(
    const std::uint32_t address, const AccessSize size, const std::uint64_t value,
    const AccessContext& context
) {
    const bool trap = trap_all_mmio_;
    const bool reversible = reversible_ram_only_;
    trap_all_mmio_ = false;
    reversible_ram_only_ = false;
    auto result = write(address, size, value, context, 0U);
    trap_all_mmio_ = trap;
    reversible_ram_only_ = reversible;
    return result;
}

MemoryResult<std::uint64_t> MemoryBus::read64(
    const std::uint32_t address,
    const AccessContext context
) const {
    return read(address, AccessSize::doubleword, context, 0);
}

MemoryResult<std::uint64_t> MemoryBus::write8(
    const std::uint32_t address,
    const std::uint8_t value,
    const AccessContext context
) {
    if (tryFastWrite(address, AccessSize::byte, value, context)) return std::uint64_t{0};
    return write(address, AccessSize::byte, value, context, 0);
}

MemoryResult<std::uint64_t> MemoryBus::write16(
    const std::uint32_t address,
    const std::uint16_t value,
    const AccessContext context
) {
    if (tryFastWrite(address, AccessSize::halfword, value, context)) return std::uint64_t{0};
    return write(address, AccessSize::halfword, value, context, 0);
}

MemoryResult<std::uint64_t> MemoryBus::write32(
    const std::uint32_t address,
    const std::uint32_t value,
    const AccessContext context
) {
    // Shared inline path with tryFastWrite32.
    if (tryFastWrite32(address, value, context)) return std::uint64_t{0};
    return write(address, AccessSize::word, value, context, 0);
}

MemoryResult<std::uint64_t> MemoryBus::write64(
    const std::uint32_t address,
    const std::uint64_t value,
    const AccessContext context
) {
    return write(address, AccessSize::doubleword, value, context, 0);
}

bool MemoryBus::tryFastRead32(
    const std::uint32_t address,
    std::uint32_t& value_out,
    const AccessContext context
) const noexcept {
    const Region* region = find(address);
    if (region == nullptr || !region->canReadBacked(address, sizeof(std::uint32_t),
            context.type == AccessType::instruction_fetch)) {
        return false;
    }
    if (context.type == AccessType::data_read && context.pc != 0U) {
        addAccessFootprint(address, sizeof(std::uint32_t));
    }
    chargeCpuData(address, AccessSize::word, context);
    const std::size_t offset = address - region->info.base;
    value_out = loadBackedWord(region->bytes.data() + offset);
    if (watchingGuest(context) && context.type == AccessType::data_read) {
        access_watch_log_.push_back({address, 4U, false, context.pc, value_out, value_out});
    }
    return true;
}

bool MemoryBus::tryFastWrite32(
    const std::uint32_t address,
    const std::uint32_t value,
    const AccessContext context,
    const bool require_nonexecutable_ram
) noexcept {
    Region* region = find(address);
    if (region == nullptr || !region->canWriteBacked(address, sizeof(value),
            reversible_ram_only_ || require_nonexecutable_ram) || interceptsFlashStore(*region, context)) {
        return false;
    }
    addStoreFootprint(address, sizeof(value), context);
    chargeCpuData(address, AccessSize::word, context);
    if (watchingGuest(context)) recordBackedWatchWrite(*region, address, 4U, value, context);
    const std::size_t offset = address - region->info.base;
    if (!storeBackedWord(*region, offset, value, context.pc == 0U))
        storeBackedBytes(*region, address, sizeof(value), value, context.pc == 0U);
    if (region->info.executable) ++execution_generation_;
    return true;
}

bool MemoryBus::isBackedRange(
    const std::uint32_t address,
    const std::uint32_t size,
    const bool is_store
) const noexcept {
    if (size == 0U) return false;
    const Region* region = find(address);
    return region != nullptr && (is_store
        ? region->canWriteBacked(address, size, false) : region->canReadBacked(address, size));
}

bool MemoryBus::tryFastRead(
    const std::uint32_t address,
    const AccessSize size,
    std::uint64_t& value_out,
    const AccessContext context
) const noexcept {
    const std::uint32_t width = static_cast<std::uint32_t>(size);
    if (width != 1U && width != 2U && width != 4U) return false;
    const Region* region = find(address);
    if (region == nullptr || !region->canReadBacked(address, width,
            context.type == AccessType::instruction_fetch)) {
        return false;
    }
    if (context.type == AccessType::data_read && context.pc != 0U) {
        addAccessFootprint(address, width);
    }
    chargeCpuData(address, size, context);
    const std::size_t offset = address - region->info.base;
    std::uint64_t value = 0U;
    if constexpr (std::endian::native == std::endian::little) {
        // memcpy is the unmodified hot path on the usual little-endian target.
        std::memcpy(&value, region->bytes.data() + offset, width);
    } else {
        value = detail::decodeLittleEndianBytes(region->bytes.data() + offset, width);
    }
    value_out = value;
    if (watchingGuest(context) && context.type == AccessType::data_read) {
        access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), false, context.pc, value, value});
    }
    return true;
}

bool MemoryBus::tryFastWrite(
    const std::uint32_t address,
    const AccessSize size,
    const std::uint64_t value,
    const AccessContext context,
    const bool require_nonexecutable_ram
) noexcept {
    const std::uint32_t width = static_cast<std::uint32_t>(size);
    if (width != 1U && width != 2U && width != 4U) return false;
    Region* region = find(address);
    if (region == nullptr || !region->canWriteBacked(address, width,
            reversible_ram_only_ || require_nonexecutable_ram) || interceptsFlashStore(*region, context)) {
        return false;
    }
    addStoreFootprint(address, width, context);
    chargeCpuData(address, size, context);
    if (watchingGuest(context)) recordBackedWatchWrite(*region, address, width, value, context);
    const std::size_t offset = address - region->info.base;
    if (width != sizeof(std::uint32_t)
        || !storeBackedWord(*region, offset, static_cast<std::uint32_t>(value), context.pc == 0U)) {
        storeBackedBytes(*region, address, width, value, context.pc == 0U);
    }
    if (region->info.executable) ++execution_generation_;
    return true;
}

bool MemoryBus::tryFastReadWords(
    const std::uint32_t address,
    const std::uint32_t count,
    std::uint32_t* values_out,
    const AccessContext context
) const noexcept {
    if (count == 0U || values_out == nullptr) return false;
    const std::uint64_t span = static_cast<std::uint64_t>(count) * 4U;
    if (span > std::numeric_limits<std::uint32_t>::max()) return false;
    const Region* region = find(address);
    if (region == nullptr || !region->canReadBacked(address, static_cast<std::uint32_t>(span))) {
        return false;
    }
    const bool footprint = read_footprint_tracking_
        && context.type == AccessType::data_read && context.pc != 0U;
    const bool log_reads = watchingGuest(context) && context.type == AccessType::data_read;
    const std::size_t base = address - region->info.base;
    if constexpr (std::endian::native == std::endian::little) {
        if (!footprint && !log_reads) {
            std::memcpy(values_out, region->bytes.data() + base, static_cast<std::size_t>(span));
            return true;
        }
    }
    for (std::uint32_t w = 0U; w < count; ++w) {
        const auto word_address = address + w * 4U;
        if (footprint) addAccessFootprint(word_address, 4U);
        values_out[w] = loadBackedWord(region->bytes.data() + base + w * 4U);
        if (log_reads) {
            access_watch_log_.push_back({word_address, 4U, false, context.pc, values_out[w], values_out[w]});
        }
    }
    return true;
}

bool MemoryBus::isReversibleRamTarget(const std::uint32_t address) const noexcept {
    const Region* region = find(address);
    return region != nullptr && region->nonExecutableRam();
}

bool MemoryBus::directReadWindow(
    const std::uint32_t probe, const std::uint8_t** const base,
    std::uint32_t* const begin, std::uint32_t* const size
) const noexcept {
    if (read_footprint_tracking_ || access_watch_log_enabled_
        || base == nullptr || begin == nullptr || size == nullptr) {
        return false;
    }
    const Region* const region = find(probe);
    if (region == nullptr || !region->info.readable || !region->backed()) return false;
    *base = region->bytes.data();
    *begin = region->info.base;
    *size = region->info.size;
    return true;
}

bool MemoryBus::directReadWindow(const std::uint32_t probe, DirectReadWindow& out) const noexcept {
    DirectReadWindow window;
    if (!directReadWindow(probe, &window.bytes, &window.begin, &window.size)) return false;
    out = window;
    return true;
}

bool MemoryBus::directWriteWindow(const std::uint32_t probe, DirectWriteWindow& out) noexcept {
    if constexpr (std::endian::native != std::endian::little) return false;
    if (read_footprint_tracking_ || store_footprint_tracking_ || write_journal_tracking_
        || access_watch_log_enabled_) return false;
    auto* const region = find(probe);
    if (region == nullptr || !region->nonExecutableRam() || !region->info.writable) return false;
    out = {region->bytes.data(), region->info.base, region->info.size,
        &mutation_sequence_, &side_effect_generation_};
    return true;
}

bool MemoryBus::tryFastWriteWords(
    const std::uint32_t address,
    const std::uint32_t count,
    const std::uint32_t* values,
    const AccessContext context,
    const bool require_nonexecutable_ram
) noexcept {
    if (count == 0U || values == nullptr) return false;
    const std::uint64_t span = static_cast<std::uint64_t>(count) * 4U;
    if (span > std::numeric_limits<std::uint32_t>::max()) return false;
    Region* region = find(address);
    if (region == nullptr || !region->canWriteBacked(address, static_cast<std::uint32_t>(span),
            reversible_ram_only_ || require_nonexecutable_ram) || interceptsFlashStore(*region, context)) {
        return false;
    }
    addStoreFootprint(address, static_cast<std::uint32_t>(span), context);
    const std::size_t base = address - region->info.base;
    const bool log_writes = watchingGuest(context);
    for (std::uint32_t w = 0U; w < count; ++w) {
        const std::uint32_t value = values[w];
        const std::size_t offset = base + w * 4U;
        if (log_writes) recordBackedWatchWrite(*region, address + w * 4U, 4U, value, context);
        if (storeBackedWord(*region, offset, value, context.pc == 0U)) continue;
        storeBackedBytes(*region, address + w * 4U, 4U, value, context.pc == 0U);
    }
    if (region->info.executable) ++execution_generation_;
    return true;
}

std::vector<MemoryRegionInfo> MemoryBus::regions() const {
    std::vector<MemoryRegionInfo> result;
    result.reserve(regions_.size());
    for (const auto& region : regions_) {
        result.push_back(region->info);
    }
    return result;
}

bool MemoryBus::containsWritableRange(
    const std::uint32_t address, const std::uint64_t size
) const noexcept {
    const std::uint64_t end = static_cast<std::uint64_t>(address) + size;
    for (const auto& region : regions_) {
        const MemoryRegionInfo& info = region->info;
        if (!info.writable || info.kind == RegionKind::mmio) continue;
        const std::uint64_t region_end = static_cast<std::uint64_t>(info.base) + info.size;
        if (address >= info.base && end <= region_end) return true;
    }
    return false;
}

bool MemoryBus::containsWritableRamRange(
    const std::uint32_t address, const std::uint64_t size
) const noexcept {
    if (size == 0U || size > std::numeric_limits<std::uint32_t>::max()) return false;
    const Region* region = find(address);
    return region != nullptr && region->info.kind == RegionKind::ram
        && region->info.writable
        && region->containsRange(address, static_cast<std::uint32_t>(size));
}

bool MemoryBus::isMmioDeviceRange(
    const std::uint32_t address, const std::uint32_t size,
    const MmioDevice& device, const std::uint32_t expected_offset
) const noexcept {
    if (size == 0U) return false;
    const Region* region = find(address);
    return region != nullptr && region->info.kind == RegionKind::mmio
        && region->device == &device && region->info.readable
        && address - region->info.base == expected_offset
        && region->containsRange(address, size);
}

void MemoryBus::addReadFootprint(
    ReadFootprint& footprint, const std::uint32_t address
) noexcept {
    static_assert(ReadFootprint::word_count * 64U == 256U);
    for (const std::size_t bit : footprintBitIndices(address)) {
        footprint.words[bit >> 6U] |= std::uint64_t{1U} << (bit & 63U);
    }
}

void MemoryBus::addAccessFootprint(
    const std::uint32_t address, const std::uint32_t width
) const noexcept {
    if (!read_footprint_tracking_ || width == 0U) return;
    // Dominant case: an aligned access within one word marks only that
    // word, skipping the span loop and 64-bit end arithmetic.
    if ((address & 3U) == 0U && width <= 4U) {
        addReadFootprint(read_footprint_, address);
        return;
    }
    const std::uint32_t first_word = address & ~std::uint32_t{3U};
    const std::uint64_t end = static_cast<std::uint64_t>(address) + width;
    for (std::uint64_t word = first_word; word < end; word += 4U) {
        addReadFootprint(read_footprint_, static_cast<std::uint32_t>(word));
    }
}

void MemoryBus::addStoreFootprint(
    const std::uint32_t address, const std::uint32_t width,
    const AccessContext& context
) noexcept {
    if (context.pc == 0U || width == 0U) return;
    if (!store_footprint_tracking_) return;
    const std::uint32_t first_word = address & ~std::uint32_t{3U};
    const std::uint64_t end = static_cast<std::uint64_t>(address) + width;
    for (std::uint64_t word = first_word; word < end; word += 4U) {
        addReadFootprint(read_footprint_, static_cast<std::uint32_t>(word));
    }
}

void MemoryBus::recordBackedWatchWrite(
    const Region& region, const std::uint32_t address, const std::uint32_t width,
    const std::uint64_t value, const AccessContext& context
) noexcept {
    const auto old = detail::decodeLittleEndianBytes(region.bytes.data() + (address - region.info.base), width);
    access_watch_log_.push_back({address, static_cast<std::uint8_t>(width), true, context.pc,
        old, value & accessWidthMask(static_cast<AccessSize>(width))});
}

bool MemoryBus::footprintContains(
    const ReadFootprint& footprint, const std::uint32_t address
) noexcept {
    static_assert(ReadFootprint::word_count * 64U == 256U);
    for (const std::size_t bit : footprintBitIndices(address)) {
        if ((footprint.words[bit >> 6U] & (std::uint64_t{1U} << (bit & 63U))) == 0U) {
            return false;
        }
    }
    return true;
}

MemoryBus::ReadFootprint MemoryBus::takeReadFootprint() noexcept {
    ReadFootprint result = read_footprint_;
    read_footprint_ = ReadFootprint{};
    read_footprint_.complete = read_footprint_tracking_;
    return result;
}

MemoryBus::SideEffectCheckpoint MemoryBus::sideEffectCheckpoint() const noexcept {
    return SideEffectCheckpoint{mutation_sequence_, mmio_generation_, journal_generation_};
}

bool MemoryBus::sideEffectsRestoredSince(const SideEffectCheckpoint checkpoint) const {
    if (checkpoint.mmio_generation != mmio_generation_
        || checkpoint.journal_generation != journal_generation_) return false;
    if (checkpoint.mutation_sequence == mutation_sequence_) return true;
    if (!write_journal_tracking_ || checkpoint.mutation_sequence > mutation_sequence_
        || mutation_sequence_ - checkpoint.mutation_sequence > mutation_journal_capacity) {
        return false;
    }

    for (std::uint64_t sequence = checkpoint.mutation_sequence + 1U;
         sequence <= mutation_sequence_; ++sequence) {
        const BackedMutation& current =
            mutation_journal_[(sequence - 1U) % mutation_journal_capacity];
        bool first_for_address = true;
        for (std::uint64_t prior_sequence = checkpoint.mutation_sequence + 1U;
             prior_sequence < sequence; ++prior_sequence) {
            const BackedMutation& prior =
                mutation_journal_[(prior_sequence - 1U) % mutation_journal_capacity];
            if (prior.address == current.address) {
                first_for_address = false;
                break;
            }
        }
        if (!first_for_address) continue;
        const Region* region = find(current.address);
        if (region == nullptr || region->info.kind == RegionKind::mmio
            || region->info.kind == RegionKind::alias) {
            return false;
        }
        const std::size_t offset = current.address - region->info.base;
        if (region->bytes[offset] != current.old_value) return false;
    }
    return true;
}

bool MemoryBus::sideEffectsCompatibleSince(
    const SideEffectCheckpoint checkpoint, const ReadFootprint& footprint
) const {
    if (checkpoint.mmio_generation != mmio_generation_
        || checkpoint.journal_generation != journal_generation_) return false;
    if (checkpoint.mutation_sequence == mutation_sequence_) return true;
    if (!footprint.complete || !write_journal_tracking_
        || checkpoint.mutation_sequence > mutation_sequence_
        || mutation_sequence_ - checkpoint.mutation_sequence > mutation_journal_capacity) {
        return false;
    }

    for (std::uint64_t sequence = checkpoint.mutation_sequence + 1U;
         sequence <= mutation_sequence_; ++sequence) {
        const BackedMutation& first =
            mutation_journal_[(sequence - 1U) % mutation_journal_capacity];
        bool first_for_address = true;
        bool only_external = first.external;
        for (std::uint64_t prior = checkpoint.mutation_sequence + 1U;
             prior < sequence; ++prior) {
            if (mutation_journal_[(prior - 1U) % mutation_journal_capacity].address
                == first.address) {
                first_for_address = false;
                break;
            }
        }
        if (!first_for_address) continue;
        for (std::uint64_t later = sequence + 1U; later <= mutation_sequence_; ++later) {
            const BackedMutation& mutation =
                mutation_journal_[(later - 1U) % mutation_journal_capacity];
            if (mutation.address == first.address) only_external &= mutation.external;
        }
        const Region* const region = find(first.address);
        if (region == nullptr || region->info.kind == RegionKind::mmio
            || region->info.kind == RegionKind::alias) return false;
        const std::size_t offset = first.address - region->info.base;
        if (region->bytes[offset] != first.old_value
            && (!only_external || footprintContains(footprint, first.address))) {
            return false;
        }
    }
    return true;
}

bool MemoryBus::ramInputsCompatibleSince(
    SideEffectCheckpoint checkpoint, const ReadFootprint& footprint
) const {
    // Certificates describe a complete read union store footprint for a
    // per-instruction RAM-neutral period. Writes outside that set cannot affect
    // replay; inside-footprint bytes must still equal their earliest old value.
    // This specialized predicate intentionally ignores only MMIO generations;
    // transaction validation remains strict in sideEffectsCompatibleSince().
    if (checkpoint.journal_generation != journal_generation_
        || !footprint.complete || !read_footprint_tracking_ || !write_journal_tracking_
        || checkpoint.mutation_sequence > mutation_sequence_
        || mutation_sequence_ - checkpoint.mutation_sequence > mutation_journal_capacity) {
        return false;
    }
    if (checkpoint.mutation_sequence == mutation_sequence_) return true;

    // Single forward pass. The original predicate rescanned every earlier
    // window entry to decide whether a candidate mutation was the first for
    // its address, which is O(window^2) for the multi-mutation windows that
    // dominate long runs. An address set yields the same answer in O(window).
    window_address_set_.beginPass();
    // Stack and DMA journals commonly contain many bytes in one region.
    // Mapping is stable throughout this synchronous validation, so retain the
    // last region while still checking every mutation's backing and identity.
    const Region* region = nullptr;
    for (std::uint64_t sequence = checkpoint.mutation_sequence + 1U;
         sequence <= mutation_sequence_; ++sequence) {
        const BackedMutation& mutation = mutation_journal_[(sequence - 1U) % mutation_journal_capacity];
        if (region == nullptr || !region->contains(mutation.address))
            region = find(mutation.address);
        if (region == nullptr || region->info.kind == RegionKind::mmio
            || region->info.kind == RegionKind::alias) return false;
        // Window validity was checked above; backing is checked per mutation.
        // Only footprint candidates need earliest-old-value reconstruction;
        // unrelated bytes cannot affect this immutable certificate.
        if (!footprintContains(footprint, mutation.address)) continue;
        // Later mutations of the same address cannot decide compatibility; only
        // the first one carries the pre-window value that must still hold.
        if (!window_address_set_.insertNew(mutation.address)) continue;

        const std::size_t offset = mutation.address - region->info.base;
        if (region->bytes[offset] != mutation.old_value) return false;
    }
    return true;
}

bool MemoryBus::canRestoreSideEffects(
    const SideEffectCheckpoint checkpoint
) const noexcept {
    if (checkpoint.mmio_generation != mmio_generation_
        || checkpoint.journal_generation != journal_generation_
        || checkpoint.mutation_sequence > mutation_sequence_) return false;
    if (checkpoint.mutation_sequence == mutation_sequence_) return true;
    return write_journal_tracking_
        && mutation_sequence_ - checkpoint.mutation_sequence <= mutation_journal_capacity;
}

bool MemoryBus::restoreSideEffects(const SideEffectCheckpoint checkpoint) {
    if (!canRestoreSideEffects(checkpoint)) return false;

    bool executable_changed = false;
    for (std::uint64_t sequence = mutation_sequence_;
         sequence > checkpoint.mutation_sequence; --sequence) {
        BackedMutation& mutation =
            mutation_journal_[(sequence - 1U) % mutation_journal_capacity];
        Region* const region = find(mutation.address);
        if (region == nullptr || region->info.kind == RegionKind::mmio
            || region->info.kind == RegionKind::alias) {
            return false;
        }
        const std::size_t offset = mutation.address - region->info.base;
        region->bytes[offset] = mutation.old_value;
        executable_changed = executable_changed || region->info.executable;
        mutation = {};
    }
    mutation_sequence_ = checkpoint.mutation_sequence;
    ++side_effect_generation_;
    if (executable_changed) ++execution_generation_;
    ++restoration_generation_;
    return true;
}

} // namespace fil::mem
