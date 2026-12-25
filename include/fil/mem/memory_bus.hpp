#pragma once

/** @file memory_bus.hpp
 *  @brief Firmware-agnostic target address map and MMIO dispatch.
 */

#include "fil/common/result.hpp"
#include "fil/mem/address.hpp"
#include "fil/mem/region.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace fil::elf {
class ElfImage;
}

namespace fil::mem {
namespace detail {
[[nodiscard]] constexpr std::uint64_t decodeLittleEndianBytes(
    const std::uint8_t* bytes, const std::size_t width ) noexcept {
    std::uint64_t value = 0U;
    for (std::size_t index = 0U; index < width; ++index) { value |= static_cast<std::uint64_t>(bytes[index]) << (index * 8U); }
    return value;
}
} // namespace detail

/** @brief Holds either a completed memory value or a structured BusFault. */
template <typename T>
class [[nodiscard]] MemoryResult {
public:
    MemoryResult(T value) : value_(std::move(value)) {}
    MemoryResult(BusFault fault) : fault_(std::make_unique<BusFault>(std::move(fault))) {}

    MemoryResult(const MemoryResult& other) : value_(other.value_),
          fault_(other.fault_ ? std::make_unique<BusFault>(*other.fault_) : nullptr) {}
    MemoryResult& operator=(const MemoryResult& other) {
        if (this == &other) return *this;
        value_ = other.value_;
        fault_ = other.fault_ ? std::make_unique<BusFault>(*other.fault_) : nullptr;
        return *this;
    }
    MemoryResult(MemoryResult&&) noexcept = default;
    MemoryResult& operator=(MemoryResult&&) noexcept = default;

    [[nodiscard]] bool hasValue() const noexcept { return fault_ == nullptr; }
    [[nodiscard]] explicit operator bool() const noexcept { return hasValue(); }
    [[nodiscard]] T& value() & { assert(hasValue()); return value_; }
    [[nodiscard]] const T& value() const& { assert(hasValue()); return value_; }
    [[nodiscard]] BusFault& fault() & { assert(fault_ != nullptr); return *fault_; }
    [[nodiscard]] const BusFault& fault() const& { assert(fault_ != nullptr); return *fault_; }

private:
    T value_{};
    std::unique_ptr<BusFault> fault_;
};

/** @brief Visibility of an MMIO access to independently executing board lanes. */
enum class MmioDomain {
    board_local,
    shared,
};

/** @brief Interface implemented by target peripheral register blocks. */
class MmioDevice {
public:
    virtual ~MmioDevice() = default;

    [[nodiscard]] virtual MemoryResult<std::uint64_t> read(
        std::uint32_t offset, AccessSize size, const AccessContext& context) = 0;
    [[nodiscard]] virtual MemoryResult<std::uint64_t> write(
        std::uint32_t offset, AccessSize size, std::uint64_t value, const AccessContext& context) = 0;
    [[nodiscard]] virtual std::string_view name() const noexcept = 0;
    [[nodiscard]] virtual MmioDomain domain(
        std::uint32_t /*offset*/, AccessSize /*size*/ ) const noexcept { return MmioDomain::board_local; }
};

/** @brief Non-overlapping 32-bit target address map with RAM, ROM, flash, alias, and MMIO regions. */
class MemoryBus {
public:
    /** @brief Collects extra blocking cycles for one checked CPU instruction. */
    class DataTimingScope {
    public:
        explicit DataTimingScope(MemoryBus& bus) noexcept;
        ~DataTimingScope();
        DataTimingScope(const DataTimingScope&) = delete;
        DataTimingScope& operator=(const DataTimingScope&) = delete;
        [[nodiscard]] std::uint32_t cycles() const noexcept { return cycles_; }
    private:
        MemoryBus& bus_;
        std::uint32_t* previous_;
        std::uint32_t cycles_{0};
    };

    /** @brief Direct read-only view of one backed memory region (RAM, ROM, or flash). */
    struct DirectReadWindow {
        const std::uint8_t* bytes{nullptr};
        std::uint32_t begin{0U};
        std::uint32_t size{0U};
    };

    /** @brief Direct writable view of one non-executable RAM region. */
    struct DirectWriteWindow {
        std::uint8_t* bytes{nullptr};
        std::uint32_t begin{0U};
        std::uint32_t size{0U};
    };

    /** @brief One exact guest data access captured for debugger watchpoints. */
    struct AccessWatchEntry {
        std::uint32_t address{0};
        std::uint8_t width{0};
        bool write{false};
        std::uint32_t pc{0};
        std::optional<std::uint64_t> old_value;
        std::uint64_t value{0};
    };

    using FlashProgramHook = std::function<void(std::uint32_t, AccessSize, std::uint64_t)>;

    MemoryBus();
    ~MemoryBus();
    MemoryBus(const MemoryBus&) = delete;
    MemoryBus& operator=(const MemoryBus&) = delete;
    MemoryBus(MemoryBus&&) noexcept;
    MemoryBus& operator=(MemoryBus&&) noexcept;

    [[nodiscard]] AccessCost accessCost(
        std::uint32_t address, AccessSize size, AccessType type, Master master) const;
    void setFlashDataLatency(std::uint8_t wait_states) noexcept { flash_data_latency_ = wait_states; }
    void setFlashProgramHook(FlashProgramHook hook) { flash_program_hook_ = std::move(hook); }

    [[nodiscard]] Result<void> mapRam(
        std::uint32_t base, std::uint32_t size, std::string name, bool executable = false);
    /** The caller retains the backing bytes and must keep them alive for the lifetime of the mapping. */
    [[nodiscard]] Result<void> mapRam(
        std::uint32_t base, std::span<std::uint8_t> bytes, std::string name, bool executable = false);
    [[nodiscard]] Result<void> mapRom(
        std::uint32_t base, std::uint32_t size, std::string name, bool executable = true);
    [[nodiscard]] Result<void> mapFlash(
        std::uint32_t base, std::uint32_t size, std::string name, bool executable = true);
    [[nodiscard]] Result<void> mapAlias(
        std::uint32_t alias_base, std::uint32_t target_base, std::uint32_t size, std::string name);
    [[nodiscard]] Result<void> mapMmio(
        std::uint32_t base, std::uint32_t size, MmioDevice& device, std::string name);

    [[nodiscard]] Result<void> loadBytes(std::uint32_t address, std::span<const std::uint8_t> bytes);
    [[nodiscard]] Result<void> materialize(const elf::ElfImage& image);

    [[nodiscard]] MemoryResult<std::uint8_t> read8(std::uint32_t address, AccessContext context = {}) const;
    [[nodiscard]] MemoryResult<std::uint16_t> read16(std::uint32_t address, AccessContext context = {}) const;
    [[nodiscard]] MemoryResult<std::uint32_t> read32(std::uint32_t address, AccessContext context = {}) const;
    [[nodiscard]] MemoryResult<std::uint64_t> read64(std::uint32_t address, AccessContext context = {}) const;

    [[nodiscard]] MemoryResult<std::uint64_t> write8(
        std::uint32_t address, std::uint8_t value, AccessContext context = {AccessType::data_write, 0});
    [[nodiscard]] MemoryResult<std::uint64_t> write16(
        std::uint32_t address, std::uint16_t value, AccessContext context = {AccessType::data_write, 0});
    [[nodiscard]] MemoryResult<std::uint64_t> write32(
        std::uint32_t address, std::uint32_t value, AccessContext context = {AccessType::data_write, 0});
    [[nodiscard]] MemoryResult<std::uint64_t> write64(
        std::uint32_t address, std::uint64_t value, AccessContext context = {AccessType::data_write, 0});

    [[nodiscard]] bool tryFastRead(
        std::uint32_t address, AccessSize size, std::uint64_t& value_out, AccessContext context) const noexcept;
    [[nodiscard]] bool tryFastRead32(
        std::uint32_t address, std::uint32_t& value_out, AccessContext context) const noexcept;
    [[nodiscard]] bool tryFastWrite(
        std::uint32_t address, AccessSize size, std::uint64_t value, AccessContext context) noexcept;
    [[nodiscard]] bool tryFastWrite32(
        std::uint32_t address, std::uint32_t value, AccessContext context) noexcept;
    [[nodiscard]] bool isBackedRange(
        std::uint32_t address, std::uint32_t size, bool is_store) const noexcept;

    [[nodiscard]] bool directReadWindow(std::uint32_t probe, DirectReadWindow& out) const noexcept;
    /** @brief Borrows a directly backed window that permits instruction fetches. */
    [[nodiscard]] bool directFetchWindow(std::uint32_t probe, DirectReadWindow& out) const noexcept;
    [[nodiscard]] bool directWriteWindow(std::uint32_t probe, DirectWriteWindow& out) noexcept;

    [[nodiscard]] std::vector<MemoryRegionInfo> regions() const;
    [[nodiscard]] bool containsWritableRange(std::uint32_t address, std::uint64_t size) const noexcept;
    [[nodiscard]] bool containsWritableRamRange(std::uint32_t address, std::uint64_t size) const noexcept;
    [[nodiscard]] bool isMmioRange(std::uint32_t address, std::uint32_t size) const noexcept;
    [[nodiscard]] bool isMmioDeviceRange(
        std::uint32_t address, std::uint32_t size, const MmioDevice& device, std::uint32_t expected_offset) const noexcept;

    void setSharedMmioTrapping(bool enabled) noexcept { trap_shared_mmio_ = enabled; }
    [[nodiscard]] bool sharedMmioTrapping() const noexcept { return trap_shared_mmio_; }
    [[nodiscard]] bool mmioTrapping() const noexcept { return trap_shared_mmio_; }

    [[nodiscard]] std::uint64_t executionGeneration() const noexcept { return execution_generation_; }
    [[nodiscard]] std::uint64_t sideEffectGeneration() const noexcept { return side_effect_generation_; }
    [[nodiscard]] std::uint64_t mmioGeneration() const noexcept { return mmio_generation_; }

    void setAccessWatchLog(bool enabled) noexcept;
    [[nodiscard]] bool accessWatchLogEnabled() const noexcept { return access_watch_log_enabled_; }
    [[nodiscard]] std::span<const AccessWatchEntry> accessWatchLog() const noexcept { return access_watch_log_; }
    void clearAccessWatchLog() noexcept { access_watch_log_.clear(); }

    /** Access using a width selected by the instruction decoder. */
    [[nodiscard]] MemoryResult<std::uint64_t> transfer(std::uint32_t address, AccessSize size,
                                                       std::uint64_t value, const AccessContext& context) {
        if (context.type == AccessType::data_write) return write(address, size, value, context, 0U);
        return read(address, size, context, 0U);
    }

private:
    struct Region;

    void storeBackedBytes(Region& region, std::uint32_t address, std::uint32_t width,
                          std::uint64_t value) noexcept;
    [[nodiscard]] bool borrowReadWindow(
        std::uint32_t probe, DirectReadWindow& out, bool fetch) const noexcept;
    [[nodiscard]] MemoryResult<std::uint64_t> read(
        std::uint32_t address, AccessSize size, const AccessContext& context, std::uint32_t alias_depth) const;
    [[nodiscard]] MemoryResult<std::uint64_t> write(
        std::uint32_t address, AccessSize size, std::uint64_t value, const AccessContext& context, std::uint32_t alias_depth);
    [[nodiscard]] Result<void> addRegion(std::unique_ptr<Region> region);
    [[nodiscard]] const Region* find(std::uint32_t address) const;
    [[nodiscard]] Region* find(std::uint32_t address);
    [[nodiscard]] bool interceptsFlashStore(const Region& region, const AccessContext& context) const noexcept;
    [[nodiscard]] bool watchingGuest(const AccessContext& context) const noexcept {
        return access_watch_log_enabled_ && context.type != AccessType::debug && (context.cpu_data_access || context.pc != 0U);
    }
    void recordBackedWatchWrite(
        const Region& region, std::uint32_t address, std::uint32_t width, std::uint64_t value, const AccessContext& context) noexcept;
    void chargeCpuData(
        std::uint32_t address, AccessSize size, const AccessContext& context) const noexcept;

    std::vector<std::unique_ptr<Region>> regions_;
    std::uint64_t execution_generation_{1};
    mutable std::uint64_t side_effect_generation_{1};
    mutable std::uint64_t mmio_generation_{1};
    mutable std::vector<AccessWatchEntry> access_watch_log_;
    bool access_watch_log_enabled_{false};
    std::uint8_t flash_data_latency_{0};
    FlashProgramHook flash_program_hook_;
    std::uint32_t* cpu_data_cycles_{nullptr};
    bool trap_shared_mmio_{false};
};
} // namespace fil::mem
