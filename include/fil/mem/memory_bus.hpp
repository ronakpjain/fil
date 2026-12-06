#pragma once

/** @file memory_bus.hpp
 *  @brief Firmware-agnostic target address map and MMIO dispatch.
 */

#include "fil/common/result.hpp"
#include "fil/mem/address.hpp"
#include "fil/mem/region.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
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
/** @brief Decodes little-endian bytes independently of host byte order. */
[[nodiscard]] constexpr std::uint64_t decodeLittleEndianBytes(
    const std::uint8_t* bytes, std::size_t width
) noexcept {
    std::uint64_t value = 0U;
    for (std::size_t index = 0U; index < width; ++index) {
        value |= static_cast<std::uint64_t>(bytes[index]) << (index * 8U);
    }
    return value;
}
} // namespace detail

/**
 * @brief Holds either a completed memory value or a structured BusFault.
 * @tparam T Successful access value type.
 */
template <typename T>
class [[nodiscard]] MemoryResult {
public:
    /** @brief Constructs a successful access result. @param value Access value. */
    MemoryResult(T value) : value_(std::move(value)) {}

    /** @brief Constructs a failed access result. @param fault Bus fault details. */
    MemoryResult(BusFault fault)
        : fault_(std::make_unique<BusFault>(std::move(fault))) {}

    MemoryResult(const MemoryResult& other)
        : value_(other.value_),
          fault_(other.fault_ ? std::make_unique<BusFault>(*other.fault_) : nullptr) {}
    MemoryResult& operator=(const MemoryResult& other) {
        if (this == &other) return *this;
        value_ = other.value_;
        fault_ = other.fault_ ? std::make_unique<BusFault>(*other.fault_) : nullptr;
        return *this;
    }
    MemoryResult(MemoryResult&&) noexcept = default;
    MemoryResult& operator=(MemoryResult&&) noexcept = default;

    /** @brief Tests whether the access succeeded. @return True when a value is present. */
    [[nodiscard]] bool hasValue() const noexcept { return fault_ == nullptr; }

    /** @brief Tests whether the access succeeded. @return True when a value is present. */
    [[nodiscard]] explicit operator bool() const noexcept { return hasValue(); }

    /** @brief Gets the successful value. @return Mutable value reference. */
    [[nodiscard]] T& value() & { assert(hasValue()); return value_; }

    /** @brief Gets the successful value. @return Const value reference. */
    [[nodiscard]] const T& value() const& { assert(hasValue()); return value_; }

    /** @brief Gets the access fault. @return Mutable fault reference. */
    [[nodiscard]] BusFault& fault() & {
        assert(fault_ != nullptr);
        return *fault_;
    }

    /** @brief Gets the access fault. @return Const fault reference. */
    [[nodiscard]] const BusFault& fault() const& {
        assert(fault_ != nullptr);
        return *fault_;
    }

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
    struct DirectWriteWord {
        using Execute = bool (*)(void*, std::uint32_t) noexcept;
        Execute execute{nullptr};
        void* context{nullptr};
    };
    /** Guarded aligned word operation. False must leave every
     * device field unchanged; true must exactly match the normal device write.
     * The operation must inspect live state and must never throw.
     * It may access device-owned state and deassert certified internal IRQ
     * routes, with no CPU, bus, scheduler or observer access. It must never
     * introduce pending interrupts: native bookkeeping is not yet published.
     */
    [[nodiscard]] virtual DirectWriteWord directWriteWord(std::uint32_t offset) noexcept {
        static_cast<void>(offset);
        return {};
    }
    /** @brief Allows polymorphic destruction through the interface. */
    virtual ~MmioDevice() = default;

    /**
     * @brief Performs one indivisible peripheral register read.
     * @param offset Byte offset from the mapped MMIO base.
     * @param size Original CPU access width.
     * @param context Access metadata.
     * @return Register value in the low bits, or a device fault.
     */
    [[nodiscard]] virtual MemoryResult<std::uint64_t> read(
        std::uint32_t offset,
        AccessSize size,
        const AccessContext& context
    ) = 0;

    /**
     * @brief Performs one indivisible peripheral register write.
     * @param offset Byte offset from the mapped MMIO base.
     * @param size Original CPU access width.
     * @param value Value in the low width-appropriate bits.
     * @param context Access metadata.
     * @return Zero on success, or a device fault.
     */
    [[nodiscard]] virtual MemoryResult<std::uint64_t> write(
        std::uint32_t offset,
        AccessSize size,
        std::uint64_t value,
        const AccessContext& context
    ) = 0;

    /** @brief Gets the device's diagnostic name. @return Static or device-owned name. */
    [[nodiscard]] virtual std::string_view name() const noexcept = 0;

    /** Borrow live storage for an aligned word read with no device effects.
     * The device must keep the word's address stable across resets. All other
     * accesses, including reads with callbacks or clear-on-read state, decline.
     */
    [[nodiscard]] virtual const std::uint32_t* directReadWord(std::uint32_t offset) const noexcept {
        static_cast<void>(offset);
        return nullptr;
    }

    /** @brief Classifies an access for conservative multi-board synchronization. */
    [[nodiscard]] virtual MmioDomain domain(
        std::uint32_t offset, AccessSize size
    ) const noexcept {
        static_cast<void>(offset);
        static_cast<void>(size);
        return MmioDomain::board_local;
    }
};

/**
 * @brief Non-overlapping 32-bit target address map.
 *
 * RAM and ROM accesses are little-endian and may be unaligned when wholly
 * contained in one region. MMIO accesses retain their original width and are
 * dispatched exactly once. Alias regions translate to another mapped address.
 */
class MemoryBus {
public:
    /** @brief Conservative maximum RAM mutations in one reversible capsule. */
    static constexpr std::size_t max_reversible_ram_mutations = 1024U;

    struct SideEffectCheckpoint {
        std::uint64_t mutation_sequence{0};
        std::uint64_t mmio_generation{0};
        std::uint64_t journal_generation{0};
    };
    struct ReadFootprint {
        static constexpr std::size_t word_count = 4U;
        std::array<std::uint64_t, word_count> words{};
        // False means some reads in this footprint interval were not tracked.
        bool complete{true};
    };
    /** @brief Restores memory-tracking settings even when a run exits exceptionally. */
    class TrackingScope {
    public:
        TrackingScope(MemoryBus& bus, bool read_footprints, bool write_journal) noexcept;
        ~TrackingScope();
        TrackingScope(const TrackingScope&) = delete;
        TrackingScope& operator=(const TrackingScope&) = delete;
        TrackingScope(TrackingScope&&) = delete;
        TrackingScope& operator=(TrackingScope&&) = delete;
    private:
        MemoryBus& bus_;
        bool previous_read_footprints_;
        bool previous_write_journal_;
    };
    /** @brief Temporarily includes CPU stores in the read footprint while compiling a certificate. */
    class StoreFootprintScope {
    public:
        explicit StoreFootprintScope(MemoryBus& bus) noexcept;
        ~StoreFootprintScope();
        StoreFootprintScope(const StoreFootprintScope&) = delete;
        StoreFootprintScope& operator=(const StoreFootprintScope&) = delete;
        StoreFootprintScope(StoreFootprintScope&&) = delete;
        StoreFootprintScope& operator=(StoreFootprintScope&&) = delete;
    private:
        MemoryBus& bus_;
        bool previous_;
    };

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
    /** @brief Constructs an empty address map. */
    MemoryBus();

    /** @brief Destroys mapped region storage; MMIO devices remain caller-owned. */
    ~MemoryBus();

    MemoryBus(const MemoryBus&) = delete;
    MemoryBus& operator=(const MemoryBus&) = delete;
    MemoryBus(MemoryBus&&) noexcept;
    MemoryBus& operator=(MemoryBus&&) noexcept;

    /** @brief Estimates data access timing without accessing device or cache state. */
    [[nodiscard]] AccessCost accessCost(
        std::uint32_t address, AccessSize size, AccessType type, Master master
    ) const;

    /** @brief Configures flash data wait states on a cache miss. */
    void setFlashDataLatency(std::uint8_t wait_states) noexcept { flash_data_latency_ = wait_states; }

    using FlashProgramHook = std::function<void(std::uint32_t, AccessSize, std::uint64_t)>;
    /** @brief Delegates guest stores; host/debugger writes still access the backing. */
    void setFlashProgramHook(FlashProgramHook hook) { flash_program_hook_ = std::move(hook); }

    /** @brief Maps zero-initialized RAM. */
    [[nodiscard]] Result<void> mapRam(
        std::uint32_t base, std::uint32_t size, std::string name, bool executable = false
    );

    /** @brief Maps erased (`0xff`) read-only storage. */
    [[nodiscard]] Result<void> mapRom(
        std::uint32_t base, std::uint32_t size, std::string name, bool executable = true
    );

    /**
     * @brief Maps writable erased (`0xff`) flash storage.
     *
     * Unlike ROM, the backing accepts CPU writes so firmware flash programming
     * can store code and data directly. It still initializes to erased bytes
     * and remains executable, matching STM32G4 flash region semantics.
     */
    [[nodiscard]] Result<void> mapFlash(
        std::uint32_t base, std::uint32_t size, std::string name, bool executable = true
    );

    /** @brief Maps an address range that translates to a target range. */
    [[nodiscard]] Result<void> mapAlias(
        std::uint32_t alias_base,
        std::uint32_t target_base,
        std::uint32_t size,
        std::string name
    );

    /** @brief Maps a caller-owned peripheral device. */
    [[nodiscard]] Result<void> mapMmio(
        std::uint32_t base,
        std::uint32_t size,
        MmioDevice& device,
        std::string name
    );

    /**
     * @brief Copies bytes into RAM, ROM, or flash without applying CPU write permissions.
     * @param address First target address.
     * @param bytes Source bytes.
     * @return Success or a map/range error.
     */
    [[nodiscard]] Result<void> loadBytes(std::uint32_t address, std::span<const std::uint8_t> bytes);

    /**
     * @brief Materializes all file-backed ELF segments at physical load addresses.
     * @param image Parsed ELF image.
     * @return Success when load and runtime ranges are mapped appropriately.
     */
    [[nodiscard]] Result<void> materialize(const elf::ElfImage& image);

    /** @brief Reads an 8-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint8_t> read8(std::uint32_t address, AccessContext context = {}) const;
    /** @brief Reads a 16-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint16_t> read16(std::uint32_t address, AccessContext context = {}) const;
    /** @brief Reads a 32-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint32_t> read32(std::uint32_t address, AccessContext context = {}) const;
    /** @brief Reads a 64-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint64_t> read64(std::uint32_t address, AccessContext context = {}) const;

    /** @brief Writes an 8-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint64_t> write8(
        std::uint32_t address, std::uint8_t value, AccessContext context = {AccessType::data_write, 0}
    );
    /** @brief Writes a 16-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint64_t> write16(
        std::uint32_t address, std::uint16_t value, AccessContext context = {AccessType::data_write, 0}
    );
    /** @brief Writes a 32-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint64_t> write32(
        std::uint32_t address, std::uint32_t value, AccessContext context = {AccessType::data_write, 0}
    );
    /** @brief Writes a 64-bit little-endian value. */
    [[nodiscard]] MemoryResult<std::uint64_t> write64(
        std::uint32_t address, std::uint64_t value, AccessContext context = {AccessType::data_write, 0}
    );

    /**
     * @brief Backed-memory-only 32-bit load without fault allocation.
     *
     * Replicates read32()'s inline fast path (RAM/ROM/flash, readable,
     * range-contained) including the read footprint. Returns false for MMIO,
     * unmapped, or faulting addresses; the caller then uses the exact slow
     * path. No observable state changes on false.
     */
    [[nodiscard]] bool tryFastRead32(
        std::uint32_t address, std::uint32_t& value_out, AccessContext context) const noexcept;
    /**
     * @brief Backed-memory-only 32-bit store without fault allocation.
     *
     * Replicates write32()'s inline fast path (RAM/ROM/flash, writable,
     * range-contained) including journaling and generation bumps. Returns
     * false for MMIO, read-only, or faulting addresses with no state change.
     */
    [[nodiscard]] bool tryFastWrite32(
        std::uint32_t address, std::uint32_t value, AccessContext context,
        bool require_nonexecutable_ram = false) noexcept;
    /**
     * @brief Side-effect-free backed-range probe for multi-word fast paths.
     *
     * True only when [address, address+size) lies in one readable (or
     * writable, for stores) RAM/ROM/flash range, i.e. a subsequent sequence
     * of tryFast* accesses cannot fault, trap, or touch MMIO. No footprint,
     * journal, or generation side effects.
     */
    [[nodiscard]] bool isBackedRange(
        std::uint32_t address, std::uint32_t size, bool is_store) const noexcept;
    /**
     * @brief Non-mutating reversible-RAM store-target check.
     *
     * True only when the target is non-executable RAM, matching the
     * reversible_ram_only_ restriction applied by tryFastWrite32. Used by
     * admission peeks; performs no journal, footprint, or generation effect.
     */
    [[nodiscard]] bool isReversibleRamTarget(std::uint32_t address) const noexcept;
    /**
     * @brief Direct-read window for host-side inlined backed-RAM loads.
     *
     * Fills the contiguous bytes backing the RAM/ROM/flash region containing
     * `probe`, but only when read-footprint tracking is off, so a direct load
     * is observationally identical to tryFastRead32. False leaves outputs
     * untouched.
     */
    [[nodiscard]] bool directReadWindow(
        std::uint32_t probe, const std::uint8_t** base, std::uint32_t* begin,
        std::uint32_t* size) const noexcept;
    struct DirectReadWindow {
        const std::uint8_t* bytes{nullptr};
        std::uint32_t begin{0U}, size{0U};
    };
    struct DirectWriteWindow {
        std::uint8_t* bytes{nullptr};
        std::uint32_t begin{0U}, size{0U};
        std::uint64_t* mutation_sequence{nullptr};
        std::uint64_t* side_effect_generation{nullptr};
    };
    struct DirectMmioReadWord {
        const std::uint32_t* value{nullptr};
        std::uint32_t address{0U};
    };
    struct DirectMmioEffects {
        std::uint64_t* mmio_generation{nullptr};
        std::uint64_t* side_effect_generation{nullptr};
    };
    struct DirectMmioWriteWord {
        MmioDevice::DirectWriteWord operation{};
        std::uint32_t address{0U};
    };
    /** Borrow a guarded device write; identical lifetime and accounting rules
     * to directMmioReadWord. Declines aliases, trapping and reversible RAM mode.
     */
    [[nodiscard]] bool directMmioWriteWord(std::uint32_t address, DirectMmioWriteWord& out,
        DirectMmioEffects& effects) noexcept;
    /** Borrow an authoritative aligned MMIO word, without performing a read.
     * Aliases, traps and devices without pure storage decline unchanged.
     * Each actual read must increment both effects counters exactly once.
     * Bus mappings, devices and trapping modes must remain fixed while borrowed.
     */
    [[nodiscard]] bool directMmioReadWord(std::uint32_t address, DirectMmioReadWord& out,
        DirectMmioEffects& effects) noexcept;
    [[nodiscard]] bool directReadWindow(std::uint32_t probe, DirectReadWindow& out) const noexcept;
    /** Borrow a committed-write binding for writable, non-executable RAM.
     * Declines with output untouched unless read/store-footprint tracking and
     * write journaling are off. Native writes must publish their exact
     * changed-byte count to both counters before returning or invoking an
     * observer. Mapping, tracking modes and bus identity
     * must remain fixed for the binding's lifetime; do not retain it past the
     * execution scope or move the bus while it is borrowed.
     */
    [[nodiscard]] bool directWriteWindow(std::uint32_t probe, DirectWriteWindow& out) noexcept;
    /**
     * @brief Width-generic backed-memory-only access without fault allocation.
     *
     * Same contract as tryFastRead32/Write32 for byte/halfword/word widths.
     * False leaves all state untouched.
     */
    [[nodiscard]] bool tryFastRead(
        std::uint32_t address, AccessSize size, std::uint64_t& value_out,
        AccessContext context) const noexcept;
    [[nodiscard]] bool tryFastWrite(
        std::uint32_t address, AccessSize size, std::uint64_t value,
        AccessContext context, bool require_nonexecutable_ram = false) noexcept;
    /**
     * @brief Single-probe bulk word transfer for multi-register handlers.
     *
     * One region lookup covers `count` consecutive words; false leaves all
     * state untouched, success performs every word (journal/footprint per
     * word, identical to sequential tryFastWrite32/Read32 calls). Restricted
     * stores (`require_nonexecutable_ram`) validate writable non-executable
     * RAM in that same lookup, independently of the reversible-memory mode.
     */
    [[nodiscard]] bool tryFastReadWords(
        std::uint32_t address, std::uint32_t count, std::uint32_t* values_out,
        AccessContext context) const noexcept;
    [[nodiscard]] bool tryFastWriteWords(
        std::uint32_t address, std::uint32_t count, const std::uint32_t* values,
        AccessContext context, bool require_nonexecutable_ram = false) noexcept;

    /** @brief Gets mapped ranges sorted by base address. */
    [[nodiscard]] std::vector<MemoryRegionInfo> regions() const;

    /**
     * @brief Reports whether [address, address+size) fits in one writable non-MMIO range.
     * Allocation-free equivalent of scanning regions(); for hot per-exception checks.
     */
    [[nodiscard]] bool containsWritableRange(std::uint32_t address, std::uint64_t size) const noexcept;

    /** @brief Side-effect-free proof of a directly mapped writable RAM range (no aliases). */
    [[nodiscard]] bool containsWritableRamRange(std::uint32_t address, std::uint64_t size) const noexcept;

    /** @brief Proves the actual direct MMIO device and device-relative offset of an access. */
    [[nodiscard]] bool isMmioDeviceRange(std::uint32_t address, std::uint32_t size,
        const MmioDevice& device, std::uint32_t expected_offset) const noexcept;

    /** @brief Enables/disables conservative data-read footprint collection (enabled by default). */
    void setReadFootprintTracking(bool enabled) noexcept;
    [[nodiscard]] bool readFootprintTracking() const noexcept { return read_footprint_tracking_; }

    /** @brief Enables/disables reversible RAM mutation journaling (enabled by default). */
    void setWriteJournalTracking(bool enabled) noexcept;
    [[nodiscard]] bool writeJournalTracking() const noexcept { return write_journal_tracking_; }

    /** @brief Restricts stores to non-executable RAM for reversible capsules. */
    void setReversibleRamOnly(bool enabled) noexcept { reversible_ram_only_ = enabled; }

    /** @brief Whether stores are currently restricted to non-executable RAM. */
    [[nodiscard]] bool reversibleRamOnly() const noexcept { return reversible_ram_only_; }

    /** @brief Makes shared MMIO return a side-effect-free worker synchronization fault. */
    void setSharedMmioTrapping(bool enabled) noexcept { trap_shared_mmio_ = enabled; }

    /** @brief Whether shared MMIO accesses currently stop before device dispatch. */
    [[nodiscard]] bool sharedMmioTrapping() const noexcept { return trap_shared_mmio_; }

    /** @brief Makes every MMIO access yield, for fully reversible worker windows. */
    void setAllMmioTrapping(bool enabled) noexcept { trap_all_mmio_ = enabled; }

    /** @brief Whether every MMIO access currently yields before dispatch. */
    [[nodiscard]] bool allMmioTrapping() const noexcept { return trap_all_mmio_; }

    /** @brief Whether any MMIO trap mode requires restartable CPU execution. */
    [[nodiscard]] bool mmioTrapping() const noexcept {
        return trap_shared_mmio_ || trap_all_mmio_;
    }

    /**
     * @brief Gets the generation of executable backing storage.
     *
     * The value changes whenever an executable mapping is created or its
     * directly backed bytes are modified. CPU instruction caches can use it as
     * a conservative self-modifying-code invalidation boundary.
     */
    [[nodiscard]] std::uint64_t executionGeneration() const noexcept {
        return execution_generation_;
    }

    /**
     * @brief Generation of externally observable data side effects.
     *
     * Changes on every MMIO read/write and every value-changing write to
     * directly backed memory. Plain RAM/ROM reads and idempotent backed writes
     * leave it unchanged so exact-state idle loops can be proven safely.
     */
    [[nodiscard]] std::uint64_t sideEffectGeneration() const noexcept {
        return side_effect_generation_;
    }

    /**
     * @brief Generation of peripheral (MMIO) accesses only.
     *
     * Unlike `sideEffectGeneration`, a plain backed-memory write leaves it
     * unchanged, so a caller can tell whether a committed step reached a device
     * and may therefore have retimed one, without walking any journal.
     */
    [[nodiscard]] std::uint64_t mmioGeneration() const noexcept {
        return mmio_generation_;
    }

    /** @brief Captures a marker for exact reversible-memory/MMIO loop proof. */
    [[nodiscard]] SideEffectCheckpoint sideEffectCheckpoint() const noexcept;

    /** @brief True when no MMIO occurred and all changed backed bytes were restored. */
    [[nodiscard]] bool sideEffectsRestoredSince(SideEffectCheckpoint checkpoint) const;

    /** @brief One exact guest data access captured for debugger watchpoints. */
    struct AccessWatchEntry {
        std::uint32_t address{0}; ///< First accessed byte.
        std::uint8_t width{0};    ///< Access width in bytes.
        bool write{false};        ///< True for stores, false for loads.
        std::uint32_t pc{0};
        std::optional<std::uint64_t> old_value;
        std::uint64_t value{0};
    };

    /**
     * @brief Enables exact guest data-access logging for debugger watchpoints.
     *
     * Disabled by default and cleared on every change. While enabled, every
     * guest read and store -- including MMIO -- appends to the log, which the
     * caller normally consumes after each instruction.
     */
    void setAccessWatchLog(bool enabled) noexcept;
    [[nodiscard]] bool accessWatchLogEnabled() const noexcept {
        return access_watch_log_enabled_;
    }
    [[nodiscard]] std::span<const AccessWatchEntry> accessWatchLog() const noexcept {
        return access_watch_log_;
    }
    void clearAccessWatchLog() noexcept { access_watch_log_.clear(); }

    /** @brief Returns and clears CPU backed-memory reads since the previous take. */
    [[nodiscard]] ReadFootprint takeReadFootprint() noexcept;
    [[nodiscard]] ReadFootprint readFootprint() const noexcept { return read_footprint_; }
    void restoreReadFootprint(const ReadFootprint& footprint) noexcept {
        read_footprint_ = read_footprint_tracking_ ? footprint : ReadFootprint{};
        if (!read_footprint_tracking_) read_footprint_.complete = false;
    }

    /** @brief Checks restored CPU writes and external writes against a read footprint. */
    [[nodiscard]] bool sideEffectsCompatibleSince(
        SideEffectCheckpoint checkpoint, const ReadFootprint& footprint
    ) const;

    /**
     * @brief Checks RAM inputs for a certified per-instruction RAM-neutral period.
     *
     * The supplied footprint must be complete and cover the union of every RAM
     * read and store performed by the certificate. Changed journaled bytes
     * outside that set are compatible regardless of write origin; changed
     * bytes inside it invalidate reuse. MMIO generations are ignored only here.
     * This is not a transaction-validity or rollback predicate. The caller MUST
     * capture restorationGeneration() with the checkpoint and require it to
     * match before reuse: journal sequence numbers can repeat after a rewind.
     */
    [[nodiscard]] bool ramInputsCompatibleSince(
        SideEffectCheckpoint checkpoint, const ReadFootprint& footprint
    ) const;

    /** @brief Whether backed-memory state can be transactionally restored. */
    [[nodiscard]] bool canRestoreSideEffects(SideEffectCheckpoint checkpoint) const noexcept;

    /** @brief Reverses backed-memory writes when no MMIO occurred since a checkpoint. */
    [[nodiscard]] bool restoreSideEffects(SideEffectCheckpoint checkpoint);

    /** @brief Monotonic invalidation token advanced after every successful restore. */
    [[nodiscard]] std::uint64_t restorationGeneration() const noexcept {
        return restoration_generation_;
    }

    /** @brief True when no MMIO read or write occurred since the checkpoint. */
    [[nodiscard]] bool mmioUnchangedSince(SideEffectCheckpoint checkpoint) const noexcept {
        return checkpoint.mmio_generation == mmio_generation_;
    }

private:
    struct Region;
    // Slot identity is implicit: while tracking, each mutation writes exactly
    // (sequence - 1) % capacity. Readers reject expired windows and tracking
    // generation changes before touching the ring. Rollback discards a suffix;
    // subsequent writes refill that suffix before its sequences can be read.
    struct BackedMutation {
        std::uint32_t address{0};
        std::uint8_t old_value{0};
        bool external{false};
    };
    static_assert(sizeof(BackedMutation) == 8U);

    static void addReadFootprint(ReadFootprint& footprint, std::uint32_t address) noexcept;
    void addAccessFootprint(std::uint32_t address, std::uint32_t width) const noexcept;
    void addStoreFootprint(std::uint32_t address, std::uint32_t width,
                           const AccessContext& context) noexcept;
    [[nodiscard]] static bool footprintContains(
        const ReadFootprint& footprint, std::uint32_t address
    ) noexcept;
    // Open-addressed address set reused across calls. Slots carry a generation
    // stamp so an untouched slot from an earlier call reads as empty without
    // clearing the table, keeping each window pass O(window) with no per-call
    // initialization. Used to find the first journal entry of each address in
    // one forward pass instead of rescanning the window per candidate.
    struct WindowAddressSet {
        static constexpr std::uint32_t size = 1U << 14U;
        struct Slot {
            std::uint32_t address{0};
            std::uint32_t stamp{0};
        };
        mutable std::array<Slot, size> slots{};
        mutable std::uint32_t generation{0};

        // Starts a fresh logical pass. Stale slots from earlier passes read as
        // empty because their stamp differs; only the rare wrap clears the table.
        void beginPass() const noexcept {
            std::uint32_t current = generation + 1U;
            if (current == 0U) {
                for (Slot& slot : slots) slot.stamp = 0U;
                current = 1U;
            }
            generation = current;
        }
        // Returns true when `address` was not present in this pass, then inserts it.
        [[nodiscard]] bool insertNew(std::uint32_t address) const noexcept {
            const std::uint32_t current = generation;
            std::uint32_t index = (address * 2654435761U) >> (32U - 14U);
            for (;;) {
                Slot& slot = slots[index];
                if (slot.stamp != current) {
                    slot.address = address;
                    slot.stamp = current;
                    return true;
                }
                if (slot.address == address) return false;
                index = (index + 1U) & (size - 1U);
            }
        }
    };
    mutable WindowAddressSet window_address_set_;
    void recordMutation(std::uint32_t address, std::uint8_t old_value, bool external) noexcept;
    void storeBackedBytes(Region& region, std::uint32_t address, std::uint32_t width,
                          std::uint64_t value, bool external) noexcept;
    [[nodiscard]] bool storeBackedWord(
        Region& region, std::size_t offset, std::uint32_t value, bool external
    ) noexcept;

    [[nodiscard]] MemoryResult<std::uint64_t> read(
        std::uint32_t address, AccessSize size, const AccessContext& context, std::uint32_t alias_depth
    ) const;
    [[nodiscard]] MemoryResult<std::uint64_t> write(
        std::uint32_t address,
        AccessSize size,
        std::uint64_t value,
        const AccessContext& context,
        std::uint32_t alias_depth
    );
    [[nodiscard]] Result<void> addRegion(std::unique_ptr<Region> region);
    [[nodiscard]] const Region* find(std::uint32_t address) const;
    [[nodiscard]] bool interceptsFlashStore(const Region& region, const AccessContext& context) const noexcept;
    [[nodiscard]] bool watchingGuest(const AccessContext& context) const noexcept {
        return access_watch_log_enabled_ && context.type != AccessType::debug
            && (context.cpu_data_access || context.pc != 0U);
    }
    void recordBackedWatchWrite(
        const Region& region, std::uint32_t address, std::uint32_t width,
        std::uint64_t value, const AccessContext& context
    ) noexcept;
    void chargeCpuData(
        std::uint32_t address, AccessSize size, const AccessContext& context
    ) const noexcept;
    [[nodiscard]] Region* find(std::uint32_t address);

    std::vector<std::unique_ptr<Region>> regions_;
    std::uint64_t execution_generation_{1};
    mutable std::uint64_t side_effect_generation_{1};
    mutable std::uint64_t mmio_generation_{1};
    std::uint64_t mutation_sequence_{0};

public:
    /** @brief Monotone backed-mutation sequence, for journal-capacity guards. */
    [[nodiscard]] std::uint64_t mutationSequence() const noexcept {
        return mutation_sequence_;
    }
    /** @brief Journal capacity, for restore-window guards. */
    [[nodiscard]] static constexpr std::size_t mutationJournalCapacity() noexcept {
        return mutation_journal_capacity;
    }

    /** @brief True when [address, address+size) lies wholly inside one MMIO region. */
    [[nodiscard]] bool isMmioRange(std::uint32_t address, std::uint32_t size) const noexcept;

    /**
     * @brief Performs one checked MMIO access ignoring reversible-span traps.
     *
     * Only call when isMmioRange() is true. A committed native span calls this
     * at the exact simulated time of the guest instruction, so the reversible
     * and trap flags used to decline speculative RAM must not hide the access.
     */
    [[nodiscard]] MemoryResult<std::uint64_t> readMmioChecked(
        std::uint32_t address, AccessSize size, const AccessContext& context
    );
    [[nodiscard]] MemoryResult<std::uint64_t> writeMmioChecked(
        std::uint32_t address, AccessSize size, std::uint64_t value, const AccessContext& context
    );

private:
    std::uint64_t journal_generation_{1};
    std::uint64_t restoration_generation_{0};
    bool write_journal_tracking_{true};
    static constexpr std::size_t mutation_journal_capacity = 8192U;
    std::array<BackedMutation, mutation_journal_capacity> mutation_journal_{};
    mutable ReadFootprint read_footprint_{};
    bool read_footprint_tracking_{true};
    mutable std::vector<AccessWatchEntry> access_watch_log_;
    bool access_watch_log_enabled_{false};
    std::uint8_t flash_data_latency_{0};
    FlashProgramHook flash_program_hook_;
    std::uint32_t* cpu_data_cycles_{nullptr};
    bool store_footprint_tracking_{false};
    bool trap_shared_mmio_{false};
    bool trap_all_mmio_{false};
    bool reversible_ram_only_{false};
};

} // namespace fil::mem
