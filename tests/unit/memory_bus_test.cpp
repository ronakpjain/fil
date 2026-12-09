#include "fil/elf/elf_loader.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/mem/mcu_map.hpp"
#include "fil/mem/mmio_router.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string_view>
#include <vector>

namespace {

class RecordingMmio final : public fil::mem::MmioDevice {
public:
    /** @brief Records one MMIO read and returns a fixed pattern. */
    fil::mem::MemoryResult<std::uint64_t> read(
        const std::uint32_t offset,
        const fil::mem::AccessSize size,
        const fil::mem::AccessContext& context
    ) override {
        ++read_count;
        last_offset = offset;
        last_size = size;
        last_context = context;
        return std::uint64_t{0x8877665544332211ULL};
    }

    /** @brief Records one MMIO write. */
    fil::mem::MemoryResult<std::uint64_t> write(
        const std::uint32_t offset,
        const fil::mem::AccessSize size,
        const std::uint64_t value,
        const fil::mem::AccessContext& context
    ) override {
        ++write_count;
        last_offset = offset;
        last_size = size;
        last_value = value;
        last_context = context;
        return std::uint64_t{0};
    }

    /** @brief Gets the test device name. */
    std::string_view name() const noexcept override { return "recording-mmio"; }

    fil::mem::MmioDomain domain(
        std::uint32_t, fil::mem::AccessSize
    ) const noexcept override {
        return shared ? fil::mem::MmioDomain::shared : fil::mem::MmioDomain::board_local;
    }

    bool shared{false};
    std::int32_t read_count{0};
    std::int32_t write_count{0};
    std::uint32_t last_offset{0};
    fil::mem::AccessSize last_size{fil::mem::AccessSize::byte};
    std::uint64_t last_value{0};
    fil::mem::AccessContext last_context;
};

/** @brief Deterministic no-op MMIO window used by map-construction tests. */
class ZeroMmio final : public fil::mem::MmioDevice {
public:
    fil::mem::MemoryResult<std::uint64_t> read(
        std::uint32_t,
        fil::mem::AccessSize,
        const fil::mem::AccessContext&
    ) override { return std::uint64_t{0}; }
    fil::mem::MemoryResult<std::uint64_t> write(
        std::uint32_t,
        fil::mem::AccessSize,
        std::uint64_t,
        const fil::mem::AccessContext&
    ) override { return std::uint64_t{0}; }
    std::string_view name() const noexcept override { return "zero-mmio"; }
};

/** @brief Creates a representative flash/RAM/boot-alias address map. */
fil::mem::MemoryBus basicBus() {
    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRom(0x08000000U, 32, "flash").hasValue()) << "maps flash";
    EXPECT_TRUE(bus.mapRam(0x20000000U, 32, "sram").hasValue()) << "maps SRAM";
    EXPECT_TRUE(bus.mapAlias(0x00000000U, 0x08000000U, 32, "boot-alias").hasValue())
        << "maps boot alias";
    return bus;
}

TEST(MemoryBusTest, GuestFlashStoresUseTheProgrammingHookWithoutMutatingBacking) {
    using namespace fil::mem;
    MemoryBus memory;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 32U, "flash"));
    ASSERT_TRUE(memory.mapAlias(0U, 0x08000000U, 32U, "boot"));
    unsigned writes = 0U;
    memory.setFlashProgramHook([&](auto address, auto size, auto value) {
        EXPECT_EQ(address, 0x08000004U);
        EXPECT_EQ(size, AccessSize::word);
        EXPECT_EQ(value, 0x12345678U);
        ++writes;
    });
    const AccessContext guest{AccessType::data_write, 0U, true};
    EXPECT_FALSE(memory.tryFastWrite32(0x08000004U, 0x12345678U, guest));
    ASSERT_TRUE(memory.write32(4U, 0x12345678U, guest));
    EXPECT_EQ(writes, 1U);
    EXPECT_EQ(memory.read32(4U).value(), 0xffffffffU);

    ASSERT_TRUE(memory.write32(4U, 0x12345678U, {AccessType::debug}));
    EXPECT_EQ(writes, 1U);
    EXPECT_EQ(memory.read32(0x08000004U).value(), 0x12345678U);
}

TEST(MemoryBusTest, DataCostsResolveAliasesAndDistinguishBusWidthsAndMasters) {
    using namespace fil::mem;
    MemoryBus memory;
    RecordingMmio apb, ahb;
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 32U, "flash"));
    ASSERT_TRUE(memory.mapAlias(0U, 0x08000000U, 32U, "boot"));
    ASSERT_TRUE(memory.mapRam(0x20000000U, 32U, "sram"));
    ASSERT_TRUE(memory.mapMmio(0x40000000U, 32U, apb, "apb"));
    ASSERT_TRUE(memory.mapMmio(0x40020000U, 32U, ahb, "ahb"));
    memory.setFlashDataLatency(4U);

    for (const auto master : {Master::cpu, Master::dma}) {
        EXPECT_EQ(memory.accessCost(0x08000000U, AccessSize::word, AccessType::data_read, master)
                      .busCycles(), 5U);
        EXPECT_EQ(memory.accessCost(0U, AccessSize::doubleword, AccessType::data_read, master)
                      .busCycles(), 10U);
        EXPECT_EQ(memory.accessCost(0U, AccessSize::word, AccessType::instruction_fetch, master)
                      .wait_states, 0U);
        EXPECT_EQ(memory.accessCost(0x20000003U, AccessSize::halfword, AccessType::data_read, master)
                      .busCycles(), 2U);
        EXPECT_EQ(memory.accessCost(0x40020000U, AccessSize::word, AccessType::data_read, master)
                      .bridge_cycles, 0U);
        const auto write = memory.accessCost(0x40000000U, AccessSize::word, AccessType::data_write, master);
        EXPECT_EQ(write.bridge_cycles, 1U);
        EXPECT_EQ(write.posted, master == Master::cpu);
    }
    EXPECT_EQ(apb.read_count + apb.write_count + ahb.read_count + ahb.write_count, 0);
}

/** @brief Bulk outputs and read dependencies match sequential checked words. */
TEST(MemoryBusTest, BulkReadMatchesWordReadsAcrossTrackingWidthsAndAlignment) {
    constexpr std::uint32_t base = 0x20000000U;
    for (unsigned kind = 0U; kind < 3U; ++kind) {
        fil::mem::MemoryBus bulk, scalar;
        std::array<std::uint8_t, 256> bytes{};
        for (std::size_t i = 0U; i < bytes.size(); ++i)
            bytes[i] = static_cast<std::uint8_t>(i * 73U + 19U);
        for (auto* bus : {&bulk, &scalar}) {
            if (kind == 0U) ASSERT_TRUE(bus->mapRam(base, bytes.size(), "ram", true));
            else if (kind == 1U) ASSERT_TRUE(bus->mapRom(base, bytes.size(), "rom"));
            else ASSERT_TRUE(bus->mapFlash(base, bytes.size(), "flash"));
            ASSERT_TRUE(bus->loadBytes(base, bytes));
        }
        for (unsigned mode = 0U; mode < 2U; ++mode) {
            const fil::mem::AccessContext context{
                mode == 1U ? fil::mem::AccessType::instruction_fetch : fil::mem::AccessType::data_read,
                0x08000000U};
            for (std::uint32_t align = 0U; align < 4U; ++align) {
                for (std::uint32_t count = 1U; count <= 16U; ++count) {
                    std::array<std::uint32_t, 18> actual, expected;
                    actual.fill(0xdeadbeefU); expected = actual;
                    const auto address = base + 64U + align;
                    for (std::uint32_t i = 0U; i < count; ++i) {
                        ASSERT_TRUE(bulk.tryFastRead32(address + i * 4U, actual[i + 1U], context));
                        const auto val = scalar.read32(address + i * 4U, context);
                        ASSERT_TRUE(val.hasValue());
                        expected[i + 1U] = val.value();
                    }
                    ASSERT_EQ(actual, expected) << kind << "/" << mode << "/" << align << "/" << count;
                }
            }
        }
    }
}

/** @brief Verifies little-endian aligned, unaligned, and alias accesses. */
TEST(MemoryBusTest, LocalityRangeProofsVerifyActualMappingsWithoutEffects) {
    fil::mem::MemoryBus memory;
    RecordingMmio trusted, other;
    ASSERT_TRUE(memory.mapRam(0x20000000U, 16U, "ram"));
    ASSERT_TRUE(memory.mapFlash(0x08000000U, 16U, "flash"));
    ASSERT_TRUE(memory.mapAlias(0x10000000U, 0x20000000U, 16U, "ram-alias"));
    ASSERT_TRUE(memory.mapMmio(0x40000000U, 16U, trusted, "trusted"));
    const auto gen = memory.sideEffectGeneration();
    EXPECT_TRUE(memory.containsWritableRamRange(0x2000000eU, 2U));
    EXPECT_FALSE(memory.containsWritableRamRange(0x2000000eU, 3U));
    EXPECT_FALSE(memory.containsWritableRamRange(0x20000000U, 0U));
    EXPECT_FALSE(memory.containsWritableRamRange(0x20000000U, 0x100000000ULL));
    EXPECT_FALSE(memory.containsWritableRamRange(0x08000000U, 2U));
    EXPECT_FALSE(memory.containsWritableRamRange(0x10000000U, 2U));
    EXPECT_TRUE(memory.isMmioDeviceRange(0x40000004U, 2U, trusted, 4U));
    EXPECT_FALSE(memory.isMmioDeviceRange(0x40000004U, 2U, other, 4U));
    EXPECT_FALSE(memory.isMmioDeviceRange(0x40000004U, 2U, trusted, 0U));
    EXPECT_FALSE(memory.isMmioDeviceRange(0x4000000fU, 2U, trusted, 15U));
    EXPECT_EQ(trusted.read_count, 0);
    EXPECT_EQ(trusted.write_count, 0);
    EXPECT_EQ(memory.sideEffectGeneration(), gen);
}

TEST(MemoryBusTest, ReadsAndWritesBackedMemory) {
    auto bus = basicBus();
    const std::vector<std::uint8_t> flash = {0x10, 0x21, 0x32, 0x43, 0x54, 0x65};
    EXPECT_TRUE(bus.loadBytes(0x08000000U, flash).hasValue())
        << "loads bytes into ROM during setup";

    const auto word = bus.read32(0x08000000U);
    const auto unaligned = bus.read32(0x08000001U);
    const auto alias = bus.read16(0x00000002U);
    EXPECT_TRUE(word && word.value() == 0x43322110U) << "reads little-endian ROM word";
    EXPECT_TRUE(unaligned && unaligned.value() == 0x54433221U) << "composes unaligned ROM word";
    EXPECT_TRUE(alias && alias.value() == 0x4332U) << "translates boot alias reads";

    EXPECT_TRUE(bus.write32(0x20000001U, 0xa1b2c3d4U).hasValue()) << "writes unaligned SRAM word";
    const auto ram = bus.read32(0x20000001U);
    EXPECT_TRUE(ram && ram.value() == 0xa1b2c3d4U) << "reads back unaligned SRAM word";

    const auto rom_write = bus.write8(0x08000000U, 0);
    EXPECT_TRUE(!rom_write && rom_write.fault().reason == fil::mem::BusFaultReason::write_protected)
        << "rejects CPU writes to ROM";
}

/** @brief Verifies precise range and permission faults. */
TEST(MemoryBusTest, ReportsStructuredFaults) {
    auto bus = basicBus();
    const auto unmapped = bus.read32(0x60000000U);
    const auto crossing = bus.read16(0x2000001fU);
    const auto overflow = bus.read32(0xfffffffeU);
    const auto execute_ram = bus.read16(
        0x20000000U,
        fil::mem::AccessContext{fil::mem::AccessType::instruction_fetch, 0x08000100U}
    );
    const auto execute_flash = bus.read16(
        0x08000000U,
        fil::mem::AccessContext{fil::mem::AccessType::instruction_fetch, 0x08000100U}
    );

    EXPECT_TRUE(!unmapped && unmapped.fault().reason == fil::mem::BusFaultReason::unmapped)
        << "reports unmapped reads";
    EXPECT_TRUE(!crossing && crossing.fault().reason == fil::mem::BusFaultReason::cross_region)
        << "reports cross-region accesses";
    EXPECT_TRUE(!overflow && overflow.fault().reason == fil::mem::BusFaultReason::address_overflow)
        << "reports address overflow";
    EXPECT_TRUE(
        !execute_ram && execute_ram.fault().reason == fil::mem::BusFaultReason::execute_protected)
        << "enforces execute permission";
    EXPECT_TRUE(execute_flash.hasValue()) << "allows instruction fetch from executable flash";
    EXPECT_TRUE(
        !execute_ram &&
        fil::mem::formatBusFault(execute_ram.fault()).find("pc=0x08000100") != std::string::npos)
        << "fault formatting includes originating PC";
}

/** @brief Verifies MMIO accesses retain width and dispatch exactly once. */
TEST(MemoryBusTest, DispatchesMmioIndivisibly) {
    fil::mem::MemoryBus bus;
    RecordingMmio device;
    EXPECT_TRUE(bus.mapMmio(0x40001000U, 16, device, "test-device").hasValue())
        << "maps MMIO device";

    const auto read = bus.read32(0x40001004U);
    EXPECT_TRUE(read && read.value() == 0x44332211U) << "masks MMIO read to requested width";
    EXPECT_TRUE(device.read_count == 1) << "dispatches one MMIO read";
    EXPECT_TRUE(device.last_offset == 4 && device.last_size == fil::mem::AccessSize::word)
        << "preserves MMIO offset and width";

    const auto write = bus.write16(0x40001002U, 0xabcdU);
    EXPECT_TRUE(write.hasValue() && device.write_count == 1) << "dispatches one MMIO write";
    EXPECT_TRUE(device.last_offset == 2 && device.last_value == 0xabcdU)
        << "preserves MMIO write value";

    const auto crossing = bus.read32(0x4000100eU);
    EXPECT_TRUE(!crossing && device.read_count == 1)
        << "rejects cross-boundary MMIO before dispatch";
}

/** @brief Verifies explicit little-endian byte decoding for every access width. */
TEST(MemoryBusTest, DecodesLittleEndianBytesAtEveryWidth) {
    constexpr std::uint8_t bytes[] = {0x10U, 0x32U, 0x54U, 0x76U,
                                      0x98U, 0xbaU, 0xdcU, 0xfeU};
    EXPECT_TRUE(fil::mem::detail::decodeLittleEndianBytes(bytes, 1U) == 0x10U);
    EXPECT_TRUE(fil::mem::detail::decodeLittleEndianBytes(bytes, 2U) == 0x3210U);
    EXPECT_TRUE(fil::mem::detail::decodeLittleEndianBytes(bytes, 4U) == 0x76543210U);
    EXPECT_TRUE(fil::mem::detail::decodeLittleEndianBytes(bytes, 8U) == 0xfedcba9876543210ULL);
}

/** @brief Verifies shared access-width helpers cover every MMIO width. */
TEST(MemoryBusTest, ValidatesAccessWidthUtilities) {
    using fil::mem::AccessSize;
    EXPECT_TRUE(fil::mem::validAccessSize(AccessSize::byte) &&
                fil::mem::validAccessSize(AccessSize::halfword) &&
                fil::mem::validAccessSize(AccessSize::word) &&
                fil::mem::validAccessSize(AccessSize::doubleword) &&
                !fil::mem::validAccessSize(static_cast<AccessSize>(3U)))
        << "recognizes only supported access widths";
    EXPECT_TRUE(fil::mem::accessWidthMask(AccessSize::byte) == 0xffU &&
                fil::mem::accessWidthMask(AccessSize::halfword) == 0xffffU &&
                fil::mem::accessWidthMask(AccessSize::word) == 0xffffffffU &&
                fil::mem::accessWidthMask(AccessSize::doubleword) == 0xffffffffffffffffULL)
        << "builds width masks without full-width shifts";
}

/** @brief Verifies compact memory results preserve values and deep-copy faults. */
TEST(MemoryBusTest, CopiesMemoryResultsSafely) {
    fil::mem::MemoryResult<std::uint32_t> success{0x12345678U};
    const auto copied_success = success;
    EXPECT_TRUE(copied_success && copied_success.value() == success.value())
        << "copies successful memory results";

    fil::mem::BusFault fault;
    fault.reason = fil::mem::BusFaultReason::device_error;
    fault.address = 0x40000010U;
    fault.region = "device";
    fault.message = "rejected";
    fil::mem::MemoryResult<std::uint32_t> failure{fault};
    auto copied_failure = failure;
    copied_failure.fault().region = "copy";
    EXPECT_TRUE(!failure && !copied_failure && failure.fault().region == "device" &&
                copied_failure.fault().region == "copy")
        << "deep-copies memory faults";

    success = failure;
    EXPECT_TRUE(!success && success.fault().reason == fil::mem::BusFaultReason::device_error)
        << "copy-assigns failed memory results";
}

/** @brief Verifies the region cache rechecks mappings that share one slot. */
TEST(MemoryBusTest, HandlesRegionCacheCollisions) {
    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRam(0x20000000U, 16U, "low").hasValue() &&
                bus.mapRam(0x20ff0000U, 16U, "high").hasValue())
        << "maps two regions in one dispatch-cache slot";
    static_cast<void>(bus.write32(0x20000000U, 0x11223344U));
    static_cast<void>(bus.write32(0x20ff0000U, 0xaabbccddU));

    bool values_match = true;
    for (std::uint32_t iteration = 0; iteration < 4U; ++iteration) {
        const auto low = bus.read32(0x20000000U);
        const auto high = bus.read32(0x20ff0000U);
        values_match = values_match
            && low && low.value() == 0x11223344U
            && high && high.value() == 0xaabbccddU;
    }
    EXPECT_TRUE(values_match) << "cache collisions fall back to the authoritative region map";
}

/** @brief Verifies map-time overlap, wraparound, and alias validation. */
TEST(MemoryBusTest, ValidatesRegionMaps) {
    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRam(0x20000000U, 32, "ram").hasValue()) << "maps initial region";
    EXPECT_TRUE(!bus.mapRom(0x20000010U, 32, "overlap")) << "rejects overlapping regions";
    EXPECT_TRUE(!bus.mapRam(0xfffffff0U, 32, "wrapping")) << "rejects wrapping regions";
    EXPECT_TRUE(!bus.mapAlias(0, 0x30000000U, 16, "bad-alias"))
        << "rejects aliases to unmapped targets";
}

TEST(MemoryBusTest, WordReadFastPathPreservesBoundsPermissionsAndUpdatedBacking) {
    using namespace fil::mem;
    MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 8U, "data"));
    ASSERT_TRUE(bus.mapRam(0x20000100U, 8U, "code", true));
    ASSERT_TRUE(bus.mapRam(0xfffffff8U, 8U, "top"));
    ASSERT_TRUE(bus.mapRam(0x20000200U, 3U, "tiny"));
    const AccessContext data{AccessType::data_read, 0x08001000U};
    const AccessContext fetch{AccessType::instruction_fetch, 0x08001000U};
    std::uint32_t value = 0xfeedfaceU;
    for (unsigned pass = 0; pass < 3U; ++pass) {
        ASSERT_TRUE(bus.tryFastRead32(0x20000004U, value, data));
        EXPECT_EQ(value, 0U);
        EXPECT_FALSE(bus.tryFastRead32(0x20000004U, value, fetch));
        EXPECT_TRUE(bus.tryFastRead32(0x20000104U, value, fetch));
        ASSERT_TRUE(bus.write32(0xfffffffCU, pass + 1U));
        EXPECT_TRUE(bus.tryFastRead32(0xfffffffCU, value, data));
        EXPECT_EQ(value, pass + 1U);
        for (const auto address : {0x20000005U, 0x20000008U, 0x20000200U, 0xfffffffdU, 0U}) {
            value = 0xfeedfaceU;
            EXPECT_FALSE(bus.tryFastRead32(address, value, data));
            EXPECT_EQ(value, 0xfeedfaceU);
        }
    }
    ASSERT_TRUE(bus.write32(0x20000000U, 0x11223344U));
    ASSERT_TRUE(bus.tryFastRead32(0x20000000U, value, data));
    EXPECT_EQ(value, 0x11223344U);
    ASSERT_TRUE(bus.write32(0x20000000U, 0xaabbccddU));
    ASSERT_TRUE(bus.tryFastRead32(0x20000000U, value, data));
    EXPECT_EQ(value, 0xaabbccddU);
}

/** @brief Verifies sub-device routing and aggregate lenient unknown handling. */
TEST(MemoryBusTest, RoutesMmioWindows) {
    fil::mem::MemoryBus bus;
    fil::mem::MmioRouter router(0x40000000U, 0x1000U, "peripherals");
    RecordingMmio device;
    EXPECT_TRUE(router.map(0x100U, 0x20U, device, "child").hasValue()) << "maps MMIO child route";
    EXPECT_TRUE(!router.map(0x110U, 0x20U, device, "overlap"))
        << "rejects overlapping MMIO child route";
    EXPECT_TRUE(bus.mapMmio(0x40000000U, 0x1000U, router, "peripherals").hasValue())
        << "maps routed MMIO window";

    const auto routed = bus.read32(0x40000104U);
    const auto unknown_read = bus.read32(0x40000200U);
    const auto unknown_write = bus.write16(0x40000200U, 0x1234U);
    EXPECT_TRUE(routed && device.last_offset == 4U) << "routes access with child-relative offset";
    EXPECT_TRUE(unknown_read && unknown_read.value() == 0U && unknown_write)
        << "handles unknown MMIO leniently";
    const auto unknown = router.unknownAccesses();
    EXPECT_TRUE(unknown.size() == 1 && unknown[0].address == 0x40000200U && unknown[0].reads == 1 &&
                unknown[0].writes == 1)
        << "aggregates unknown MMIO counts by absolute address";

    router.setLenient(false);
    const auto strict = bus.read32(0x40000300U);
    EXPECT_TRUE(!strict && strict.fault().reason == fil::mem::BusFaultReason::device_error)
        << "faults on unknown MMIO in strict mode";
}

TEST(MemoryBusTest, RouterCacheKeepsFullWidthChecksAndMappingChanges) {
    using fil::mem::AccessSize;
    fil::mem::MmioRouter router(0x40000000U, 0x1000U, "peripherals", false);
    RecordingMmio upper, lower, adjacent;
    upper.shared = true;
    ASSERT_TRUE(router.map(0x200U, 0x10U, upper, "upper"));
    ASSERT_TRUE(router.read(0x204U, AccessSize::word, {}));
    EXPECT_EQ(upper.last_offset, 4U);
    ASSERT_TRUE(router.map(0x100U, 0x10U, lower, "lower"));
    ASSERT_TRUE(router.map(0x110U, 0x10U, adjacent, "adjacent"));
    ASSERT_TRUE(router.read(0x104U, AccessSize::word, {}));
    EXPECT_EQ(lower.last_offset, 4U);
    EXPECT_FALSE(router.read(0x10fU, AccessSize::word, {}));
    EXPECT_EQ(adjacent.read_count, 0U);
    ASSERT_TRUE(router.read(0x110U, AccessSize::word, {}));
    EXPECT_EQ(adjacent.last_offset, 0U);
    EXPECT_EQ(router.domain(0x204U, AccessSize::word), fil::mem::MmioDomain::shared);
    EXPECT_EQ(router.domain(0x104U, AccessSize::word), fil::mem::MmioDomain::board_local);
    EXPECT_FALSE(router.read(0U, AccessSize::word, {}));
    EXPECT_FALSE(router.read(0xfffU, AccessSize::word, {}));
    router.setLenient(true);
    ASSERT_TRUE(router.read(0x300U, AccessSize::word, {}));
    ASSERT_TRUE(router.map(0x300U, 0x10U, lower, "formerly-unknown"));
    ASSERT_TRUE(router.write(0x304U, AccessSize::word, 7U, {}));
    EXPECT_EQ(lower.write_count, 1U);
    EXPECT_EQ(lower.last_offset, 4U);
    EXPECT_EQ(router.unknownAccesses().size(), 1U);
}

/** @brief Verifies ELF bytes load at physical addresses without initializing runtime SRAM. */
TEST(MemoryBusTest, MaterializesElfLoadImage) {
    const auto fixture = std::filesystem::path(FIL_SOURCE_DIR) / "tests/fixtures/elf/split_image.elf";
    const auto image = fil::elf::load(fixture);
    EXPECT_TRUE(image.hasValue()) << "loads ELF fixture for memory materialization";
    if (!image) return;

    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRom(0x08000000U, 64, "flash").hasValue()) << "maps fixture flash";
    EXPECT_TRUE(bus.mapRam(0x20000000U, 64, "sram").hasValue()) << "maps fixture SRAM";
    EXPECT_TRUE(bus.materialize(image.value()).hasValue()) << "materializes ELF image";

    const auto vector = bus.read32(0x08000000U);
    const auto initializer = bus.read32(0x08000018U);
    const auto runtime_data = bus.read32(0x20000000U);
    const auto erased = bus.read8(0x08000030U);
    EXPECT_TRUE(vector && vector.value() == 0x20020000U) << "loads vector bytes into flash";
    EXPECT_TRUE(initializer && initializer.value() == 0x12345678U)
        << "loads .data initializer at physical flash address";
    EXPECT_TRUE(runtime_data && runtime_data.value() == 0)
        << "leaves .data runtime SRAM at reset value";
    EXPECT_TRUE(erased && erased.value() == 0xffU) << "leaves unloaded ROM bytes erased";
}

/** @brief Verifies config-driven STM32 map construction and reset validation. */
TEST(MemoryBusTest, BuildsMcuResetMap) {
    const auto fixture = std::filesystem::path(FIL_SOURCE_DIR) / "tests/fixtures/elf/split_image.elf";
    const auto image = fil::elf::load(fixture);
    if (!image) {
        EXPECT_TRUE(false) << "loads ELF fixture for MCU map";
        return;
    }
    const fil::config::McuConfig mcu{
        1, "fixture-mcu", 0x08000000U, 0x1000U,
        0x20000000U, 0x20000U, 0x10000000U, 0x8000U,
    };
    ZeroMmio peripherals;
    ZeroMmio system;
    auto memory = fil::mem::buildMcuMemoryMap(
        mcu, image.value(), {peripherals, system}
    );
    EXPECT_TRUE(memory.hasValue()) << "builds standard config-driven MCU memory map";
    if (!memory) return;
    const auto regions = memory.value().regions();
    EXPECT_TRUE(regions.size() == 7) << "maps all standard memory windows";
    const auto aliased_vector = memory.value().read32(0x00000000U);
    EXPECT_TRUE(aliased_vector && aliased_vector.value() == image.value().initialMsp())
        << "boot alias exposes loaded vector table";
}

} // namespace

/** @brief Runs all memory bus unit-test cases. */
