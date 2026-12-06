#include "fil/elf/elf_loader.hpp"

#include "../fixture_support.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace {

const std::filesystem::path fixture_path =
    std::filesystem::path(FIL_SOURCE_DIR) / "tests/fixtures/elf/split_image.elf";

/// @brief Reads the committed synthetic ELF fixture.
std::vector<std::uint8_t> fixtureBytes() {
    std::ifstream input(fixture_path, std::ios::binary);
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

/// @brief Writes a mutated ELF image for a negative parser test.
std::filesystem::path writeTemporaryElf(
    const fil::test::TemporaryDirectory& directory,
    const std::string& name,
    const std::vector<std::uint8_t>& bytes
) {
    const auto* data = reinterpret_cast<const char*>(bytes.data());
    return directory.write(name, std::string_view(data, bytes.size()));
}

/// @brief Writes a little-endian 32-bit value into fixture bytes.
void writeU32(std::vector<std::uint8_t>& bytes, const std::size_t offset, const std::uint32_t value) {
    bytes[offset] = static_cast<std::uint8_t>(value);
    bytes[offset + 1] = static_cast<std::uint8_t>(value >> 8U);
    bytes[offset + 2] = static_cast<std::uint8_t>(value >> 16U);
    bytes[offset + 3] = static_cast<std::uint8_t>(value >> 24U);
}

/// @brief Verifies split physical/load and virtual/runtime addresses.
TEST(ElfLoaderTest, LoadsSplitAddressImage) {
    const auto image = fil::elf::load(fixture_path);
    EXPECT_TRUE(image.hasValue()) << "loads synthetic ELF fixture";
    if (!image) {
        return;
    }

    EXPECT_TRUE(image.value().entryPoint() == 0x08000009U) << "reads ELF entry point";
    EXPECT_TRUE(image.value().initialMsp() == 0x20020000U) << "reads initial MSP";
    EXPECT_TRUE(image.value().resetHandler() == 0x08000009U) << "reads reset vector";
    EXPECT_TRUE(image.value().hardFloatAbi()) << "reads hard-float EABI flag";
    EXPECT_TRUE(image.value().segments().size() == 3) << "reads all PT_LOAD segments";

    const auto& data_segment = image.value().segments()[1];
    EXPECT_TRUE(data_segment.physical_address == 0x08000018U) << "preserves .data load address";
    EXPECT_TRUE(data_segment.virtual_address == 0x20000000U) << "preserves .data runtime address";
    const auto initializer = image.value().readLoadImage(0x08000018U, 4);
    EXPECT_TRUE(
        initializer && initializer.value() == std::vector<std::uint8_t>({0x78, 0x56, 0x34, 0x12}))
        << "reads .data initializer from flash load address";
    EXPECT_TRUE(!image.value().readLoadImage(0x20000000U, 4))
        << "does not confuse .data runtime address with load address";
}

/// @brief Verifies symbol and ARM build-attribute parsing.
TEST(ElfLoaderTest, LoadsSymbolsAndAttributes) {
    const auto image = fil::elf::load(fixture_path);
    if (!image) {
        EXPECT_TRUE(false) << "fixture is available for metadata test";
        return;
    }

    const fil::elf::ElfSymbol* reset = image.value().symbolAtOrBefore(0x0800000aU);
    EXPECT_TRUE(reset != nullptr && reset->name == "Reset_Handler")
        << "finds nearest function symbol";
    EXPECT_TRUE(reset != nullptr && reset->function) << "preserves function symbol type";
    EXPECT_TRUE(reset != nullptr && reset->address == 0x08000008U)
        << "normalizes the Thumb bit in function symbol addresses";
    EXPECT_TRUE(image.value().armAttributes().cpu_name == std::optional<std::string>("Cortex-M4"))
        << "reads ARM CPU name attribute";
    EXPECT_TRUE(image.value().armAttributes().thumb_isa_use == 2U) << "reads Thumb-2 attribute";
    EXPECT_TRUE(image.value().armAttributes().fp_arch == 6U) << "reads FPv4-D16 attribute";
    EXPECT_TRUE(image.value().armAttributes().vfp_args == 1U) << "reads VFP argument attribute";
}

/// @brief Verifies malformed and ambiguous ELF images are rejected.
TEST(ElfLoaderTest, RejectsMalformedImages) {
    fil::test::TemporaryDirectory directory{"fil-elf-tests"};
    auto bad_magic_bytes = fixtureBytes();
    bad_magic_bytes[0] = 0;
    const auto bad_magic = fil::elf::load(
        writeTemporaryElf(directory, "bad-magic.elf", bad_magic_bytes)
    );

    auto bad_sizes_bytes = fixtureBytes();
    // ELF32 e_phoff is at 28; p_filesz/p_memsz are at +16/+20 in the first entry.
    const std::uint32_t program_headers = static_cast<std::uint32_t>(bad_sizes_bytes[28])
        | (static_cast<std::uint32_t>(bad_sizes_bytes[29]) << 8U)
        | (static_cast<std::uint32_t>(bad_sizes_bytes[30]) << 16U)
        | (static_cast<std::uint32_t>(bad_sizes_bytes[31]) << 24U);
    writeU32(bad_sizes_bytes, program_headers + 16U, 64U);
    writeU32(bad_sizes_bytes, program_headers + 20U, 32U);
    const auto bad_sizes = fil::elf::load(
        writeTemporaryElf(directory, "bad-sizes.elf", bad_sizes_bytes)
    );

    auto overlap_bytes = fixtureBytes();
    writeU32(overlap_bytes, program_headers + 32U + 12U, 0x08000000U);
    const auto overlap = fil::elf::load(
        writeTemporaryElf(directory, "overlap.elf", overlap_bytes)
    );

    auto wrap_bytes = fixtureBytes();
    writeU32(wrap_bytes, program_headers + 32U + 12U, 0xfffffffeU);
    const auto wrap = fil::elf::load(writeTemporaryElf(directory, "wrap.elf", wrap_bytes));

    std::vector<std::uint8_t> truncated(20, 0);
    const auto short_file = fil::elf::load(
        writeTemporaryElf(directory, "truncated.elf", truncated)
    );
    const auto bad_vector = fil::elf::load(fixture_path, 0x08010000U);

    EXPECT_TRUE(!bad_magic && bad_magic.error().message.find("magic") != std::string::npos)
        << "rejects bad ELF magic";
    EXPECT_TRUE(!bad_sizes && bad_sizes.error().message.find("p_filesz") != std::string::npos)
        << "rejects p_filesz greater than p_memsz";
    EXPECT_TRUE(!overlap && overlap.error().message.find("overlap") != std::string::npos)
        << "rejects conflicting load-address overlap";
    EXPECT_TRUE(!wrap && wrap.error().message.find("wraps") != std::string::npos)
        << "rejects target address wraparound";
    EXPECT_TRUE(!short_file && short_file.error().message.find("smaller") != std::string::npos)
        << "rejects truncated ELF headers";
    EXPECT_TRUE(!bad_vector && bad_vector.error().message.find("vector table") != std::string::npos)
        << "rejects vector bases outside load memory";
}

/// @brief Exercises a broader malformed-corpus table for structural ELF fields.
TEST(ElfLoaderTest, RejectsMalformedCorpusVariants) {
    fil::test::TemporaryDirectory directory{"fil-elf-corpus-tests"};
    const auto baseline = fixtureBytes();
    const auto writeU16 = [](std::vector<std::uint8_t>& bytes, const std::size_t offset,
                             const std::uint16_t value) {
        bytes[offset] = static_cast<std::uint8_t>(value);
        bytes[offset + 1] = static_cast<std::uint8_t>(value >> 8U);
    };
    const auto expectRejected = [&](const std::string& name, const auto& mutate) {
        auto bytes = baseline;
        mutate(bytes);
        const auto image = fil::elf::load(writeTemporaryElf(directory, name, bytes));
        EXPECT_FALSE(image.hasValue()) << "malformed corpus case was accepted: " << name;
    };
    const std::uint32_t program_headers = static_cast<std::uint32_t>(baseline[28])
        | (static_cast<std::uint32_t>(baseline[29]) << 8U)
        | (static_cast<std::uint32_t>(baseline[30]) << 16U)
        | (static_cast<std::uint32_t>(baseline[31]) << 24U);

    expectRejected("class64.elf", [](auto& bytes) { bytes[4] = 2U; });
    expectRejected("big-endian.elf", [](auto& bytes) { bytes[5] = 2U; });
    expectRejected("bad-ident-version.elf", [](auto& bytes) { bytes[6] = 0U; });
    expectRejected("short-header-size.elf",
        [&](auto& bytes) { writeU16(bytes, 40U, 40U); });
    expectRejected("zero-phdr-entry-size.elf",
        [&](auto& bytes) { writeU16(bytes, 42U, 0U); });
    expectRejected("huge-phdr-count.elf",
        [&](auto& bytes) { writeU16(bytes, 44U, 0xffffU); });
    expectRejected("phdr-outside-file.elf",
        [](auto& bytes) { writeU32(bytes, 28U, 0xfffffff0U); });
    expectRejected("segment-outside-file.elf",
        [&](auto& bytes) { writeU32(bytes, program_headers + 4U, 0xfffffff0U); });
    expectRejected("segment-size-overflow.elf", [&](auto& bytes) {
        writeU32(bytes, program_headers + 16U, 0xffffffffU);
        writeU32(bytes, program_headers + 20U, 0xffffffffU);
    });
}

} // namespace

/// @brief Runs all ELF loader unit-test cases.
