#include "fil/sim/board.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string_view>

// Spec-backed conformance run of a compiled hard-float Cortex-M4F fixture.
// Sources: ARM DDI 0403E.e A7.7.228 (VCVT/VCVTR rounding), IEEE-754 binary32;
// hard-float ABI/build attributes follow the Arm EABI (IHI 0045). Conflicts are
// recorded in CONFLICTS.md.

namespace {

std::optional<std::uint32_t> hardFloatSymbol(
    const fil::elf::ElfImage& image,
    const std::string_view name
) {
    for (const auto& symbol : image.symbols()) {
        if (symbol.name == name) return symbol.address;
    }
    return std::nullopt;
}

std::optional<std::uint32_t> readHardFloatWord(
    fil::sim::Board& board,
    const std::string_view name
) {
    const auto address = hardFloatSymbol(board.image(), name);
    if (!address) return std::nullopt;
    const auto value = board.memory().read32(*address);
    if (!value) return std::nullopt;
    return value.value();
}

// Spec: DDI0403 A7.7.228: VCVT.S32.F32 / VCVT.U32.F32 without the R suffix
// always round toward zero, independent of FPSCR.RMode. IEEE-754 binary32
// arithmetic gives (1.5+2.25)*4.0=15.0, 9.0/4.0=2.25, (float)-37 = -37.0,
// (float)42 = 42.0. The ELF build attributes (Tag_ABI_VFP_args=1,
// Tag_CPU_arch=6/VFPv4-D16) are an Arm EABI property.
TEST(HardFloatFirmwareTest, ExecutesCompiledHardFloatFirmware) {
    fil::config::BoardConfig config;
    config.name = "hard-float-firmware";
    config.mcu_path = std::filesystem::path(FIL_SOURCE_DIR)
        / "configs/mcus/stm32g474retx.json";
    config.elf_path = std::filesystem::path(FIL_SOURCE_DIR)
        / "tests/fixtures/elf/hard_float.elf";
    config.vector_base = 0x08000000U;

    auto loaded = fil::sim::Board::load(config, true);
    EXPECT_TRUE(loaded.hasValue()) << "loads compiled Cortex-M4F hard-float fixture";
    if (!loaded) return;
    auto& board = *loaded.value();

    const auto& image = board.image();
    const auto& attributes = image.armAttributes();
    EXPECT_TRUE(image.hardFloatAbi()) << "fixture ELF declares the hard-float ABI";
    EXPECT_TRUE(attributes.fp_arch == 6U) << "fixture declares the VFPv4-D16 architecture";
    EXPECT_TRUE(attributes.hard_fp_use == 1U && attributes.vfp_args == 1U)
        << "fixture declares scalar HardFP use and VFP argument passing";

    const auto results = hardFloatSymbol(image, "hard_float_results");
    EXPECT_TRUE(results.has_value()) << "hard-float fixture exposes its result array";
    if (!results) return;

    fil::sim::BoardRunOptions options;
    options.max_instructions = 128U;
    options.duration_ns = 0U;
    options.detect_spin = false;
    const auto result = board.run(options);

    EXPECT_TRUE(result.reason != fil::sim::BoardStopReason::unimplemented_instruction)
        << "compiled hard-float firmware uses no unsupported instruction";
    EXPECT_TRUE(result.reason == fil::sim::BoardStopReason::breakpoint)
        << "compiled hard-float firmware completes and stops at BKPT";

    const std::array<std::uint32_t, 4> expected_float_bits{
        0x41700000U, // (1.5 + 2.25) * 4.0 = 15.0
        0x40100000U, // 9.0 / 4.0 = 2.25
        0xc2140000U, // signed -37 converted to float
        0x42280000U, // unsigned 42 converted to float
    };
    for (std::size_t index = 0; index < expected_float_bits.size(); ++index) {
        const auto value = board.memory().read32(
            *results + static_cast<std::uint32_t>(index * sizeof(std::uint32_t))
        );
        EXPECT_TRUE(value && value.value() == expected_float_bits[index])
            << "compiled scalar VFP result has exact binary32 bits";
    }
    // The fixture's C cast `(int32_t)value` compiles to VCVT.S32.F32 without
    // the R suffix, which always rounds toward zero (DDI0403 A7.7.228), not
    // FPSCR.RMode. -12.75 -> -12 and 255.75 -> 255.
    // CONFLICT: the old expectations (-13/256) assumed rounding-to-nearest.
    EXPECT_TRUE(readHardFloatWord(board, "hard_signed_result") == 0xfffffff4U)
        << "VCVT.S32.F32 truncates toward zero: -12.75 -> -12";
    EXPECT_TRUE(readHardFloatWord(board, "hard_unsigned_result") == 255U)
        << "VCVT.U32.F32 truncates toward zero: 255.75 -> 255";
    EXPECT_TRUE(readHardFloatWord(board, "hard_float_complete") == 0xf00dcafeU)
        << "hard-float main reaches its completion sentinel";
}

} // namespace
