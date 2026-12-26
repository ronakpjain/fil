#pragma once

/** @file cpu_profiles.hpp
 *  @brief Selectable Cortex-M and Cortex-A CPU profiles shared by cores and CLI.
 */

#include <cstdint>
#include <optional>
#include <string_view>

namespace fil::cpu {
/** @brief Supported 32-bit Cortex-M profiles. */
enum class MProfile : std::uint8_t {
    m4,
    m7,
    m33,
};

/** @brief Supported 64-bit Cortex-A profiles. */
enum class AProfile : std::uint8_t {
    a35,
    a53,
    a55,
    a57,
    a72,
    a76,
};

struct McuProfileInfo {
    MProfile profile;
    std::string_view name;
    std::string_view architecture;
    std::uint32_t cpuid;
    bool double_precision_fpu;
    bool dsp;
    bool mpu;
    bool cache;
    bool trustzone;
};

struct AProfileInfo {
    AProfile profile;
    std::string_view name;
    std::string_view architecture;
    std::string_view fdt_compatible;
    unsigned part;
    std::uint32_t midr;
    unsigned l1_icache_ways;
    unsigned l1_icache_sets;
    unsigned l1_dcache_ways;
    unsigned l1_dcache_sets;
    unsigned l2_ways;
    unsigned l2_sets;
};

[[nodiscard]] std::optional<MProfile> parseMProfile(std::string_view name);
[[nodiscard]] std::optional<AProfile> parseAProfile(std::string_view name);
[[nodiscard]] const McuProfileInfo& mcuProfile(MProfile profile);
[[nodiscard]] const AProfileInfo& aProfile(AProfile profile);
} // namespace fil::cpu
