#pragma once

/** @file cpu_profiles.hpp
 *  @brief Selectable Cortex-M and Cortex-A CPU profiles shared by cores and CLI.
 */

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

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

/** @brief Instruction set family of one configured CPU core. */
enum class CoreKind : std::uint8_t {
    cortex_m,
    cortex_a,
};

/** @brief One named CPU core in an MCU or SoC topology. */
struct CoreConfig {
    std::string name; ///< Stable core name, unique within the SoC.
    CoreKind kind{CoreKind::cortex_m}; ///< Cortex-M or Cortex-A family.
    MProfile m_profile{MProfile::m4}; ///< M-profile when kind is cortex_m.
    AProfile a_profile{AProfile::a53}; ///< A-profile when kind is cortex_a.
};

[[nodiscard]] inline CoreConfig cortexMCore(std::string name, const MProfile profile) {
    return {std::move(name), CoreKind::cortex_m, profile, AProfile::a53};
}

[[nodiscard]] inline CoreConfig cortexACore(std::string name, const AProfile profile) {
    return {std::move(name), CoreKind::cortex_a, MProfile::m4, profile};
}

[[nodiscard]] std::optional<MProfile> parseMProfile(std::string_view name);
[[nodiscard]] std::optional<AProfile> parseAProfile(std::string_view name);
[[nodiscard]] const McuProfileInfo& mcuProfile(MProfile profile);
[[nodiscard]] const AProfileInfo& aProfile(AProfile profile);
[[nodiscard]] std::string_view coreProfileName(const CoreConfig& core) noexcept;
} // namespace fil::cpu
