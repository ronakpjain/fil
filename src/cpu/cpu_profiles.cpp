#include "fil/cpu/cpu_profiles.hpp"

#include <array>

namespace fil::cpu {
namespace {
constexpr std::array<McuProfileInfo, 3> mcu_profiles{{
    {MProfile::m4, "cortex-m4", "armv7e-m", 0x410fc241U, false, true, true, false, false},
    {MProfile::m7, "cortex-m7", "armv7e-m", 0x410fc271U, true, true, true, true, false},
    {MProfile::m33, "cortex-m33", "armv8-m.main", 0x410fd211U, false, true, true, false, true},
}};

constexpr std::array<AProfileInfo, 6> a_profiles{{
    {AProfile::a35, "cortex-a35", "armv8-a", "arm,cortex-a35", 0xd04U, 0x410fd041U, 2, 256, 2, 256, 4, 512},
    {AProfile::a53, "cortex-a53", "armv8-a", "arm,cortex-a53", 0xd03U, 0x410fd034U, 2, 256, 4, 128, 8, 1024},
    {AProfile::a55, "cortex-a55", "armv8.2-a", "arm,cortex-a55", 0xd05U, 0x410fd052U, 2, 256, 2, 256, 4, 512},
    {AProfile::a57, "cortex-a57", "armv8-a", "arm,cortex-a57", 0xd07U, 0x410fd074U, 3, 256, 4, 128, 16, 2048},
    {AProfile::a72, "cortex-a72", "armv8-a", "arm,cortex-a72", 0xd08U, 0x410fd084U, 3, 256, 4, 128, 16, 1024},
    {AProfile::a76, "cortex-a76", "armv8.2-a", "arm,cortex-a76", 0xd0bU, 0x410fd0b2U, 4, 256, 4, 256, 8, 512},
}};
} // namespace

std::optional<MProfile> parseMProfile(const std::string_view name) {
    for (const auto& entry : mcu_profiles) {
        if (entry.name == name) return entry.profile;
    }
    return std::nullopt;
}

std::optional<AProfile> parseAProfile(const std::string_view name) {
    for (const auto& entry : a_profiles) {
        if (entry.name == name) return entry.profile;
    }
    return std::nullopt;
}

const McuProfileInfo& mcuProfile(const MProfile profile) {
    for (const auto& entry : mcu_profiles) {
        if (entry.profile == profile) return entry;
    }
    return mcu_profiles.front();
}

const AProfileInfo& aProfile(const AProfile profile) {
    for (const auto& entry : a_profiles) {
        if (entry.profile == profile) return entry;
    }
    return a_profiles[1];
}

std::string_view coreProfileName(const CoreConfig& core) noexcept {
    return core.kind == CoreKind::cortex_m ? mcuProfile(core.m_profile).name : aProfile(core.a_profile).name;
}
} // namespace fil::cpu
