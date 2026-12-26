#pragma once

/** @file cpu_state.hpp
 *  @brief Uniform, side-effect-free CPU state snapshots for CLI and GUI inspection.
 */

#include "fil/cpu/cpu_profiles.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::cpu {
class CortexM4;
class CortexA53;

/** @brief Logical grouping used to organize register listings in UIs. */
enum class CpuRegisterGroup : std::uint8_t {
    general,
    stack,
    control,
    status,
    floating_point,
    vector,
    system,
};

/** @brief One named register captured in a CPU state snapshot. */
struct CpuRegister {
    std::string name; ///< Canonical lowercase register name.
    CpuRegisterGroup group{CpuRegisterGroup::general}; ///< Display group.
    std::uint64_t value{0}; ///< Low 64 bits (or full value for narrow registers).
    std::uint64_t high{0}; ///< High 64 bits for 128-bit vector registers.
    unsigned bits{32}; ///< Architectural width in bits (32, 64, or 128).
};

/** @brief Side-effect-free snapshot of one core, independent of core family. */
struct CpuStateSnapshot {
    std::string core_name{"cpu"}; ///< Instance or core name.
    std::string profile; ///< Profile such as `cortex-m4` or `cortex-a55`.
    std::string architecture; ///< Architecture family string.
    CoreKind kind{CoreKind::cortex_m};
    bool halted{false};
    std::uint64_t pc{0};
    std::vector<CpuRegister> registers;

    /** @brief Finds a register by canonical name or accepted alias. */
    [[nodiscard]] const CpuRegister* find(std::string_view name) const noexcept;
    /** @brief Reads one register value by name, if present. */
    [[nodiscard]] std::optional<std::uint64_t> read(std::string_view name) const noexcept;
};

/** @brief Captures a uniform snapshot of a Cortex-M core and its profile identity. */
[[nodiscard]] CpuStateSnapshot snapshotCortexM(const CortexM4& core, std::string_view core_name = "cpu");

/** @brief Captures a uniform snapshot of an AArch64 core and its profile identity. */
[[nodiscard]] CpuStateSnapshot snapshotCortexA(const CortexA53& core, std::string_view core_name = "cpu",
                                               bool halted = false);

/** @brief Formats one register value as fixed-width lowercase hexadecimal. */
[[nodiscard]] std::string formatRegisterValue(const CpuRegister& reg);

/** @brief Human-readable multi-line CPU state listing. */
[[nodiscard]] std::string formatCpuState(const CpuStateSnapshot& snapshot);

/** @brief Stable JSON object representation of a CPU state snapshot. */
[[nodiscard]] std::string formatCpuStateJson(const CpuStateSnapshot& snapshot);
} // namespace fil::cpu
