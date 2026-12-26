#pragma once

/** @file heterogeneous_machine.hpp
 *  @brief Deterministic multi-core SoC runtime sharing one RAM image.
 */

#include "fil/cortexa/image.hpp"
#include "fil/cpu/cortex_a53.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/cpu_profiles.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/mem/memory_bus.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fil::soc {
/** @brief Physical base of the shared RAM visible to every core. */
inline constexpr std::uint64_t shared_ram_base = cortexa::ram_base;
/** @brief Cortex-M private peripheral base mapped into each M-core bus. */
inline constexpr std::uint32_t system_control_base = 0xe0000000;

enum class MachineStop : std::uint8_t {
    running,
    all_cores_stopped,
    instruction_budget,
    fault,
};

struct MachineRunResult {
    MachineStop reason{MachineStop::running};
    std::uint64_t instructions{0};
    std::vector<std::uint64_t> core_instructions;
    std::size_t faulting_core{0};
    std::string fault_message;
};

/**
 * @brief Runs a configured topology of Cortex-A and Cortex-M cores over shared RAM.
 *
 * Each core owns its private CPU state, MMU, buses and local devices. All cores
 * observe the same RAM bytes via the span supplied to the constructor, so
 * inter-core communication is coherent and requires no explicit cache flush.
 *
 * Scheduling is deterministic lockstep: each call to step() retires at most one
 * instruction from every running core, in configuration order. An A-profile core
 * stops on PSCI poweroff; an M-profile core stops when halted or in lockup.
 */
class HeterogeneousMachine {
public:
    HeterogeneousMachine(std::span<std::uint8_t> shared_memory, std::span<const cpu::CoreConfig> cores);
    ~HeterogeneousMachine();
    HeterogeneousMachine(const HeterogeneousMachine&) = delete;
    HeterogeneousMachine& operator=(const HeterogeneousMachine&) = delete;
    HeterogeneousMachine(HeterogeneousMachine&&) noexcept;
    HeterogeneousMachine& operator=(HeterogeneousMachine&&) noexcept;

    [[nodiscard]] std::span<std::uint8_t> memory() const noexcept;
    [[nodiscard]] std::size_t coreCount() const noexcept;
    [[nodiscard]] const cpu::CoreConfig& topology(std::size_t index) const;
    [[nodiscard]] std::size_t findCore(std::string_view name) const noexcept;
    [[nodiscard]] bool coreStopped(std::size_t index) const noexcept;

    /** @brief Typed access to core state; returns null for the other core family. */
    [[nodiscard]] cpu::CortexA53* cortexA(std::size_t index) noexcept;
    [[nodiscard]] cpu::CortexM4* cortexM(std::size_t index) noexcept;
    [[nodiscard]] mem::MemoryBus* bus(std::size_t index) noexcept;
    [[nodiscard]] cortexm::SystemControl* systemControl(std::size_t index) noexcept;

    /** @brief Runs one lockstep round (at most one instruction per running core). */
    MachineStop step();
    /** @brief Runs until the aggregate instruction budget is reached or all cores stop. */
    MachineRunResult run(std::uint64_t instruction_budget);
    [[nodiscard]] std::uint64_t instructions() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
} // namespace fil::soc
