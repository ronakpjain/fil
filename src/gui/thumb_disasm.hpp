#pragma once

/** @file thumb_disasm.hpp
 *  @brief Non-invasive Thumb/Thumb-2 disassembly, symbolization, and STM32G474 IRQ names for the GUI.
 */

#include "fil/cpu/instruction.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/mem/memory_bus.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fil::gui {

/** @brief High-level visual category for a decoded instruction. */
enum class DisasmCategory : std::uint8_t {
    alu,
    branch,
    memory,
    fp,
    system,
    unknown,
};

/** @brief One decoded instruction row for display around a CPU's PC. */
struct DisasmLine {
    std::uint32_t address{0};
    std::uint32_t raw{0};
    std::uint8_t width{2};
    std::uint16_t base_cycles{1};
    bool is_pc{false};
    DisasmCategory category{DisasmCategory::unknown};
    std::string bytes_hex;
    std::string mnemonic;
    std::string operands;
    std::string annotation;
    std::optional<std::uint32_t> branch_target;
    std::optional<cpu::Condition> condition;
};

/** @brief Formats one decoded instruction into mnemonic, operands, and optional target/literal annotation. */
DisasmLine formatInstruction(std::uint32_t address, std::uint16_t first, std::uint16_t second, bool wide,
                             const std::optional<cpu::DecodedInstruction>& decoded, const mem::MemoryBus* memory,
                             const elf::ElfImage* image);

/** @brief Non-invasively reads and decodes a window of Thumb instructions centered on `pc`. */
std::vector<DisasmLine> disassembleWindow(const mem::MemoryBus& memory, const elf::ElfImage& image, std::uint32_t pc,
                                          std::size_t before_count, std::size_t after_count);

/** @brief Resolves a symbol+offset string for a code address, or empty if unavailable. */
std::string symbolizeAddress(const elf::ElfImage& image, std::uint32_t address, bool require_function = false);

/** @brief Nearest containing STT_FUNC name for a PC, or empty when unavailable. */
std::string_view currentFunctionName(const elf::ElfImage& image, std::uint32_t pc) noexcept;

/** @brief Human-readable name for an STM32G474 external NVIC IRQ (0..239), or empty if unnamed. */
std::string_view stm32g4IrqName(std::uint16_t irq) noexcept;

/** @brief Human-readable name for any Cortex-M exception number (0=Thread, 1..15 core, 16+ IRQ). */
std::string formatExceptionName(std::uint16_t exception_number);

/** @brief Describes an ARMv7-M EXC_RETURN sentinel, or empty if `value` is not an EXC_RETURN token. */
std::string_view describeExcReturn(std::uint32_t value) noexcept;

/** @brief Formats active CFSR fault flag names separated by spaces (empty when cfsr == 0). */
std::string formatCfsrFlags(std::uint32_t cfsr);

/** @brief Formats active HFSR fault flag names separated by spaces (empty when hfsr == 0). */
std::string formatHfsrFlags(std::uint32_t hfsr);

/** @brief Formats an ARM condition code suffix (lowercase, e.g. "eq", "ne", or "" for AL). */
std::string_view conditionSuffix(cpu::Condition cond) noexcept;

/** @brief Formats a Thumb IT-block state byte (e.g. "ITTE NE" or empty when inactive). */
std::string formatItState(std::uint8_t it_state);

} // namespace fil::gui
