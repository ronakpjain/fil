#pragma once

/** @file jit.hpp
 *  @brief Bounded native execution for straight-line AArch64 integer blocks.
 */

#include "fil/cpu/jit_stats.hpp"

#include <cstdint>
#include <span>

namespace fil::cortexa {
struct Registers;

/** @brief Small native-code cache for bounded straight-line AArch64 blocks. */
class Jit {
public:
    Jit();
    ~Jit();
    Jit(const Jit&) = delete;
    Jit& operator=(const Jit&) = delete;
    Jit(Jit&&) noexcept;
    Jit& operator=(Jit&&) noexcept;
    [[nodiscard]] static bool supports(std::uint32_t word) noexcept;

    /**
     * @brief Executes a supported block at r.pc without changing r.pc.
     *
     * Returns zero without changing architectural state when the host is
     * unsupported, code cannot be safely compiled, or the first instruction
     * is not supported. Otherwise returns the executed instruction count; the
     * caller is responsible for advancing `r.pc`.
     * Supplying next_pc allows a final conditional branch and reports the next
     * guest PC on success. The caller bounds `code` to the page and budget.
     */
    [[nodiscard]] unsigned run(Registers& r, std::span<const std::uint8_t> code, unsigned threshold = 1,
                               std::uint64_t* next_pc = nullptr);
    [[nodiscard]] cpu::JitStats stats() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};
} // namespace fil::cortexa
