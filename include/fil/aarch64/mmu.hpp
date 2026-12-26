#pragma once

#include <cstdint>
#include <functional>

namespace fil::aarch64 {

enum class Access {
    fetch,
    read,
    write
};

struct Translation {
    std::uint64_t pa{};
    std::uint32_t fault{}; // ESR_ELx.DFSC/IFSC; zero means successful translation.
};

/**
 * @brief Minimal AArch64 EL1 stage-1 translation registers and 4 KiB walker.
 *
 * Supports the 4 KiB granule, TTBR0/TTBR1 address spaces, table, block and
 * page descriptors, access flag, AP, PXN/UXN and table permission restrictions.
 * Memory attributes and cacheability are not modeled.
 */
struct Mmu {
    std::uint64_t sctlr{};
    std::uint64_t tcr{};
    std::uint64_t ttbr0{};
    std::uint64_t ttbr1{};
    std::uint64_t mair{};

    [[nodiscard]] Translation translate(std::uint64_t va, Access access, bool user,
                                        const std::function<bool(std::uint64_t, std::uint64_t&)>& read64) const;
};

} // namespace fil::aarch64
