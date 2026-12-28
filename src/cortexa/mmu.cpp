#include "fil/cortexa/mmu.hpp"

namespace fil::cortexa {
namespace {
constexpr std::uint64_t sctlr_m = 1ULL;
constexpr std::uint64_t sctlr_wxn = 1ULL << 19U;
constexpr std::uint64_t descriptor_valid = 1ULL;
constexpr std::uint64_t descriptor_table_or_page = 2ULL;
constexpr std::uint64_t descriptor_af = 1ULL << 10U;
constexpr std::uint64_t descriptor_pxn = 1ULL << 53U;
constexpr std::uint64_t descriptor_uxn = 1ULL << 54U;
constexpr std::uint64_t descriptor_pxn_table = 1ULL << 59U;
constexpr std::uint64_t descriptor_uxn_table = 1ULL << 60U;
constexpr std::uint64_t descriptor_ap_table = 3ULL << 61U;
constexpr std::uint64_t descriptor_ap = 3ULL << 6U;
constexpr std::uint64_t descriptor_output_address = 0x0000'ffff'ffff'f000ULL;

std::uint32_t translationFault(const unsigned level) { return 0x04U + level; }

std::uint32_t accessFlagFault(const unsigned level) { return 0x08U + level; }

std::uint32_t permissionFault(const unsigned level) { return 0x0cU + level; }

Translation failed(const std::uint32_t fault) { return Translation{0U, fault}; }
} // namespace

Translation Mmu::translate(const std::uint64_t va, const Access access, const bool user,
                           const std::function<bool(std::uint64_t, std::uint64_t&)>& read64) const {
    if ((sctlr & sctlr_m) == 0U) return Translation{va, 0U};

    const bool upper = ((va >> 55U) & 1U) != 0U;
    const unsigned size_shift = upper ? 16U : 0U;
    const unsigned disabled_shift = upper ? 23U : 7U;
    const unsigned granule_shift = upper ? 30U : 14U;
    const unsigned size = static_cast<unsigned>((tcr >> size_shift) & 0x3fU);
    const unsigned granule = static_cast<unsigned>((tcr >> granule_shift) & 3U);
    const bool disabled = ((tcr >> disabled_shift) & 1U) != 0U;
    const std::uint32_t initial_fault = translationFault(0U);
    if (disabled || granule != (upper ? 2U : 0U) || size < 16U || size > 39U) { return failed(initial_fault); }

    const unsigned va_bits = 64U - size;
    const std::uint64_t low_mask = (1ULL << va_bits) - 1ULL;
    const bool ignore_tag = ((tcr >> (upper ? 38U : 37U)) & 1U) != 0U;
    const auto high_mask = ~low_mask & (ignore_tag ? 0x00ff'ffff'ffff'ffffULL : ~0ULL);
    if ((va & high_mask) != (upper ? high_mask : 0U)) { return failed(initial_fault); }

    // 4 KiB tables have 9 index bits per level and a 12-bit page offset.
    const unsigned levels_below_root = (va_bits - 12U + 8U) / 9U;
    const unsigned start_level = 4U - levels_below_root;
    const std::uint64_t root = upper ? ttbr1 : ttbr0;
    const unsigned root_bits = va_bits - 12U - 9U * (3U - start_level);
    const auto root_mask = (1ULL << root_bits) - 1;
    std::uint64_t table = root & 0x0000'ffff'ffff'ffffULL & ~((root_mask << 3) | 7U);
    bool table_no_el0 = false;
    bool table_read_only = false;
    bool table_pxn = false;
    bool table_uxn = false;

    for (unsigned level = start_level; level <= 3U; ++level) {
        const unsigned shift = 12U + 9U * (3U - level);
        const std::uint64_t index = (va >> shift) & (level == start_level ? root_mask : 0x1ffU);
        std::uint64_t descriptor{};
        if (!read64(table + index * 8U, descriptor)) return failed(0x14U + level);
        if ((descriptor & descriptor_valid) == 0U) return failed(translationFault(level));

        const bool is_table_or_page = (descriptor & descriptor_table_or_page) != 0U;
        if (is_table_or_page && level < 3U) {
            table_pxn = table_pxn || (descriptor & descriptor_pxn_table) != 0U;
            table_uxn = table_uxn || (descriptor & descriptor_uxn_table) != 0U;
            const unsigned ap_table = static_cast<unsigned>((descriptor & descriptor_ap_table) >> 61U);
            table_no_el0 = table_no_el0 || (ap_table & 1U) != 0U;
            table_read_only = table_read_only || (ap_table & 2U) != 0U;
            table = descriptor & descriptor_output_address;
            continue;
        }
        if (level == 0U || (level == 3U && !is_table_or_page)) { return failed(translationFault(level)); }

        if ((descriptor & descriptor_af) == 0U) return failed(accessFlagFault(level));
        const unsigned ap = static_cast<unsigned>((descriptor & descriptor_ap) >> 6U);
        const bool el0_allowed = (ap & 1U) != 0U && !table_no_el0;
        const bool read_only = (ap & 2U) != 0U || table_read_only;
        if ((user && !el0_allowed) || (access == Access::write && read_only)) { return failed(permissionFault(level)); }
        if (access == Access::fetch) {
            const bool execute_never = user ? ((descriptor & descriptor_uxn) != 0U || table_uxn)
                                            : ((descriptor & descriptor_pxn) != 0U || table_pxn);
            if (execute_never || (!read_only && (sctlr & sctlr_wxn))) return failed(permissionFault(level));
        }

        const std::uint64_t block_size = 1ULL << shift;
        const std::uint64_t output_base = descriptor & descriptor_output_address & ~(block_size - 1ULL);
        return Translation{output_base | (va & (block_size - 1ULL)), 0U};
    }
    return failed(translationFault(3U));
}

} // namespace fil::cortexa
