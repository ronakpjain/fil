#include "fil/cortexa/mmu.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <unordered_map>

namespace {
using fil::cortexa::Access;
using fil::cortexa::Mmu;
using fil::cortexa::Translation;

constexpr std::uint64_t valid_table = 3ULL;
constexpr std::uint64_t valid_page = 3ULL | (1ULL << 10U);
constexpr std::uint64_t valid_block = 1ULL | (1ULL << 10U);

struct Tables {
    std::unordered_map<std::uint64_t, std::uint64_t> entries;

    bool read64(const std::uint64_t address, std::uint64_t& value) const {
        const auto found = entries.find(address);
        if (found == entries.end()) return false;
        value = found->second;
        return true;
    }

    void put(const std::uint64_t table, const unsigned level, const std::uint64_t va, const std::uint64_t descriptor) {
        const unsigned shift = 12U + 9U * (3U - level);
        entries[table + ((va >> shift) & 0x1ffULL) * 8ULL] = descriptor;
    }
};

Mmu enabledMmu() {
    Mmu mmu;
    mmu.sctlr = 1U;
    mmu.tcr = 16U | (16ULL << 16U) | (2ULL << 30U); // 48-bit TTBR0 and TTBR1, both 4 KiB.
    mmu.ttbr0 = 0x4000U;
    mmu.ttbr1 = 0x8000U;
    return mmu;
}

void mapPage(Tables& tables, const std::uint64_t root, const std::uint64_t va, const std::uint64_t pa,
             const std::uint64_t attributes = 0U) {
    constexpr std::uint64_t l1 = 0x10000U;
    constexpr std::uint64_t l2 = 0x11000U;
    constexpr std::uint64_t l3 = 0x12000U;
    tables.put(root, 0U, va, l1 | valid_table);
    tables.put(l1, 1U, va, l2 | valid_table);
    tables.put(l2, 2U, va, l3 | valid_table);
    tables.put(l3, 3U, va, (pa & 0x0000'ffff'ffff'f000ULL) | valid_page | attributes);
}

Translation walk(const Mmu& mmu, const Tables& tables, const std::uint64_t va, const Access access = Access::read,
                 const bool user = false) {
    return mmu.translate(va, access, user, [&tables](const std::uint64_t address, std::uint64_t& value) {
        return tables.read64(address, value);
    });
}

TEST(CortexAMmuTest, WxnUsesEffectiveWritePermission) {
    auto mmu = enabledMmu();
    mmu.sctlr |= 1U << 19;
    Tables tables;
    mapPage(tables, mmu.ttbr0, 0, 0, 1U << 6);
    EXPECT_EQ(walk(mmu, tables, 0, Access::fetch).fault, 0xfU);
    EXPECT_EQ(walk(mmu, tables, 0, Access::fetch, true).fault, 0xfU);
    EXPECT_EQ(walk(mmu, tables, 0, Access::write, true).fault, 0U);
    tables.entries[mmu.ttbr0] |= 1ULL << 62;
    EXPECT_EQ(walk(mmu, tables, 0, Access::fetch, true).fault, 0U);
}

TEST(CortexAMmuTest, DisabledMmuIsIdentityMapped) {
    Mmu mmu;
    const auto result = mmu.translate(0xffff'1234'5678'9abcULL, Access::fetch, false, {});
    EXPECT_EQ(result.pa, 0xffff'1234'5678'9abcULL);
    EXPECT_EQ(result.fault, 0U);
}

TEST(CortexAMmuTest, WalksTtbr0AndTtbr1Pages) {
    auto mmu = enabledMmu();
    Tables tables;
    mapPage(tables, mmu.ttbr0, 0x1234'5678ULL, 0x3456'7000ULL);
    constexpr std::uint64_t upper_va = 0xffff'0000'1235'5678ULL;
    mapPage(tables, mmu.ttbr1, upper_va, 0x7654'3000ULL);

    const auto lower = walk(mmu, tables, 0x1234'5678ULL);
    EXPECT_EQ(lower.pa, 0x3456'7678ULL);
    EXPECT_EQ(lower.fault, 0U);
    const auto upper = walk(mmu, tables, upper_va);
    EXPECT_EQ(upper.pa, 0x7654'3678ULL);
    EXPECT_EQ(upper.fault, 0U);
}

TEST(CortexAMmuTest, TranslatesL1AndL2Blocks) {
    auto mmu = enabledMmu();
    Tables tables;
    constexpr std::uint64_t va = 0x1234'5678ULL;
    tables.put(mmu.ttbr0, 0U, va, 0x10000U | valid_table);
    tables.put(0x10000U, 1U, va, 0x4000'0000ULL | valid_block);
    auto l1 = walk(mmu, tables, va);
    EXPECT_EQ(l1.pa, 0x5234'5678ULL);
    EXPECT_EQ(l1.fault, 0U);

    Tables l2_tables;
    l2_tables.put(mmu.ttbr0, 0U, va, 0x10000U | valid_table);
    l2_tables.put(0x10000U, 1U, va, 0x11000U | valid_table);
    l2_tables.put(0x11000U, 2U, va, 0x8000'0000ULL | valid_block);
    const auto l2 = walk(mmu, l2_tables, va);
    EXPECT_EQ(l2.pa, 0x8014'5678ULL);
    EXPECT_EQ(l2.fault, 0U);
}

TEST(CortexAMmuTest, ReportsTranslationAndTableWalkExternalFaults) {
    auto mmu = enabledMmu();
    Tables empty;
    empty.put(mmu.ttbr0, 0U, 0U, 0U);
    EXPECT_EQ(walk(mmu, empty, 0U).fault, 0x4U); // L0 translation fault.

    Tables missing_next_level;
    missing_next_level.put(mmu.ttbr0, 0U, 0U, 0x10000U | valid_table);
    EXPECT_EQ(walk(mmu, missing_next_level, 0U).fault, 0x15U); // L1 walk external abort.

    Tables invalid_l2_block;
    invalid_l2_block.put(mmu.ttbr0, 0U, 0U, 0x10000U | valid_table);
    invalid_l2_block.put(0x10000U, 1U, 0U, 0x11000U | valid_table);
    invalid_l2_block.put(0x11000U, 2U, 0U, 0U); // Invalid descriptor.
    EXPECT_EQ(walk(mmu, invalid_l2_block, 0U).fault, 0x6U);
}

TEST(CortexAMmuTest, ReportsAccessFlagAndPermissionFaults) {
    auto mmu = enabledMmu();
    Tables tables;
    constexpr std::uint64_t va = 0x4000U;
    mapPage(tables, mmu.ttbr0, va, 0x9000U, 0U);
    tables.put(0x12000U, 3U, va, 0x9003U);
    EXPECT_EQ(walk(mmu, tables, va).fault, 0xBU); // L3 access-flag fault.

    mapPage(tables, mmu.ttbr0, va, 0x9000U, 2ULL << 6U); // Privileged read-only.
    EXPECT_EQ(walk(mmu, tables, va, Access::write).fault, 0xFU);
    EXPECT_EQ(walk(mmu, tables, va, Access::read, true).fault, 0xFU);
}

TEST(CortexAMmuTest, EnforcesExecuteNeverForCurrentExceptionLevel) {
    auto mmu = enabledMmu();
    Tables tables;
    constexpr std::uint64_t va = 0x4000U;
    mapPage(tables, mmu.ttbr0, va, 0x9000U, (1ULL << 6U) | (1ULL << 54U));
    EXPECT_EQ(walk(mmu, tables, va, Access::fetch, true).fault, 0xFU);
    EXPECT_EQ(walk(mmu, tables, va, Access::fetch, false).fault, 0U);

    mapPage(tables, mmu.ttbr0, va, 0x9000U, (1ULL << 6U) | (1ULL << 53U));
    EXPECT_EQ(walk(mmu, tables, va, Access::fetch, false).fault, 0xFU);
    EXPECT_EQ(walk(mmu, tables, va, Access::fetch, true).fault, 0U);
}

TEST(CortexAMmuTest, RejectsMalformedTcrAndNoncanonicalAddresses) {
    auto mmu = enabledMmu();
    Tables tables;
    mmu.tcr = (mmu.tcr & ~(3ULL << 14U)) | (1ULL << 14U); // Unsupported TG0.
    EXPECT_EQ(walk(mmu, tables, 0U).fault, 0x4U);
    mmu = enabledMmu();
    EXPECT_EQ(walk(mmu, tables, 0x0001'0000'0000'0000ULL).fault, 0x4U);
    EXPECT_EQ(walk(mmu, tables, 0xfffe'7fff'ffff'ffffULL).fault, 0x4U);
}

TEST(CortexAMmuTest, IgnoresUserPointerTagOnlyWhenTbi0IsEnabled) {
    auto mmu = enabledMmu();
    Tables tables;
    mapPage(tables, mmu.ttbr0, 0x4000U, 0x9000U, 1U << 6);
    constexpr auto tagged = 0xab00'0000'0000'4005ULL;
    EXPECT_EQ(walk(mmu, tables, tagged, Access::read, true).fault, 4U);
    mmu.tcr |= 1ULL << 37;
    EXPECT_EQ(walk(mmu, tables, tagged, Access::read, true).pa, 0x9005U);
}
} // namespace
