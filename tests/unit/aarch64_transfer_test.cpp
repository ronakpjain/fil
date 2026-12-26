#include "fil/aarch64/transfer.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <map>

namespace {
using fil::aarch64::Exclusive;
using fil::aarch64::Registers;

struct Memory {
    std::map<std::uint64_t, std::uint8_t> bytes;
    bool fault{};
    unsigned calls{};

    bool access(std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        ++calls;
        if (fault) return false;
        if (write) {
            for (unsigned i = 0; i < count; ++i) { bytes[address + i] = static_cast<std::uint8_t>(value >> (8U * i)); }
        } else {
            value = 0;
            for (unsigned i = 0; i < count; ++i) value |= std::uint64_t{bytes[address + i]} << (8 * i);
        }
        return true;
    }
};

TEST(Aarch64TransferTest, UnsignedScaledAndUnscaledSignedLoads) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.set(1, 0x1000);
    mem.bytes[0x100c] = 0x80;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x39803020U, ex, access)); // LDRSB X0,[X1,#12]
    EXPECT_EQ(r.get(0), 0xffffffffffffff80ULL);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x38400020U, ex, access)); // LDURB W0,[X1]
    EXPECT_EQ(r.get(0), 0U);
}

TEST(Aarch64TransferTest, PairPostIndexAndLiteralLoad) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.pc = 0x2000;
    r.set(2, 0x3000);
    mem.bytes[0x3000] = 0x34;
    mem.bytes[0x3008] = 0x78;
    mem.bytes[0x2004] = 0xcd;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xa8c10440U, ex, access)); // LDP X0,X1,[X2],#16
    EXPECT_EQ(r.get(2), 0x3010U);
    EXPECT_EQ(r.get(0), 0x34U);
    EXPECT_EQ(r.get(1), 0x78U);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x18000020U, ex, access)); // LDR W0,[PC,#4]
    EXPECT_EQ(r.get(0), 0xcdU);
}

TEST(Aarch64TransferTest, ExclusivePairAndFaultDoNotCommitWriteback) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.set(3, 0x4000);
    mem.bytes[0x4000] = 0x5a;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x885f7c60U, ex, access)); // LDXR W0,[X3]
    EXPECT_TRUE(ex.valid);
    r.set(2, 0xa5);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x88017c62U, ex, access)); // STXR W1,W2,[X3]
    EXPECT_EQ(r.get(1), 0U);
    EXPECT_EQ(mem.bytes[0x4000], 0xa5U);
    r.set(1, 0x5000);
    mem.fault = true;
    EXPECT_FALSE(fil::aarch64::transfer(r, 0xf8408420U, ex, access)); // LDR X0,[X1],#8
    EXPECT_EQ(r.get(1), 0x5000U);
}

TEST(Aarch64TransferTest, AcquireReleaseAndExclusivePairUseArchitecturalFields) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.set(3, 0x6000);
    mem.bytes[0x6000] = 0x11;
    mem.bytes[0x6008] = 0x22;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };

    EXPECT_TRUE(fil::aarch64::transfer(r, 0xc87f0440U, ex, access)); // LDXP X0,X1,[X2]
    EXPECT_EQ(r.get(0), 0U);
    EXPECT_EQ(r.get(1), 0U);
    EXPECT_TRUE(ex.valid); // LDXP establishes a reservation even at address zero.

    r.set(2, 0x6000);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xc87f0440U, ex, access));
    EXPECT_TRUE(ex.valid);
    r.set(0, 0x33);
    r.set(1, 0x44);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xc8230440U, ex, access)); // STXP W3,X0,X1,[X2]
    EXPECT_EQ(r.get(3), 0U);
    EXPECT_EQ(mem.bytes[0x6000], 0x33U);
    EXPECT_EQ(mem.bytes[0x6008], 0x44U);

    r.set(3, 0x6000);
    mem.bytes[0x6000] = 0x80;
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x885ffc60U, ex, access)); // LDAXR W0,[X3]
    EXPECT_TRUE(ex.valid);
    EXPECT_EQ(r.get(0), 0x80U);
    r.set(2, 0x33);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x889ffc62U, ex, access)); // STLR W2,[X3]
    EXPECT_EQ(mem.bytes[0x6000], 0x33U);

    mem.bytes[0x6000] = 0x12;
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x88dffc60U, ex, access)); // LDAR W0,[X3]
    EXPECT_FALSE(ex.valid);
    EXPECT_EQ(r.get(0), 0x12U);
    r.set(2, 0x56);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x8801fc62U, ex, access)); // STLXR W1,W2,[X3]
    EXPECT_EQ(r.get(1), 1U); // The preceding LDAR did not reserve the address.
    EXPECT_EQ(mem.bytes[0x6000], 0x12U);
}

TEST(Aarch64TransferTest, SignedWordLoadsExtendTo64AndPrefetchDoesNotAccessMemory) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.pc = 0x7000;
    r.set(2, 0x7100);
    mem.bytes[0x7100] = 0;
    mem.bytes[0x7101] = 0;
    mem.bytes[0x7102] = 0;
    mem.bytes[0x7103] = 0x80;
    mem.bytes[0x7004] = 0;
    mem.bytes[0x7005] = 0;
    mem.bytes[0x7006] = 0;
    mem.bytes[0x7007] = 0x80;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x98000020U, ex, access)); // LDRSW X0,[PC,#4]
    EXPECT_EQ(r.get(0), 0xffffffff80000000ULL);

    EXPECT_TRUE(fil::aarch64::transfer(r, 0xf9800440U, ex, access)); // PRFM PLDL1KEEP,[X2,#8]
    EXPECT_EQ(r.get(2), 0x7100U);
    const unsigned calls = mem.calls;
    EXPECT_EQ(calls, 1U); // Only LDRSW literal accessed memory.
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x68c10440U, ex, access)); // LDPSW X0,X1,[X2],#8
    EXPECT_EQ(r.get(0), 0xffffffff80000000ULL);
    EXPECT_EQ(r.get(1), 0U);
    EXPECT_EQ(r.get(2), 0x7108U);
    EXPECT_EQ(mem.calls, calls + 2U);
}

TEST(Aarch64TransferTest, RejectsSimdScalarAndPairEncodings) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.set(1, 0x8000);
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };
    EXPECT_FALSE(fil::aarch64::transfer(r, 0x3dc00020U, ex, access)); // LDR Q0,[X1]
    EXPECT_FALSE(fil::aarch64::transfer(r, 0xad010440U, ex, access)); // STP Q0,Q1,[X2,#32]
    EXPECT_EQ(mem.calls, 0U);
}

TEST(Aarch64TransferTest, RegisterOffsetAndPreIndexUseCorrectAddressAndWriteback) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.set(1, 0x8ff0);
    r.set(2, 2);
    r.set(0, 0xfeedfaceU);
    mem.bytes[0x9000] = 0x5a;
    mem.bytes[0x8fec] = 0x34;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };

    EXPECT_TRUE(fil::aarch64::transfer(r, 0xf8627820U, ex, access)); // LDR X0,[X1,X2,LSL #3]
    EXPECT_EQ(r.get(0), 0x5aU);
    r.set(0, 0xfeedfaceU);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xb81fcc20U, ex, access)); // STR W0,[X1,#-4]!
    EXPECT_EQ(r.get(1), 0x8fecU);
    EXPECT_EQ(mem.bytes[0x8fec], 0xceU);

    mem.bytes[0x8feb] = 0x80;
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x389ff020U, ex, access)); // LDURSB X0,[X1,#-1]
    EXPECT_EQ(r.get(0), 0xffffffffffffff80ULL);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0x38dff020U, ex, access)); // LDURSB W0,[X1,#-1]
    EXPECT_EQ(r.get(0), 0xffffff80U);
}

TEST(Aarch64TransferTest, UnprivilegedAndRcpcLoadsAreScalarAndPrefetchIsInert) {
    Registers r;
    Exclusive ex;
    Memory mem;
    r.set(1, 0x9000);
    r.set(2, 2);
    mem.bytes[0x8ffc] = 0x12;
    mem.bytes[0x9000] = 0x34;
    const auto access = [&](std::uint64_t address, unsigned count, std::uint64_t& value, bool write) {
        return mem.access(address, count, value, write);
    };

    EXPECT_TRUE(fil::aarch64::transfer(r, 0xb85fc820U, ex, access)); // LDTR W0,[X1,#-4]
    EXPECT_EQ(r.get(0), 0x12U);
    EXPECT_EQ(r.get(1), 0x9000U);
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xb8bfc020U, ex, access)); // LDAPR W0,[X1]
    EXPECT_EQ(r.get(0), 0x34U);
    const unsigned calls = mem.calls;
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xf8a26820U, ex, access)); // PRFM PLDL1KEEP,[X1,X2]
    EXPECT_TRUE(fil::aarch64::transfer(r, 0xf89fc020U, ex, access)); // PRFUM PLDL1KEEP,[X1,#-4]
    EXPECT_EQ(mem.calls, calls);
}
} // namespace
