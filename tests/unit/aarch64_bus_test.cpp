#include "fil/aarch64/image.hpp"
#include "fil/cpu/cortex_a53_core.hpp"
#include "fil/common/little_endian.hpp"

#include <gtest/gtest.h>

#include <array>

namespace fil::cpu {
namespace {
using aarch64::Devices;
using aarch64::ram_base;

TEST(Aarch64BusTest, MachineUsesExternalRamForWideTransfers) {
    std::array<std::uint8_t, 4096> ram{};
    CortexA53Core machine(ram);
    writeLittle(ram, 0, 0xf9000020U); // str x0, [x1]
    writeLittle(ram, 4, 0xf9400022U); // ldr x2, [x1]
    machine.regs.pc = ram_base;
    machine.regs.x[0] = 0x8877665544332211ULL;
    machine.regs.x[1] = ram_base + 128;

    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(readLittle<std::uint64_t>(ram, 128), machine.regs.x[0]);
    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(machine.regs.x[2], machine.regs.x[0]);
}

TEST(Aarch64BusTest, MachineRoutesMmioAndRejectsPhysicalAddressesAbove32Bits) {
    std::array<std::uint8_t, 4096> ram{};
    CortexA53Core machine(ram);
    writeLittle(ram, 0, 0xb9400022U); // ldr w2, [x1]
    machine.regs.pc = ram_base;
    machine.regs.x[1] = Devices::uart_base + 0x18;
    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(machine.regs.x[2], 0x90U);

    machine.regs.pc = ram_base;
    machine.regs.x[1] = 0x1'0000'0000ULL;
    ASSERT_EQ(machine.step(), A64Stop::unhandled_fault);
    EXPECT_EQ(machine.system.far, machine.regs.x[1]);
}

} // namespace
} // namespace fil::cpu
