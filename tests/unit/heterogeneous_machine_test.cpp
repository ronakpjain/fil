#include "fil/common/little_endian.hpp"
#include "fil/config/config.hpp"
#include "fil/soc/heterogeneous_machine.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <vector>

namespace fil::soc {
namespace {
constexpr std::uint64_t a_code = shared_ram_base;
constexpr std::uint64_t m_code = shared_ram_base + 0x400;
constexpr std::uint64_t mailbox = shared_ram_base + 0x800;

TEST(HeterogeneousMachineTest, SharedStoresInvalidateOverlappingExclusiveReservations) {
    std::array<std::uint8_t, 4096> ram{};
    const std::array cores{cpu::cortexACore("a0", cpu::AProfile::a55), cpu::cortexACore("a1", cpu::AProfile::a55)};
    HeterogeneousMachine machine(ram, cores);
    auto& a = *machine.cortexA(0);
    auto& b = *machine.cortexA(1);
    writeLittle(ram, 0, 0xd53800a3U); // mrs x3, MPIDR_EL1
    writeLittle(ram, 4, 0xc85f7c20U); // ldxr x0,[x1]
    writeLittle(ram, 8, 0xc8027c20U); // stxr w2,x0,[x1]
    writeLittle(ram, 12, 0xb9000020U); // str w0,[x1]
    a.regs.pc = b.regs.pc = a_code;
    ASSERT_EQ(machine.step(), MachineStop::running);
    EXPECT_EQ(a.regs.x[3], 0x80000000U);
    EXPECT_EQ(b.regs.x[3], 0x80000001U);
    a.regs.x[1] = mailbox;
    const auto attempt = [&](unsigned offset, unsigned value) {
        a.regs.pc = a_code + 4;
        b.regs.pc = a_code + 12;
        b.regs.x[0] = value;
        b.regs.x[1] = mailbox + offset;
        EXPECT_EQ(machine.step(), MachineStop::running);
        EXPECT_EQ(a.step(), cpu::A64Stop::running);
        return a.regs.x[2];
    };
    EXPECT_EQ(attempt(4, 42), 1U);
    EXPECT_EQ(readLittle<std::uint32_t>(ram, 0x804), 42U);
    EXPECT_EQ(attempt(4, 42), 1U); // Same-value writes still invalidate.
    EXPECT_EQ(attempt(8, 42), 0U);
}

TEST(HeterogeneousMachineTest, SameValueThumbStoreInvalidatesExclusiveLoad) {
    std::array<std::uint8_t, 4096> ram{};
    const std::array cores{cpu::cortexACore("a", cpu::AProfile::a55), cpu::cortexMCore("m", cpu::MProfile::m33)};
    HeterogeneousMachine machine(ram, cores);
    writeLittle(ram, 0, 0xc85f7c20U); // ldxr x0,[x1]
    writeLittle(ram, 4, 0xc8027c20U); // stxr w2,x0,[x1]
    writeLittle<std::uint16_t>(ram, 0x400, 0x6008); // str r0,[r1]
    auto& a = *machine.cortexA(0);
    a.regs.pc = a_code;
    a.regs.x[1] = mailbox;
    auto& m = machine.cortexM(1)->state();
    m.r[15] = m_code;
    m.r[1] = mailbox;
    m.r[0] = 0;
    ASSERT_EQ(machine.step(), MachineStop::running);
    ASSERT_EQ(a.step(), cpu::A64Stop::running);
    EXPECT_EQ(a.regs.x[2], 1U);
}

TEST(HeterogeneousMachineTest, A55AndM33ExchangeDataThroughSharedRam) {
    std::vector<std::uint8_t> ram(4096U, 0U);
    const std::array<cpu::CoreConfig, 2> cores{
        cpu::cortexACore("a55", cpu::AProfile::a55),
        cpu::cortexMCore("m33", cpu::MProfile::m33),
    };
    HeterogeneousMachine machine(ram, cores);
    ASSERT_EQ(machine.coreCount(), 2U);
    ASSERT_EQ(machine.findCore("a55"), 0U);
    ASSERT_EQ(machine.findCore("m33"), 1U);

    // A55: ldr w1,[x0]; add w1,w1,#2; str w1,[x0,#4]; b .
    const std::array<std::uint32_t, 4> a_words{0xb9400001U, 0x11000821U, 0xb9000401U, 0x14000000U};
    for (std::size_t i = 0; i < a_words.size(); ++i) {
        writeLittle(ram, static_cast<std::size_t>(a_code - shared_ram_base) + i * 4U, a_words[i]);
    }
    // M33: loop: ldr r1,[r0,#4]; cmp r1,#0; beq loop; adds r1,#1; str r1,[r0,#8]; b .
    constexpr std::array<std::uint8_t, 12> m_code_bytes{0x41, 0x68, 0x00, 0x29, 0xfc, 0xd0,
                                                        0x01, 0x31, 0x81, 0x60, 0xfe, 0xe7};
    for (std::size_t i = 0; i < m_code_bytes.size(); ++i) {
        ram[static_cast<std::size_t>(m_code - shared_ram_base) + i] = m_code_bytes[i];
    }
    writeLittle<std::uint32_t>(ram, static_cast<std::size_t>(mailbox - shared_ram_base), 7U);

    auto* a = machine.cortexA(0);
    ASSERT_NE(a, nullptr);
    a->regs.pc = a_code;
    a->regs.x[0] = mailbox;
    auto* m = machine.cortexM(1);
    ASSERT_NE(m, nullptr);
    auto& m_state = m->state();
    m_state.r[15] = static_cast<std::uint32_t>(m_code);
    m_state.r[0] = static_cast<std::uint32_t>(mailbox);
    EXPECT_EQ(machine.systemControl(1)->profile(), cpu::MProfile::m33);
    EXPECT_EQ(a->system.profile, cpu::AProfile::a55);

    const auto result = machine.run(200U);
    EXPECT_EQ(result.reason, MachineStop::instruction_budget);
    EXPECT_GT(result.core_instructions[0], 0U);
    EXPECT_GT(result.core_instructions[1], 0U);
    EXPECT_EQ(readLittle<std::uint32_t>(ram, static_cast<std::size_t>(mailbox + 4U - shared_ram_base)), 9U);
    EXPECT_EQ(readLittle<std::uint32_t>(ram, static_cast<std::size_t>(mailbox + 8U - shared_ram_base)), 10U);
}

TEST(HeterogeneousMachineTest, Imx93TopologyExposesAllCoresOverOneMemorySpan) {
    std::vector<std::uint8_t> ram(8192U, 0U);
    const std::array<cpu::CoreConfig, 3> cores{
        cpu::cortexACore("a55_0", cpu::AProfile::a55),
        cpu::cortexACore("a55_1", cpu::AProfile::a55),
        cpu::cortexMCore("m33", cpu::MProfile::m33),
    };
    HeterogeneousMachine machine(ram, cores);
    ASSERT_EQ(machine.coreCount(), 3U);
    EXPECT_NE(machine.cortexA(0), nullptr);
    EXPECT_NE(machine.cortexA(1), nullptr);
    EXPECT_EQ(machine.cortexA(2), nullptr);
    EXPECT_EQ(machine.cortexM(0), nullptr);
    EXPECT_NE(machine.cortexM(2), nullptr);
    ASSERT_NE(machine.bus(2), nullptr);
    const auto written = machine.bus(2)->write32(static_cast<std::uint32_t>(shared_ram_base + 0x10U), 0x12345678U, {});
    ASSERT_TRUE(written);
    EXPECT_EQ(readLittle<std::uint32_t>(ram, 0x10U), 0x12345678U);
    EXPECT_EQ(machine.memory().data(), ram.data());
    EXPECT_EQ(machine.topology(1).name, "a55_1");
}

TEST(HeterogeneousMachineTest, StopsWhenEveryCoreStops) {
    std::vector<std::uint8_t> ram(4096U, 0U);
    const std::array<cpu::CoreConfig, 2> cores{
        cpu::cortexACore("a55", cpu::AProfile::a55),
        cpu::cortexMCore("m33", cpu::MProfile::m33),
    };
    HeterogeneousMachine machine(ram, cores);
    // A55: mov x0,#8; movk x0,#0x8400,lsl #16; hvc #0 (PSCI SYSTEM_OFF)
    const std::array<std::uint32_t, 3> poweroff{0xd2800100U, 0xf2b08000U, 0xd4000002U};
    for (std::size_t i = 0; i < poweroff.size(); ++i) { writeLittle(ram, i * 4U, poweroff[i]); }
    machine.cortexA(0)->regs.pc = shared_ram_base;
    machine.cortexM(1)->state().halted = true;
    const auto result = machine.run(100U);
    EXPECT_EQ(result.reason, MachineStop::all_cores_stopped);
    EXPECT_TRUE(machine.coreStopped(0U));
    EXPECT_TRUE(machine.coreStopped(1U));
}

TEST(HeterogeneousMachineTest, BuildsImx93MachineFromCommittedConfigTopology) {
    const auto mcu = config::loadMcuConfig(std::filesystem::path(FIL_SOURCE_DIR) / "configs/mcus/nxp_imx93.json");
    ASSERT_TRUE(mcu) << (mcu ? "" : mcu.error().message);
    std::vector<std::uint8_t> ram(8192U, 0U);
    HeterogeneousMachine machine(ram, mcu.value().cpus);
    ASSERT_EQ(machine.coreCount(), 3U);
    EXPECT_EQ(machine.topology(0).name, "a55_0");
    EXPECT_EQ(machine.topology(1).name, "a55_1");
    EXPECT_EQ(machine.topology(2).name, "m33");
    ASSERT_NE(machine.cortexM(2), nullptr);
    EXPECT_EQ(machine.cortexM(2)->profile(), cpu::MProfile::m33);
    EXPECT_EQ(machine.systemControl(2)->profile(), cpu::MProfile::m33);
    EXPECT_EQ(machine.memory().data(), ram.data());
}

TEST(HeterogeneousMachineTest, RejectsInvalidTopologies) {
    std::vector<std::uint8_t> ram(4096U, 0U);
    const std::array<cpu::CoreConfig, 2> duplicate{
        cpu::cortexMCore("core", cpu::MProfile::m33),
        cpu::cortexMCore("core", cpu::MProfile::m33),
    };
    EXPECT_THROW(HeterogeneousMachine(ram, duplicate), std::invalid_argument);
    const std::array<cpu::CoreConfig, 0> empty{};
    EXPECT_THROW(HeterogeneousMachine(ram, empty), std::invalid_argument);
}
} // namespace
} // namespace fil::soc
