#include "fil/cortexa/image.hpp"
#include "fil/cpu/cortex_a53.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/cpu_state.hpp"
#include "fil/mem/memory_bus.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <sstream>

namespace fil::cpu {
namespace {
TEST(CpuStateTest, CortexMSnapshotExposesNamedRegistersAliasesAndFormats) {
    mem::MemoryBus bus;
    CortexM4 core{bus};
    core.state().r[0] = 0x12345678U;
    core.state().r[13] = 0x20001000U;
    core.state().r[14] = 0x08000101U;
    core.state().r[15] = 0x08000201U;
    core.state().xpsr = 0x61000000U;
    core.state().msp = 0x20001000U;
    core.state().s[1] = 1.5F;
    auto snapshot = snapshotCortexM(core, "m33");
    EXPECT_EQ(snapshot.core_name, "m33");
    EXPECT_EQ(snapshot.profile, "cortex-m4");
    EXPECT_EQ(snapshot.architecture, "armv7e-m");
    EXPECT_EQ(snapshot.kind, CoreKind::cortex_m);
    EXPECT_EQ(snapshot.pc, 0x08000200U);
    ASSERT_NE(snapshot.find("r0"), nullptr);
    EXPECT_EQ(snapshot.find("r0")->value, 0x12345678U);
    EXPECT_EQ(snapshot.read("r13"), std::optional<std::uint64_t>{0x20001000U});
    EXPECT_EQ(snapshot.read("r14"), std::optional<std::uint64_t>{0x08000101U});
    EXPECT_EQ(snapshot.read("r15"), std::optional<std::uint64_t>{0x08000200U});
    EXPECT_EQ(snapshot.read("PSR"), std::optional<std::uint64_t>{0x61000000U});
    EXPECT_EQ(snapshot.read("psr"), snapshot.read("xpsr"));
    EXPECT_EQ(snapshot.read("s1"), std::optional<std::uint64_t>{0x3fc00000U});
    EXPECT_EQ(snapshot.read("missing"), std::nullopt);

    const auto text = formatCpuState(snapshot);
    EXPECT_NE(text.find("core: m33\n"), std::string::npos);
    EXPECT_NE(text.find("profile: cortex-m4 (armv7e-m)\n"), std::string::npos);
    EXPECT_NE(text.find("state: running\n"), std::string::npos);
    EXPECT_NE(text.find("pc: 0x08000200\n"), std::string::npos);
    EXPECT_NE(text.find("r0"), std::string::npos);
    EXPECT_NE(text.find("0x12345678"), std::string::npos);
    EXPECT_NE(text.find("s1"), std::string::npos);
    const auto json = formatCpuStateJson(snapshot);
    EXPECT_NE(json.find("\"profile\":\"cortex-m4\""), std::string::npos);
    EXPECT_NE(json.find("\"pc\":\"0x08000200\""), std::string::npos);
    EXPECT_NE(json.find("\"r0\":\"0x12345678\""), std::string::npos);
    EXPECT_NE(json.find("\"halted\":false"), std::string::npos);
}

TEST(CpuStateTest, CortexASnapshotIncludesGeneralSystemAndVectorState) {
    std::array<std::uint8_t, 4096> ram{};
    CortexA53 core{ram};
    core.system.profile = AProfile::a55;
    core.regs.x[0] = 0x1122334455667788ULL;
    core.regs.x[30] = 0xaabbccddeeff0011ULL;
    core.regs.sp = 0x40000ff0ULL;
    core.regs.pc = cortexa::ram_base;
    core.regs.pstate = 0x3c5U;
    core.system.vbar = 0x40001000ULL;
    core.simd.v[0] = {0x0123456789abcdefULL, 0xfedcba9876543210ULL};
    auto snapshot = snapshotCortexA(core, "a55_0");
    EXPECT_EQ(snapshot.core_name, "a55_0");
    EXPECT_EQ(snapshot.profile, "cortex-a55");
    EXPECT_EQ(snapshot.kind, CoreKind::cortex_a);
    EXPECT_EQ(snapshot.pc, cortexa::ram_base);
    EXPECT_EQ(snapshot.read("x0"), std::optional<std::uint64_t>{0x1122334455667788ULL});
    EXPECT_EQ(snapshot.read("r14"), std::optional<std::uint64_t>{0xaabbccddeeff0011ULL});
    EXPECT_EQ(snapshot.read("sp"), std::optional<std::uint64_t>{0x40000ff0ULL});
    EXPECT_EQ(snapshot.read("pstate"), std::optional<std::uint64_t>{0x3c5U});
    EXPECT_EQ(snapshot.read("vbar"), std::optional<std::uint64_t>{0x40001000ULL});
    const auto* q0 = snapshot.find("q0");
    ASSERT_NE(q0, nullptr);
    EXPECT_EQ(q0->bits, 128U);
    EXPECT_NE(formatRegisterValue(*q0).find("0xfedcba98765432100123456789abcdef"), std::string::npos);
    const auto text = formatCpuState(snapshot);
    EXPECT_NE(text.find("profile: cortex-a55 (armv8.2-a)\n"), std::string::npos);
    EXPECT_NE(text.find("0x0000000040000000"), std::string::npos);
    EXPECT_NE(text.find("[vector]"), std::string::npos);
    EXPECT_NE(formatCpuStateJson(snapshot).find("\"x30\":\"0xaabbccddeeff0011\""), std::string::npos);
}
} // namespace
} // namespace fil::cpu
