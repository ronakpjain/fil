#include "fil/aarch64/image.hpp"
#include "fil/aarch64/registers.hpp"
#include "fil/cpu/cortex_a53_core.hpp"
#include "fil/cli/cli.hpp"
#include "fil/common/little_endian.hpp"
#include "fil/sim/aarch64_board.hpp"

#include <gtest/gtest.h>

#include <array>
#include <sstream>

namespace fil::cpu {
namespace {
using aarch64::ram_base;
using aarch64::Registers;
class CortexA53CoreTest : public testing::Test {
protected:
    std::array<std::uint8_t, 8192> ram{};
    CortexA53Core machine{ram};
    Registers& r = machine.regs;

    void program(std::initializer_list<std::uint32_t> words) {
        r.pc = ram_base;
        std::size_t offset{};
        for (auto word : words) {
            writeLittle(ram, offset, word);
            offset += 4;
        }
    }
};

TEST_F(CortexA53CoreTest, CallLoopReturnAndPowerOff) {
    program({0x94000002, 0xd4000002, 0xd1000421, 0xb5ffffe1, 0xd65f03c0});
    r.x[0] = 0x84000008;
    r.x[1] = 3;
    for (unsigned step = 0; step < 8; ++step) { ASSERT_EQ(machine.step(), A64Stop::running); }
    EXPECT_EQ(r.pc, ram_base + 4);
    EXPECT_EQ(r.x[1], 0U);
    EXPECT_EQ(machine.step(), A64Stop::poweroff);
}

TEST_F(CortexA53CoreTest, UartAndCrossPageUnalignedTransfer) {
    program({0xf9000020, 0xf9400022, 0x39000062});
    r.x[0] = 0x8877665544332241;
    r.x[1] = ram_base + 4093;
    r.x[3] = 0x09000000;
    std::string serial;
    machine.devices.output = [&](char c) { serial += c; };
    for (unsigned step = 0; step < 3; ++step) { ASSERT_EQ(machine.step(), A64Stop::running); }
    EXPECT_EQ(r.x[2], r.x[0]);
    EXPECT_EQ(serial, "A");
}

TEST_F(CortexA53CoreTest, SupervisorCallReturnsToUserspaceOnSeparateStack) {
    program({0xd4000001, 0xd503201f});
    machine.system.vbar = ram_base;
    machine.system.sp1 = ram_base + 8192;
    writeLittle(ram, 0x400, 0xd69f03e0U);
    r.pstate = 0;
    r.sp = ram_base + 4096;
    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(r.pc, ram_base + 0x400);
    EXPECT_EQ(machine.system.esr, 0x56000000U);
    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(r.pc, ram_base + 4);
    EXPECT_EQ(r.sp, ram_base + 4096);
    EXPECT_EQ(r.pstate, 0U);
}

TEST_F(CortexA53CoreTest, BudgetBoundsNativeExecution) {
    program({0x91000400, 0x91000400, 0x91000400, 0x91000400});
    while (machine.instructions < 3) {
        ASSERT_EQ(machine.step(static_cast<unsigned>(3 - machine.instructions)), A64Stop::running);
    }
    EXPECT_EQ(machine.instructions, 3U);
    EXPECT_EQ(r.x[0], 3U);
    EXPECT_EQ(r.pc, ram_base + 12);
}

TEST_F(CortexA53CoreTest, HotLoopMatchesSingleSteppingAtAnInteriorBudgetStop) {
    program({0x91000400, 0xd1000421, 0x17fffffe}); // add; sub; b -8
    CortexA53Core reference(ram);
    reference.regs = r;
    constexpr unsigned budget = 301;
    for (unsigned i = 0; i < budget; ++i) { ASSERT_EQ(reference.step(), A64Stop::running); }
    while (machine.instructions < budget) {
        ASSERT_EQ(machine.step(static_cast<unsigned>(budget - machine.instructions)), A64Stop::running);
    }
    EXPECT_EQ(r.x, reference.regs.x);
    EXPECT_EQ(r.pc, reference.regs.pc);
    EXPECT_EQ(machine.instructions, budget);
    const auto stats = machine.jitStats();
    EXPECT_GT(stats.native_instructions, 0U);
    EXPECT_EQ(stats.native_instructions + stats.single_generic, budget);
    EXPECT_GT(stats.native_executions, stats.native_compilations);
}

TEST_F(CortexA53CoreTest, DeliversPhysicalTimerAtFirstUnmaskedInstruction) {
    program({0xd50342ff, 0xd503201f}); // msr daifclr,#2; nop
    auto& devices = machine.devices;
    machine.system.vbar = ram_base;
    writeLittle(ram, 0x280, 0xd503201fU);
    std::uint64_t value = 1;
    ASSERT_TRUE(devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(devices.access(0x08010000, 4, value, true));
    ASSERT_TRUE(devices.timer(0xd51be220, value, true)); // msr cntp_ctl_el0,x0
    value = 1U << 30;
    ASSERT_TRUE(devices.access(0x08000100, 4, value, true));
    value = 255;
    ASSERT_TRUE(devices.access(0x08010004, 4, value, true));
    ASSERT_TRUE(devices.irq());
    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(r.pc, ram_base + 4);
    ASSERT_EQ(machine.step(), A64Stop::running);
    EXPECT_EQ(machine.system.elr, ram_base + 4);
    EXPECT_EQ(r.pc, ram_base + 0x284);
}

TEST_F(CortexA53CoreTest, FailedDataAccessPreservesFaultingAddressAndPc) {
    program({0xf9400020}); // ldr x0, [x1]
    r.x[1] = 0xdead0000;
    ASSERT_EQ(machine.step(), A64Stop::unhandled_fault);
    EXPECT_EQ(machine.system.far, r.x[1]);
    EXPECT_EQ(machine.system.elr, ram_base);
    EXPECT_EQ(machine.system.esr, 0x96000010U);
}

TEST(Aarch64LinuxCommand, RejectsInvalidProfileAndMemoryBeforeOpeningImage) {
    std::ostringstream out, err;
    using namespace std::literals;
    EXPECT_EQ(cli::run(std::array{"linux"sv, "Image"sv, "--cpu"sv, "cortex-m4"sv}, out, err),
              cli::ExitCode::usage_error);
    EXPECT_EQ(cli::run(std::array{"linux"sv, "Image"sv, "--memory"sv, "0"sv}, out, err), cli::ExitCode::usage_error);
}

TEST(Aarch64Board, SharesEventBoundariesFractionalTimeAndTraceFormat) {
    std::array<std::uint8_t, 16> memory{};
    writeLittle(memory, 0, 0x91000400U); // add x0,x0,#1
    writeLittle(memory, 4, 0x17ffffffU); // b -4
    sim::Aarch64Board board(memory);
    board.cpu.regs.pc = ram_base;
    sim::ExecutionOptions<std::uint64_t> options;
    options.duration_ns = 1000;
    std::uint64_t observed{};
    static_cast<void>(board.events.scheduleAt(500, [&] { observed = board.cpu.regs.x[0]; }));
    EXPECT_EQ(board.run(options), A64Stop::running);
    EXPECT_EQ(observed, 6U);
    EXPECT_EQ(board.cpu.regs.x[0], 12U);
    EXPECT_EQ(board.events.now(), 1000U);
    options.trace_instructions = true;
    options.stop_address = ram_base + 4;
    EXPECT_EQ(board.run(options), A64Stop::running);
    EXPECT_EQ(board.events.now(), 1041U);
    EXPECT_EQ(board.trace.jsonLines(), "{\"time_ns\":1000,\"sequence\":0,\"source\":\"aarch64\",\"type\":\"instr\","
                                       "\"pc\":\"0x0000000040000000\",\"raw\":\"0x91000400\"}\n");
}
} // namespace
} // namespace fil::cpu
