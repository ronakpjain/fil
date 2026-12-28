#include "fil/cortexa/image.hpp"
#include "fil/cortexa/registers.hpp"
#include "fil/cli/cli.hpp"
#include "fil/common/little_endian.hpp"
#include "fil/cpu/cortex_a53.hpp"
#include "fil/cpu/cpu_profiles.hpp"
#include "fil/sim/cortex_a53_board.hpp"

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <unistd.h>

namespace fil::cpu {
namespace {
using cortexa::ram_base;
using cortexa::Registers;
class CortexA53Test : public testing::Test {
protected:
    std::array<std::uint8_t, 8192> ram{};
    CortexA53 machine{ram};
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

TEST_F(CortexA53Test, CallLoopReturnAndPowerOff) {
    program({0x94000002, 0xd4000002, 0xd1000421, 0xb5ffffe1, 0xd65f03c0});
    r.x[0] = 0x84000008;
    r.x[1] = 3;
    for (unsigned step = 0; step < 8; ++step) { ASSERT_EQ(machine.step(), A64Stop::running); }
    EXPECT_EQ(r.pc, ram_base + 4);
    EXPECT_EQ(r.x[1], 0U);
    EXPECT_EQ(machine.step(), A64Stop::poweroff);
}

TEST_F(CortexA53Test, UartAndCrossPageUnalignedTransfer) {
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

TEST_F(CortexA53Test, SupervisorCallReturnsToUserspaceOnSeparateStack) {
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

TEST_F(CortexA53Test, UserSystemRegisterTrapsAndEnableBits) {
    machine.system.vbar = ram_base;
    const auto user = [&](std::uint32_t op) {
        program({op});
        r.pstate = 0;
        r.x[0] = 0x3c0;
        EXPECT_EQ(machine.step(), A64Stop::running);
        return r.pc;
    };
    EXPECT_EQ(user(0xd51bd060), ram_base + 0x400); // MSR TPIDRRO_EL0
    EXPECT_EQ(machine.system.tpidrro, 0U);
    EXPECT_EQ(machine.system.esr, 1U << 25);
    EXPECT_EQ(user(0xd51b4220), ram_base + 0x400); // MSR DAIF
    EXPECT_EQ(machine.system.spsr, 0U);
    EXPECT_EQ(machine.system.esr >> 26, 0x18U);
    machine.system.mmu.sctlr |= 1U << 9;
    EXPECT_EQ(user(0xd51b4220), ram_base + 4);
    EXPECT_EQ(r.pstate, 0x3c0U);
    EXPECT_EQ(user(0xd53be040), ram_base + 0x400); // CNTVCT
    EXPECT_EQ(user(0xd51be220), ram_base + 0x400); // CNTP_CTL
    machine.system.cntkctl = 2U | (1U << 9);
    EXPECT_EQ(user(0xd53be040), ram_base + 4);
    EXPECT_EQ(user(0xd51be220), ram_base + 4);
    EXPECT_EQ(user(0xd53be020), ram_base + 0x400); // CNTPCT
    EXPECT_EQ(user(0xd51be320), ram_base + 0x400); // CNTV_CTL
}

TEST_F(CortexA53Test, ShiftedRegisterStartsNativeBlockWithinBudget) {
    program({0x8b010000, 0xaa0003e2, 0x91000463});
    r.x[1] = 1;
    for (unsigned i = 0; i < 8; ++i) {
        r.pc = ram_base;
        ASSERT_EQ(machine.step(2), A64Stop::running);
    }
    EXPECT_EQ(machine.jitStats().native_instructions, 2U);
    EXPECT_EQ(r.x[2], 8U);
    EXPECT_EQ(r.x[3], 0U);
}

TEST_F(CortexA53Test, UnmaskedNativeBlockStopsAtTimerInterrupt) {
    program({0x91000400, 0x91000400, 0x91000400, 0x91000400});
    r.pstate = 5;
    machine.system.vbar = ram_base;
    writeLittle(ram, 0x280, 0xd503201fU); // NOP at EL1h IRQ vector
    std::uint64_t value = 1;
    ASSERT_TRUE(machine.devices.access(0x08000000, 4, value, true));
    ASSERT_TRUE(machine.devices.access(0x08010000, 4, value, true));
    value = 1U << 30;
    ASSERT_TRUE(machine.devices.access(0x08000100, 4, value, true));
    for (unsigned i = 0; i < 7; ++i) {
        ASSERT_EQ(machine.step(4), A64Stop::running);
        r.pc = ram_base;
    }
    value = 2;
    ASSERT_TRUE(machine.devices.timer(0xd51be200, value, true)); // CNTP_TVAL
    value = 1;
    ASSERT_TRUE(machine.devices.timer(0xd51be220, value, true)); // CNTP_CTL
    ASSERT_EQ(machine.step(4), A64Stop::running);
    EXPECT_EQ(machine.jitStats().native_instructions, 2U);
    EXPECT_EQ(machine.devices.ticks(), 9U);
    EXPECT_EQ(r.pc, ram_base + 8);
    ASSERT_EQ(machine.step(4), A64Stop::running);
    EXPECT_EQ(machine.system.elr, ram_base + 8);
    EXPECT_EQ(r.pc, ram_base + 0x284);
    EXPECT_EQ(r.x[0], 9U);
}

TEST_F(CortexA53Test, BudgetBoundsNativeExecution) {
    program({0x91000400, 0x91000400, 0x91000400, 0x91000400});
    while (machine.instructions < 3) {
        ASSERT_EQ(machine.step(static_cast<unsigned>(3 - machine.instructions)), A64Stop::running);
    }
    EXPECT_EQ(machine.instructions, 3U);
    EXPECT_EQ(r.x[0], 3U);
    EXPECT_EQ(r.pc, ram_base + 12);
}

TEST_F(CortexA53Test, HotLoopMatchesSingleSteppingAtAnInteriorBudgetStop) {
    program({0x91000400, 0xd1000421, 0x17fffffe}); // add; sub; b -8
    CortexA53 reference(ram);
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

TEST_F(CortexA53Test, DeliversPhysicalTimerAtFirstUnmaskedInstruction) {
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

TEST_F(CortexA53Test, FailedDataAccessPreservesFaultingAddressAndPc) {
    program({0xf9400020}); // ldr x0, [x1]
    r.x[1] = 0xdead0000;
    ASSERT_EQ(machine.step(), A64Stop::unhandled_fault);
    EXPECT_EQ(machine.system.far, r.x[1]);
    EXPECT_EQ(machine.system.elr, ram_base);
    EXPECT_EQ(machine.system.esr, 0x96000010U);
}

TEST(CortexA53LinuxCommand, RejectsInvalidProfileAndMemoryBeforeOpeningImage) {
    std::ostringstream out, err;
    using namespace std::literals;
    EXPECT_EQ(cli::run(std::array{"linux"sv, "Image"sv, "--cpu"sv, "cortex-m4"sv}, out, err),
              cli::ExitCode::usage_error);
    EXPECT_EQ(cli::run(std::array{"linux"sv, "Image"sv, "--memory"sv, "0"sv}, out, err), cli::ExitCode::usage_error);
}

TEST(CortexA53LinuxCommand, HelpListsEveryAProfile) {
    using namespace std::literals;
    std::ostringstream out, err;
    EXPECT_EQ(cli::run(std::array{"linux"sv, "--help"sv}, out, err), cli::ExitCode::success);
    for (const std::string_view name :
         {"cortex-a35"sv, "cortex-a53"sv, "cortex-a55"sv, "cortex-a57"sv, "cortex-a72"sv, "cortex-a76"sv}) {
        EXPECT_NE(out.str().find(name), std::string::npos) << name;
    }
}

TEST(CortexA53LinuxCommand, RunsAllProfilesAndLabelsTraceWithSelectedName) {
    using namespace std::literals;
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / ("fil-linux-test-" + std::to_string(::getpid()) + ".img");
    struct Cleanup {
        const std::filesystem::path& path;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    } cleanup{path};
    std::string image(64, '\0');
    image[0] = '\x1f'; // nop at kernel entry
    image[1] = '\x20';
    image[2] = '\x03';
    image[3] = '\xd5';
    image.replace(56, 4, "ARMd");
    image[18] = 16; // 4 KiB reserved image size
    {
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(file.good());
        file.write(image.data(), static_cast<std::streamsize>(image.size()));
    }
    const std::string path_str = path.string();
    for (const auto profile : {cpu::AProfile::a35, cpu::AProfile::a53, cpu::AProfile::a55, cpu::AProfile::a57,
                               cpu::AProfile::a72, cpu::AProfile::a76}) {
        const auto& info = cpu::aProfile(profile);
        std::ostringstream out, err;
        SCOPED_TRACE(info.name);
        EXPECT_EQ(cli::run(std::array{"linux"sv, std::string_view(path_str), "--cpu"sv, info.name, "--memory"sv, "64"sv,
                                      "--instruction-budget"sv, "1"sv, "--trace-instr"sv},
                           out, err),
                  cli::ExitCode::success);
        EXPECT_NE(err.str().find("\"source\":\"" + std::string(info.name) + "\""), std::string::npos);
    }
}

TEST(CortexA53Board, SharesEventBoundariesFractionalTimeAndTraceFormat) {
    std::array<std::uint8_t, 16> memory{};
    writeLittle(memory, 0, 0x91000400U); // add x0,x0,#1
    writeLittle(memory, 4, 0x17ffffffU); // b -4
    sim::CortexA53Board board(memory);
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
    EXPECT_EQ(board.trace.jsonLines(), "{\"time_ns\":1000,\"sequence\":0,\"source\":\"cortex-a53\",\"type\":\"instr\","
                                       "\"pc\":\"0x0000000040000000\",\"raw\":\"0x91000400\"}\n");
}
} // namespace
} // namespace fil::cpu
