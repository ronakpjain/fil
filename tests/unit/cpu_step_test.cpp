#include "fil/cpu/cortex_m4.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/elf/elf_loader.hpp"
#include "fil/mem/memory_bus.hpp"

#include <gtest/gtest.h>

#include <bit>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <vector>

// Spec-backed conformance rewrite for Cortex-M4 instruction execution.
//
// Primary sources: ARM DDI 0403E.e (ARMv7-M Architecture Reference Manual),
// chapter A7 for instruction semantics, A3.4 for the exclusive monitor, B1.5 for
// exception entry/return and lazy FP stacking; ARM DUI 0553B (Cortex-M4
// Devices Generic User Guide) for NVIC/SCB/SysTick programmer's view.
// STM32G4 implements 4 NVIC priority bits (cmsis-device-g4
// stm32g474xx.h __NVIC_PRIO_BITS = 4).
// Conflicts are recorded in CONFLICTS.md.

namespace {

constexpr std::uint32_t flash_base = 0x08000000U;
constexpr std::uint32_t ram_base = 0x20000000U;

class SharedMmio final : public fil::mem::MmioDevice {
public:
    fil::mem::MemoryResult<std::uint64_t> read(
        std::uint32_t, fil::mem::AccessSize, const fil::mem::AccessContext&
    ) override { return std::uint64_t{0}; }
    fil::mem::MemoryResult<std::uint64_t> write(
        std::uint32_t, fil::mem::AccessSize, std::uint64_t,
        const fil::mem::AccessContext&
    ) override {
        ++writes;
        return std::uint64_t{0};
    }
    std::string_view name() const noexcept override { return "shared-mmio"; }
    fil::mem::MmioDomain domain(
        std::uint32_t, fil::mem::AccessSize
    ) const noexcept override { return fil::mem::MmioDomain::shared; }

    std::uint32_t writes{0};
};

[[nodiscard]] std::vector<std::uint8_t> halfwords(
    const std::initializer_list<std::uint16_t> words
) {
    std::vector<std::uint8_t> bytes;
    bytes.reserve(words.size() * 2U);
    for (const std::uint16_t word : words) {
        bytes.push_back(static_cast<std::uint8_t>(word));
        bytes.push_back(static_cast<std::uint8_t>(word >> 8U));
    }
    return bytes;
}

[[nodiscard]] fil::mem::MemoryBus basicBus(const std::uint32_t flash_size = 256U) {
    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRom(flash_base, flash_size, "cpu-test-flash").hasValue())
        << "maps executable test flash";
    EXPECT_TRUE(bus.mapRam(ram_base, 256, "cpu-test-ram").hasValue()) << "maps CPU test RAM";
    return bus;
}

void prepare(fil::cpu::CortexM4& cpu, const std::uint32_t pc = flash_base) {
    cpu.state() = fil::cpu::CpuState{};
    cpu.state().r[15] = pc;
    cpu.state().instruction_address = pc;
    cpu.state().msp = ram_base + 0xf0U;
    cpu.state().r[13] = cpu.state().msp;
}

// Spec: DDI0403 A7.7.185 TBB/TBH: target = PC + 2*entry (TBB) or PC +
// 2*halfword (TBH), where PC is the address of the instruction plus 4; APSR
// flags are unchanged. Cycle count is a Cortex-M4 implementation detail.
TEST(CpuStepTest, ExecutesTbbAndTbhWithArchitecturalPcAndPreservesFlags) {
    for (const bool halfword : {false, true}) {
        fil::mem::MemoryBus bus;
        ASSERT_TRUE(bus.mapRam(flash_base, 64U, "table-branch-code", true).hasValue());
        ASSERT_TRUE(bus.mapRam(ram_base, 256U, "table-branch-data").hasValue());
        const std::uint16_t first = 0xe8d0U;
        const std::uint16_t second = halfword ? 0xf012U : 0xf001U;
        ASSERT_TRUE(bus.write16(flash_base, first, {fil::mem::AccessType::data_write, 0U}));
        ASSERT_TRUE(bus.write16(flash_base + 2U, second, {fil::mem::AccessType::data_write, 0U}));
        const std::uint32_t table = ram_base + 0x20U;
        ASSERT_TRUE(bus.write8(table + (halfword ? 4U : 1U), 3U,
            {fil::mem::AccessType::data_write, 0U}));
        ASSERT_TRUE(bus.write16(table + 4U, 3U,
            {fil::mem::AccessType::data_write, 0U}));
        if (halfword) {
            const auto entry = bus.read16(table + 4U,
                {fil::mem::AccessType::data_read, flash_base});
            ASSERT_TRUE(entry);
            EXPECT_EQ(entry.value(), 3U);
        } else {
            const auto entry = bus.read8(table + 1U,
                {fil::mem::AccessType::data_read, flash_base});
            ASSERT_TRUE(entry);
            EXPECT_EQ(entry.value(), 3U);
        }

        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().r[0] = table;
        cpu.state().r[halfword ? 2U : 1U] = halfword ? 2U : 1U;
        cpu.state().xpsr |= fil::cpu::xpsr_n | fil::cpu::xpsr_c | fil::cpu::xpsr_v;
        const std::uint32_t preserved_flags = cpu.state().xpsr
            & (fil::cpu::xpsr_n | fil::cpu::xpsr_z | fil::cpu::xpsr_c | fil::cpu::xpsr_v);
        const auto result = cpu.step();
        ASSERT_EQ(result.reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().r[15], flash_base + 10U)
            << "table branch target is PC+4 plus twice the loaded entry";
        EXPECT_EQ(cpu.state().xpsr
            & (fil::cpu::xpsr_n | fil::cpu::xpsr_z | fil::cpu::xpsr_c | fil::cpu::xpsr_v),
            preserved_flags) << "TBB/TBH preserve APSR flags";
        EXPECT_EQ(result.cycles, 4U) << "taken table branch includes the branch refill";
    }
}

// Spec: DDI0403 A7.7.166 STRD (immediate): stores Rt then Rt2; Rt==Rt2 is
// not constrained for STRD (only Rt/Rt2 in {13,15} and writeback overlap with
// Rn are UNPREDICTABLE). The same value is stored twice.
TEST(CpuStepTest, StrdStoresRepeatedSourceRegisterTwice) {
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(flash_base, 64U, "strd-code", true).hasValue());
    ASSERT_TRUE(bus.mapRam(ram_base, 256U, "strd-data").hasValue());
    ASSERT_TRUE(bus.write16(flash_base, 0xe9c0U,
        {fil::mem::AccessType::data_write, 0U}));
    ASSERT_TRUE(bus.write16(flash_base + 2U, 0x3303U,
        {fil::mem::AccessType::data_write, 0U}));
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = ram_base + 0x20U;
    cpu.state().r[3] = 0x12345678U;
    const auto result = cpu.step();
    ASSERT_EQ(result.reason, fil::cpu::StopReason::step_complete);
    const auto first = bus.read32(ram_base + 0x2cU,
        {fil::mem::AccessType::data_read, flash_base});
    const auto second = bus.read32(ram_base + 0x30U,
        {fil::mem::AccessType::data_read, flash_base});
    ASSERT_TRUE(first && second);
    EXPECT_EQ(first.value(), 0x12345678U);
    EXPECT_EQ(second.value(), 0x12345678U);
}

// Spec: DDI0403 A7.7.96 MOVT: writes imm16 to bits 31:16 and preserves
// bits 15:0 of the destination register.
TEST(CpuStepTest, ExecutesMovtAndPreservesLowHalfword) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({0xf2c1U, 0x2034U})).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = 0x00001c0cU;
    const auto result = cpu.stepFast();
    EXPECT_EQ(result.reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(result.raw, 0xf2c12034U);
    EXPECT_EQ(cpu.state().r[0], 0x12341c0cU);
}

// MODEL CONTRACT (spec-undefined): bitwise comparison of the host CpuState,
// including NaN payloads and control fields, is a simulator API. Architectural
// register equality would compare bit patterns, not numeric NaNs.
TEST(CpuStepTest, ComparesCpuStateByStoredRepresentation) {
    fil::cpu::CpuState left;
    left.s[0] = std::bit_cast<float>(0x7fc00001U);
    auto identical = left;
    auto different = left;
    different.s[0] = std::bit_cast<float>(0x7fc00002U);

    EXPECT_TRUE(fil::cpu::bitwiseEqual(left, identical))
        << "CPU-state comparison accepts identical NaN payloads";
    EXPECT_TRUE(!fil::cpu::bitwiseEqual(left, different))
        << "CPU-state comparison distinguishes FP payload bits";
    different = left;
    different.primask = 1U;
    EXPECT_TRUE(!fil::cpu::bitwiseEqual(left, different))
        << "CPU-state comparison covers architectural control fields";
}

// Spec: DDI0403 B1.5.5/B3.2 reset: MSP <- vector[0], PC <- vector[1] & ~1,
// T bit set; CONTROL.SPSEL selects PSP in Thread mode, handler mode always
// uses MSP (B1.4.2).
TEST(CpuStepTest, ResetUsesElfVectorsAndSelectsActiveStack) {
    const auto fixture = std::filesystem::path(FIL_SOURCE_DIR) / "tests/fixtures/elf/split_image.elf";
    const auto image = fil::elf::load(fixture);
    EXPECT_TRUE(image.hasValue()) << "loads CPU reset ELF fixture";
    if (!image) return;

    auto bus = basicBus();
    fil::cpu::CortexM4 cpu(bus);
    EXPECT_TRUE(cpu.reset(image.value())) << "accepts Thumb reset vector";
    EXPECT_TRUE(cpu.state().msp == image.value().initialMsp())
        << "reset initializes MSP from vector";
    EXPECT_TRUE(cpu.state().r[15] == (image.value().resetHandler() & ~1U))
        << "reset clears stored PC Thumb bit";
    EXPECT_TRUE(cpu.state().thumb && (cpu.state().xpsr & fil::cpu::xpsr_t) != 0U)
        << "reset establishes Thumb xPSR state";

    cpu.state().psp = 0x20000080U;
    cpu.state().control = 2U;
    EXPECT_TRUE(cpu.state().activeSp() == 0x20000080U) << "thread mode CONTROL.SPSEL selects PSP";
    cpu.state().xpsr = (cpu.state().xpsr & ~fil::cpu::xpsr_ipsr_mask) | 3U;
    EXPECT_TRUE(cpu.state().activeSp() == image.value().initialMsp())
        << "handler mode always selects MSP";
}

// MODEL CONTRACT (ELF fixture): materializing a test image and executing its
// reset handler is simulator infrastructure; architectural reset semantics are
// in DDI0403 B1.5.5.
TEST(CpuStepTest, RunsFromMaterializedElfResetVector) {
    const auto fixture = std::filesystem::path(FIL_SOURCE_DIR) / "tests/fixtures/elf/split_image.elf";
    const auto image = fil::elf::load(fixture);
    EXPECT_TRUE(image.hasValue()) << "loads executable CPU ELF fixture";
    if (!image) return;

    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRom(flash_base, 64, "fixture-flash").hasValue()) << "maps ELF fixture flash";
    EXPECT_TRUE(bus.mapRam(ram_base, 64, "fixture-ram").hasValue()) << "maps ELF fixture RAM";
    EXPECT_TRUE(bus.materialize(image.value()).hasValue()) << "materializes CPU ELF fixture";
    fil::cpu::CortexM4 cpu(bus);
    EXPECT_TRUE(cpu.reset(image.value())) << "resets CPU at materialized ELF handler";

    const auto result = cpu.run(8);
    EXPECT_TRUE(result.reason == fil::cpu::StopReason::breakpoint && result.instructions == 3U)
        << "runs actual ELF reset handler to BKPT";
    EXPECT_TRUE(cpu.state().r[0] == ram_base && cpu.state().r[1] == ram_base + 4U)
        << "ELF literal loads use aligned architectural PC";
}

// Spec: DDI0403 A5.1/A5.3: Thumb instructions are 16 or 32 bits; a 32-bit
// instruction is two halfwords and advances PC by 4. NOP is A7.7.99; MOVW is
// A7.7.97.
TEST(CpuStepTest, FetchesSixteenAndThirtyTwoBitInstructions) {
    auto bus = basicBus();
    const auto code = halfwords({0xbf00U, 0xf241U, 0x2034U});
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads mixed-width test instructions";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    const auto narrow = cpu.step();
    EXPECT_TRUE(narrow.reason == fil::cpu::StopReason::step_complete) << "steps a 16-bit NOP";
    EXPECT_TRUE(narrow.diagnostic.instruction_address == flash_base &&
                narrow.diagnostic.instruction_size == 2U)
        << "reports precise 16-bit instruction address";
    EXPECT_TRUE(cpu.state().r[15] == flash_base + 2U) << "16-bit fetch advances PC by two";

    const auto wide = cpu.step();
    EXPECT_TRUE(wide.reason == fil::cpu::StopReason::step_complete) << "steps a 32-bit MOVW";
    EXPECT_TRUE(wide.diagnostic.raw == 0xf2412034U && wide.diagnostic.instruction_size == 4U)
        << "reports both wide halfwords";
    EXPECT_TRUE(cpu.state().r[0] == 0x1234U && cpu.state().r[15] == flash_base + 6U)
        << "executes wide instruction and advances by four";
}

// MODEL CONTRACT (spec-undefined): ARMv7-M requires a DSB/ISB and cache
// maintenance sequence after modifying code (DDI0403 A3.5.4/B2.2.4); the
// model's automatic decoded-instruction invalidation is simulator policy.
TEST(CpuStepTest, InvalidatesDecodedInstructionsAfterExecutableWrites) {
    fil::mem::MemoryBus bus;
    EXPECT_TRUE(bus.mapRam(ram_base, 16U, "self-modifying-code", true).hasValue())
        << "maps executable RAM for decoded-cache invalidation";
    const auto first_code = halfwords({0x2001U}); // movs r0, #1
    EXPECT_TRUE(bus.loadBytes(ram_base, first_code).hasValue())
        << "loads first self-modifying instruction";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu, ram_base);
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete && cpu.state().r[0] == 1U)
        << "executes and caches instruction from RAM";

    EXPECT_TRUE(bus.write16(ram_base, 0x2002U).hasValue())
        << "rewrites cached executable instruction";
    cpu.state().r[15] = ram_base;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete && cpu.state().r[0] == 2U)
        << "executable write invalidates decoded instruction cache";
}

// MODEL CONTRACT (spec-undefined): shared-MMIO trapping and exact pre-
// instruction rollback are simulator coordination APIs, not ARMv7-M.
TEST(CpuStepTest, YieldsAndRestartsBeforeSharedMmio) {
    auto bus = basicBus();
    SharedMmio device;
    EXPECT_TRUE(bus.mapMmio(0x40000000U, 0x100U, device, "shared").hasValue() &&
                bus.loadBytes(flash_base, halfwords({0x6008U})).hasValue())
        << "maps shared MMIO store fixture";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = 0x12345678U;
    cpu.state().r[1] = 0x40000000U;

    bus.setSharedMmioTrapping(true);
    const auto trapped = cpu.stepFast();
    EXPECT_TRUE(trapped.reason == fil::cpu::StopReason::synchronization_required &&
                trapped.instructions == 0U && trapped.cycles == 0U &&
                cpu.state().r[15] == flash_base && device.writes == 0U)
        << "CPU restores its pre-instruction state at shared MMIO";

    bus.setSharedMmioTrapping(false);
    const auto committed = cpu.stepFast();
    EXPECT_TRUE(committed.reason == fil::cpu::StopReason::step_complete &&
                cpu.state().r[15] == flash_base + 2U && device.writes == 1U)
        << "coordinator can restart and commit the trapped instruction once";
}

// Spec: DDI0403 A7.7.193 UDF is permanently undefined and raises
// UsageFault UNDEFINSTR (B3.2.1); a fetch fault raises BusFault/MemManage.
// MODEL CONTRACT: the step API returns a stop reason instead of vectoring.
TEST(CpuStepTest, ReportsDecoderAndFetchFailuresWithoutLosingPc) {
    {
        auto bus = basicBus();
        const auto code = halfwords({0xde00U});
        EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue()) << "loads reserved instruction";
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        const auto result = cpu.step();
        EXPECT_TRUE(result.reason == fil::cpu::StopReason::undefined_instruction)
            << "reserved encoding stops as undefined";
        EXPECT_TRUE(cpu.state().r[15] == flash_base)
            << "undefined instruction leaves PC at faulting address";
        EXPECT_TRUE(result.diagnostic.raw == 0xde00U &&
                    result.diagnostic.message.find("pc=0x08000000") != std::string::npos)
            << "undefined diagnostic includes raw encoding and PC";
    }
    {
        fil::mem::MemoryBus bus;
        EXPECT_TRUE(bus.mapRam(ram_base, 8, "non-executable").hasValue())
            << "maps non-executable fetch target";
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu, ram_base);
        const auto result = cpu.step();
        EXPECT_TRUE(result.reason == fil::cpu::StopReason::bus_fault)
            << "execute-protected fetch returns bus fault";
        EXPECT_TRUE(result.diagnostic.bus_fault && result.diagnostic.bus_fault->context.type ==
                                                       fil::mem::AccessType::instruction_fetch)
            << "fetch fault retains execute access metadata";
        EXPECT_TRUE(
            result.diagnostic.bus_fault && result.diagnostic.bus_fault->context.pc == ram_base)
            << "fetch fault retains originating PC";
    }
    {
        fil::mem::MemoryBus bus;
        EXPECT_TRUE(bus.mapRom(flash_base, 2, "short-flash").hasValue())
            << "maps one-halfword executable region";
        const auto prefix = halfwords({0xf000U});
        EXPECT_TRUE(bus.loadBytes(flash_base, prefix).hasValue()) << "loads lone wide prefix";
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        const auto result = cpu.step();
        EXPECT_TRUE(result.reason == fil::cpu::StopReason::bus_fault)
            << "missing second halfword returns fetch fault";
        EXPECT_TRUE(
            result.diagnostic.bus_fault && result.diagnostic.bus_fault->address == flash_base + 2U)
            << "second-halfword fault reports its precise address";
        EXPECT_TRUE(cpu.state().r[15] == flash_base) << "partial wide fetch leaves PC unchanged";
    }
}

// Spec: DDI0403 A7.7 instructions (MOVS, ADDS, STR, LDR, CMP, IT, PUSH, POP,
// BL, BX, BKPT); PUSH/POP use ascending register order (A7.7.104/A7.7.100).
// MODEL CONTRACT: instruction-count accounting for the BKPT stop.
TEST(CpuStepTest, RunsSyntheticStartupSliceToBreakpoint) {
    auto bus = basicBus();
    const auto code = halfwords({
        0x2005U,             // movs r0, #5
        0x2103U,             // movs r1, #3
        0x1842U,             // adds r2, r0, r1
        0x9200U,             // str r2, [sp]
        0x9b00U,             // ldr r3, [sp]
        0x2b08U,             // cmp r3, #8
        0xbf08U,             // it eq
        0x2409U,             // moveq r4, #9
        0xb403U,             // push {r0, r1}
        0xbc60U,             // pop {r5, r6}
        0xf000U, 0xf801U,    // bl subroutine (+2)
        0xbe00U,             // bkpt #0
        0x3701U,             // subroutine: adds r7, #1
        0x4770U,             // bx lr
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads synthetic startup instruction slice";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    const auto initial_sp = cpu.state().activeSp();

    const auto result = cpu.run(32);
    EXPECT_TRUE(result.reason == fil::cpu::StopReason::breakpoint) << "startup slice stops at BKPT";
    EXPECT_TRUE(result.instructions == 14U) << "run reports exact executed instruction count";
    EXPECT_TRUE(cpu.state().r[2] == 8U && cpu.state().r[3] == 8U)
        << "startup ALU/store/load round-trip is exact";
    EXPECT_TRUE(cpu.state().r[4] == 9U) << "IT-conditioned startup instruction executes";
    EXPECT_TRUE(cpu.state().r[5] == 5U && cpu.state().r[6] == 3U)
        << "PUSH/POP preserve ascending register order";
    EXPECT_TRUE(cpu.state().r[7] == 1U) << "BL/BX executes and returns from subroutine";
    EXPECT_TRUE(cpu.state().activeSp() == initial_sp) << "balanced PUSH/POP restores active SP";
    EXPECT_TRUE(cpu.state().it_state == 0U) << "IT state advances after its controlled instruction";
}

// MODEL CONTRACT (spec-undefined): suppress_loop_observation is a simulator
// loop-proof hint; BL and BX behavior is DDI0403 A7.7.18/A7.7.20.
TEST(CpuStepTest, MarksCallsAndReturnsAsLoopProofBarriers) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xf000U, 0xf801U, // bl subroutine (+2)
        0xbe00U,          // bkpt #0
        0x3001U,          // subroutine: adds r0, #1
        0x4770U,          // bx lr
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads call/return loop-proof fixture";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    const auto call = cpu.stepFast();
    const auto body = cpu.stepFast();
    const auto return_step = cpu.stepFast();
    EXPECT_TRUE(
        call.reason == fil::cpu::StopReason::step_complete && call.suppress_loop_observation)
        << "suppresses loop observation after a direct call";
    EXPECT_TRUE(
        body.reason == fil::cpu::StopReason::step_complete && !body.suppress_loop_observation)
        << "keeps ordinary instructions eligible for loop observation";
    EXPECT_TRUE(return_step.reason == fil::cpu::StopReason::step_complete &&
                return_step.suppress_loop_observation && cpu.state().r[15] == flash_base + 4U)
        << "suppresses loop observation after a standard return";
}

// Spec: DDI0403 A7.7.159/161/162/164 (STRB/LDRB/STRH/LDRH) and A7.7.100
// POP {pc}: loads PC from the stack, requires bit0=1 and clears it for the
// branch target (A5.1.1).
TEST(CpuStepTest, ExecutesLoadStoreWidthsAndPcPop) {
    auto bus = basicBus();
    const auto code = halfwords({
        0x70caU, // strb r2, [r1, #3]
        0x78cbU, // ldrb r3, [r1, #3]
        0x808aU, // strh r2, [r1, #4]
        0x888cU, // ldrh r4, [r1, #4]
        0xbd00U, // pop {pc}
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads width and PC-load instruction slice";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[1] = ram_base;
    cpu.state().r[2] = 0x1234abcdU;
    const auto return_word = halfwords({0x0021U, 0x0800U});
    EXPECT_TRUE(bus.loadBytes(cpu.state().activeSp(), return_word).hasValue())
        << "loads odd POP return target";

    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes STRB";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes LDRB";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes STRH";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes LDRH";
    EXPECT_TRUE(cpu.state().r[3] == 0xcdU && cpu.state().r[4] == 0xabcdU)
        << "byte and halfword loads zero-extend correctly";
    const auto pop_pc = cpu.stepFast();
    EXPECT_TRUE(pop_pc.reason == fil::cpu::StopReason::step_complete)
        << "executes POP PC with Thumb target";
    EXPECT_TRUE(cpu.state().r[15] == 0x08000020U) << "POP PC validates and clears target Thumb bit";
    EXPECT_TRUE(pop_pc.suppress_loop_observation)
        << "suppresses loop observation after a stack return";
}

// MODEL CONTRACT (run budget is simulator API). Spec: a store to read-only
// memory raises MemManage/BusFault (DDI0403 B3.2); TBB data load faults leave
// the branch untaken and report the precise instruction address.
TEST(CpuStepTest, BoundedRunAndDataFaultsAreStructured) {
    {
        auto bus = basicBus();
        const auto code = halfwords({0xbf00U, 0xbf00U, 0xbf00U});
        EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue()) << "loads NOP budget fixture";
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        const auto result = cpu.run(2);
        EXPECT_TRUE(
            result.reason == fil::cpu::StopReason::instruction_budget && result.instructions == 2U)
            << "bounded run stops exactly at instruction budget";
        EXPECT_TRUE(cpu.state().r[15] == flash_base + 4U) << "budget stop preserves next PC";
    }
    {
        auto bus = basicBus();
        const auto code = halfwords({0x6008U}); // str r0, [r1]
        EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue()) << "loads faulting store";
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().r[1] = flash_base;
        const auto result = cpu.step();
        EXPECT_TRUE(result.reason == fil::cpu::StopReason::bus_fault)
            << "data permission failure stops CPU";
        EXPECT_TRUE(result.diagnostic.bus_fault &&
                    result.diagnostic.bus_fault->context.type == fil::mem::AccessType::data_write)
            << "data fault retains write access type";
        EXPECT_TRUE(
            result.diagnostic.bus_fault && result.diagnostic.bus_fault->context.pc == flash_base)
            << "data fault retains precise instruction PC";
    }
    {
        fil::mem::MemoryBus bus;
        ASSERT_TRUE(bus.mapRam(flash_base, 64U, "table-branch-code", true).hasValue());
        ASSERT_TRUE(bus.write16(flash_base, 0xe8d0U,
            {fil::mem::AccessType::data_write, 0U}));
        ASSERT_TRUE(bus.write16(flash_base + 2U, 0xf001U,
            {fil::mem::AccessType::data_write, 0U}));
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().r[0] = 0x40000000U;
        cpu.state().r[1] = 0U;
        const auto result = cpu.step();
        EXPECT_EQ(result.reason, fil::cpu::StopReason::bus_fault);
        EXPECT_EQ(cpu.state().r[15], flash_base + 4U) << "faulting table load does not branch";
        EXPECT_TRUE(result.diagnostic.bus_fault.has_value()) << "reports the table data fault";
    }
}

// Spec: DDI0403 A7.7.38 IT: the IT instruction always executes and installs
// ITSTATE; the following instruction is skipped when its condition is false,
// and ITSTATE advances. VLDMEQ A7.7.242 does not access memory when skipped.
TEST(CpuStepTest, ItAlwaysInstallsConditionBeforeConditionalVfpContextTransfer) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xf01eU, 0x0f10U, // tst.w lr, #16
        0xbf08U,          // it eq
        0xecb0U, 0x8a10U, // vldmiaeq r0!, {s16-s31}
        0xbf00U,
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads real PendSV conditional VFP slice";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = ram_base + 0x40U;
    cpu.state().r[14] = 0xfffffffdU;

    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes PendSV TST.W";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_z) == 0U) << "TST sees basic EXC_RETURN bit set";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "IT executes even when its EQ condition is false";
    EXPECT_TRUE(cpu.state().it_state != 0U) << "IT installs its condition state unconditionally";
    const std::uint32_t original_psp = cpu.state().r[0];
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "false VLDMEQ slot is skipped without a fault";
    EXPECT_TRUE(cpu.state().r[0] == original_psp)
        << "skipped VLDMEQ does not advance task stack pointer";
    EXPECT_TRUE(cpu.state().it_state == 0U) << "false conditional VFP slot still advances IT state";
}

// Spec: DDI0403 A7.7: ORR (modified immediate), CMP.W shifted register,
// MOV.W shifted register, LSL.W register, UDIV, MLS, MUL, CLZ, BFC, UBFX,
// MLA, UMULL, ADDW. Results follow the architectural pseudocode.
TEST(CpuStepTest, ExecutesRealWideAluMultiplyAndBitfieldEncodings) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xf443U, 0x0370U, // orr.w r3, r3, #0x00f00000
        0xebb6U, 0x0fa5U, // cmp.w r6, r5, asr #2
        0xea4fU, 0x0c93U, // mov.w ip, r3, lsr #2
        0xfa03U, 0xf000U, // lsl.w r0, r3, r0
        0xfbb5U, 0xf2f6U, // udiv r2, r5, r6
        0xfb06U, 0x5212U, // mls r2, r6, r2, r5
        0xfb02U, 0xf303U, // mul.w r3, r2, r3
        0xfab2U, 0xf282U, // clz r2, r2
        0xf36fU, 0x230fU, // bfc r3, #8, #8
        0xf3c3U, 0x1303U, // ubfx r3, r3, #4, #4
        0xfb01U, 0x3002U, // mla r0, r1, r2, r3
        0xfba1U, 0x1303U, // umull r1, r3, r1, r3
        0xf602U, 0x420cU, // addw r2, r2, #0xc0c
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads real wide ALU and multiply encodings";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    cpu.state().r[3] = 0x123U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes ORR.W modified immediate";
    EXPECT_TRUE(cpu.state().r[3] == 0x00f00123U) << "Thumb modified immediate expands exactly";

    cpu.state().r[6] = 10U;
    cpu.state().r[5] = 8U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes CMP.W shifted register";
    EXPECT_TRUE(
        (cpu.state().xpsr & fil::cpu::xpsr_c) != 0U && (cpu.state().xpsr & fil::cpu::xpsr_z) == 0U)
        << "CMP.W uses shifted operand and updates flags";

    cpu.state().r[3] = 0x40U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes MOV.W shifted register";
    EXPECT_TRUE(cpu.state().r[12] == 0x10U) << "MOV.W applies immediate LSR";

    cpu.state().r[3] = 3U;
    cpu.state().r[0] = 4U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes register-controlled LSL.W";
    EXPECT_TRUE(cpu.state().r[0] == 48U) << "LSL.W takes low byte of shift register";

    cpu.state().r[5] = 101U;
    cpu.state().r[6] = 10U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes UDIV";
    EXPECT_TRUE(cpu.state().r[2] == 10U) << "UDIV computes unsigned quotient";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MLS";
    EXPECT_TRUE(cpu.state().r[2] == 1U) << "MLS computes remainder idiom";

    cpu.state().r[2] = 7U;
    cpu.state().r[3] = 9U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MUL.W";
    EXPECT_TRUE(cpu.state().r[3] == 63U) << "MUL.W keeps low product";

    cpu.state().r[2] = 0x1000U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes CLZ";
    EXPECT_TRUE(cpu.state().r[2] == 19U) << "CLZ counts all leading zeroes";

    cpu.state().r[3] = 0x1234abcdU;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes BFC";
    EXPECT_TRUE(cpu.state().r[3] == 0x123400cdU) << "BFC clears only the requested bit range";

    cpu.state().r[3] = 0x0ab0U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes UBFX";
    EXPECT_TRUE(cpu.state().r[3] == 0x0bU) << "UBFX extracts requested bit field";

    cpu.state().r[1] = 7U;
    cpu.state().r[2] = 6U;
    cpu.state().r[3] = 5U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MLA";
    EXPECT_TRUE(cpu.state().r[0] == 47U) << "MLA multiplies then accumulates with wrap semantics";

    cpu.state().r[1] = 0xffffffffU;
    cpu.state().r[3] = 2U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes UMULL";
    EXPECT_TRUE(cpu.state().r[1] == 0xfffffffeU && cpu.state().r[3] == 1U)
        << "UMULL writes low and high halves";

    cpu.state().r[2] = 0x1000U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes ADDW plain immediate";
    EXPECT_TRUE(cpu.state().r[2] == 0x1c0cU) << "ADDW reconstructs all twelve immediate bits";

}

// Spec: DDI0403 A7.7.167/168 UXTB/SXTB/UXTH; A7.7.166 STRD pre-indexed
// writeback; A7.7.53 LDRD; A7.7.243 VSTMDB / A7.7.240 VLDMIA with s16-s31
// (D=16, 16 singles = 64 bytes).
TEST(CpuStepTest, ExecutesExtendDoublewordAndVfpContextTransfers) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xb2f6U,             // uxtb r6, r6
        0xb264U,             // sxtb r4, r4
        0xfa1fU, 0xfc8cU,    // uxth.w ip, ip
        0xe96dU, 0xce04U,    // strd ip, lr, [sp, #-16]!
        0xe9ddU, 0x2302U,    // ldrd r2, r3, [sp, #8]
        0xed20U, 0x8a10U,    // vstmdb r0!, {s16-s31}
        0xecb0U, 0x8a10U,    // vldmia r0!, {s16-s31}
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads extend, doubleword, and VFP context encodings";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[6] = 0x123456feU;
    cpu.state().r[4] = 0x80U;
    cpu.state().r[12] = 0x12345678U;

    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes UXTB";
    EXPECT_TRUE(cpu.state().r[6] == 0xfeU) << "UXTB zero extends byte";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes SXTB";
    EXPECT_TRUE(cpu.state().r[4] == 0xffffff80U) << "SXTB sign extends byte";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes UXTH.W";
    EXPECT_TRUE(cpu.state().r[12] == 0x5678U) << "UXTH.W zero extends halfword";

    const std::uint32_t initial_sp = cpu.state().activeSp();
    cpu.state().r[14] = 0x89abcdefU;
    EXPECT_TRUE(bus.write32(initial_sp - 8U, 0x11223344U).hasValue()) << "seeds first LDRD word";
    EXPECT_TRUE(bus.write32(initial_sp - 4U, 0xaabbccddU).hasValue()) << "seeds second LDRD word";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes pre-decrement STRD with LR as Rt2";
    EXPECT_TRUE(cpu.state().activeSp() == initial_sp - 16U) << "STRD writeback decrements SP once";
    const auto stored_ip = bus.read32(initial_sp - 16U);
    const auto stored_lr = bus.read32(initial_sp - 12U);
    EXPECT_TRUE(stored_ip && stored_ip.value() == 0x5678U) << "STRD stores first register";
    EXPECT_TRUE(stored_lr && stored_lr.value() == 0x89abcdefU)
        << "STRD accepts and stores LR as second register";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes LDRD with positive offset";
    EXPECT_TRUE(cpu.state().r[2] == 0x11223344U && cpu.state().r[3] == 0xaabbccddU)
        << "LDRD loads both consecutive words";

    cpu.state().r[0] = ram_base + 0xc0U;
    for (std::size_t index = 16U; index < 32U; ++index) {
        cpu.state().s[index] = static_cast<float>(index) + 0.25F;
    }
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes FreeRTOS VSTMDB context save";
    EXPECT_TRUE(cpu.state().r[0] == ram_base + 0x80U) << "VSTMDB writes back decremented base";
    for (std::size_t index = 16U; index < 32U; ++index) cpu.state().s[index] = 0.0F;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes FreeRTOS VLDMIA context restore";
    EXPECT_TRUE(cpu.state().r[0] == ram_base + 0xc0U) << "VLDMIA writes back incremented base";
    EXPECT_TRUE(cpu.state().s[16] == 16.25F && cpu.state().s[31] == 31.25F)
        << "VFP context transfer preserves s16-s31 bits";
}

// Spec: DDI0403 A7.7.68/69 MRS/MSR (IPSR, BASEPRI, PSP, CONTROL),
// A7.7.25/26 CPSID/CPSIE, A7.7.30/31/32 DSB/DMB/ISB, A7.7.176 SVC,
// A7.7.20 BX with EXC_RETURN (B1.5.8). Barriers order memory, not registers;
// a functional model may treat them as no-ops.
TEST(CpuStepTest, ExecutesSystemInstructionsAndRaisesConsumableMarkers) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xf3efU, 0x8305U, // mrs r3, IPSR
        0xf383U, 0x8811U, // msr BASEPRI, r3
        0xf380U, 0x8809U, // msr PSP, r0
        0xf380U, 0x8814U, // msr CONTROL, r0
        0xb672U,          // cpsid i
        0xb662U,          // cpsie i
        0xf3bfU, 0x8f4fU, // dsb sy
        0xf3bfU, 0x8f5fU, // dmb sy
        0xf3bfU, 0x8f6fU, // isb sy
        0xdf2aU,          // svc #42
        0x4770U,          // bx lr
        0xbd00U,          // pop {pc}
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads real system and exception-return encodings";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().xpsr = (cpu.state().xpsr & ~fil::cpu::xpsr_ipsr_mask) | 11U;

    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MRS IPSR";
    EXPECT_TRUE(cpu.state().r[3] == 11U) << "MRS reads IPSR exception number";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MSR BASEPRI";
    EXPECT_TRUE(cpu.state().basepri == 0U) << "MSR BASEPRI ignores unimplemented low bits";

    cpu.state().xpsr &= ~fil::cpu::xpsr_ipsr_mask;
    cpu.state().r[0] = ram_base + 0x80U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MSR PSP";
    EXPECT_TRUE(cpu.state().psp == ram_base + 0x80U) << "MSR writes aligned PSP";
    cpu.state().r[0] = 3U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes MSR CONTROL";
    EXPECT_TRUE(cpu.state().control == 3U && cpu.state().activeSp() == ram_base + 0x80U)
        << "CONTROL selects PSP in thread mode";

    EXPECT_TRUE(
        cpu.step().reason == fil::cpu::StopReason::step_complete && cpu.state().primask == 1U)
        << "CPSID i masks interrupts";
    EXPECT_TRUE(
        cpu.step().reason == fil::cpu::StopReason::step_complete && cpu.state().primask == 0U)
        << "CPSIE i unmasks interrupts";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "DSB is a deterministic CPU no-op";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "DMB is a deterministic CPU no-op";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "ISB is a deterministic CPU no-op";

    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes SVC";
    EXPECT_TRUE(cpu.state().pending_exception && *cpu.state().pending_exception == 11U)
        << "SVC requests architectural exception 11";

    cpu.state().r[14] = 0xfffffffdU;
    const std::uint32_t pc_after_bx = cpu.state().r[15] + 2U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes BX EXC_RETURN";
    EXPECT_TRUE(cpu.state().pending_exc_return && *cpu.state().pending_exc_return == 0xfffffffdU)
        << "BX exposes consumable EXC_RETURN marker";
    EXPECT_TRUE(cpu.state().r[15] == pc_after_bx) << "BX EXC_RETURN never fetches from 0xfffffffX";

    cpu.state().pending_exc_return.reset();
    EXPECT_TRUE(bus.write32(cpu.state().activeSp(), 0xfffffff9U).hasValue())
        << "seeds POP EXC_RETURN";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes POP EXC_RETURN";
    EXPECT_TRUE(cpu.state().pending_exc_return && *cpu.state().pending_exc_return == 0xfffffff9U)
        << "POP exposes consumable EXC_RETURN marker";
}

// Spec: DDI0403 B1.5.8: loading PC with 0xFFFFFFF1/F9/FD triggers an
// exception return; the LDR post-index writeback still occurs. A normal
// target must have bit0=1 and branches to target & ~1.
TEST(CpuStepTest, WordLoadToPcRecognizesExceptionReturnAndPreservesWriteback) {
    for (const std::uint32_t target : {0xfffffff1U, 0xfffffff9U, 0xfffffffdU,
                                      flash_base + 0x21U}) {
        SCOPED_TRACE(target);
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({0xf85dU, 0xfb04U})).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().xpsr = (cpu.state().xpsr & ~fil::cpu::xpsr_ipsr_mask) | 102U;
        const std::uint32_t original_sp = cpu.state().activeSp();
        ASSERT_TRUE(bus.write32(original_sp, target).hasValue());

        EXPECT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().activeSp(), original_sp + 4U);
        if (target >= 0xfffffff0U) {
            ASSERT_TRUE(cpu.state().pending_exc_return.has_value());
            EXPECT_EQ(*cpu.state().pending_exc_return, target);
            EXPECT_EQ(cpu.state().r[15], flash_base + 4U);
        } else {
            EXPECT_FALSE(cpu.state().pending_exc_return.has_value());
            EXPECT_EQ(cpu.state().r[15], target & ~1U);
        }
    }
}

// Spec: DDI0403 A7.7.94/95 PLD/PLI are memory hints; they may be ignored,
// must not fault and must not change registers or flags.
TEST(CpuStepTest, PrefetchDataImmediateHintDoesNotReadMemoryOrModifyRegisters) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
        0xf890U, 0xf000U, // pld [r0]
        0xf891U, 0xf020U, // pld [r1, #32]
    })).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = 0xffff0000U; // Unmapped addresses must not cause a bus fault.
    cpu.state().r[1] = 0xffff0000U;
    const auto registers = cpu.state().r;
    const auto xpsr = cpu.state().xpsr;
    for (unsigned step = 0U; step < 2U; ++step) {
        EXPECT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        for (unsigned reg = 0U; reg < 15U; ++reg) {
            EXPECT_EQ(cpu.state().r[reg], registers[reg]);
        }
        EXPECT_EQ(cpu.state().r[15], flash_base + (step + 1U) * 4U);
        EXPECT_EQ(cpu.state().xpsr, xpsr);
    }
}

// Spec: DDI0403 B1.5.4/B5.2.3: BASEPRI bits corresponding to unimplemented
// priority bits are RAZ/WI. STM32G4 implements 4 priority bits, so only 7:4
// are writable (mask 0xF0).
TEST(CpuStepTest, MasksBasepriToImplementedPriorityBits) {
    for (const std::uint32_t value : {0U, 0x0fU, 0x10U, 0x1fU, 0xffU, 0x100U}) {
        SCOPED_TRACE(value);
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
            0xf383U, 0x8811U, // MSR BASEPRI, r3
            0xf3efU, 0x8111U, // MRS r1, BASEPRI
        })));
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().basepri = 0x20U;
        cpu.state().r[3] = value;
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().basepri, value & 0xf0U);
        EXPECT_EQ(cpu.state().r[1], value & 0xf0U);
    }
}

// Spec: DDI0403 B5.2.3: writing BASEPRI_MAX updates BASEPRI only if the new
// value is greater than the current one (higher priority, numerically lower);
// writing zero or a lower/equal priority leaves it unchanged.
TEST(CpuStepTest, BasepriMaxOnlyRaisesImplementedExecutionPriority) {
    struct Case { std::uint32_t initial, requested, expected; };
    const Case cases[]{
        {0U, 0U, 0U}, {0U, 0x0fU, 0U}, {0U, 0x2fU, 0x20U},
        {0x20U, 0x3fU, 0x20U}, {0x20U, 0x2fU, 0x20U},
        {0x20U, 0x1fU, 0x10U}, {0x20U, 0U, 0x20U}, {0x20U, 0x0fU, 0x20U},
    };
    for (const auto& test : cases) {
        SCOPED_TRACE(::testing::Message() << test.initial << " -> " << test.requested);
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
            0xf383U, 0x8812U, // MSR BASEPRI_MAX, r3
            0xf3efU, 0x8111U, // MRS r1, BASEPRI
        })));
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().basepri = test.initial;
        cpu.state().r[3] = test.requested;
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().basepri, test.expected);
        EXPECT_EQ(cpu.state().r[1], test.expected);
    }
}

// Spec: DDI0403 A7.7.228 VCVT and A7.7.227 VMOV/VCMPE; FPv4-SP arithmetic.
// Core<->single moves are bit exact; VCVT.S32.F32 without R rounds toward
// zero; VCMPE sets FPSCR N/Z/C/V (A2.7.7).
TEST(CpuStepTest, ExecutesRealScalarVfpPipeline) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xee07U, 0x6a90U, // vmov s15, r6
        0xeeb8U, 0x0a67U, // vcvt.f32.u32 s0, s15
        0xee10U, 0x3a10U, // vmov r3, s0
        0xeef7U, 0x7a00U, // vmov.f32 s15, #1.0
        0xed82U, 0x7a00U, // vstr s14, [r2]
        0xed92U, 0x7a00U, // vldr s14, [r2]
        0xee37U, 0x7a20U, // vadd.f32 s14, s14, s1
        0xee77U, 0x7a67U, // vsub.f32 s15, s14, s15
        0xee27U, 0x7a87U, // vmul.f32 s14, s15, s14
        0xeec6U, 0x7a87U, // vdiv.f32 s15, s13, s14
        0xeeb4U, 0x7ac0U, // vcmpe.f32 s14, s0
        0xeef1U, 0xfa10U, // vmrs APSR_nzcv, fpscr
        0xeef8U, 0x7ae7U, // vcvt.f32.s32 s15, s15
        0xeefdU, 0x7ae7U, // vcvt.s32.f32 s15, s15
        0xee17U, 0x3a90U, // vmov r3, s15
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue()) << "loads real scalar VFP pipeline";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    cpu.state().r[6] = 42U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes core-to-S VMOV";
    EXPECT_TRUE(std::bit_cast<std::uint32_t>(cpu.state().s[15]) == 42U)
        << "core-to-S VMOV is bit exact";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes VCVT.F32.U32";
    EXPECT_TRUE(cpu.state().s[0] == 42.0F) << "unsigned integer converts to float32";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes S-to-core VMOV";
    EXPECT_TRUE(cpu.state().r[3] == std::bit_cast<std::uint32_t>(42.0F))
        << "S-to-core VMOV preserves float bits";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes VMOV.F32 immediate";
    EXPECT_TRUE(cpu.state().s[15] == 1.0F) << "VFP immediate expands to 1.0 exactly";

    cpu.state().r[2] = ram_base;
    cpu.state().s[14] = 3.25F;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes scalar VSTR";
    cpu.state().s[14] = 0.0F;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes scalar VLDR";
    EXPECT_TRUE(cpu.state().s[14] == 3.25F) << "scalar VSTR/VLDR round-trip preserves bits";

    cpu.state().s[1] = 0.75F;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VADD.F32";
    EXPECT_TRUE(cpu.state().s[14] == 4.0F) << "VADD uses split S-register fields";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VSUB.F32";
    EXPECT_TRUE(cpu.state().s[15] == 3.0F) << "VSUB computes ordered operands";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VMUL.F32";
    EXPECT_TRUE(cpu.state().s[14] == 12.0F) << "VMUL computes float32 product";
    cpu.state().s[13] = 24.0F;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VDIV.F32";
    EXPECT_TRUE(cpu.state().s[15] == 2.0F) << "VDIV computes float32 quotient";

    cpu.state().s[14] = 1.0F;
    cpu.state().s[0] = 2.0F;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VCMPE.F32";
    EXPECT_TRUE((cpu.state().fpscr & fil::cpu::xpsr_n) != 0U)
        << "VCMP writes FPSCR less-than flags";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes VMRS APSR_nzcv,FPSCR";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_n) != 0U)
        << "VMRS transfers FPSCR comparison flags";

    cpu.state().s[15] = std::bit_cast<float>(0xfffffff9U);
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes VCVT.F32.S32";
    EXPECT_TRUE(cpu.state().s[15] == -7.0F) << "signed integer converts to float32";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes VCVT.S32.F32";
    EXPECT_TRUE(std::bit_cast<std::uint32_t>(cpu.state().s[15]) == 0xfffffff9U)
        << "float32 converts toward zero to signed integer bits";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "moves converted integer bits to core register";
    EXPECT_TRUE(cpu.state().r[3] == 0xfffffff9U)
        << "converted integer reaches core register unchanged";
}

// Spec: DDI0403 A7.7.132 REV16, A7.7.127 SDIV (truncates toward zero),
// A7.7.149 SMULL, A7.7.191 UADD8 (per-byte wrap + APSR.GE), A7.7.128 SEL
// (selects bytes using APSR.GE). Results follow the architectural pseudocode.
TEST(CpuStepTest, ExecutesRemainingRealBoardIntegerEncodings) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xba5bU,             // rev16 r3, r3
        0xfb93U, 0xf1f2U,    // sdiv r1, r3, r2
        0xfb82U, 0x1203U,    // smull r1, r2, r2, r3
        0xfa85U, 0xf547U,    // uadd8 r5, r5, r7
        0xfaa3U, 0xf587U,    // sel r5, r3, r7
    });
    EXPECT_TRUE(bus.loadBytes(flash_base, code).hasValue())
        << "loads residual production-board integer encodings";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    cpu.state().r[3] = 0x11223344U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes REV16";
    EXPECT_TRUE(cpu.state().r[3] == 0x22114433U) << "REV16 swaps bytes within both halfwords";

    cpu.state().r[3] = std::bit_cast<std::uint32_t>(-10);
    cpu.state().r[2] = 3U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes SDIV";
    EXPECT_TRUE(cpu.state().r[1] == std::bit_cast<std::uint32_t>(-3))
        << "SDIV rounds signed quotient toward zero";

    cpu.state().r[2] = std::bit_cast<std::uint32_t>(-2);
    cpu.state().r[3] = 3U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes SMULL";
    EXPECT_TRUE(cpu.state().r[1] == 0xfffffffaU && cpu.state().r[2] == 0xffffffffU)
        << "SMULL writes signed low and high halves";

    cpu.state().r[5] = 0xff01fe80U;
    cpu.state().r[7] = 0x01020390U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes UADD8";
    EXPECT_TRUE(cpu.state().r[5] == 0x00030110U) << "UADD8 wraps each byte independently";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_ge_mask) == 0x000b0000U)
        << "UADD8 records per-byte carry in APSR.GE";

    cpu.state().r[3] = 0xa1b2c3d4U;
    cpu.state().r[7] = 0x11223344U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes SEL";
    EXPECT_TRUE(cpu.state().r[5] == 0xa122c3d4U) << "SEL chooses each byte from APSR.GE lane";
}

// Spec: DDI0403 B1.5.7/B1.4.2: executing an FP instruction that accesses the
// FP register file sets CONTROL.FPCA (ASPEN behavior); the next exception
// entry then reserves an extended frame.
TEST(CpuStepTest, ClaimsFpOwnershipOnRegisterAccess) {
    auto bus = basicBus();
    // VADD.F32 (decoder-covered encoding).
    EXPECT_TRUE(bus.loadBytes(flash_base, halfwords({0xee37U, 0x7a20U})).hasValue())
        << "loads VADD";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    EXPECT_TRUE((cpu.state().control & 4U) == 0U) << "starts without FP ownership";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VADD";
    EXPECT_TRUE((cpu.state().control & 4U) != 0U)
        << "FP register access claims CONTROL.FPCA like ASPEN hardware";
}

// Spec: DDI0403 B1.5.7: every FPU instruction, including VMRS/VMSR, calls
// ExecuteFPCheck(); with ASPEN=1 and CONTROL.FPCA=0 it claims the FP context.
TEST(CpuStepTest, VmrsClaimsFpOwnershipThroughExecuteFpCheck) {
    auto bus = basicBus();
    // VMRS APSR_nzcv,FPSCR moves FPSCR without touching the register file.
    EXPECT_TRUE(bus.loadBytes(flash_base, halfwords({0xeef1U, 0xfa10U})).hasValue())
        << "loads VMRS";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    fil::cortexm::SystemControl system;
    cpu.setSystemControl(&system);
    EXPECT_EQ(system.fpccr(), 0xc0000000U) << "Cortex-M4F ASPEN reset default";
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete) << "executes VMRS";
    EXPECT_TRUE((cpu.state().control & 4U) != 0U)
        << "VMRS runs ExecuteFPCheck and sets CONTROL.FPCA";
}

// Spec: DDI0403 B1.5.7 lazy FP stacking: a reserved lazy frame stores
// S0-S15 at the frame base and FPSCR at base+0x40 when the handler first
// touches the FP register file. The basic frame sits below it.
TEST(CpuStepTest, HandlerFpTouchMaterializesLazyFrame) {
    auto bus = basicBus();
    EXPECT_TRUE(bus.loadBytes(flash_base, halfwords({0xee37U, 0x7a20U})).hasValue())
        << "loads VADD";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().xpsr =
        (cpu.state().xpsr & ~fil::cpu::xpsr_ipsr_mask) | 15U;
    cpu.state().s[0] = 1.5F;
    cpu.state().s[15] = -2.25F;
    cpu.state().fpscr = 0x01000000U;
    cpu.state().fp_lazy_active = true;
    cpu.state().fp_lazy_base = ram_base + 0x80U;
    EXPECT_TRUE(cpu.step().reason == fil::cpu::StopReason::step_complete)
        << "executes VADD in a handler with a pending lazy frame";
    const auto stacked_s0 = bus.read32(ram_base + 0x80U, {fil::mem::AccessType::data_read, 0U});
    const auto stacked_s15 = bus.read32(ram_base + 0xbcU, {fil::mem::AccessType::data_read, 0U});
    const auto stacked_fpscr = bus.read32(ram_base + 0xc0U, {fil::mem::AccessType::data_read, 0U});
    EXPECT_TRUE(stacked_s0 && stacked_s0.value() == std::bit_cast<std::uint32_t>(1.5F))
        << "first FP touch pushes S0 to the reserved area";
    EXPECT_TRUE(stacked_s15 && stacked_s15.value() == std::bit_cast<std::uint32_t>(-2.25F))
        << "first FP touch pushes S15 to the reserved area";
    EXPECT_TRUE(stacked_fpscr && stacked_fpscr.value() == 0x01000000U)
        << "first FP touch pushes FPSCR to the reserved area";
    EXPECT_TRUE(!cpu.state().fp_lazy_active)
        << "first FP touch clears the pending lazy reservation";
}

// Spec: DDI0403 A3.4 exclusive monitor: LDREX/LDREXB/LDREXH arm the monitor,
// a matching STREX consumes it (0=success, 1=failure), CLREX clears it, and a
// store to the monitored address clears it. Exclusive accesses must be
// naturally aligned; unaligned use is a UsageFault (A3.4.4).
TEST(CpuStepTest, ExecutesExclusiveMonitorWidthsAndClearRules) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xe851U, 0x0f00U, // ldrex r0, [r1]
        0xe841U, 0x0200U, // strex r2, r0, [r1]
        0xe841U, 0x0300U, // strex r3, r0, [r1] (monitor already consumed)
        0xe851U, 0x0f00U, // ldrex r0, [r1]
        0x6008U,          // str r0, [r1]  (intervening store clears monitor)
        0xe841U, 0x0300U, // strex r3, r0, [r1] fails
        0xe851U, 0x0f00U, // ldrex r0, [r1]
        0xf3bfU, 0x8f2fU, // clrex
        0xe841U, 0x0300U, // strex r3, r0, [r1] fails
        0xe8d5U, 0x4f4fU, // ldrexb r4, [r5]
        0xe8c5U, 0x4f46U, // strexb r6, r4, [r5]
        0xe8d8U, 0x7f5fU, // ldrexh r7, [r8]
        0xe8c8U, 0x7f59U, // strexh r9, r7, [r8]
        0xbf00U,
    });
    ASSERT_TRUE(bus.loadBytes(flash_base, code).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    const std::uint32_t word_address = ram_base + 0x20U;
    const std::uint32_t byte_address = ram_base + 0x31U;
    const std::uint32_t half_address = ram_base + 0x42U;
    ASSERT_TRUE(bus.write32(word_address, 0x11223344U).hasValue());
    ASSERT_TRUE(bus.write8(byte_address, 0xabU).hasValue());
    ASSERT_TRUE(bus.write16(half_address, 0xbeefU).hasValue());
    cpu.state().r[1] = word_address;
    cpu.state().r[5] = byte_address;
    cpu.state().r[8] = half_address;

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x11223344U) << "LDREX loads the monitored word";
    EXPECT_TRUE(cpu.state().exclusive_valid) << "LDREX arms the local monitor";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[2], 0U) << "STREX reports success as zero";
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[3], 1U) << "second STREX fails without a new LDREX";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[3], 1U) << "an intervening store clears the monitor";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // LDREX re-arms
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // CLREX
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // STREX fails
    EXPECT_EQ(cpu.state().r[3], 1U) << "CLREX clears the monitor";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // LDREXB
    EXPECT_EQ(cpu.state().r[4], 0xabU);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // STREXB
    EXPECT_EQ(cpu.state().r[6], 0U) << "byte exclusive store succeeds";
    const auto stored_byte = bus.read8(byte_address);
    EXPECT_TRUE(stored_byte && stored_byte.value() == 0xabU);

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // LDREXH
    EXPECT_EQ(cpu.state().r[7], 0xbeefU);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete); // STREXH
    EXPECT_EQ(cpu.state().r[9], 0U) << "halfword exclusive store succeeds";
    const auto stored_half = bus.read16(half_address);
    EXPECT_TRUE(stored_half && stored_half.value() == 0xbeefU);

    // Unaligned exclusive accesses are UsageFaults even without
    // CCR.UNALIGN_TRP.
    cpu.state().r[15] = flash_base;
    cpu.state().instruction_address = flash_base;
    cpu.state().pending_exception.reset();
    cpu.state().r[1] = word_address + 2U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[15], flash_base)
        << "unaligned LDREX leaves the stacked PC at the faulting instruction";
    ASSERT_TRUE(cpu.state().pending_exception.has_value());
    EXPECT_EQ(*cpu.state().pending_exception, 6U)
        << "without an SCB the CPU requests UsageFault";
}

// Spec: DDI0403 A7.7.138 SMLAL, A7.7.194 UMLAL, A7.7.152 SSAT, A7.7.196
// USAT. SSAT/USAT apply the optional shift before signed/unsigned saturation
// and set APSR.Q on saturation (A7.7.152/196).
TEST(CpuStepTest, ExecutesLongMultiplyAndSaturationAdditions) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xfbc2U, 0x0103U, // smlal r0, r1, r2, r3
        0xfbe6U, 0x4507U, // umlal r4, r5, r6, r7
        0xf301U, 0x000fU, // ssat r0, #16, r1
        0xf325U, 0x14d3U, // ssat r4, #20, r5, asr #7
        0xf387U, 0x0610U, // usat r6, #16, r7
        0xf389U, 0x0887U, // usat r8, #7, r9, lsl #2
        0xf321U, 0x0007U, // ssat16 r0, #8, r1
        0xf3a1U, 0x0008U, // usat16 r0, #8, r1
        0xbf00U,
    });
    ASSERT_TRUE(bus.loadBytes(flash_base, code).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = 1U;
    cpu.state().r[1] = 0U;
    cpu.state().r[2] = 3U;
    cpu.state().r[3] = 4U;
    cpu.state().r[4] = 0xffffffffU;
    cpu.state().r[5] = 1U;
    cpu.state().r[6] = 2U;
    cpu.state().r[7] = 3U;

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 13U) << "SMLAL adds the signed product to the pair";
    EXPECT_EQ(cpu.state().r[1], 0U) << "SMLAL keeps the high word clear on no overflow";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[4], 5U) << "UMLAL accumulates across the 64-bit carry";
    EXPECT_EQ(cpu.state().r[5], 2U) << "UMLAL carries into the high word";

    cpu.state().r[1] = 0x0001ffffU;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x7fffU) << "SSAT clips the positive overflow";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U) << "SSAT sets Q on saturation";

    cpu.state().r[5] = static_cast<std::uint32_t>(-1280);
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[4], static_cast<std::uint32_t>(-10))
        << "SSAT applies ASR before saturation";
    EXPECT_EQ((cpu.state().xpsr & fil::cpu::xpsr_q), 0U)
        << "in-range SSAT leaves Q clear";

    cpu.state().r[7] = 0xffffffffU;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[6], 0U) << "USAT clamps negative values to zero";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U) << "USAT sets Q on saturation";

    cpu.state().r[9] = 100U;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[8], 127U) << "USAT shifts then clamps to the field size";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U);

    cpu.state().r[1] = 0x12345678U;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x007f007fU)
        << "SSAT16 saturates each halfword independently";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U) << "SSAT16 sets Q";

    cpu.state().r[1] = 0x12345678U;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x00ff00ffU)
        << "USAT16 is not the 32-bit USAT encoding";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U) << "USAT16 sets Q";
}

// Spec: DDI0403 A7.7.122 SADD8, A7.7.121 SADD16, A7.7.93 PKHBT, A7.7.156
// SSUB16, A7.7.190 UADD16, A7.7.195 USAD8/USADA8, A7.7.130 RBIT, A7.7.14
// BFI, A7.7.126 SBFX, A7.7.102 QADD, A7.7.109 QSUB. GE/SEL and saturation
// follow the instruction pseudocode.
TEST(CpuStepTest, ExecutesDspPackingParallelAndBitfieldAdditions) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xfa81U, 0xf002U, // sadd8 r0, r1, r2
        0xfa94U, 0xf305U, // sadd16 r3, r4, r5
        0xeac7U, 0x1608U, // pkhbt r6, r7, r8, lsl #4
        0xfadaU, 0xf90bU, // ssub16 r9, r10, r11
        0xfa91U, 0xf042U, // uadd16 r0, r1, r2
        0xfa91U, 0xf042U, // uadd16 r0, r1, r2 (carry GE case)
        0xfb74U, 0xf305U, // usad8 r3, r4, r5
        0xfb77U, 0x9608U, // usada8 r6, r7, r8, r9
        0xfa91U, 0xf0a1U, // rbit r0, r1
        0xf363U, 0x220fU, // bfi r2, r3, #8, #8
        0xf345U, 0x140bU, // sbfx r4, r5, #4, #12
        0xfa82U, 0xf081U, // qadd r0, r1, r2
        0xfa85U, 0xf3a4U, // qsub r3, r4, r5
        0xbf00U,
    });
    ASSERT_TRUE(bus.loadBytes(flash_base, code).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    cpu.state().r[1] = 0x7f017f80U;
    cpu.state().r[2] = 0x01010101U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x80028081U) << "SADD8 adds each byte independently";
    // GE[i] is set iff the full-precision signed sum for lane i is >= 0
    // (ARMv7-M A7.7.122/SADD8, as in QEMU's SARITH8): lane sums are
    // -127, +128, +2, +128, so GE = 0b1110.
    EXPECT_EQ(cpu.state().xpsr & fil::cpu::xpsr_ge_mask, 0x000e0000U)
        << "SADD8 sets GE from the full-precision lane sums";

    cpu.state().r[4] = 0x7fff0001U;
    cpu.state().r[5] = 0x00010002U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[3], 0x80000003U) << "SADD16 adds each halfword independently";

    cpu.state().r[7] = 0xaaaaffffU;
    cpu.state().r[8] = 0x12345678U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    // PKHBT Rd,Rn,Rm,LSL #4: low half from Rn (0xffff), high half from
    // (Rm << 4) = 0x23456780 -> 0x2345. ARMv7-M A7.7.93.
    // CONFLICT: old expectation 0xAAAA6780 is not the PKHBT result.
    EXPECT_EQ(cpu.state().r[6], 0x2345ffffU) << "PKHBT shifts Rm and merges low Rn";

    cpu.state().r[10] = 0x00010000U;
    cpu.state().r[11] = 0x00020001U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[9], 0xffffffffU)
        << "SSUB16 subtracts the halfwords with wrap";

    cpu.state().r[1] = 0x00010002U;
    cpu.state().r[2] = 0x00030004U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x00040006U) << "UADD16 adds unsigned halfwords";

    cpu.state().r[1] = 0x80008000U;
    cpu.state().r[2] = 0x80008000U;
    cpu.state().xpsr &= ~fil::cpu::xpsr_ge_mask;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0U) << "UADD16 wraps each halfword";
    EXPECT_EQ(cpu.state().xpsr & fil::cpu::xpsr_ge_mask, 0x000f0000U)
        << "UADD16 sets GE on carry out of each halfword";

    cpu.state().r[4] = 0x01020304U;
    cpu.state().r[5] = 0x00000000U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[3], 10U) << "USAD8 sums byte absolute differences";

    cpu.state().r[7] = 5U;
    cpu.state().r[8] = 0U;
    cpu.state().r[9] = 5U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[6], 10U) << "USADA8 adds the accumulator";

    cpu.state().r[1] = 0x00000001U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x80000000U) << "RBIT reverses the word";

    cpu.state().r[2] = 0xffffffffU;
    cpu.state().r[3] = 0x000000abU;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[2], 0xffffabffU) << "BFI inserts the low source byte";

    cpu.state().r[5] = 0x0000f000U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[4], 0xffffff00U) << "SBFX sign-extends the extracted field";

    cpu.state().r[1] = 0x7fffffffU;
    cpu.state().r[2] = 1U;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x7fffffffU) << "QADD saturates at INT32_MAX";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U) << "QADD sets the Q flag";

    cpu.state().r[4] = 5U;
    cpu.state().r[5] = 3U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[3], 2U) << "QSUB computes Rm - Rn";
}

// Spec: DDI0403 A7.7.179 SEV / A7.7.197 WFE event register (B1.4.3), PLD/PLI
// hints, and A7.7.18 BL (immediate). BLX immediate is an A32-only
// instruction: ARMv7-M Thumb provides only BLX (register), A7.7.19.
TEST(CpuStepTest, ExecutesEventLatchPrefetchHintsAndImmediateBl) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xbf40U,          // sev
        0xbf20U,          // wfe
        0xf890U, 0xf000U, // pld [r0]
        0xf992U, 0xf000U, // pli [r2]
        0xf000U, 0xf824U, // bl +0x48 -> 0x08000058 (BLX immediate is A32-only)
        0xbf00U,
    });
    ASSERT_TRUE(bus.loadBytes(flash_base, code).hasValue());
    ASSERT_TRUE(bus.loadBytes(flash_base + 0x58U, halfwords({0xbf00U})).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[0] = 0x40000000U; // Unmapped: PLD must not read it.
    cpu.state().r[2] = 0x40000100U;

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE(cpu.state().event_register) << "SEV sets the local event register";
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_FALSE(cpu.state().event_register) << "WFE consumes the event register";
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[15], flash_base + 12U)
        << "PLD/PLI prefetch hints do not read memory";

    const auto bl = cpu.step();
    ASSERT_EQ(bl.reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[15], flash_base + 0x58U) << "BL branches to PC+4+offset";
    EXPECT_EQ(cpu.state().r[14], flash_base + 12U + 4U + 1U)
        << "BL links the instruction after itself";

    fil::cpu::CortexM4 event_cpu(bus);
    prepare(event_cpu);
    event_cpu.setEventRegister();
    EXPECT_TRUE(event_cpu.consumeEventRegister());
    EXPECT_FALSE(event_cpu.consumeEventRegister()) << "event consumption is one-shot";
}

// Spec: DDI0403 A7.3.2: an undefined instruction in a condition-failed IT slot
// is a NOP; IT advance must also not occur on a precise fault so the retried
// instruction sees the same slot.
TEST(CpuStepTest, HandlesUndefinedItSlotsAndPreservesItStateOnPreciseFaults) {
    {
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
            0xbf08U,          // it eq
            0xde00U,          // udf #0 (must be a NOP when EQ is false)
            0xbf00U,
        })).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().xpsr &= ~fil::cpu::xpsr_z; // EQ false.
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        const auto skipped = cpu.step();
        EXPECT_EQ(skipped.reason, fil::cpu::StopReason::step_complete)
            << "condition-failed undefined instruction retires as a NOP";
        EXPECT_EQ(cpu.state().r[15], flash_base + 4U);
        EXPECT_EQ(cpu.state().it_state, 0U) << "the false IT slot still advances";
    }
    {
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
            0xbf08U,          // it eq
            0xe851U, 0x0f00U, // ldrex r0, [r1] (unaligned below)
        })).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().xpsr |= fil::cpu::xpsr_z; // EQ true.
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        ASSERT_TRUE(fil::cpu::inItBlock(cpu.state().it_state));
        const std::uint8_t slot = cpu.state().it_state;
        cpu.state().r[1] = ram_base + 2U; // Unaligned LDREX.
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        ASSERT_TRUE(cpu.state().pending_exception.has_value());
        EXPECT_EQ(*cpu.state().pending_exception, 6U);
        EXPECT_EQ(cpu.state().it_state, slot)
            << "precise faults leave ITSTATE at the faulting slot";
        EXPECT_EQ(cpu.state().r[15], flash_base + 2U)
            << "stacked PC points at the faulting instruction";
    }
    {
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({0xbfe8U, 0xbf00U})).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete)
            << "IT AL is a valid one-instruction IT block";
        EXPECT_TRUE(fil::cpu::inItBlock(cpu.state().it_state));
        EXPECT_EQ(fil::cpu::currentItCondition(cpu.state().it_state), fil::cpu::Condition::al);
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().it_state, 0U);
    }
}

// Spec: DDI0403 B1.5.4/B3.2: enabled faults that cannot preempt because of
// PRIMASK/active priority escalate to HardFault with HFSR.FORCED; a fault in
// HardFault/NMI locks up (PC = 0xFFFFFFFE, no further exceptions).
TEST(CpuStepTest, EscalatesMaskedFaultsAndEntersLockup) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({0xde00U})).hasValue())
        << "loads UDF #0";
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    fil::cortexm::SystemControl system;
    ASSERT_TRUE(system.write(0xed24U, fil::mem::AccessSize::word,
        fil::cortexm::SystemControl::shcsr_usgfaultena, {}).hasValue());
    cpu.setSystemControl(&system);

    cpu.state().primask = 1U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    ASSERT_TRUE(cpu.state().pending_exception.has_value());
    EXPECT_EQ(*cpu.state().pending_exception, 3U)
        << "PRIMASK-masked UsageFault escalates to HardFault";
    EXPECT_TRUE((system.hfsr() & fil::cortexm::SystemControl::hfsr_forced) != 0U);
    EXPECT_TRUE((system.cfsr() & fil::cortexm::SystemControl::cfsr_undefinstr) != 0U);

    // Now execute the same fault from an active HardFault handler.
    cpu.state().primask = 0U;
    cpu.state().pending_exception.reset();
    cpu.state().xpsr = (cpu.state().xpsr & ~fil::cpu::xpsr_ipsr_mask) | 3U;
    system.enter(3U);
    cpu.state().r[15] = flash_base;
    cpu.state().instruction_address = flash_base;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE(cpu.state().halted) << "fault in HardFault enters lockup";
    EXPECT_EQ(cpu.state().r[15], 0xfffffffeU);
    EXPECT_FALSE(cpu.state().pending_exception.has_value());
}

// Spec: DDI0403 B3.2.7 CCR: UNALIGN_TRP traps unaligned LDR/STR/LDRH/TBH;
// DIV_0_TRP traps UDIV/SDIV by zero. Mandatory alignment for LDM/STM/PUSH/POP,
// LDRD/STRD and VLDR/VSTR/VLDM/VSTM applies regardless of UNALIGN_TRP.
TEST(CpuStepTest, HonorsCcrTrapsAndMandatoryAlignment) {
    const auto run_fault = [](const std::initializer_list<std::uint16_t>& code,
                              const std::uint32_t ccr,
                              const std::uint32_t base_register,
                              const std::uint32_t address,
                              const bool use_sp,
                              const std::uint32_t expected_cfsr) {
        SCOPED_TRACE(ccr);
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords(code)).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        fil::cortexm::SystemControl system;
        ASSERT_TRUE(system.write(0xed14U, fil::mem::AccessSize::word, ccr, {}).hasValue());
        ASSERT_TRUE(system.write(0xed24U, fil::mem::AccessSize::word,
            fil::cortexm::SystemControl::shcsr_usgfaultena, {}).hasValue());
        cpu.setSystemControl(&system);
        if (use_sp) cpu.state().msp = cpu.state().r[13] = address;
        else cpu.state().r[base_register] = address;
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        ASSERT_TRUE(cpu.state().pending_exception.has_value());
        EXPECT_EQ(*cpu.state().pending_exception, 6U);
        EXPECT_TRUE((system.cfsr() & expected_cfsr) != 0U);
    };

    // CCR.UNALIGN_TRP applies to word and halfword loads.
    run_fault({0x6808U}, 0x208U, 1U, ram_base + 1U, false,
        fil::cortexm::SystemControl::cfsr_unaligned);
    run_fault({0x8808U}, 0x208U, 1U, ram_base + 1U, false,
        fil::cortexm::SystemControl::cfsr_unaligned);

    // Mandatory word alignment with UNALIGN_TRP=0.
    run_fault({0xb401U}, 0x200U, 0U, ram_base + 0x31U, true,
        fil::cortexm::SystemControl::cfsr_unaligned);
    run_fault({0xc802U}, 0x200U, 0U, ram_base + 1U, false,
        fil::cortexm::SystemControl::cfsr_unaligned);
    run_fault({0xe9d0U, 0x2300U}, 0x200U, 0U, ram_base + 2U, false,
        fil::cortexm::SystemControl::cfsr_unaligned);
    run_fault({0xed90U, 0x0a00U}, 0x200U, 0U, ram_base + 2U, false,
        fil::cortexm::SystemControl::cfsr_unaligned);

    // DIV_0_TRP.
    {
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({0xfbb1U, 0xf0f2U})).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        fil::cortexm::SystemControl system;
        ASSERT_TRUE(system.write(0xed14U, fil::mem::AccessSize::word, 0x210U, {}).hasValue());
        ASSERT_TRUE(system.write(0xed24U, fil::mem::AccessSize::word,
            fil::cortexm::SystemControl::shcsr_usgfaultena, {}).hasValue());
        cpu.setSystemControl(&system);
        cpu.state().r[1] = 7U;
        cpu.state().r[2] = 0U;
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        ASSERT_TRUE(cpu.state().pending_exception.has_value());
        EXPECT_EQ(*cpu.state().pending_exception, 6U);
        EXPECT_TRUE((system.cfsr()
            & fil::cortexm::SystemControl::cfsr_divbyzero) != 0U);
    }
}
// Spec: DDI0403 A7.7.53/52/167: LDRD literal loads PC+4+imm (aligned) and
// LDREX/STREX accept a multiple-of-four imm8 byte offset.
TEST(CpuStepTest, ExecutesLdrdLiteralAndExclusiveOffsets) {
    {
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({0xe9dfU, 0x0102U})).hasValue());
        ASSERT_TRUE(bus.loadBytes(flash_base + 0x0cU,
            halfwords({0x3344U, 0x1122U, 0x7788U, 0x5566U})).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().r[0], 0x11223344U) << "LDRD literal loads PC+4+imm";
        EXPECT_EQ(cpu.state().r[1], 0x55667788U) << "LDRD literal loads the second word";
    }
    {
        auto bus = basicBus();
        ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
            0xe851U, 0x0f01U, // ldrex r0, [r1, #4]
            0xe843U, 0x2001U, // strex r0, r2, [r3, #4]
            0xbf00U,
        })).hasValue());
        ASSERT_TRUE(bus.write32(ram_base + 4U, 0xaabbccddU).hasValue());
        fil::cpu::CortexM4 cpu(bus);
        prepare(cpu);
        cpu.state().r[1] = ram_base;
        cpu.state().r[3] = ram_base;
        cpu.state().r[2] = 0x01020304U;
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().r[0], 0xaabbccddU)
            << "LDREX applies its imm8 byte offset";
        ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
        EXPECT_EQ(cpu.state().r[0], 0U) << "STREX with the matching offset succeeds";
        const auto stored = bus.read32(ram_base + 4U);
        ASSERT_TRUE(stored);
        EXPECT_EQ(stored.value(), 0x01020304U);
    }
}

// Spec: DDI0403E.e A7.7.103/107/154/157/166/199/203: exchange add/subtract
// operates on the low halfword with the other operand's high halfword.
// ASX forms subtract low and add high; SAX forms add low and subtract high.
TEST(CpuStepTest, ExecutesExchangeAddSubtractInArmOrder) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
        0xfaa1U, 0xf002U, // sasx r0, r1, r2
        0xfae4U, 0xf305U, // ssax r3, r4, r5
        0xfaa7U, 0xf648U, // uasx r6, r7, r8
        0xfaeaU, 0xf94bU, // usax r9, r10, r11
        0xfaa1U, 0xf012U, // qasx r0, r1, r2
        0xfae1U, 0xf012U, // qsax r0, r1, r2
    })).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    const auto set_operands = [&] {
        cpu.state().r[1] = 0x00010002U;
        cpu.state().r[2] = 0x00030004U;
        cpu.state().r[4] = 0x00010002U;
        cpu.state().r[5] = 0x00030004U;
        cpu.state().r[7] = 0x00010002U;
        cpu.state().r[8] = 0x00030004U;
        cpu.state().r[10] = 0x00010002U;
        cpu.state().r[11] = 0x00030004U;
        cpu.state().xpsr &= ~fil::cpu::xpsr_ge_mask;
    };

    set_operands();
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x0005ffffU)
        << "SASX: low = Rn.low - Rm.high, high = Rn.high + Rm.low";
    EXPECT_EQ(cpu.state().xpsr & fil::cpu::xpsr_ge_mask, 0x000c0000U)
        << "SASX GE: diff negative, sum positive";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[3], 0xfffd0005U)
        << "SSAX: low = Rn.low + Rm.high, high = Rn.high - Rm.low";
    EXPECT_EQ(cpu.state().xpsr & fil::cpu::xpsr_ge_mask, 0x00030000U)
        << "SSAX GE: sum positive, diff negative";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[6], 0x0005ffffU) << "UASX uses the same lane order";
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[9], 0xfffd0005U) << "USAX uses the same lane order";

    set_operands();
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x0005ffffU) << "QASX matches SASX before saturation";
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0xfffd0005U) << "QSAX matches SSAX before saturation";
}

TEST(CpuStepTest, ExecutesVmrsAndVmsrFpscrMoves) {
    auto bus = basicBus();
    const auto code = halfwords({
        0xeee1U, 0x1a10U, // vmsr fpscr, r1
        0xeef1U, 0x0a10U, // vmrs r0, fpscr
        0xbf00U,
    });
    ASSERT_TRUE(bus.loadBytes(flash_base, code).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().r[1] = 0x00c00000U;

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().fpscr, 0x00c00000U) << "VMSR writes the FPSCR";
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x00c00000U) << "VMRS reads the FPSCR into a core register";
}

// Spec: ARMv7E-M DSP families from DDI0403 A7.7.113/117/180/184/196 and the
// SMLAD/SMMUL/SMLALD/SXTAB sections: saturating and halving parallel ops set
// APSR.Q on saturation, dual multiplies accumulate correctly, and TEQ updates
// N/Z/C from EOR.
TEST(CpuStepTest, ExecutesArmv7EmDspMultiplyAndSaturatingFamilies) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
        0xfa81U, 0xf012U, // qadd8  r0, r1, r2
        0xfa81U, 0xf022U, // shadd8 r0, r1, r2
        0xfa81U, 0xf052U, // uqadd8 r0, r1, r2
        0xfa81U, 0xf062U, // uhadd8 r0, r1, r2
        0xfb21U, 0x3002U, // smlad  r0, r1, r2, r3
        0xfb21U, 0x3002U, // smlad  r0, r1, r2, r3 (overflow case)
        0xfb51U, 0xf002U, // smmul  r0, r1, r2
        0xfbc2U, 0x01c3U, // smlald r0, r1, r2, r3
        0xfa41U, 0xf082U, // sxtab  r0, r1, r2
        0xfa2fU, 0xf081U, // sxtb16 r0, r1
        0xea90U, 0x0f01U, // teq    r0, r1
        0xfb31U, 0x3002U, // smlawb r0, r1, r2, r3
        0xfb11U, 0x3002U, // smlabb r0, r1, r2, r3
    })).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    cpu.state().r[1] = 0x7f7f7f7fU;
    cpu.state().r[2] = 0x01010101U;
    cpu.state().xpsr |= fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x7f7f7f7fU) << "QADD8 saturates each signed byte";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U)
        << "parallel saturating forms do not disturb APSR.Q";

    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x40404040U) << "SHADD8 halves each full-precision sum";
    EXPECT_EQ((cpu.state().xpsr & fil::cpu::xpsr_q), 0U) << "halving does not set Q";

    cpu.state().r[1] = 0xff00ff00U;
    cpu.state().r[2] = 0x01020102U;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0xff02ff02U) << "UQADD8 saturates unsigned bytes";
    EXPECT_EQ((cpu.state().xpsr & fil::cpu::xpsr_q), 0U)
        << "UQADD8 does not set Q";

    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x80018001U) << "UHADD8 halves unsigned bytes";

    cpu.state().r[1] = 0x00010002U;
    cpu.state().r[2] = 0x00030004U;
    cpu.state().r[3] = 10U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 21U) << "SMLAD accumulates two 16-bit products";

    cpu.state().r[1] = 0x7fff7fffU;
    cpu.state().r[2] = 0x7fff7fffU;
    cpu.state().r[3] = 0x7fffffffU;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U)
        << "SMLAD sets Q on 32-bit accumulation overflow";

    cpu.state().r[1] = 0x40000000U;
    cpu.state().r[2] = 0x40000000U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x10000000U) << "SMMUL keeps the high product word";

    cpu.state().r[0] = 5U;
    cpu.state().r[1] = 0U;
    cpu.state().r[2] = 0x00010002U;
    cpu.state().r[3] = 0x00030004U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 16U) << "SMLALD accumulates into RdLo";
    EXPECT_EQ(cpu.state().r[1], 0U) << "SMLALD carries the high word";

    cpu.state().r[1] = 0x100U;
    cpu.state().r[2] = 0x00000080U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x80U) << "SXTAB adds a sign-extended byte";

    cpu.state().r[1] = 0x00000080U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x0000ff80U) << "SXTB16 sign-extends two bytes";

    cpu.state().r[0] = 0xf0000000U;
    cpu.state().r[1] = 0x0fffffffU;
    cpu.state().xpsr |= fil::cpu::xpsr_c;
    cpu.state().xpsr &= ~(fil::cpu::xpsr_n | fil::cpu::xpsr_z | fil::cpu::xpsr_v);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_n) != 0U) << "TEQ sets N from EOR";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_z) == 0U);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_c) != 0U)
        << "TEQ with LSL #0 preserves carry";
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_v) == 0U);

    cpu.state().r[1] = 0x7fffffffU;
    cpu.state().r[2] = 1U;
    cpu.state().r[3] = 0x7fffffffU;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U)
        << "SMLAW sets Q when the 48-bit accumulate overflows";

    cpu.state().r[1] = 0x00007fffU;
    cpu.state().r[2] = 0x00007fffU;
    cpu.state().r[3] = 0x7fffffffU;
    cpu.state().xpsr &= ~fil::cpu::xpsr_q;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U)
        << "SMLABB sets Q when the 32-bit accumulate addition overflows";
}

// Spec: DDI0403 A7.7.228: VCVT integer->float always rounds to nearest
// regardless of FPSCR.RMode; float->integer saturates, converts NaN to zero,
// and sets IXC for inexact results. VCMPE raises IOC for a quiet NaN while
// VCMP does not (A7.7.225). VFNMA/VFNMS negate the accumulate operand.
TEST(CpuStepTest, ConvertsVcvtSaturatesAndComparesNanExactly) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
        0xeeb8U, 0x0ae0U, // vcvt.f32.s32 s0, s1
        0xeebdU, 0x0ae0U, // vcvt.s32.f32 s0, s1
        0xeebcU, 0x0ae0U, // vcvt.u32.f32 s0, s1
        0xeeb4U, 0x0ae0U, // vcmpe.f32 s0, s1
        0xeeb4U, 0x0a60U, // vcmp.f32 s0, s1
    })).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    const auto step_at = [&](const std::uint32_t offset) {
        cpu.state().r[15] = flash_base + offset;
        cpu.state().instruction_address = flash_base + offset;
        return cpu.step().reason;
    };

    cpu.state().fpscr = 3U << 22U; // RZ: must be ignored for int->float.
    cpu.state().s[1] = std::bit_cast<float>(0x7fffffffU);
    ASSERT_EQ(step_at(0U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 0x4f000000U)
        << "VCVT.F32.S32 rounds to nearest even under RMODE=RZ";
    EXPECT_TRUE((cpu.state().fpscr & (1U << 4U)) != 0U) << "inexact conversion sets IXC";

    cpu.state().fpscr = 0U;
    cpu.state().s[1] = std::bit_cast<float>(0x7f800000U); // +inf
    ASSERT_EQ(step_at(4U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 0x7fffffffU)
        << "signed overflow saturates to INT32_MAX";
    EXPECT_TRUE((cpu.state().fpscr & 1U) != 0U) << "overflow sets IOC";

    cpu.state().fpscr = 0U;
    cpu.state().s[1] = std::bit_cast<float>(0x7fc00000U); // quiet NaN
    ASSERT_EQ(step_at(4U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 0U)
        << "NaN converts to signed zero";
    EXPECT_TRUE((cpu.state().fpscr & 1U) != 0U);

    cpu.state().fpscr = 0U;
    cpu.state().s[1] = 1.75F;
    ASSERT_EQ(step_at(4U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 1U)
        << "VCVT.S32.F32 truncates toward zero";
    EXPECT_TRUE((cpu.state().fpscr & (1U << 4U)) != 0U) << "inexact float->int sets IXC";

    cpu.state().fpscr = 0U;
    cpu.state().s[1] = -0.5F;
    ASSERT_EQ(step_at(8U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 0U);
    EXPECT_TRUE((cpu.state().fpscr & 1U) == 0U) << "truncation to zero is not an invalid op";
    EXPECT_TRUE((cpu.state().fpscr & (1U << 4U)) != 0U) << "IXC records the inexact result";

    cpu.state().fpscr = 0U;
    cpu.state().s[0] = std::bit_cast<float>(0x7fc00000U);
    cpu.state().s[1] = 1.0F;
    ASSERT_EQ(step_at(12U), fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().fpscr & 1U) != 0U) << "VCMPE raises IOC for a quiet NaN";
    EXPECT_TRUE((cpu.state().fpscr & fil::cpu::xpsr_c) != 0U);
    EXPECT_TRUE((cpu.state().fpscr & fil::cpu::xpsr_v) != 0U);

    cpu.state().fpscr = 0U;
    ASSERT_EQ(step_at(16U), fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().fpscr & 1U) == 0U)
        << "VCMP does not raise IOC for a quiet NaN";
    EXPECT_TRUE((cpu.state().fpscr & fil::cpu::xpsr_c) != 0U);
    EXPECT_TRUE((cpu.state().fpscr & fil::cpu::xpsr_v) != 0U);
}

// Spec: DDI0403 A7.7.225/234/227: VFNMA/VFNMS, VCVTB/VCVTT half conversions,
// and the 64-bit VMOV between two core and two single-precision registers.
TEST(CpuStepTest, ExecutesVfnmaHalfConversionsAndVmovPairs) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
        0xeea0U, 0x0a81U, // vfma.f32 s0, s1, s2
        0xeea0U, 0x0ac1U, // vfms.f32 s0, s1, s2
        0xee90U, 0x0ac1U, // vfnma.f32 s0, s1, s2
        0xee90U, 0x0a81U, // vfnms.f32 s0, s1, s2
        0xeeb2U, 0x0a60U, // vcvtb.f32.f16 s0, s1
        0xeeb3U, 0x0ae0U, // vcvtt.f16.f32 s0, s1
        0xec41U, 0x0a11U, // vmov s2, s3, r0, r1
        0xec51U, 0x0a11U, // vmov r0, r1, s2, s3
    })).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    const auto step_at = [&](const std::uint32_t offset) {
        cpu.state().r[15] = flash_base + offset;
        cpu.state().instruction_address = flash_base + offset;
        return cpu.step().reason;
    };

    cpu.state().s[0] = 10.0F;
    cpu.state().s[1] = 2.0F;
    cpu.state().s[2] = 3.0F;
    ASSERT_EQ(step_at(0U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().s[0], 16.0F) << "VFMA: Rd + Rn*Rm";
    cpu.state().s[0] = 10.0F;
    ASSERT_EQ(step_at(4U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().s[0], 4.0F) << "VFMS: Rd - Rn*Rm";
    cpu.state().s[0] = 10.0F;
    ASSERT_EQ(step_at(8U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().s[0], -4.0F) << "VFNMA: -Rd + Rn*Rm";
    cpu.state().s[0] = 10.0F;
    ASSERT_EQ(step_at(12U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().s[0], -16.0F) << "VFNMS: -Rd - Rn*Rm";

    cpu.state().s[1] = std::bit_cast<float>(0x00003c00U); // low half 0x3c00 = 1.0
    ASSERT_EQ(step_at(16U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 0x3f800000U)
        << "VCVTB.F32.F16 converts the bottom half";
    cpu.state().s[0] = 0.0F;
    cpu.state().s[1] = 2.5F;
    ASSERT_EQ(step_at(20U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[0]), 0x41000000U)
        << "VCVTT.F16.F32 writes the top half and preserves the bottom half";

    cpu.state().r[0] = 0x11223344U;
    cpu.state().r[1] = 0x55667788U;
    ASSERT_EQ(step_at(24U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[2]), 0x11223344U);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[3]), 0x55667788U);
    cpu.state().r[0] = 0U;
    cpu.state().r[1] = 0U;
    ASSERT_EQ(step_at(28U), fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0], 0x11223344U) << "VMOV pair moves Rt from Sm";
    EXPECT_EQ(cpu.state().r[1], 0x55667788U) << "VMOV pair moves Rt2 from Sm+1";
}

// Spec: DDI0403 A7.7.68: MRS APSR/IAPSR/EAPSR/XPSR/EPSR/IEPSR and masked MSR
// APSR. Only the APSR flag bytes selected by the MSR mask are writable.
TEST(CpuStepTest, MovesApsrAndXpsrThroughMrsAndMaskedMsr) {
    auto bus = basicBus();
    ASSERT_TRUE(bus.loadBytes(flash_base, halfwords({
        0xf3efU, 0x8000U, // mrs r0, APSR
        0xf3efU, 0x8103U, // mrs r1, XPSR
        0xf380U, 0x8800U, // msr APSR, r0 (mask=10 -> bits 31:24)
        0xf3efU, 0x8200U, // mrs r2, APSR
    })).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);
    cpu.state().xpsr |= fil::cpu::xpsr_n | fil::cpu::xpsr_z | fil::cpu::xpsr_q
        | (1U << 16U);
    const std::uint32_t original = cpu.state().xpsr;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[0],
        original & (fil::cpu::xpsr_n | fil::cpu::xpsr_z | fil::cpu::xpsr_c
            | fil::cpu::xpsr_v | fil::cpu::xpsr_q | fil::cpu::xpsr_ge_mask));
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[1], original) << "MRS XPSR returns the full xPSR";
    cpu.state().r[0] = 0x88000000U; // N and Q, no Z/V.
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_n) != 0U);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_q) != 0U);
    EXPECT_TRUE((cpu.state().xpsr & fil::cpu::xpsr_z) == 0U)
        << "masked MSR APSR replaces the flag byte";
    EXPECT_EQ(cpu.state().xpsr & fil::cpu::xpsr_ipsr_mask,
        original & fil::cpu::xpsr_ipsr_mask);
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(cpu.state().r[2] & fil::cpu::xpsr_z, 0U);
}

// CFSR.NOCP and escalates to HardFault when UsageFault is disabled (HFSR.FORCED).
// FPSCR: FZ bit24 flushes subnormals and sets UFC bit3; DN bit25 selects the
// default NaN 0x7FC00000 and sets IOC bit0; DZC is bit1; RMode 23:22 selects
// RN/RP/RM/RZ (A2.7.7). UNDEFINSTR is CFSR bit16, UsageFault exception 6.
TEST(CpuStepTest, EnforcesCpacrAndModelsFpscrFlagsRoundingAndNan) {
    auto bus = basicBus();
    // vadd s14, s14, s1 ; vdiv s15, s13, s14 ; vcvtr.s32.f32 s15, s15
    // VCVTR uses FPSCR.RMode; the non-R VCVT is always round-toward-zero
    // (ARMv7-M A7.7.228).
    const auto code = halfwords({
        0xee37U, 0x7a20U,
        0xeec6U, 0x7a87U,
        0xeefdU, 0x7a67U,
        0xbf00U,
        0xde00U, // reserved encoding for fault-escalation coverage (offset 14)
    });
    ASSERT_TRUE(bus.loadBytes(flash_base, code).hasValue());
    fil::cpu::CortexM4 cpu(bus);
    prepare(cpu);

    fil::cortexm::SystemControl system;
    ASSERT_TRUE(system.write(0xed88U, fil::mem::AccessSize::word, 0U, {}).hasValue());
    cpu.setSystemControl(&system);
    EXPECT_FALSE(system.fpuEnabled()) << "explicit CPACR=0 disables CP10/CP11";
    cpu.state().r[0] = 1U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ((system.cfsr() & fil::cortexm::SystemControl::cfsr_nocp) != 0U, true)
        << "FP instruction with CPACR disabled sets CFSR.NOCP";
    ASSERT_TRUE(cpu.state().pending_exception.has_value());
    EXPECT_EQ(*cpu.state().pending_exception, 3U)
        << "NOCP escalates to HardFault when UsageFault is disabled";
    EXPECT_TRUE((system.hfsr() & fil::cortexm::SystemControl::hfsr_forced) != 0U)
        << "escalated fault sets HFSR.FORCED";

    ASSERT_TRUE(system.write(
        0xed88U, fil::mem::AccessSize::word, 0x00f00000U, {}).hasValue());
    EXPECT_TRUE(system.fpuEnabled()) << "full CP10/CP11 access re-enables the FPU";
    cpu.state().pending_exception.reset();
    cpu.state().r[15] = flash_base;
    cpu.state().instruction_address = flash_base;
    // Existing FP context (FPCA=1) so ExecuteFPCheck preserves FPSCR instead
    // of creating a new context from FPDSCR.
    cpu.state().control |= 4U;

    cpu.state().s[14] = std::bit_cast<float>(0x00000001U);
    cpu.state().s[1] = std::bit_cast<float>(0x00000001U);
    cpu.state().fpscr = 1U << 24U; // FZ
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[14]), 0U)
        << "FZ flushes a subnormal arithmetic result to signed zero";
    EXPECT_TRUE((cpu.state().fpscr & (1U << 3U)) != 0U) << "FZ sets UFC";

    cpu.state().s[13] = 0.0F;
    cpu.state().s[14] = 0.0F;
    cpu.state().fpscr = 1U << 25U; // DN
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[15]), 0x7fc00000U)
        << "DN produces the canonical default NaN for 0/0";
    EXPECT_TRUE((cpu.state().fpscr & 1U) != 0U) << "invalid operation sets IOC";

    cpu.state().s[15] = 1.75F;
    cpu.state().fpscr = 0U; // RN
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[15]), 2U)
        << "RMODE=RN rounds 1.75 to 2";

    cpu.state().r[15] = flash_base + 8U;
    cpu.state().instruction_address = flash_base + 8U;
    cpu.state().s[15] = 1.75F;
    cpu.state().fpscr = 3U << 22U; // RZ
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_EQ(std::bit_cast<std::uint32_t>(cpu.state().s[15]), 1U)
        << "RMODE=RZ truncates 1.75 to 1";

    cpu.state().r[15] = flash_base + 4U;
    cpu.state().instruction_address = flash_base + 4U;
    cpu.state().s[13] = 1.0F;
    cpu.state().s[14] = 0.0F;
    cpu.state().fpscr = 0U;
    ASSERT_EQ(cpu.step().reason, fil::cpu::StopReason::step_complete);
    EXPECT_TRUE((cpu.state().fpscr & 2U) != 0U) << "division by zero sets DZC";

    ASSERT_TRUE(system.write(0xed24U, fil::mem::AccessSize::word,
        fil::cortexm::SystemControl::shcsr_usgfaultena, {}).hasValue());
    cpu.state().pending_exception.reset();
    cpu.state().r[15] = flash_base + 14U;
    cpu.state().instruction_address = flash_base + 14U;
    const auto fault = cpu.step();
    EXPECT_EQ(fault.reason, fil::cpu::StopReason::step_complete)
        << "with an SCB attached, UNDEFINSTR is converted to an architectural exception";
    ASSERT_TRUE(cpu.state().pending_exception.has_value());
    EXPECT_EQ(*cpu.state().pending_exception, 6U)
        << "enabled UsageFault handles undefined instructions";
    EXPECT_TRUE((system.cfsr() & fil::cortexm::SystemControl::cfsr_undefinstr) != 0U)
        << "UNDEFINSTR is recorded in CFSR";
    EXPECT_EQ(cpu.state().r[15], flash_base + 14U)
        << "the stacked PC is the faulting instruction";
}

} // namespace
