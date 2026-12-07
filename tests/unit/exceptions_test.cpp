#include "fil/cortexm/exceptions.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/mem/memory_bus.hpp"

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstdint>
#include <span>

namespace {

bool setupExceptionTest(
    fil::mem::MemoryBus& memory,
    fil::cpu::CpuState& state,
    const std::uint32_t vector_address,
    const std::span<const std::uint8_t> handlers
) {
    if (!memory.mapRom(0x08000000U, 0x200U, "flash") ||
        !memory.mapRam(0x20000000U, 0x1000U, "ram") ||
        !memory.loadBytes(vector_address, handlers)) {
        return false;
    }
    state.msp = state.r[13] = 0x20001000U;
    state.r[15] = 0x08000080U;
    state.xpsr = fil::cpu::xpsr_t;
    return true;
}

TEST(ExceptionTest, StacksAndReturnsBasicFrame) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x01U, 0x01U, 0x00U, 0x08U};
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x0800002cU, handler));
    fil::cortexm::ExceptionController exceptions(memory, system);
    state.r[0] = 0x12345678U;
    state.r[14] = 0x08000041U;
    state.xpsr |= fil::cpu::xpsr_z;
    state.exclusive_valid = true;
    state.exclusive_address = 0x20000020U;
    state.exclusive_size = 4U;

    auto entered = exceptions.enter(state, 11U);
    EXPECT_TRUE(entered.hasValue()) << "enters SVC exception";
    EXPECT_FALSE(state.exclusive_valid) << "exception entry clears the local monitor";
    EXPECT_TRUE(state.r[15] == 0x08000100U && state.ipsr() == 11U)
        << "vectors to SVC handler in handler mode";
    EXPECT_TRUE(state.r[14] == 0xfffffff9U && state.msp == 0x20000fe0U)
        << "installs EXC_RETURN and basic frame";
    const auto stacked_r0 = memory.read32(state.msp);
    EXPECT_TRUE(stacked_r0 && stacked_r0.value() == 0x12345678U)
        << "stacks core registers at fixed offsets";

    auto returned = exceptions.exceptionReturn(state, 0xfffffff9U);
    EXPECT_TRUE(returned.hasValue()) << "returns from SVC exception";
    EXPECT_TRUE(state.r[15] == 0x08000080U && state.ipsr() == 0U) << "restores thread PC and mode";
    EXPECT_TRUE(state.msp == 0x20001000U && state.r[0] == 0x12345678U)
        << "restores stack pointer and registers";
}

TEST(ExceptionTest, NestedReturnPreservesRependedOuterInterrupt) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 8> handlers{
        0x01U, 0x01U, 0x00U, 0x08U, 0x21U, 0x01U, 0x00U, 0x08U,
    };
    fil::cortexm::SystemControl system;
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x08000040U, handlers));
    fil::cortexm::ExceptionController exceptions(memory, system);
    ASSERT_TRUE(system.write(0xe100U, fil::mem::AccessSize::word, 3U, {}));
    ASSERT_TRUE(system.write(0xe400U, fil::mem::AccessSize::word, 0x4080U, {}));

    system.pend(16U);
    auto entered = exceptions.enterPending(state);
    ASSERT_TRUE(entered && entered.value());
    EXPECT_EQ(state.ipsr(), 16U);
    system.pend(17U);
    entered = exceptions.enterPending(state);
    ASSERT_TRUE(entered && entered.value());
    EXPECT_EQ(state.ipsr(), 17U);
    system.pend(16U); // A second occurrence while the outer handler is preempted.

    ASSERT_TRUE(exceptions.exceptionReturn(state, 0xfffffff1U));
    EXPECT_EQ(state.ipsr(), 16U);
    EXPECT_EQ(system.activeException(), 16U);
    const auto pending = system.read(0xe200U, fil::mem::AccessSize::word, {});
    ASSERT_TRUE(pending);
    EXPECT_EQ(pending.value() & 1U, 1U);
    const auto active = system.read(0xe300U, fil::mem::AccessSize::word, {});
    ASSERT_TRUE(active);
    EXPECT_EQ(active.value() & 3U, 1U);
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U)); // Cannot preempt itself.

    ASSERT_TRUE(exceptions.exceptionReturn(state, 0xfffffff9U));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 16U);
    entered = exceptions.enterPending(state);
    ASSERT_TRUE(entered && entered.value());
    EXPECT_EQ(state.ipsr(), 16U);
    ASSERT_TRUE(exceptions.exceptionReturn(state, 0xfffffff9U));
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
}

TEST(ExceptionTest, StacksAndReturnsExtendedFloatingPointFrame) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x01U, 0x01U, 0x00U, 0x08U};
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x0800003cU, handler));
    fil::cortexm::ExceptionController exceptions(memory, system);
    // Eager extended-frame layout: keep ASPEN, disable lazy stacking.
    system.setFpccr(fil::cortexm::SystemControl::fpccr_aspen);
    state.control = 4U;
    state.s[0] = 1.5F;
    state.s[15] = -2.25F;
    state.fpscr = 0x01000000U;

    auto entered = exceptions.enter(state, 15U);
    EXPECT_TRUE(entered.hasValue()) << "enters an exception with active FP context";
    EXPECT_TRUE(state.r[14] == 0xffffffe9U && state.msp == 0x20000f98U)
        << "uses extended-frame EXC_RETURN and reserves 104 bytes";
    const auto stacked_s0 = memory.read32(state.msp + 0x20U);
    const auto stacked_s15 = memory.read32(state.msp + 0x5cU);
    const auto stacked_fpscr = memory.read32(state.msp + 0x60U);
    const auto stacked_xpsr = memory.read32(state.msp + 0x1cU);
    EXPECT_TRUE(stacked_s0 && stacked_s0.value() == std::bit_cast<std::uint32_t>(1.5F))
        << "stacks S0 in the FP area at SP+0x20";
    EXPECT_TRUE(stacked_s15 && stacked_s15.value() == std::bit_cast<std::uint32_t>(-2.25F))
        << "stacks S15 at SP+0x5C";
    EXPECT_TRUE(stacked_fpscr && stacked_fpscr.value() == 0x01000000U)
        << "stacks FPSCR at SP+0x60";
    EXPECT_TRUE(stacked_xpsr && (stacked_xpsr.value() & fil::cpu::xpsr_t) != 0U)
        << "places the basic frame first, with xPSR at SP+0x1C";
    EXPECT_EQ((state.control & 4U), 0U) << "exception entry clears CONTROL.FPCA";

    state.s[0] = 0.0F;
    state.s[15] = 0.0F;
    state.fpscr = 0U;
    auto returned = exceptions.exceptionReturn(state, 0xffffffe9U);
    EXPECT_TRUE(returned.hasValue()) << "returns from an extended floating-point frame";
    EXPECT_TRUE(state.s[0] == 1.5F && state.s[15] == -2.25F && state.fpscr == 0x01000000U)
        << "restores S0-S15 and FPSCR";
    EXPECT_TRUE((state.control & 4U) != 0U)
        << "FPCA is restored from EXC_RETURN[4] on return";
    EXPECT_TRUE(state.msp == 0x20001000U && state.r[15] == 0x08000080U)
        << "restores the pre-exception stack and PC after an extended frame";
}

TEST(ExceptionTest, RestoresThreadStackSelectionFromExcReturn) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x01U, 0x01U, 0x00U, 0x08U};
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x0800002cU, handler));
    fil::cortexm::ExceptionController exceptions(memory, system);
    state.psp = 0x20000f00U;
    state.r[13] = state.psp;
    state.control = 2U;

    EXPECT_TRUE(exceptions.enter(state, 11U).hasValue()) << "enters SVC from PSP thread mode";
    state.control = 0U;
    EXPECT_TRUE(exceptions.exceptionReturn(state, 0xfffffffdU).hasValue())
        << "returns to PSP thread mode";
    EXPECT_TRUE((state.control & 2U) != 0U && state.r[13] == state.psp)
        << "EXC_RETURN bit 2 restores CONTROL.SPSEL and visible SP";
}

TEST(ExceptionTest, DefersFloatingPointStackingUntilHandlerTouch) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x01U, 0x01U, 0x00U, 0x08U};
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x0800003cU, handler));
    fil::cortexm::ExceptionController exceptions(memory, system);
    state.control = 4U;
    state.s[0] = 1.5F;
    state.s[15] = -2.25F;
    state.fpscr = 0x01000000U;

    EXPECT_TRUE(system.fpccr() == 0xc0000000U)
        << "Cortex-M4F FPCCR resets with ASPEN and LSPEN set";
    system.setFpccr(0xc0000000U);
    EXPECT_TRUE((system.fpccr() & 0x40000000U) != 0U) << "firmware-style FPCCR write enables LSPEN";
    EXPECT_TRUE(exceptions.enter(state, 15U).hasValue())
        << "enters an exception with active FP context";
    EXPECT_TRUE(state.r[14] == 0xffffffe9U && state.msp == 0x20000f98U)
        << "reserves the full extended frame including the FP area";
    EXPECT_TRUE(state.fp_lazy_active && state.fp_lazy_base == 0x20000fb8U)
        << "records a pending lazy FP reservation at the S0 slot (SP+0x20)";
    EXPECT_TRUE(system.fpccr() & fil::cortexm::SystemControl::fpccr_lspact)
        << "lazy entry sets FPCCR.LSPACT";
    EXPECT_EQ(system.fpcar(), 0x20000fb8U) << "FPCAR points at the S0 slot";
    const auto reserved_s0 = memory.read32(state.msp + 0x20U);
    EXPECT_TRUE(reserved_s0 && reserved_s0.value() == 0U)
        << "leaves the reserved FP area unwritten";
    const auto stacked_xpsr = memory.read32(state.msp + 0x1cU);
    EXPECT_TRUE(stacked_xpsr && (stacked_xpsr.value() & fil::cpu::xpsr_t) != 0U)
        << "stacks the basic frame before the reserved FP area";

    state.s[0] = 0.0F;
    state.s[15] = 0.0F;
    state.fpscr = 0U;
    EXPECT_TRUE(exceptions.exceptionReturn(state, 0xffffffe9U).hasValue())
        << "returns from an untouched lazy frame";
    EXPECT_TRUE(!state.fp_lazy_active)
        << "clears the pending lazy reservation on return";
    EXPECT_TRUE(state.msp == 0x20001000U && state.r[15] == 0x08000080U)
        << "restores stack and PC without reading the reserved area";
    EXPECT_TRUE(state.s[0] == 0.0F && state.s[15] == 0.0F && state.fpscr == 0U)
        << "leaves FP state untouched when nothing was stacked";
}

TEST(ExceptionTest, NestedEntryPreservesOuterLazyReservation) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 8> handlers{
        0x01U, 0x01U, 0x00U, 0x08U, 0x01U, 0x01U, 0x00U, 0x08U,
    };
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x08000038U, handlers));
    system.setFpccr(0xc0000000U);
    fil::cortexm::ExceptionController exceptions(memory, system);
    state.control = 4U;
    state.s[0] = 1.5F;
    state.fpscr = 0x01000000U;

    EXPECT_TRUE(exceptions.enter(state, 15U).hasValue()) << "enters outer exception lazily";
    EXPECT_TRUE(state.fp_lazy_active) << "outer reservation is pending";
    const std::uint32_t outer_sp = state.msp;
    const std::uint32_t outer_lazy_base = state.fp_lazy_base;
    EXPECT_TRUE(exceptions.enter(state, 14U).hasValue()) << "enters nested exception";
    // Exception entry cleared CONTROL.FPCA, so the nested exception uses a
    // basic frame; the outer lazy reservation stays pending (B1.5.7).
    EXPECT_TRUE(state.fp_lazy_active) << "nested entry preserves the outer lazy reservation";
    EXPECT_EQ(state.fp_lazy_base, outer_lazy_base);
    EXPECT_TRUE((state.r[14] & 0x10U) != 0U)
        << "nested entry uses a basic (non-extended) EXC_RETURN";
    EXPECT_TRUE(state.msp < outer_sp) << "nested basic frame is below the outer frame";
    EXPECT_TRUE(exceptions.exceptionReturn(state, 0xfffffff1U).hasValue())
        << "returns from the nested basic frame";
    EXPECT_TRUE(state.fp_lazy_active) << "outer lazy reservation survives the nested return";
    EXPECT_EQ(state.fp_lazy_base, outer_lazy_base);
    EXPECT_TRUE(exceptions.exceptionReturn(state, 0xffffffe9U).hasValue())
        << "returns from the outer lazy frame";
    EXPECT_FALSE(state.fp_lazy_active) << "outer return clears the lazy reservation";
    EXPECT_FALSE(system.fpccr() & fil::cortexm::SystemControl::fpccr_lspact);
}

TEST(ExceptionTest, ForcesEightByteAlignmentForExtendedFrame) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x01U, 0x01U, 0x00U, 0x08U};
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x0800003cU, handler));
    system.setFpccr(fil::cortexm::SystemControl::fpccr_aspen); // Eager FP frame.
    fil::cortexm::ExceptionController exceptions(memory, system);
    state.control = 4U;
    state.msp = state.r[13] = 0x20000ffcU;

    ASSERT_TRUE(exceptions.enter(state, 15U).hasValue());
    EXPECT_EQ(state.msp, 0x20000f90U)
        << "extended frame adds 104 bytes plus 4 bytes of padding";
    EXPECT_EQ(state.msp & 7U, 0U)
        << "the FP frame is 8-byte aligned regardless of CCR.STKALIGN";
    const auto xpsr = memory.read32(state.msp + 0x1cU);
    ASSERT_TRUE(xpsr);
    EXPECT_TRUE((xpsr.value() & (1U << 9U)) != 0U)
        << "stack alignment padding is recorded in xPSR bit 9";
    ASSERT_TRUE(exceptions.exceptionReturn(state, 0xffffffe9U).hasValue());
    EXPECT_EQ(state.msp, 0x20000ffcU) << "unstacking removes the padding";
}

TEST(ExceptionTest, VectorFetchFaultRaisesVecttblHardFault) {
    fil::mem::MemoryBus memory;
    // Only vectors 0-3 are mapped; exception 11's vector address is outside.
    ASSERT_TRUE(memory.mapRom(0x08000000U, 16U, "vectors"));
    ASSERT_TRUE(memory.mapRam(0x20000000U, 0x400U, "ram"));
    const std::array<std::uint8_t, 4> hard_fault_handler{0x41U, 0x00U, 0x00U, 0x08U};
    ASSERT_TRUE(memory.loadBytes(0x0800000cU, hard_fault_handler));
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    state.msp = state.r[13] = 0x20000400U;
    state.r[15] = 0x08000080U;
    state.instruction_address = state.r[15];
    state.xpsr = fil::cpu::xpsr_t;
    fil::cortexm::ExceptionController exceptions(memory, system);

    const auto entered = exceptions.enter(state, 11U);
    EXPECT_TRUE(entered.hasValue()) << "vector-fetch fault does not stop the host";
    EXPECT_TRUE((system.hfsr() & fil::cortexm::SystemControl::hfsr_vecttbl) != 0U)
        << "HFSR.VECTTBL records the failed vector fetch";
    EXPECT_EQ(state.ipsr(), 3U) << "HardFault services the vector-table fault";
    EXPECT_EQ(state.r[15], 0x08000040U);
}

TEST(ExceptionTest, StackingFaultSetsStkerrAndEscalates) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x41U, 0x00U, 0x00U, 0x08U};
    ASSERT_TRUE(memory.mapRom(0x08000000U, 0x200U, "flash"));
    ASSERT_TRUE(memory.loadBytes(0x0800002cU, handler));
    // No writable RAM is mapped: stacking must fail.
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    state.msp = state.r[13] = 0x20001000U;
    state.r[15] = 0x08000080U;
    state.instruction_address = state.r[15];
    state.xpsr = fil::cpu::xpsr_t;
    fil::cortexm::ExceptionController exceptions(memory, system);

    const auto entered = exceptions.enter(state, 11U);
    EXPECT_TRUE(entered.hasValue()) << "stacking fault is converted to an exception";
    EXPECT_TRUE((system.cfsr() & fil::cortexm::SystemControl::cfsr_stkerr) != 0U)
        << "CFSR.STKERR records the failed stack write";
    ASSERT_TRUE(state.pending_exception.has_value());
    EXPECT_EQ(*state.pending_exception, 3U)
        << "disabled BusFault escalates to HardFault";
    EXPECT_TRUE((system.hfsr() & fil::cortexm::SystemControl::hfsr_forced) != 0U);
}

TEST(ExceptionTest, ReservedExceptionReturnSetsInvpc) {
    fil::mem::MemoryBus memory;
    const std::array<std::uint8_t, 4> handler{0x41U, 0x00U, 0x00U, 0x08U};
    fil::cortexm::SystemControl system(0x08000000U);
    fil::cpu::CpuState state;
    ASSERT_TRUE(setupExceptionTest(memory, state, 0x0800002cU, handler));
    fil::cortexm::ExceptionController exceptions(memory, system);
    ASSERT_TRUE(exceptions.enter(state, 11U).hasValue());

    const auto returned = exceptions.exceptionReturn(state, 0xffffffe2U);
    EXPECT_TRUE(returned.hasValue()) << "reserved EXC_RETURN raises a UsageFault";
    EXPECT_TRUE((system.cfsr() & fil::cortexm::SystemControl::cfsr_invpc) != 0U)
        << "CFSR.INVPC records the reserved EXC_RETURN";
    EXPECT_EQ(exceptions.activeStack().size(), 1U)
        << "the faulting return does not pop the active exception";
}

} // namespace
