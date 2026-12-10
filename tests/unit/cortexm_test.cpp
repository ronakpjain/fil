#include "fil/cortexm/system_control.hpp"

#include <gtest/gtest.h>

#include <cstdint>

// Spec-backed checks for NVIC/SCB/SysTick/DWT programmer's-view registers.
// Sources: ARM DUI 0553B (Cortex-M4 Devices Generic User Guide) and ARM DDI
// 0403E.e B3 (SCS/SCB/NVIC) and B1.5.4 (priority/preemption); RM0440 §14.2
// fixes the SysTick calibration value (0x3E8) and §14.1 the 4 priority bits.
// Register offsets below are from the PPB base 0xE0000000.
// Conflicts are recorded in CONFLICTS.md.

namespace {
// RM0440 section 14.2 specifies the STM32G4 read-only calibration literal.
// Spec: RM0440 §14.2: SysTick calibration value is 0x3E8 (1 ms reference).
// DUI0553B SysTick CALIB is read-only; writes are ignored.
TEST(CortexMTest, ReportsReadOnlySysTickCalibrationValue) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    auto calibration = system.read(0xe01cU, word, {});
    ASSERT_TRUE(calibration);
    EXPECT_EQ(calibration.value(), 0x3e8U);
    ASSERT_TRUE(system.write(0xe01cU, word, 0xffffffffU, {}));
    calibration = system.read(0xe01cU, word, {});
    ASSERT_TRUE(calibration);
    EXPECT_EQ(calibration.value(), 0x3e8U);
}

// RM0440 section 14.1 specifies four implemented priority bits (16 levels).
// Spec: ARMv7-M B1.5.4/B3.4/STM32G4 __NVIC_PRIO_BITS=4: only bits 7:4 of each
// NVIC IPR byte are implemented; bits 3:0 are RAZ/WI. G474 implements 102
// external IRQs.
TEST(CortexMTest, AllDeviceInterruptPrioritiesImplementExactlyFourBits) {
    fil::cortexm::SystemControl system;
    for (std::uint32_t irq = 0U; irq < 102U; ++irq) {
        for (const std::uint32_t value : {0U, 0x0fU, 0x10U, 0x7fU, 0xa5U, 0xffU}) {
            SCOPED_TRACE(irq);
            SCOPED_TRACE(value);
            ASSERT_TRUE(system.write(0xe400U + irq, fil::mem::AccessSize::byte, value, {}));
            const auto priority = system.read(0xe400U + irq, fil::mem::AccessSize::byte, {});
            ASSERT_TRUE(priority);
            EXPECT_EQ(priority.value(), value & 0xf0U);
        }
    }
}

// Spec: DUI0553B SysTick: LOAD is 24 bits; the counter decrements every
// processor clock, reloads from LOAD on wrap; COUNTFLAG (CTRL bit16) is set
// on wrap and cleared by reading CTRL. TICKINT controls pending generation.
// MODEL CONTRACT: exact cycle accounting.
TEST(CortexMTest, ModelsSysTick) {
    fil::cortexm::SystemControl system;
    EXPECT_TRUE(system.write(0xe014U, fil::mem::AccessSize::word, 3U, {}).hasValue()) << "writes SysTick LOAD";
    EXPECT_TRUE(system.write(0xe010U, fil::mem::AccessSize::word, 7U, {}).hasValue()) << "enables SysTick interrupt with CLKSOURCE=1 (processor clock)";
    system.advanceCycles(3);
    EXPECT_TRUE(!system.nextPending(0, 0, 0).has_value()) << "SysTick does not pend before LOAD+1 cycles";
    system.advanceCycles(1);
    const auto next = system.nextPending(0, 0, 0);
    EXPECT_TRUE(next == static_cast<std::uint16_t>(fil::cortexm::ExceptionNumber::sys_tick)) << "pends SysTick deterministically on wrap";
    const auto ctrl = system.read(0xe010U, fil::mem::AccessSize::word, {});
    const auto ctrl_again = system.read(0xe010U, fil::mem::AccessSize::word, {});
    EXPECT_TRUE(ctrl && (ctrl.value() & (1U << 16U)) != 0) << "reports SysTick COUNTFLAG";
    EXPECT_TRUE(ctrl_again && (ctrl_again.value() & (1U << 16U)) == 0) << "clears COUNTFLAG on read";
}

// Spec: ARMv7-M B3.4.1: an external interrupt line is level-sensitive
// but the NVIC pending bit latches on assertion even while disabled; writing
// ICPR clears pending but a still-high level re-pends. A new pulse during the
// active handler sets pending again for the next activation.
TEST(CortexMTest, SamplesInterruptLevelsWithoutInventingPendingEdges) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    system.setInterruptLine(5U, true);
    EXPECT_FALSE(system.hasEnabledPending()); // Latched even while disabled.
    ASSERT_TRUE(system.write(0xe100U, word, 1U << 5U, {}));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 21U);
    system.clearPending(21U);
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 21U);
    ASSERT_TRUE(system.write(0xe280U, word, 1U << 5U, {}));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 21U);

    system.enter(21U);
    system.setInterruptLine(5U, true); // Same level, not a new edge.
    const auto pending = system.read(0xe200U, word, {});
    ASSERT_TRUE(pending);
    EXPECT_EQ(pending.value() & (1U << 5U), 0U);
    system.setInterruptLine(5U, false); // Handler acknowledges source.
    system.leave(21U);
    EXPECT_FALSE(system.hasEnabledPending());

    system.setInterruptLine(5U, true);
    system.setInterruptLine(5U, false); // A pulse still latches pending.
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 21U);
    system.enter(21U);
    system.setInterruptLine(5U, true); // New edge during active handler.
    system.setInterruptLine(5U, false);
    system.leave(21U);
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 21U);
    system.enter(21U);
    system.leave(21U);
    EXPECT_FALSE(system.hasEnabledPending());
}

// Spec: ARMv7-M B3.4: a system reset clears NVIC enables/pending/active
// state; IRQ numbers outside the implemented range have no effect.
TEST(CortexMTest, ResetClearsInterruptLevelsAndPendingSummary) {
    fil::cortexm::SystemControl system;
    ASSERT_TRUE(system.write(0xe100U, fil::mem::AccessSize::word, 1U, {}));
    system.setInterruptLine(0U, true);
    system.reset(0x08000000U);
    ASSERT_TRUE(system.write(0xe100U, fil::mem::AccessSize::word, 1U, {}));
    EXPECT_FALSE(system.hasEnabledPending());
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
    system.setInterruptLine(240U, true); // Outside implemented IRQ range.
    EXPECT_FALSE(system.hasEnabledPending());
}

// Spec: ARMv7-M B1.5.4: an exception is takable if enabled, pending, and its
// priority is higher than the current execution priority (PRIMASK/BASEPRI/
// active exception). Equal priority cannot preempt. MODEL CONTRACT: the
// takable-pending cache and generation bookkeeping.
TEST(CortexMTest, TakablePendingCacheTracksMasksPrioritiesAndLifecycle) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;

    ASSERT_TRUE(system.write(0xe100U, word, 0x3U, {})); // IRQ0 and IRQ1 enabled.
    ASSERT_TRUE(system.write(0xe400U, word, 0x4020U, {})); // IRQ0=0x20, IRQ1=0x40.
    system.pend(16U);
    system.pend(17U);
    EXPECT_TRUE(system.hasTakablePending(0U, 0U, 0U));
    EXPECT_FALSE(system.hasTakablePending(1U, 0U, 0U));
    EXPECT_FALSE(system.hasTakablePending(0U, 0x20U, 0U));
    EXPECT_FALSE(system.hasTakablePending(0U, 0U, 1U));
    EXPECT_FALSE(system.hasTakablePending(0U, 0U, 1U)); // Cache the masked null result.
    EXPECT_TRUE(system.hasTakablePending(0U, 0U, 0U)); // Unmask without a generation change.

    ASSERT_TRUE(system.write(0xe401U, fil::mem::AccessSize::byte, 0x10U, {}));
    system.clearPending(16U);
    EXPECT_TRUE(system.hasTakablePending(0U, 0U, 0U)); // IRQ1 now outranks IRQ0.

    // A pending peripheral line is visible after its NVIC enable is written.
    system.reset(0x08000000U);
    system.setInterruptLine(5U, true);
    EXPECT_FALSE(system.hasTakablePending(0U, 0U, 0U));
    ASSERT_TRUE(system.write(0xe100U, word, 1U << 5U, {}));
    EXPECT_TRUE(system.hasTakablePending(0U, 0U, 0U));

    // Active exception changes affect nesting; a lower-urgency pending IRQ
    // cannot preempt until the current exception returns.
    ASSERT_TRUE(system.write(0xe405U, fil::mem::AccessSize::byte, 0x40U, {}));
    ASSERT_TRUE(system.write(0xe406U, fil::mem::AccessSize::byte, 0x60U, {}));
    system.enter(21U);
    ASSERT_TRUE(system.write(0xe100U, word, 1U << 6U, {})); // Enable the nested IRQ too.
    system.pend(22U);
    EXPECT_FALSE(system.hasTakablePending(0U, 0U, 0U));
    ASSERT_TRUE(system.write(0xe406U, fil::mem::AccessSize::byte, 0x10U, {}));
    EXPECT_TRUE(system.hasTakablePending(0U, 0U, 0U));
    system.leave(21U);
    EXPECT_TRUE(system.hasTakablePending(0U, 0U, 0U));

    system.reset(0x08000000U);
    EXPECT_FALSE(system.hasTakablePending(0U, 0U, 0U));
}

// Spec: ARMv7-M B1.5.4/B5.2.3: BASEPRI masks exceptions whose implemented
// priority value is >= BASEPRI; unimplemented low bits are ignored, so 0x1F
// behaves as 0x10.
TEST(CortexMTest, BasepriArbitrationUsesOnlyImplementedPriorityBits) {
    fil::cortexm::SystemControl system;
    ASSERT_TRUE(system.write(0xe100U, fil::mem::AccessSize::word, 1U, {}));
    ASSERT_TRUE(system.write(0xe400U, fil::mem::AccessSize::byte, 0x10U, {}));
    system.pend(16U);
    EXPECT_EQ(system.nextPending(0U, 0x0fU, 0U), 16U);
    EXPECT_EQ(system.nextPending(0U, 0x20U, 0U), 16U);
    EXPECT_FALSE(system.nextPending(0U, 0x10U, 0U));
    EXPECT_FALSE(system.nextPending(0U, 0x1fU, 0U));
}

// Spec: ARMv7-M B3.4/B3.2.4: ISER/IPR enable and prioritize IRQs; PRIMASK masks
// configurable priorities; BASEPRI masks equal/lower priority; ICSR
// PENDSVSET/PENDSVCLR and PENDSTSET/PENDSTCLR; AIRCR requires VECTKEY
// 0x05FA and SYSRESETREQ is bit2; CPACR CP10/CP11 bits 23:20.
TEST(CortexMTest, ModelsNvicAndScb) {
    fil::cortexm::SystemControl system(0x08000000U);
    EXPECT_TRUE(system.write(0xe100U, fil::mem::AccessSize::word, 1U << 5U, {}).hasValue()) << "enables external IRQ";
    EXPECT_TRUE(system.write(0xe405U, fil::mem::AccessSize::byte, 0x80U, {}).hasValue()) << "programs IRQ priority byte";
    system.pend(21U);
    EXPECT_TRUE(system.nextPending(0, 0, 0) == 21U) << "selects enabled external IRQ";
    EXPECT_TRUE(!system.nextPending(1, 0, 0)) << "PRIMASK masks external IRQ";
    EXPECT_TRUE(!system.nextPending(0, 0x80U, 0)) << "BASEPRI masks equal-priority IRQ";
    system.clearPending(21U);
    system.pend(22U);
    EXPECT_TRUE(!system.nextPending(0, 0, 0)) << "ignores a pending but disabled external IRQ";
    system.pend(21U);
    EXPECT_TRUE(system.write(0xe406U, fil::mem::AccessSize::byte, 0xffU, {}).hasValue()) << "writes all priority bits";
    const auto priority_word = system.read(0xe404U, fil::mem::AccessSize::word, {});
    EXPECT_TRUE(priority_word && ((priority_word.value() >> 16U) & 0xffU) == 0xf0U) << "implements four NVIC priority bits";

    EXPECT_TRUE(system.write(0xed04U, fil::mem::AccessSize::word, 1U << 28U, {}).hasValue()) << "pends PendSV through ICSR";
    EXPECT_TRUE(system.nextPending(0, 0, 0) == 14U) << "lower exception number wins equal-priority tie";
    system.enter(11U);
    EXPECT_TRUE(!system.nextPending(0, 0, 0)) << "equal-priority PendSV cannot preempt an active SVC";
    system.leave(11U);
    EXPECT_TRUE(system.write(0xed88U, fil::mem::AccessSize::word, 0x00f00000U, {}).hasValue()) << "writes CPACR";
    EXPECT_TRUE(system.fpuEnabled()) << "recognizes full CP10/CP11 access";
    EXPECT_TRUE(system.write(0xed0cU, fil::mem::AccessSize::word, 0x05fa0004U, {}).hasValue()) << "writes keyed AIRCR reset request";
    EXPECT_TRUE(system.consumeResetRequest() && !system.consumeResetRequest()) << "consumes reset request once";
}

// RM0440 14.1 delegates these architectural registers to PM0214. These
// tests pin the modeled contract; they are not a substitute for that audit.
// Spec: ARMv7-M B3.4.2/B3.4.3: ISER/ICER (0xE100/0xE180), ISPR/ICPR (0xE200/
// 0xE280), IABR (0xE300), STIR (0xEF00). STIR value n pends exception 16+n;
// entering moves pending to active and leaving clears active.
TEST(CortexMTest, SetsAndClearsInterruptEnablePendingAndActiveBits) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xe100U, word, 1U << 17U, {}));
    ASSERT_TRUE(system.write(0xef00U, word, 17U, {}));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 33U);
    ASSERT_TRUE(system.write(0xe280U, word, 1U << 17U, {}));
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
    ASSERT_TRUE(system.write(0xe200U, word, 1U << 17U, {}));
    system.enter(33U);
    EXPECT_EQ(system.read(0xe300U, word, {}).value(), 1U << 17U);
    EXPECT_EQ(system.read(0xe200U, word, {}).value(), 0U);
    system.leave(33U);
    EXPECT_EQ(system.read(0xe300U, word, {}).value(), 0U);
    ASSERT_TRUE(system.write(0xe180U, word, 1U << 17U, {}));
    EXPECT_EQ(system.read(0xe100U, word, {}).value(), 0U);
}

// Spec: ARMv7-M B3.2.4 ICSR: PENDSVSET bit28, PENDSVCLR bit27, PENDSTSET
// bit26, PENDSTCLR bit25; VECTACTIVE bits 8:0. A lower exception number wins
// an equal-priority tie (PendSV 14 before SysTick 15).
TEST(CortexMTest, SetsAndClearsSystemExceptionPendingBits) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xed04U, word, (1U << 28U) | (1U << 26U), {}));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 14U);
    const auto status = system.read(0xed04U, word, {});
    ASSERT_TRUE(status);
    EXPECT_EQ((status.value() >> 12U) & 0x1ffU, 14U);
    ASSERT_TRUE(system.write(0xed04U, word, 1U << 27U, {}));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 15U);
    ASSERT_TRUE(system.write(0xed04U, word, 1U << 25U, {}));
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
}

// Spec: ARMv7-M B3.2.9-11: SHPR1/2/3 at 0xED18/0xED1C/0xED20; only bits 7:4
// of each priority byte are implemented. A byte write affects only its lane.
TEST(CortexMTest, MasksSystemHandlerPriorityBytesAndPreservesNeighborLanes) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xed18U, word, 0xabcdef12U, {}));
    EXPECT_EQ(system.read(0xed18U, word, {}).value(), 0xa0c0e010U);
    ASSERT_TRUE(system.write(0xed19U, fil::mem::AccessSize::byte, 0x35U, {}));
    EXPECT_EQ(system.read(0xed18U, word, {}).value(), 0xa0c03010U);
    EXPECT_EQ(system.priority(5U), 0x30U);
}

// Spec: ARMv7-M B3.2.6 AIRCR: writes require VECTKEY 0x05FA in bits 31:16;
// SYSRESETREQ bit2. B3.2.5 VTOR: bits 6:0 reserved (128-byte alignment), so
// 0x080081FF aligns to 0x08008180.
TEST(CortexMTest, RequiresAircrKeyAndAlignsVectorTableBase) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xed0cU, word, 0x12340004U, {}));
    EXPECT_FALSE(system.resetRequested());
    ASSERT_TRUE(system.write(0xed0cU, word, 0x05fa0304U, {}));
    EXPECT_TRUE(system.consumeResetRequest());
    EXPECT_FALSE(system.consumeResetRequest());
    EXPECT_EQ(system.read(0xed0cU, word, {}).value(), 0xfa050300U);
    ASSERT_TRUE(system.write(0xed08U, word, 0x080081ffU, {}));
    EXPECT_EQ(system.vectorBase(), 0x08008180U);
}

// Spec: ARMv7-M DWT CYCCNT (0xE0001004) and CTRL (0xE0001000): CYCCNT
// increments only when CYCCNTENA is set, and wraps modulo 2^32.
TEST(CortexMTest, CycleCounterAdvancesOnlyWhenEnabledAndWraps) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0x1004U, word, 0xfffffffeU, {}));
    system.advanceCycles(10U);
    EXPECT_EQ(system.read(0x1004U, word, {}).value(), 0xfffffffeU);
    ASSERT_TRUE(system.write(0x1000U, word, 1U, {}));
    system.advanceCycles(3U);
    EXPECT_EQ(system.read(0x1004U, word, {}).value(), 1U);
    ASSERT_TRUE(system.write(0x1000U, word, 0U, {}));
    system.advanceCycles(100U);
    EXPECT_EQ(system.read(0x1004U, word, {}).value(), 1U);
}

// Spec: ARMv7-M B3.2.3: CPUID is read-only 0x410FC241 (Cortex-M4 r0p1); CCR
// resets to STKALIGN=1 (bit9); VTOR holds the vector base. MODEL CONTRACT:
// writing arbitrary/partially reserved SCS offsets and reading them back is
// simulator lane storage, not architectural behaviour.
TEST(CortexMTest, StoresSystemControlLanesAndResetsThem) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    for (const auto offset : {0xed10U, 0xed14U, 0xed24U, 0xed34U, 0xed38U,
                              0xed88U, 0xedfcU}) {
        SCOPED_TRACE(offset);
        ASSERT_TRUE(system.write(offset, word, 0x12345678U, {}));
        ASSERT_TRUE(system.write(offset + 2U, fil::mem::AccessSize::halfword, 0xabcdU, {}));
        EXPECT_EQ(system.read(offset, word, {}).value(), 0xabcd5678U);
    }
    EXPECT_FALSE(system.fpuEnabled());
    ASSERT_TRUE(system.write(0xed88U, word, 0x00f00000U, {}));
    EXPECT_TRUE(system.fpuEnabled());
    system.reset(0x08008000U);
    EXPECT_EQ(system.ccr(), 1U << 9U);
    EXPECT_EQ(system.vectorBase(), 0x08008000U);
    EXPECT_EQ(system.fpccr(), 0xc0000000U);
    EXPECT_FALSE(system.fpuEnabled());
    EXPECT_EQ(system.read(0xed00U, word, {}).value(), 0x410fc241U);
    ASSERT_TRUE(system.write(0xed00U, word, 0U, {}));
    EXPECT_EQ(system.read(0xed00U, word, {}).value(), 0x410fc241U);
}

// Spec: ARMv7-M B3.2.20/B3.2.18: FPCCR resets with ASPEN/LSPEN set; LSPACT
// is read-only and FPCAR/FPDSCR are writable FP context registers. DWT_CTRL
// reports NUMCOMP=4; ICTR reports INTLINESNUM=3 for the G474's 102 IRQs.
TEST(CortexMTest, ReportsFpuDebugAndInterruptControllerRegisters) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    EXPECT_EQ(system.fpccr(), 0xc0000000U);
    ASSERT_TRUE(system.write(0xef38U, word, 0x20000fb8U, {}));
    EXPECT_EQ(system.fpcar(), 0x20000fb8U);
    ASSERT_TRUE(system.write(0xef3cU, word, 0x01000000U, {}));
    EXPECT_EQ(system.fpdcsr(), 0x01000000U);
    system.setLspact(true);
    EXPECT_TRUE((system.fpccr() & 1U) != 0U);
    ASSERT_TRUE(system.write(0xef34U, word, 0U, {}));
    EXPECT_TRUE((system.fpccr() & 1U) != 0U) << "LSPACT is read-only from the MMIO write path";
    system.setLspact(false);
    EXPECT_EQ(system.read(0xe004U, word, {}).value(), 3U) << "ICTR reports INTLINESNUM=3 for 102 IRQs";
    EXPECT_EQ(system.read(0x0e04U, word, {}).value(), 0U) << "reserved ITM offset does not alias ICTR";
    EXPECT_EQ(system.read(0xed30U, word, {}).value(), 0U) << "DFSR present";
    EXPECT_EQ(system.read(0x1000U, word, {}).value(), 0x40000000U) << "DWT_CTRL resets with NUMCOMP=4";
    EXPECT_EQ(system.read(0x2000U, word, {}).value(), 0x150U) << "FPB_CTRL reports six code and two literal comparators";
}

// MODEL CONTRACT (spec-undefined): ARMv7-M does not define sub-word
// accesses that straddle SCS register boundaries; the model rejects them and
// unmapped SCS offsets.
TEST(CortexMTest, RejectsCrossRegisterSystemAccesses) {
    fil::cortexm::SystemControl system;
    EXPECT_FALSE(system.read(0xe013U, fil::mem::AccessSize::halfword, {}));
    EXPECT_FALSE(system.write(0xe013U, fil::mem::AccessSize::halfword, 0U, {}));
    EXPECT_FALSE(system.read(0x100000U, fil::mem::AccessSize::word, {}));
    EXPECT_FALSE(system.write(0x100000U, fil::mem::AccessSize::word, 0U, {}));
}

// Spec: ARMv7-M B1.5.4/B3.2.4: NMI has fixed priority -2, can be pended only
// through NMIPENDSET/SCB, and preempts every configurable exception.
TEST(CortexMTest, PendsAndTakesNmiAtFixedHighestPriority) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    system.pend(2U);
    EXPECT_EQ(system.nextPending(1U, 0xf0U, 0U), 2U) << "NMI is not masked by PRIMASK/BASEPRI";
    EXPECT_TRUE((system.read(0xed04U, word, {}).value() & (1U << 31U)) != 0U) << "ICSR.NMIPENDSET reflects the pending NMI";
    system.enter(2U);
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U).has_value()) << "NMI cannot preempt itself";
    system.pend(16U);
    ASSERT_TRUE(system.write(0xe100U, word, 1U, {}));
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U).has_value()) << "a configurable IRQ cannot preempt active NMI";
    system.leave(2U);
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 16U);
    ASSERT_TRUE(system.write(0xed04U, word, 1U << 31U, {}));
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 2U) << "NMIPENDSET through ICSR pends NMI";
}

// Spec: DUI0553B SysTick: LOAD is 24 bits (writes are masked to 24 bits);
// CALIB is read-only; COUNTFLAG is cleared by reading CTRL and by any write to
// VAL. CLKSOURCE=0 selects HCLK/8 on STM32G4 (RM0440 §14.2), so eight CPU
// cycles produce one SysTick tick.
TEST(CortexMTest, MasksSysTickReloadAndClearsCountFlagOnCurrentWrite) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xe014U, word, 0xff000003U, {}));
    EXPECT_EQ(system.read(0xe014U, word, {}).value(), 3U);
    ASSERT_TRUE(system.write(0xe010U, word, 5U, {})); // ENABLE | CLKSOURCE=1.
    system.advanceCycles(4U);
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
    EXPECT_NE(system.read(0xe010U, word, {}).value() & (1U << 16U), 0U) << "COUNTFLAG set by the wrap";
    ASSERT_TRUE(system.write(0xe018U, word, 0xffffffffU, {}));
    EXPECT_EQ(system.read(0xe018U, word, {}).value(), 0U);
    EXPECT_EQ(system.read(0xe010U, word, {}).value() & (1U << 16U), 0U) << "any write to VAL clears COUNTFLAG (B3.3.3)";
    ASSERT_TRUE(system.write(0xe010U, word, 0U, {}));
    system.advanceCycles(10U);
    EXPECT_EQ(system.read(0xe018U, word, {}).value(), 0U);
}

// Spec: RM0440 §14.2 SysTick clock selection: CLKSOURCE=0 divides HCLK by 8.
TEST(CortexMTest, SysTickClockSourceZeroCountsHclkDividedByEight) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xe014U, word, 1U, {})); // Period = 2 ticks.
    ASSERT_TRUE(system.write(0xe010U, word, 3U, {})); // ENABLE|TICKINT, CLKSOURCE=0.
    system.advanceCycles(8U); // One tick.
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
    system.advanceCycles(8U); // Second tick: wrap.
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 15U);
    system.clearPending(15U);
    ASSERT_TRUE(system.write(0xe010U, word, 7U, {})); // Switch to HCLK.
    ASSERT_TRUE(system.write(0xe018U, word, 0U, {}));
    system.advanceCycles(2U);
    EXPECT_TRUE(system.nextPending(0U, 0U, 0U).has_value());
}

TEST(CortexMTest, SysTickDividedClockPreservesCycleRemainderAcrossAdvances) {
    fil::cortexm::SystemControl system;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(system.write(0xe014U, word, 1U, {})); // Period = 2 ticks.
    ASSERT_TRUE(system.write(0xe010U, word, 3U, {})); // ENABLE|TICKINT, CLKSOURCE=0.
    system.advanceCycles(10U); // One tick plus a 2-cycle remainder.
    EXPECT_FALSE(system.nextPending(0U, 0U, 0U));
    system.advanceCycles(6U); // Remainder completes the second tick: wrap.
    EXPECT_EQ(system.nextPending(0U, 0U, 0U), 15U);
}
} // namespace
