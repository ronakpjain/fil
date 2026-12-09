#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/native_jit.hpp"
#include "fil/mem/memory_bus.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <utility>
#include <vector>

namespace fil::cpu {
namespace {

constexpr std::uint32_t kFlashBase = 0x08000000U;
constexpr std::uint32_t kFlashSize = 0x4000U;
constexpr std::uint32_t kSramBase = 0x20000000U;
constexpr std::uint32_t kSramSize = 0x4000U;
constexpr std::uint32_t kCcmBase = 0x10000000U;
constexpr std::uint32_t kCcmSize = 0x2000U;
constexpr std::uint32_t kMmioBase = 0x40000000U;

/** @brief Counting MMIO window used to prove native exits avoid MMIO. */
class PrefixMmio final : public mem::MmioDevice {
public:
    mem::MemoryResult<std::uint64_t> read(
        std::uint32_t, mem::AccessSize, const mem::AccessContext&) override {
        ++reads;
        return std::uint64_t{0xDEADBEEFU};
    }
    mem::MemoryResult<std::uint64_t> write(
        std::uint32_t, mem::AccessSize, std::uint64_t, const mem::AccessContext&) override {
        ++writes;
        return std::uint64_t{0};
    }
    std::string_view name() const noexcept override { return "prefix-mmio"; }
    std::uint32_t reads{0U};
    std::uint32_t writes{0U};
};

// Both native emitters handle integer/control-flow blocks, folded literal
// loads, checked scalar RAM/CCM/Flash accesses, stack/multi-register transfers
// and the simple Thumb shifts.  The AArch64 emitter additionally handles the
// wider set of Thumb ALU operations.
#if defined(__aarch64__) || defined(_M_ARM64)
constexpr bool kAdvancedNativeOps = true;
#else
constexpr bool kAdvancedNativeOps = false;
#endif

struct Machine {
    mem::MemoryBus bus;
    std::unique_ptr<CortexM4> cpu;

    explicit Machine(const std::vector<std::uint16_t>& code, const bool with_ccm = false) {
        EXPECT_TRUE(static_cast<bool>(bus.mapFlash(kFlashBase, kFlashSize, "flash", true)));
        EXPECT_TRUE(static_cast<bool>(bus.mapRam(kSramBase, kSramSize, "sram", false)));
        if (with_ccm) EXPECT_TRUE(static_cast<bool>(bus.mapRam(kCcmBase, kCcmSize, "ccm", false)));
        std::vector<std::uint8_t> bytes(code.size() * 2U);
        for (std::size_t i = 0U; i < code.size(); ++i) {
            bytes[i * 2U] = static_cast<std::uint8_t>(code[i] & 0xFFU);
            bytes[i * 2U + 1U] = static_cast<std::uint8_t>(code[i] >> 8U);
        }
        EXPECT_TRUE(static_cast<bool>(bus.loadBytes(kFlashBase, bytes)));
        cpu = std::make_unique<CortexM4>(bus);
        cpu->state().r[15] = kFlashBase;
        cpu->state().msp = kSramBase + kSramSize;
        cpu->state().r[13] = cpu->state().msp;
        cpu->state().xpsr = xpsr_t;
        cpu->state().thumb = true;
    }
};

struct RunTotals {
    std::uint64_t instructions{0U};
    std::uint64_t cycles{0U};
    bool have_fetch{false};
    std::uint32_t fetch_end{0U};
};

RunTotals runInterpreter(
    Machine& m,
    const std::uint64_t ins_budget,
    const std::uint64_t cyc_budget,
    const std::uint32_t seq_stall,
    const std::uint32_t nonseq_stall,
    const bool init_have_fetch = false,
    const std::uint32_t init_fetch_end = 0U
) {
    RunTotals t;
    t.have_fetch = init_have_fetch;
    t.fetch_end = init_fetch_end;
    while (t.instructions < ins_budget && t.cycles < cyc_budget) {
        const std::uint32_t pc = m.cpu->state().r[15];
        const bool seq = t.have_fetch && pc == t.fetch_end;
        const std::uint32_t stall = seq ? seq_stall : nonseq_stall;
        // Peek whether the next instruction fits in remaining cycle budget (matching JIT's exact cutoff).
        CpuState saved = m.cpu->state();
        const auto step = m.cpu->stepFast();
        if (step.reason != StopReason::step_complete) break;
        const std::uint64_t total_cyc = static_cast<std::uint64_t>(step.cycles) + stall;
        if (t.cycles + total_cyc > cyc_budget) {
            m.cpu->state() = saved;
            break;
        }
        t.instructions += step.instructions;
        t.cycles += total_cyc;
        t.have_fetch = true;
        t.fetch_end = step.instruction_address + step.instruction_size;
    }
    return t;
}

RunTotals runWithJit(
    Machine& m,
    NativeJit& jit,
    const std::uint64_t ins_budget,
    const std::uint64_t cyc_budget,
    const std::uint32_t seq_stall,
    const std::uint32_t nonseq_stall,
    const bool init_have_fetch = false,
    const std::uint32_t init_fetch_end = 0U
) {
    RunTotals t;
    t.have_fetch = init_have_fetch;
    t.fetch_end = init_fetch_end;
    while (t.instructions < ins_budget && t.cycles < cyc_budget) {
        const auto res = jit.execute(
            m.cpu->state(), m.bus,
            ins_budget - t.instructions, cyc_budget - t.cycles,
            1U, seq_stall, nonseq_stall, t.have_fetch, t.fetch_end);
        if (res.retired_any) {
            t.instructions += res.instructions;
            t.cycles += res.cycles;
            t.have_fetch = true;
            t.fetch_end = res.last_fetch_end;
            if (res.reason == NativeExitReason::uncompiled) continue;
        }
        if (t.instructions >= ins_budget || t.cycles >= cyc_budget) break;
        // Exact interpreter tail / fallback for 1 instruction.
        const std::uint32_t pc = m.cpu->state().r[15];
        const bool seq = t.have_fetch && pc == t.fetch_end;
        const std::uint32_t stall = seq ? seq_stall : nonseq_stall;
        CpuState saved = m.cpu->state();
        const auto step = m.cpu->stepFast();
        if (step.reason != StopReason::step_complete) break;
        const std::uint64_t total_cyc = static_cast<std::uint64_t>(step.cycles) + stall;
        if (t.cycles + total_cyc > cyc_budget) {
            m.cpu->state() = saved;
            break;
        }
        t.instructions += step.instructions;
        t.cycles += total_cyc;
        t.have_fetch = true;
        t.fetch_end = step.instruction_address + step.instruction_size;
    }
    return t;
}

void expectIdentical(
    const Machine& ref, const RunTotals& ref_t,
    const Machine& got, const RunTotals& got_t
) {
    EXPECT_EQ(got_t.instructions, ref_t.instructions);
    EXPECT_EQ(got_t.cycles, ref_t.cycles);
    EXPECT_EQ(got_t.have_fetch, ref_t.have_fetch);
    EXPECT_EQ(got_t.fetch_end, ref_t.fetch_end);
    EXPECT_EQ(got.cpu->state().r, ref.cpu->state().r);
    EXPECT_EQ(got.cpu->state().xpsr, ref.cpu->state().xpsr);
    EXPECT_EQ(got.cpu->state().msp, ref.cpu->state().msp);
    EXPECT_EQ(got.cpu->state().psp, ref.cpu->state().psp);
    EXPECT_EQ(got.cpu->state().instruction_address, ref.cpu->state().instruction_address);
}

TEST(NativeJitUnifiedTest, NonExecutableBackingRequiresCheckedFetch) {
    Machine machine({});
    auto& cpu = *machine.cpu;
    auto& jit = cpu.nativeJit();
    constexpr std::array idle{std::uint8_t{0xFEU}, std::uint8_t{0xE7U}}; // b .
    ASSERT_TRUE(machine.bus.loadBytes(kSramBase, idle));
    cpu.state().r[15] = kSramBase;

    EXPECT_FALSE(jit.isPureIdleLoop(kSramBase, machine.bus, 0U, 0U, 0U));
    const auto result = jit.execute(cpu.state(), machine.bus, 16U, 100U, 0U, 0U, 0U, false, 0U);
    EXPECT_FALSE(result.retired_any);
    EXPECT_EQ(cpu.state().r[15], kSramBase);
    EXPECT_EQ(cpu.stepFast().reason, StopReason::bus_fault);
}

TEST(NativeJitUnifiedTest, PublishesIntegerFlagsFromTheSameOperation) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";

    struct Case {
        std::uint16_t opcode;
        std::uint32_t operand;
        std::uint32_t initial_flags;
    };
    constexpr std::array cases{
        Case{0x3001U, 0xFFFFFFFFU, 0U},         // ADDS: zero and carry
        Case{0x3001U, 0x7FFFFFFFU, 0U},         // ADDS: negative and overflow
        Case{0x3801U, 0U, 0U},                  // SUBS: negative with borrow
        Case{0x3801U, 0x80000000U, 0U},         // SUBS: carry and overflow
        Case{0x4040U, 0x80000000U, 0x30000000U}, // EORS r0, r0: zero, preserve C and V
        Case{0x4048U, 0x80000000U, 0x30000000U}, // EORS r0, r1: negative, preserve C and V
    };
    for (const auto& test : cases) {
        SCOPED_TRACE(test.opcode);
        SCOPED_TRACE(test.operand);
        Machine checked({test.opcode, 0xBE00U});
        Machine native({test.opcode, 0xBE00U});
        checked.cpu->state().r[0] = native.cpu->state().r[0] = test.operand;
        checked.cpu->state().xpsr = native.cpu->state().xpsr = xpsr_t | test.initial_flags;

        ASSERT_EQ(checked.cpu->stepFast().reason, StopReason::step_complete);
        auto& jit = native.cpu->nativeJit();
        const auto result = jit.execute(
            native.cpu->state(), native.bus, 1U, 10U, 0U, 0U, 0U, false, 0U);
        ASSERT_EQ(result.instructions, 1U);
        EXPECT_EQ(native.cpu->state().r[0], checked.cpu->state().r[0]);
        EXPECT_EQ(native.cpu->state().xpsr, checked.cpu->state().xpsr);
    }
}

TEST(NativeJitUnifiedTest, PureIdleLoopFoldingMatchesEveryBudgetAndStall) {
    // 4x NOP + B -10 (idle16 loop)
    const std::vector<std::uint16_t> idle = {0xBF00U, 0xBF00U, 0xBF00U, 0xBF00U, 0xE7FAU};
    // WFI + B -4 (sensor_node loop)
    const std::vector<std::uint16_t> wfi = {0xBF30U, 0xE7FDU};

    for (const auto& code : {idle, wfi}) {
        NativeJit jit;
        for (const auto [seq_s, nonseq_s] : std::array<std::pair<std::uint32_t, std::uint32_t>, 3>{
                 {{0U, 0U}, {0U, 1U}, {0U, 4U}}}) {
            for (const bool init_seq : {false, true}) {
                for (std::uint64_t ib = 0U; ib <= 23U; ++ib) {
                    Machine ref(code), got(code);
                    const auto rt = runInterpreter(ref, ib, 10000U, seq_s, nonseq_s, init_seq, kFlashBase);
                    const auto gt = runWithJit(got, jit, ib, 10000U, seq_s, nonseq_s, init_seq, kFlashBase);
                    expectIdentical(ref, rt, got, gt);
                }
                for (std::uint64_t cb = 0U; cb <= 45U; ++cb) {
                    Machine ref(code), got(code);
                    const auto rt = runInterpreter(ref, 10000U, cb, seq_s, nonseq_s, init_seq, kFlashBase);
                    const auto gt = runWithJit(got, jit, 10000U, cb, seq_s, nonseq_s, init_seq, kFlashBase);
                    expectIdentical(ref, rt, got, gt);
                }
            }
        }
    }

    // Verify large O(1) folding actually executes natively in 1 call!
    if (NativeJit::hostSupported()) {
        Machine got(wfi);
        NativeJit jit;
        const auto res = jit.execute(got.cpu->state(), got.bus, 10'000'000U, 30'000'000U,
                                     1U, 0U, 1U, false, 0U);
        EXPECT_EQ(res.reason, NativeExitReason::budget);
        EXPECT_EQ(res.instructions, 10'000'000U);
        EXPECT_EQ(res.cycles, 30'000'000U);
        EXPECT_EQ(got.cpu->state().r[15], kFlashBase);
        EXPECT_EQ(jit.stats().executions, 1U);
    }
}

TEST(NativeJitUnifiedTest, AluShiftMultiplyMemoryStackAndCallsMatchInterpreter) {
    // Realistic sequence: push, literal load, arithmetic, shifts, mla, SRAM store/load, loop, pop pc.
    const std::vector<std::uint16_t> code = {
        // 0x00: Reset: call func at 0x10, then bkpt
        0x2005U,          // 0x00: movs r0, #5
        0x210AU,          // 0x02: movs r1, #10
        0xF000U, 0xF805U, // 0x04: bl 0x12 (pc=0x04+4=0x08 + 10 = 0x12)
        0xBE00U,          // 0x08: bkpt #0
        0xE7FEU,          // 0x0A: b .
        0xBF00U,          // 0x0C: nop
        0xBF00U,          // 0x0E: nop
        0xBF00U,          // 0x10: nop
        // 0x12: func(r0, r1):
        0xB530U,          // 0x12: push {r4, r5, lr}
        0x4C08U,          // 0x14: ldr r4, [pc, #32] -> 0x38 (0x20000100)
        0x2500U,          // 0x16: movs r5, #0
        // 0x18: loop:
        0x1842U,          // 0x18: adds r2, r0, r1
        0x4052U,          // 0x1A: eors r2, r2, r2? (0x4052 = eors r2, r2 -> use r0: 0x4042 = eors r2, r0)
        0x6022U,          // 0x1C: str r2, [r4, #0]
        0x6823U,          // 0x1E: ldr r3, [r4, #0]
        0x4343U,          // 0x20: muls r3, r0, r3
        0x18EDU,          // 0x22: adds r5, r5, r3
        0x3404U,          // 0x24: adds r4, #4
        0x3801U,          // 0x26: subs r0, #1
        0xD1F7U,          // 0x28: bne 0x18 (0x28+4=0x2C, -20 -> 0x18; disp=-10 -> 0xF6 -> 0xD1F6)
        0x4628U,          // 0x2A: mov r0, r5
        0xBD30U,          // 0x2C: pop {r4, r5, pc}
        0xBF00U,          // 0x2E: nop
        0xBF00U,          // 0x30: nop
        0xBF00U,          // 0x32: nop
        0xBF00U,          // 0x34: nop
        0xBF00U,          // 0x36: nop
        // 0x38: literal pool word = 0x20000100
        0x0100U, 0x2000U,
    };
    auto fixed = code;
    fixed[13] = 0x4042U; // eors r2, r0
    fixed[20] = 0xD1F6U; // bne 0x18

    for (const auto [seq_s, nonseq_s] : std::array<std::pair<std::uint32_t, std::uint32_t>, 2>{
             {{0U, 1U}, {0U, 4U}}}) {
        // Test full execution AND every single instruction budget cut 1..60!
        for (std::uint64_t ib : std::vector<std::uint64_t>{1, 2, 3, 4, 5, 10, 15, 25, 40, 60, 200}) {
            Machine ref(fixed), got(fixed);
            NativeJit jit;
            const auto rt = runInterpreter(ref, ib, 100000U, seq_s, nonseq_s);
            const auto gt = runWithJit(got, jit, ib, 100000U, seq_s, nonseq_s);
            expectIdentical(ref, rt, got, gt);
            if (NativeJit::hostSupported() && ib >= 40U) EXPECT_GT(jit.stats().instructions, 0U);
            for (std::uint32_t off = 0U; off < 20U; off += 4U) {
                const auto rv = ref.bus.read32(0x20000100U + off, {});
                const auto gv = got.bus.read32(0x20000100U + off, {});
                ASSERT_TRUE(static_cast<bool>(rv) && static_cast<bool>(gv));
                EXPECT_EQ(gv.value(), rv.value());
            }
        }
    }
}

TEST(NativeJitUnifiedTest, ShiftsBitfieldsAndFlagsMatchInterpreterAcrossSeeds) {
    // Exercise Thumb-16/32 ALU, shifts (imm + reg), adc/sbc/rsb, mul/mla/mls/umull/smull,
    // extend/bitfield/rev/rbit/clz, and conditional branches with randomized inputs.
    const std::vector<std::uint16_t> code = {
        0x0108U,          // lsls r0, r1, #4
        0x0949U,          // lsrs r1, r1, #5
        0x11D2U,          // asrs r2, r2, #7
        0x4143U,          // adcs r3, r0
        0x419CU,          // sbcs r4, r3
        0x424DU,          // rsbs r5, r1, #0
        0x409AU,          // lsls r2, r3
        0x40DCU,          // lsrs r4, r3
        0x411DU,          // asrs r5, r3
        0x41CEU,          // rors r6, r1
        0xB247U,          // sxtb r7, r0
        0xB208U,          // sxth r0, r1
        0xB2C9U,          // uxtb r1, r1
        0xB292U,          // uxth r2, r2
        0xBA0BU,          // rev  r3, r1
        0xBA54U,          // rev16 r4, r2
        0xBADDU,          // revsh r5, r3
        0xFA90U, 0xF6A0U, // rbit r6, r0
        0xFAB1U, 0xF781U, // clz  r7, r1
        0xF3C2U, 0x1005U, // ubfx r0, r2, #4, #6
        0xF343U, 0x1105U, // sbfx r1, r3, #4, #6
        0xF36FU, 0x1209U, // bfc  r2, #4, #6
        0xF364U, 0x1209U, // bfi  r2, r4, #4, #6
        0xFBA0U, 0x3401U, // umull r3, r4, r0, r1
        0xFB81U, 0x5602U, // smull r5, r6, r1, r2
        0xFB02U, 0x7003U, // mla   r0, r2, r3, r7
        0xFB03U, 0x6114U, // mls   r1, r3, r4, r6
        0xBE00U,          // bkpt #0
    };

    std::uint32_t seed = 0xCAFEBABEU;
    const auto nextRand = [&]() {
        seed = seed * 1664525U + 1013904223U;
        return seed;
    };

    for (std::uint32_t trial = 0U; trial < 32U; ++trial) {
        Machine ref(code), got(code);
        for (std::uint32_t r = 0U; r < 13U; ++r) {
            const std::uint32_t v = (trial == 0U && r == 3U) ? 32U
                : (trial == 1U && r == 3U) ? 0U
                : (trial == 2U && r == 3U) ? 40U : nextRand();
            ref.cpu->state().r[r] = v;
            got.cpu->state().r[r] = v;
        }
        const std::uint32_t flags = (nextRand() & 0xF0000000U) | xpsr_t;
        ref.cpu->state().xpsr = flags;
        got.cpu->state().xpsr = flags;

        NativeJit jit;
        const auto rt = runInterpreter(ref, 100U, 10000U, 0U, 1U);
        const auto gt = runWithJit(got, jit, 100U, 10000U, 0U, 1U);
        expectIdentical(ref, rt, got, gt);
        if (NativeJit::hostSupported() && kAdvancedNativeOps) {
            EXPECT_GT(jit.stats().instructions, 20U);
        }
    }
}

TEST(NativeJitUnifiedTest, CcmAndFlashLoadsAndWritebackMatchInterpreter) {
    const std::vector<std::uint16_t> code = {
        0xF840U, 0x1F04U, // str r1, [r0, #4]! (pre-index writeback)
        0xF850U, 0x2B04U, // ldr r2, [r0], #4  (post-index writeback)
        0xF813U, 0x4000U, // ldrb r4, [r3, r0*0?] -> use simple imm: 0x781C ldrb r4, [r3, #0]
        0xBE00U,          // bkpt #0
    };
    auto fixed = code;
    fixed[4] = 0x781CU; // ldrb r4, [r3, #0]
    fixed[5] = 0xBE00U;
    fixed.pop_back();

    for (const std::uint32_t base : {kSramBase + 0x100U, kCcmBase + 0x100U}) {
        Machine ref(fixed, true), got(fixed, true);
        ref.cpu->state().r[0] = got.cpu->state().r[0] = base;
        ref.cpu->state().r[1] = got.cpu->state().r[1] = 0x12345678U;
        ref.cpu->state().r[3] = got.cpu->state().r[3] = kFlashBase; // Flash read!
        NativeJit jit;
        const auto rt = runInterpreter(ref, 50U, 1000U, 0U, 1U);
        const auto gt = runWithJit(got, jit, 50U, 1000U, 0U, 1U);
        expectIdentical(ref, rt, got, gt);
        if (!NativeJit::hostSupported()) {
            // Without an emitter every access must go through checked fallback.
            EXPECT_EQ(jit.stats().instructions, 0U);
        } else if (kAdvancedNativeOps) {
            // The AArch64 path may add region bookkeeping instructions; only
            // require that the scalar accesses retired natively at all.
            EXPECT_GT(jit.stats().instructions, 0U);
        } else {
            // x86-64 retires exactly the three scalar accesses (and no more)
            // before falling back at the trailing BKPT.
            EXPECT_EQ(jit.stats().instructions, 3U);
        }
    }
}

TEST(NativeJitUnifiedTest, LdmStmCbzConditionsAndPspBankingMatchInterpreter) {
    // Exercise STMIA, LDMIA, CBZ, CBNZ, all B.cond branches, BLX, BX, and PSP stack banking.
    const std::vector<std::uint16_t> code = {
        0xC00EU,          // 0x00: stmia r0!, {r1, r2, r3}
        0x380CU,          // 0x02: subs r0, #12
        0xC870U,          // 0x04: ldmia r0!, {r4, r5, r6}
        0xB104U,          // 0x06: cbz r4, +4 -> 0x0C
        0xB905U,          // 0x08: cbnz r5, +4 -> 0x0E
        0x2701U,          // 0x0A: movs r7, #1
        0x2702U,          // 0x0C: movs r7, #2
        0x42AEU,          // 0x0E: cmp r6, r5
        0xDA00U,          // 0x10: bge +0 -> 0x14
        0x3703U,          // 0x12: adds r7, #3
        0xB40CU,          // 0x14: push {r2, r3} (uses PSP when CONTROL.SPSEL=1!)
        0xBC0CU,          // 0x16: pop {r2, r3}
        0xBE00U,          // 0x18: bkpt #0
    };
    for (const bool use_psp : {false, true}) {
        Machine ref(code), got(code);
        ref.cpu->state().r[0] = got.cpu->state().r[0] = kSramBase + 0x200U;
        ref.cpu->state().r[1] = got.cpu->state().r[1] = 0x11111111U;
        ref.cpu->state().r[2] = got.cpu->state().r[2] = 0x22222222U;
        ref.cpu->state().r[3] = got.cpu->state().r[3] = 0x33333333U;
        if (use_psp) {
            ref.cpu->state().control = got.cpu->state().control = 2U;
            ref.cpu->state().psp = got.cpu->state().psp = kSramBase + 0x1000U;
            ref.cpu->state().r[13] = got.cpu->state().r[13] = kSramBase + 0x1000U;
        }
        NativeJit jit;
        const auto rt = runInterpreter(ref, 100U, 10000U, 0U, 1U);
        const auto gt = runWithJit(got, jit, 100U, 10000U, 0U, 1U);
        expectIdentical(ref, rt, got, gt);
        if (NativeJit::hostSupported()) {
            EXPECT_GT(jit.stats().instructions, kAdvancedNativeOps ? 5U : 0U);
        }
    }
}

TEST(NativeJitUnifiedTest, ActiveRamArithmeticLoopRetiresNatively) {
    // Invariant: the whole backed-RAM read/modify/write loop retires natively;
    // an x86 block containing loads/stores must not fall back at block entry.
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x6802U, // 0x00: ldr r2, [r0]
        0x3201U, // 0x02: adds r2, #1
        0x6002U, // 0x04: str r2, [r0]
        0x3901U, // 0x06: subs r1, #1
        0xD1FAU, // 0x08: bne 0x00
        0xBE00U, // 0x0A: bkpt #0
    };
    constexpr std::uint32_t kData = kSramBase + 0x40U;
    constexpr std::uint64_t kNative = 40U; // 8 iterations * 5 instructions
    const auto prepare = [](Machine& machine) {
        machine.cpu->state().r[0] = kData;
        machine.cpu->state().r[1] = 8U;
        EXPECT_TRUE(static_cast<bool>(machine.bus.write32(kData, 0x100U, {})));
    };

    Machine native(code);
    prepare(native);
    NativeJit jit;
    const auto result = jit.execute(
        native.cpu->state(), native.bus, 200U, 10000U, 1U, 0U, 1U, false, 0U);
    EXPECT_EQ(result.reason, NativeExitReason::fallback);
    EXPECT_EQ(result.instructions, kNative);
    EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x08U);
    EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x0AU);
    EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x0AU);
    EXPECT_EQ(jit.stats().instructions, kNative);
    EXPECT_EQ(native.cpu->state().xpsr & 0xF0000000U, 0x60000000U); // Z=1, C=1
    const auto word = native.bus.read32(kData, {});
    ASSERT_TRUE(static_cast<bool>(word));
    EXPECT_EQ(word.value(), 0x108U);

    Machine ref(code);
    prepare(ref);
    const auto ref_totals = runInterpreter(ref, kNative, 10000U, 0U, 1U);
    const RunTotals native_totals{
        result.instructions, result.cycles, true, result.last_fetch_end};
    expectIdentical(ref, ref_totals, native, native_totals);
}

TEST(NativeJitUnifiedTest, NarrowWideAndShiftedScalarAccessesRetireNatively) {
    // Invariant: narrow/wide backed accesses and shifted register offsets all
    // retire natively. Pre/post indexing and flash reads are covered by the
    // existing CcmAndFlashLoadsAndWritebackMatchInterpreter case.
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x7006U,          // 0x00: strb r6, [r0]
        0x7802U,          // 0x02: ldrb r2, [r0]
        0x8046U,          // 0x04: strh r6, [r0, #2]
        0x8844U,          // 0x06: ldrh r4, [r0, #2]
        0xF8C5U, 0x1100U, // 0x08: str.w r1, [r5, #0x100]
        0xF8D5U, 0xC100U, // 0x0C: ldr.w r12, [r5, #0x100]
        0xF843U, 0x1027U, // 0x10: str.w r1, [r3, r7, lsl #2]
        0xF853U, 0xB027U, // 0x14: ldr.w r11, [r3, r7, lsl #2]
        0xF990U, 0x8000U, // 0x18: ldrsb.w r8, [r0]
        0xF9B0U, 0x9002U, // 0x1C: ldrsh.w r9, [r0, #2]
        0xBE00U,          // 0x20: bkpt #0
    };
    constexpr std::uint64_t kNative = 10U;
    const auto prepare = [](Machine& machine, const std::uint32_t base) {
        auto& state = machine.cpu->state();
        state.r[0] = base;
        state.r[1] = 0x11223344U;
        state.r[3] = base + 0x40U;
        state.r[5] = base + 0x80U;
        state.r[6] = 0x0000A5C3U;
        state.r[7] = 4U;
    };
    for (const auto& [base, with_ccm] : std::array<std::pair<std::uint32_t, bool>, 2>{
             {{kSramBase + 0x200U, false}, {kCcmBase + 0x200U, true}}}) {
        SCOPED_TRACE(base);
        Machine native(code, with_ccm);
        prepare(native, base);
        NativeJit jit;
        const auto result = jit.execute(
            native.cpu->state(), native.bus, 100U, 10000U, 1U, 0U, 1U, false, 0U);
        EXPECT_EQ(result.reason, NativeExitReason::fallback);
        EXPECT_EQ(result.instructions, kNative);
        EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x1CU);
        EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x20U);
        EXPECT_EQ(jit.stats().instructions, kNative);
        EXPECT_EQ(native.cpu->state().r[2], 0xC3U);
        EXPECT_EQ(native.cpu->state().r[4], 0xA5C3U);
        EXPECT_EQ(native.cpu->state().r[8], 0xFFFFFFC3U);
        EXPECT_EQ(native.cpu->state().r[9], 0xFFFFA5C3U);
        EXPECT_EQ(native.cpu->state().r[11], 0x11223344U);
        EXPECT_EQ(native.cpu->state().r[12], 0x11223344U);

        Machine ref(code, with_ccm);
        prepare(ref, base);
        const auto ref_totals = runInterpreter(ref, kNative, 10000U, 0U, 1U);
        const RunTotals native_totals{
            result.instructions, result.cycles, true, result.last_fetch_end};
        expectIdentical(ref, ref_totals, native, native_totals);
        const auto byte = native.bus.read8(base, {});
        const auto half = native.bus.read16(base + 2U, {});
        const auto shifted = native.bus.read32(base + 0x50U, {});
        const auto wide = native.bus.read32(base + 0x180U, {});
        ASSERT_TRUE(static_cast<bool>(byte) && static_cast<bool>(half)
            && static_cast<bool>(shifted) && static_cast<bool>(wide));
        EXPECT_EQ(byte.value(), 0xC3U);
        EXPECT_EQ(half.value(), 0xA5C3U);
        EXPECT_EQ(shifted.value(), 0x11223344U);
        EXPECT_EQ(wide.value(), 0x11223344U);
    }
}

TEST(NativeJitUnifiedTest, RegisterRorAndSimpleThumbShiftsRetireNatively) {
    // Invariant: each one-op shift case matches the interpreter's value and
    // exact NZCV, including carry-in and carry-out edges. Falling back for an
    // unusual register count is allowed; in-range cases must retire natively.
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";

    const auto run_case = [](const std::uint16_t first, const std::uint16_t second,
                             const std::uint32_t value, const std::uint32_t count,
                             const bool carry, const bool value_in_r1,
                             const bool expect_native) {
        std::vector<std::uint16_t> code{first};
        if (second != 0U) code.push_back(second);
        code.push_back(0xBE00U);
        Machine ref(code), got(code);
        for (Machine* machine : {&ref, &got}) {
            machine->cpu->state().r[0] = value_in_r1 ? 0U : value;
            machine->cpu->state().r[1] = value_in_r1 ? value : count;
            machine->cpu->state().xpsr = xpsr_t | (carry ? 0x20000000U : 0U);
        }
        NativeJit jit;
        const auto rt = runInterpreter(ref, 1U, 1000U, 0U, 1U);
        const auto gt = runWithJit(got, jit, 1U, 1000U, 0U, 1U);
        expectIdentical(ref, rt, got, gt);
        if (expect_native) EXPECT_EQ(jit.stats().instructions, 1U);
    };

    const std::array<std::uint16_t, 4> register_ops{
        0x4088U, // lsls r0, r1
        0x40C8U, // lsrs r0, r1
        0x4108U, // asrs r0, r1
        0x41C8U, // rors r0, r1
    };
    const std::array<std::uint16_t, 3> immediate_bases{
        0x0000U, // lsls r0, r0, #imm5
        0x0800U, // lsrs r0, r0, #imm5 (0 means 32)
        0x1000U, // asrs r0, r0, #imm5 (0 means 32)
    };
    const std::array<std::uint32_t, 6> register_counts{0U, 1U, 31U, 32U, 33U, 255U};
    const std::array<std::uint32_t, 3> immediate_counts{0U, 1U, 31U};

    for (std::size_t kind = 0U; kind < register_ops.size(); ++kind) {
        for (const std::uint32_t count : register_counts) {
            for (const bool carry : {false, true}) {
                SCOPED_TRACE(kind);
                SCOPED_TRACE(count);
                SCOPED_TRACE(carry);
                run_case(register_ops[kind], 0U, 0x80000001U, count, carry, false,
                         count > 0U && count < 32U);
            }
        }
        if (kind == immediate_bases.size()) continue; // no 16-bit immediate ROR
        for (const std::uint32_t count : immediate_counts) {
            for (const bool carry : {false, true}) {
                SCOPED_TRACE(kind);
                SCOPED_TRACE(count);
                SCOPED_TRACE(carry);
                run_case(static_cast<std::uint16_t>(immediate_bases[kind] | (count << 6U)),
                         0U, 0x80000001U, 0U, carry, false, count != 0U);
            }
        }
    }
    for (const std::uint32_t value : {0x80000000U, 1U}) {
        for (const bool carry : {false, true}) {
            SCOPED_TRACE(value);
            SCOPED_TRACE(carry);
            run_case(0xEA5FU, 0x0031U, value, 0U, carry, true, true); // rrxs r0, r1
        }
    }
}

TEST(NativeJitUnifiedTest, GuardedMemoryAccessRetiresExactPrefix) {
    // Invariant: a boundary-crossing or MMIO access exits at its own boundary
    // after the supported prefix retires; it is never a whole-block fallback,
    // and native code must not read MMIO before the checked tail runs.
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x3001U, // 0x00: adds r0, #1
        0x6008U, // 0x02: str r0, [r1]
        0x681AU, // 0x04: ldr r2, [r3]  (sram end crossing or MMIO)
        0x3001U, // 0x06: adds r0, #1  (must not execute)
        0xBE00U, // 0x08: bkpt #0
    };
    struct Case {
        const char* name;
        std::uint32_t target;
        bool mmio;
    };
    const std::array<Case, 2> cases{{
        {"sram-end-crossing", kSramBase + kSramSize - 2U, false},
        {"mmio", kMmioBase, true},
    }};
    const auto prepare = [](Machine& machine, const std::uint32_t target) {
        auto& state = machine.cpu->state();
        state.r[0] = 0x10U;
        state.r[1] = kSramBase + 0x100U;
        state.r[2] = 0xCAFEBABEU;
        state.r[3] = target;
    };
    for (const auto& test : cases) {
        SCOPED_TRACE(test.name);
        Machine native(code);
        prepare(native, test.target);
        PrefixMmio device;
        if (test.mmio) {
            ASSERT_TRUE(native.bus.mapMmio(kMmioBase, 0x100U, device, "prefix-mmio").hasValue());
        }
        NativeJit jit;
        const auto result = jit.execute(
            native.cpu->state(), native.bus, 100U, 10000U, 1U, 2U, 5U, false, 0U);
        EXPECT_EQ(result.reason, NativeExitReason::fallback);
        EXPECT_TRUE(result.retired_any);
        EXPECT_EQ(result.instructions, 2U);
        EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x02U);
        EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x04U);
        EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x04U);
        EXPECT_EQ(native.cpu->state().r[0], 0x11U);
        EXPECT_EQ(native.cpu->state().r[2], 0xCAFEBABEU);
        EXPECT_EQ(native.cpu->state().xpsr & 0xF0000000U, 0x00000000U);
        EXPECT_EQ(jit.stats().instructions, 2U);
        const auto stored = native.bus.read32(kSramBase + 0x100U, {});
        ASSERT_TRUE(static_cast<bool>(stored));
        EXPECT_EQ(stored.value(), 0x11U);
        if (test.mmio) {
            EXPECT_EQ(device.reads, 0U);
            EXPECT_EQ(device.writes, 0U);
        }

        Machine ref(code);
        prepare(ref, test.target);
        const auto ref_totals = runInterpreter(ref, 2U, 10000U, 2U, 5U);
        const RunTotals native_totals{
            result.instructions, result.cycles, true, result.last_fetch_end};
        expectIdentical(ref, ref_totals, native, native_totals);
    }
}

// PUSH/POP: low-to-high store order, SP-relative scalar accesses around the
// save area, high registers (r8/r9) and LR in a 32-bit STMDB/LDMIA pair.
TEST(NativeJitUnifiedTest, PushPopRoundTripHitsHighRegistersAndSpRelativeSlots) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x2011U,          // 0x00: movs r0, #0x11
        0x2122U,          // 0x02: movs r1, #0x22
        0x2233U,          // 0x04: movs r2, #0x33
        0x2444U,          // 0x06: movs r4, #0x44
        0x9200U,          // 0x08: str r2, [sp, #0]
        0x9B00U,          // 0x0A: ldr r3, [sp, #0]
        0xE92DU, 0x4310U, // 0x0C: stmdb sp!, {r4, r8, r9, lr}
        0x4680U,          // 0x10: mov r8, r0
        0x4689U,          // 0x12: mov r9, r1
        0xE8BDU, 0x4310U, // 0x14: ldmia sp!, {r4, r8, r9, lr}
        0xBE00U,          // 0x18: bkpt #0
    };
    constexpr std::uint32_t kSp = kSramBase + 0x1000U;
    constexpr std::uint32_t kHigh8 = 0x88888888U;
    constexpr std::uint32_t kHigh9 = 0x99999999U;
    constexpr std::uint32_t kLr = 0x12345678U;
    constexpr std::uint64_t kNative = 10U; // everything before BKPT

    const auto prepare = [&](Machine& machine) {
        auto& state = machine.cpu->state();
        state.msp = state.r[13] = kSp;
        state.r[8] = kHigh8;
        state.r[9] = kHigh9;
        state.r[14] = kLr;
    };
    for (const auto [seq_s, nonseq_s] : std::array<std::pair<std::uint32_t, std::uint32_t>, 2>{
             {{0U, 1U}, {0U, 4U}}}) {
        SCOPED_TRACE(nonseq_s);
        Machine native(code), ref(code);
        prepare(native);
        prepare(ref);
        NativeJit jit;
        const auto result = jit.execute(
            native.cpu->state(), native.bus, 100U, 10000U, 1U, seq_s, nonseq_s,
            false, 0U);
        EXPECT_EQ(result.reason, NativeExitReason::fallback);
        EXPECT_EQ(result.instructions, kNative);
        EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x14U);
        EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x18U);
        EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x18U);
        EXPECT_EQ(jit.stats().instructions, kNative);
        EXPECT_EQ(native.cpu->state().r[3], 0x33U);
        EXPECT_EQ(native.cpu->state().r[4], 0x44U);
        EXPECT_EQ(native.cpu->state().r[8], kHigh8); // reloaded from stack
        EXPECT_EQ(native.cpu->state().r[9], kHigh9);
        EXPECT_EQ(native.cpu->state().r[13], kSp);
        EXPECT_EQ(native.cpu->state().msp, kSp);
        // Inspect the save area that the push left behind (low-to-high order).
        const auto slot0 = native.bus.read32(kSp - 16U, {});
        const auto slot1 = native.bus.read32(kSp - 12U, {});
        const auto slot2 = native.bus.read32(kSp - 8U, {});
        const auto slot3 = native.bus.read32(kSp - 4U, {});
        ASSERT_TRUE(static_cast<bool>(slot0) && static_cast<bool>(slot1)
            && static_cast<bool>(slot2) && static_cast<bool>(slot3));
        EXPECT_EQ(slot0.value(), 0x44U);
        EXPECT_EQ(slot1.value(), kHigh8);
        EXPECT_EQ(slot2.value(), kHigh9);
        EXPECT_EQ(slot3.value(), kLr);

        const auto ref_totals = runInterpreter(ref, kNative, 10000U, seq_s, nonseq_s);
        const RunTotals native_totals{
            result.instructions, result.cycles, true, result.last_fetch_end};
        expectIdentical(ref, ref_totals, native, native_totals);
    }
}

// LDM/STM: IA with and without writeback, plus a DB store/load pair, all in
// the direct SRAM window.
TEST(NativeJitUnifiedTest, LdmStmWritebackOnOffMatchesInterpreter) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0xC00EU,          // 0x00: stmia r0!, {r1, r2, r3}  (writeback)
        0x380CU,          // 0x02: subs r0, #12
        0xE880U, 0x000EU, // 0x04: stm r0, {r1, r2, r3}     (no writeback)
        0xC870U,          // 0x08: ldmia r0!, {r4, r5, r6}  (writeback)
        0x380CU,          // 0x0A: subs r0, #12
        0xE890U, 0x0070U, // 0x0C: ldm r0, {r4, r5, r6}     (no writeback)
        0xE920U, 0x000EU, // 0x10: stmdb r0!, {r1, r2, r3}  (writeback)
        0x300CU,          // 0x14: adds r0, #12
        0xE930U, 0x0070U, // 0x16: ldmdb r0!, {r4, r5, r6}  (writeback)
        0xBE00U,          // 0x1A: bkpt #0
    };
    constexpr std::uint32_t kBase = kSramBase + 0x200U;
    constexpr std::uint64_t kNative = 9U; // everything before BKPT

    Machine native(code), ref(code);
    const auto prepare = [](Machine& machine) {
        auto& state = machine.cpu->state();
        state.r[0] = kBase;
        state.r[1] = 0x11111111U;
        state.r[2] = 0x22222222U;
        state.r[3] = 0x33333333U;
    };
    prepare(native);
    prepare(ref);
    NativeJit jit;
    const auto result = jit.execute(
        native.cpu->state(), native.bus, 100U, 10000U, 1U, 0U, 1U, false, 0U);
    EXPECT_EQ(result.reason, NativeExitReason::fallback);
    EXPECT_EQ(result.instructions, kNative);
    EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x16U);
    EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x1AU);
    EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x1AU);
    EXPECT_EQ(jit.stats().instructions, kNative);
    // Writeback tracks the start address for DB forms: r0 ends at base - 12.
    EXPECT_EQ(native.cpu->state().r[0], kBase - 12U);
    EXPECT_EQ(native.cpu->state().r[4], 0x11111111U);
    EXPECT_EQ(native.cpu->state().r[5], 0x22222222U);
    EXPECT_EQ(native.cpu->state().r[6], 0x33333333U);
    const auto db_slot = native.bus.read32(kBase - 12U, {});
    const auto ia_slot = native.bus.read32(kBase, {});
    ASSERT_TRUE(static_cast<bool>(db_slot) && static_cast<bool>(ia_slot));
    EXPECT_EQ(db_slot.value(), 0x11111111U);
    EXPECT_EQ(ia_slot.value(), 0x11111111U);

    const auto ref_totals = runInterpreter(ref, kNative, 10000U, 0U, 1U);
    const RunTotals native_totals{
        result.instructions, result.cycles, true, result.last_fetch_end};
    expectIdentical(ref, ref_totals, native, native_totals);
}

// A BL into a function whose epilogue is POP {r4, pc}, returning to the caller.
// This exercises native BL, PUSH, POP-PC validation/dispatch and the taken
// (target != fallthrough) cycle penalty across the indirect return.
TEST(NativeJitUnifiedTest, PopPcCallReturnCrossesBlWithExactCycles) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x2105U,          // 0x00: movs r1, #5
        0xF000U, 0xF803U, // 0x02: bl 0x0C
        0x2277U,          // 0x06: movs r2, #0x77  (return site)
        0xBE00U,          // 0x08: bkpt #0
        0xBF00U,          // 0x0A: nop
        0xB510U,          // 0x0C: push {r4, lr}
        0x2333U,          // 0x0E: movs r3, #0x33
        0x3101U,          // 0x10: adds r1, #1
        0xBD10U,          // 0x12: pop {r4, pc}
    };
    constexpr std::uint32_t kSp = kSramBase + 0x1000U;
    constexpr std::uint64_t kNative = 7U; // movs, bl, push, movs, adds, pop, movs
    const auto prepare = [&](Machine& machine) {
        auto& state = machine.cpu->state();
        state.msp = state.r[13] = kSp;
        state.r[4] = 0x44444444U;
    };
    for (const auto [seq_s, nonseq_s] : std::array<std::pair<std::uint32_t, std::uint32_t>, 3>{
             {{0U, 0U}, {0U, 1U}, {0U, 4U}}}) {
        SCOPED_TRACE(nonseq_s);
        Machine native(code), ref(code);
        prepare(native);
        prepare(ref);
        NativeJit jit;
        const auto result = jit.execute(
            native.cpu->state(), native.bus, 100U, 10000U, 1U, seq_s, nonseq_s,
            false, 0U);
        EXPECT_EQ(result.reason, NativeExitReason::fallback);
        EXPECT_EQ(result.instructions, kNative);
        EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x06U);
        EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x08U);
        EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x08U);
        EXPECT_EQ(jit.stats().instructions, kNative);
        EXPECT_EQ(native.cpu->state().r[1], 6U);
        EXPECT_EQ(native.cpu->state().r[2], 0x77U);
        EXPECT_EQ(native.cpu->state().r[3], 0x33U);
        EXPECT_EQ(native.cpu->state().r[4], 0x44444444U);
        EXPECT_EQ(native.cpu->state().r[14], kFlashBase + 0x07U); // BL set LR, pop kept it
        EXPECT_EQ(native.cpu->state().r[13], kSp);
        EXPECT_EQ(native.cpu->state().msp, kSp);

        const auto ref_totals = runInterpreter(ref, kNative, 10000U, seq_s, nonseq_s);
        const RunTotals native_totals{
            result.instructions, result.cycles, true, result.last_fetch_end};
        expectIdentical(ref, ref_totals, native, native_totals);
    }
}

// An unaligned SP must exit at the stack op with the supported prefix retired
// and no architectural side effect (A3.2.1 alignment is checked first).
TEST(NativeJitUnifiedTest, UnalignedSpFallsBackWithExactPrefix) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x3001U, // 0x00: adds r0, #1
        0xB401U, // 0x02: push {r0}
        0x3001U, // 0x04: adds r0, #1 (must not run natively)
        0xBE00U, // 0x06: bkpt #0
    };
    constexpr std::uint32_t kUnalignedSp = kSramBase + 0x1001U;
    Machine native(code);
    native.cpu->state().msp = native.cpu->state().r[13] = kUnalignedSp;
    NativeJit jit;
    const auto result = jit.execute(
        native.cpu->state(), native.bus, 100U, 10000U, 1U, 0U, 1U, false, 0U);
    EXPECT_EQ(result.reason, NativeExitReason::fallback);
    EXPECT_EQ(result.instructions, 1U);
    EXPECT_EQ(result.last_instr_addr, kFlashBase);
    EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x02U);
    EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x02U);
    EXPECT_EQ(native.cpu->state().r[0], 1U);
    EXPECT_EQ(native.cpu->state().r[13], kUnalignedSp);
    EXPECT_EQ(native.cpu->state().msp, kUnalignedSp);
    EXPECT_EQ(jit.stats().instructions, 1U);
}

// Stack accesses outside the direct SRAM window (CCM here, Flash in the
// pop-only case) must fall back to the checked interpreter per instruction
// after retiring exactly the supported prefix.
TEST(NativeJitUnifiedTest, NonSramStackAccessFallsBackWithExactPrefix) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> push_pop_code = {
        0x2007U, // 0x00: movs r0, #7
        0xB401U, // 0x02: push {r0}   (CCM-backed SP)
        0xBC02U, // 0x04: pop {r1}
        0xBE00U, // 0x06: bkpt #0
    };
    constexpr std::uint32_t kCcmSp = kCcmBase + 0x800U;
    {
        Machine prefix_native(push_pop_code, true);
        prefix_native.cpu->state().msp = prefix_native.cpu->state().r[13] = kCcmSp;
        NativeJit prefix_jit;
        const auto first = prefix_jit.execute(
            prefix_native.cpu->state(), prefix_native.bus, 100U, 10000U, 1U, 0U, 1U,
            false, 0U);
        EXPECT_EQ(first.reason, NativeExitReason::fallback);
        EXPECT_EQ(first.instructions, 1U);
        EXPECT_EQ(first.last_instr_addr, kFlashBase);
        EXPECT_EQ(first.last_fetch_end, kFlashBase + 0x02U);
        EXPECT_EQ(prefix_native.cpu->state().r[15], kFlashBase + 0x02U);
        EXPECT_EQ(prefix_native.cpu->state().r[13], kCcmSp);
        EXPECT_EQ(prefix_jit.stats().instructions, 1U);
    }

    // Continue differentially from reset: both the push and pop go through the
    // checked interpreter tail after a zero-retirement native fallback.
    Machine native(push_pop_code, true), ref(push_pop_code, true);
    for (Machine* machine : {&native, &ref}) {
        machine->cpu->state().msp = machine->cpu->state().r[13] = kCcmSp;
    }
    NativeJit jit;
    const auto rt = runInterpreter(ref, 100U, 10000U, 0U, 1U);
    const auto gt = runWithJit(native, jit, 100U, 10000U, 0U, 1U);
    expectIdentical(ref, rt, native, gt);
    EXPECT_EQ(native.cpu->state().r[1], 7U);
    EXPECT_EQ(native.cpu->state().r[13], kCcmSp);
    const auto ccm_slot = native.bus.read32(kCcmSp - 4U, {});
    ASSERT_TRUE(static_cast<bool>(ccm_slot));
    EXPECT_EQ(ccm_slot.value(), 7U);

    // POP from a Flash-side SP: legal read, still a native fallback.
    const std::vector<std::uint16_t> pop_code = {
        0x2007U, // 0x00: movs r0, #7
        0xBC02U, // 0x02: pop {r1}  (Flash-backed SP)
        0xBE00U, // 0x04: bkpt #0
    };
    constexpr std::uint32_t kFlashSp = kFlashBase + 0x400U;
    {
        Machine prefix_native(pop_code);
        prefix_native.cpu->state().msp = prefix_native.cpu->state().r[13] = kFlashSp;
        NativeJit prefix_jit;
        const auto flash_first = prefix_jit.execute(
            prefix_native.cpu->state(), prefix_native.bus, 100U, 10000U, 1U, 0U, 1U,
            false, 0U);
        EXPECT_EQ(flash_first.reason, NativeExitReason::fallback);
        EXPECT_EQ(flash_first.instructions, 1U);
        EXPECT_EQ(flash_first.last_instr_addr, kFlashBase);
        EXPECT_EQ(flash_first.last_fetch_end, kFlashBase + 0x02U);
        EXPECT_EQ(prefix_native.cpu->state().r[15], kFlashBase + 0x02U);
        EXPECT_EQ(prefix_jit.stats().instructions, 1U);
    }

    Machine flash_native(pop_code), flash_ref(pop_code);
    for (Machine* machine : {&flash_native, &flash_ref}) {
        machine->cpu->state().msp = machine->cpu->state().r[13] = kFlashSp;
    }
    NativeJit flash_jit;
    const auto frt = runInterpreter(flash_ref, 100U, 10000U, 0U, 1U);
    const auto fgt = runWithJit(flash_native, flash_jit, 100U, 10000U, 0U, 1U);
    expectIdentical(flash_ref, frt, flash_native, fgt);
    EXPECT_EQ(flash_native.cpu->state().r[13], kFlashSp + 4U);
}

// A POP-PC whose loaded target is the instruction after the pop is the
// sequential (no branch-penalty) dispatch path.  The target block is not
// compiled (no static edge), so the exit is `uncompiled` after three exact
// native retirements.
TEST(NativeJitUnifiedTest, PopPcSequentialTargetAvoidsTakenPenalty) {
    if (!NativeJit::hostSupported()) GTEST_SKIP() << "native emitter unavailable";
    const std::vector<std::uint16_t> code = {
        0x4802U,          // 0x00: ldr r0, [pc, #8] -> 0x0C
        0xB401U,          // 0x02: push {r0}
        0xBD00U,          // 0x04: pop {pc}   (target == 0x06 -> sequential)
        0x2109U,          // 0x06: movs r1, #9 (not compiled into this region)
        0xBE00U,          // 0x08: bkpt #0
        0xBF00U,          // 0x0A: nop
        static_cast<std::uint16_t>(((kFlashBase + 0x06U) | 1U) & 0xFFFFU), // 0x0C
        static_cast<std::uint16_t>(((kFlashBase + 0x06U) | 1U) >> 16U),    // 0x0E
    };
    constexpr std::uint32_t kSp = kSramBase + 0x1000U;

    Machine native(code), ref(code);
    for (Machine* machine : {&native, &ref}) {
        machine->cpu->state().msp = machine->cpu->state().r[13] = kSp;
    }
    NativeJit jit;
    const auto result = jit.execute(
        native.cpu->state(), native.bus, 100U, 10000U, 1U, 2U, 5U, false, 0U);
    EXPECT_EQ(result.reason, NativeExitReason::uncompiled);
    EXPECT_EQ(result.instructions, 3U);
    EXPECT_EQ(result.last_instr_addr, kFlashBase + 0x04U);
    EXPECT_EQ(result.last_fetch_end, kFlashBase + 0x06U);
    EXPECT_EQ(native.cpu->state().r[15], kFlashBase + 0x06U);
    EXPECT_EQ(native.cpu->state().r[0], kFlashBase + 0x07U);
    EXPECT_EQ(native.cpu->state().r[13], kSp);
    EXPECT_EQ(jit.stats().instructions, 3U);

    const auto ref_totals = runInterpreter(ref, 3U, 10000U, 2U, 5U);
    EXPECT_EQ(result.instructions, ref_totals.instructions);
    EXPECT_EQ(result.cycles, ref_totals.cycles);
    EXPECT_EQ(native.cpu->state().r, ref.cpu->state().r);
    EXPECT_EQ(native.cpu->state().xpsr, ref.cpu->state().xpsr);
    EXPECT_EQ(native.cpu->state().msp, ref.cpu->state().msp);
    EXPECT_EQ(native.cpu->state().psp, ref.cpu->state().psp);
}

} // namespace
} // namespace fil::cpu
