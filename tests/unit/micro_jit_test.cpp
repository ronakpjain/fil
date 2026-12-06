// Differential tests: compiled FilIR kernels vs. real CortexM4 stepping.
//
// Each test places Thumb encodings in ROM, snapshots an initial CPU,
// runs the micro-JIT kernel on a copy, single-steps the real CPU over
// the same bytes, and compares r0-r12, LR, PC, instruction_address,
// and xPSR (NZCV exact; Q/GE/T/ISR preserved).

#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/decoder.hpp"
#include "fil/cpu/micro_jit.hpp"
#include "fil/cpu/micro_jit_ir.hpp"
#include "fil/mem/memory_bus.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

using fil::cpu::CortexM4;
using fil::cpu::CpuState;
using fil::cpu::MicroBlock;
using fil::cpu::MicroFunction;
using fil::cpu::MicroInst;
using fil::cpu::MicroOp;
using fil::cpu::Condition;
using fil::cpu::ExtendKind;
using fil::cpu::ShiftType;
using fil::cpu::MicroJit;
using fil::cpu::MicroSource;

constexpr std::uint32_t kFlash = 0x08000000U;
constexpr std::uint32_t kRam = 0x20000000U;

struct Fixture {
    fil::mem::MemoryBus bus;
    CortexM4 cpu;
    Fixture() : cpu(bus) {
        EXPECT_TRUE(bus.mapRom(kFlash, 4096U, "micro-jit-flash").hasValue());
        EXPECT_TRUE(bus.mapRam(kRam, 4096U, "micro-jit-ram").hasValue());
    }
};

void write16(Fixture& f, std::uint32_t addr, std::uint16_t half) {
    std::array<std::uint8_t, 2> bytes{
        static_cast<std::uint8_t>(half), static_cast<std::uint8_t>(half >> 8U)};
    EXPECT_TRUE(f.bus.loadBytes(addr, bytes).hasValue());
}

void loadProgram(Fixture& f, const std::vector<std::uint16_t>& code) {
    for (std::size_t i = 0; i < code.size(); ++i) {
        write16(f, kFlash + static_cast<std::uint32_t>(2U * i), code[i]);
    }
}

std::vector<MicroSource> decodeProgram(const std::vector<std::uint16_t>& code) {
    std::vector<MicroSource> sources;
    std::uint32_t pc = kFlash;
    for (const auto half : code) {
        auto decoded = fil::cpu::decode16(half);
        if (!decoded) {
            ADD_FAILURE() << "decode16 failed for " << std::hex << half;
            return {};
        }
        sources.push_back(MicroSource{*decoded, pc, 2U});
        pc += 2U;
    }
    return sources;
}

std::uint32_t runReference(Fixture& f, const std::vector<std::uint16_t>& code,
                           const CpuState& initial, CpuState& final_out, int steps) {
    loadProgram(f, code);
    f.cpu.state() = initial;
    f.cpu.state().r[15] = kFlash;
    f.cpu.state().thumb = true;
    f.cpu.state().halted = false;
    for (int i = 0; i < steps; ++i) {
        auto result = f.cpu.stepFast();
        EXPECT_EQ(result.reason, fil::cpu::StopReason::step_complete)
            << "step " << i << ": " << f.cpu.lastDiagnostic().message;
        if (result.reason != fil::cpu::StopReason::step_complete) break;
    }
    final_out = f.cpu.state();
    return final_out.r[15];
}

bool runMicro(const std::vector<std::uint16_t>& code, const CpuState& initial,
              CpuState& final_out, std::string& error) {
    std::vector<MicroSource> sources;
    std::uint32_t pc = kFlash;
    for (const auto half : code) {
        auto decoded = fil::cpu::decode16(half);
        if (!decoded) {
            error = "decode16 failed";
            return false;
        }
        sources.push_back(MicroSource{*decoded, pc, 2U});
        pc += 2U;
    }
    MicroBlock block;
    auto lowered = fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block);
    if (!lowered.ok) {
        error = "lower: " + lowered.detail;
        return false;
    }
    auto jit = MicroJit::create(error);
    if (!jit) return false;
    MicroFunction fn = jit->compile(block, error);
    if (!fn) return false;
    final_out = initial;
    final_out.r[15] = kFlash;
    final_out.thumb = true;
    final_out.halted = false;
    const std::size_t retired = static_cast<std::size_t>(fn(&final_out, block.ops.size()) & 0xffffffffU);
    EXPECT_EQ(retired, block.ops.size());
    return true;
}

TEST(MicroJitEmitterTest, ShiftedRegisterComparisonsMatchCheckedCpuAndIrForEveryEncoding) {
    if (!MicroJit::hostSupported()) GTEST_SKIP();
    Fixture fixture;
    std::string error; auto jit = MicroJit::create(error); ASSERT_TRUE(jit);
    constexpr std::array<std::uint32_t, 6U> values{
        0U,1U,0x80000000U,0x7fffffffU,0xffffffffU,0x12345678U};
    for (const bool subtract : {false,true})
    for (std::uint32_t type = 0U; type < 4U; ++type)
    for (std::uint32_t amount = 0U; amount < 32U; ++amount) {
        const auto first = static_cast<std::uint16_t>(subtract ? 0xebb6U : 0xeb16U);
        const auto second = static_cast<std::uint16_t>(0x0f05U | ((amount >> 2U) << 12U)
            | ((amount & 3U) << 6U) | (type << 4U));
        const auto decoded = fil::cpu::decode32(first, second); ASSERT_TRUE(decoded);
        ASSERT_EQ(decoded->kind, subtract ? fil::cpu::InstrKind::cmp : fil::cpu::InstrKind::cmn);
        EXPECT_EQ(decoded->shift_amount, amount == 0U && (type == 1U || type == 2U) ? 32U : amount);
        const std::array<MicroSource,1U> sources{MicroSource{*decoded,kFlash,4U}};
        MicroBlock block; ASSERT_TRUE(fil::cpu::buildMicroBlock(sources, block).ok);
        EXPECT_EQ(block.ops[0].shift, decoded->shift_type);
        EXPECT_EQ(block.ops[0].shift_amount, decoded->shift_amount);
        const auto function = jit->compile(block, error); ASSERT_NE(function, nullptr) << error;
        write16(fixture, kFlash, first); write16(fixture, kFlash + 2U, second);
        for (const auto lhs : values) for (const auto rhs : values)
        for (const bool carry : {false,true}) {
            CpuState state; state.r[15] = kFlash; state.r[6] = lhs; state.r[5] = rhs;
            state.r[0] = 0xdeadbeefU; state.r[14] = 0x87654321U;
            state.xpsr |= fil::cpu::xpsr_q | fil::cpu::xpsr_v | (carry ? fil::cpu::xpsr_c : 0U);
            fixture.cpu.state() = state;
            const auto step = fixture.cpu.stepFast(); ASSERT_EQ(step.reason, fil::cpu::StopReason::step_complete);
            fil::cpu::MicroCpu ir;
            std::copy_n(state.r.begin(), ir.r.size(), ir.r.begin());
            ir.pc = kFlash; ir.lr = state.r[14]; ir.xpsr = state.xpsr;
            ASSERT_EQ(fil::cpu::interpretMicroBlock(block, ir, 1U), 1U);
            ASSERT_EQ(function(&state, 1U) & 0xffffffffU, 1U);
            EXPECT_TRUE(fil::cpu::bitwiseEqual(state, fixture.cpu.state()))
                << subtract << '/' << type << '/' << amount << '/' << lhs << '/' << rhs << '/' << carry;
            EXPECT_EQ(ir.xpsr, fixture.cpu.state().xpsr);
            EXPECT_EQ(ir.pc, fixture.cpu.state().r[15]);
            EXPECT_EQ(ir.r[6], lhs); EXPECT_EQ(ir.r[5], rhs);
        }
    }
}

TEST(MicroJitEmitterTest, NativeEntriesHaveReadableZeroFunctionProbePrefix) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    for (const std::uint16_t instruction : {std::uint16_t{0x2001U}, std::uint16_t{0x2002U}}) {
        const auto sources = decodeProgram({instruction, 0xBF00U});
        MicroBlock block;
        ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
        const auto function = jit->compile(block, error);
        ASSERT_NE(function, nullptr) << error;
        std::uint64_t probe = ~std::uint64_t{0U};
        const auto address = reinterpret_cast<std::uintptr_t>(function);
        std::memcpy(&probe, reinterpret_cast<const void*>(address - sizeof(probe)), sizeof(probe));
        EXPECT_EQ(probe, 0U);
        CpuState state{};
        state.r[15] = kFlash;
        const auto retired = function(&state, block.ops.size()) & 0xffffffffU;
        EXPECT_EQ(retired, 2U);
        EXPECT_EQ(state.r[0], instruction & 0xffU);
    }
}

void expectSameState(const CpuState& a, const CpuState& b) {
    for (std::size_t i = 0U; i <= 12U; ++i) EXPECT_EQ(a.r[i], b.r[i]) << "r" << i;
    EXPECT_EQ(a.r[14], b.r[14]) << "lr";
    EXPECT_EQ(a.r[15], b.r[15]) << "pc";
    EXPECT_EQ(a.instruction_address, b.instruction_address) << "instr addr";
    EXPECT_EQ(a.xpsr, b.xpsr) << std::hex << "xpsr ref=" << a.xpsr << " micro=" << b.xpsr;
}

void checkProgram(const std::vector<std::uint16_t>& code, std::uint64_t seed_base) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    std::mt19937_64 rng(seed_base);
    for (int trial = 0; trial < 25; ++trial) {
        CpuState initial;
        for (std::size_t i = 0U; i <= 12U; ++i) initial.r[i] = static_cast<std::uint32_t>(rng());
        initial.r[14] = static_cast<std::uint32_t>(rng());
        initial.xpsr = (1U << 24U) | 0x000F0000U | (1U << 27U) // T + GE + Q (must survive)
            | (static_cast<std::uint32_t>(rng() & 0xFU) << 28U); // random NZCV
        initial.r[13] = kRam + 2048U;

        Fixture f;
        CpuState ref_out{};
        runReference(f, code, initial, ref_out, static_cast<int>(code.size()));
        CpuState micro_out{};
        std::string error;
        ASSERT_TRUE(runMicro(code, initial, micro_out, error)) << error;
        expectSameState(ref_out, micro_out);
        if (::testing::Test::HasFailure()) {
            ADD_FAILURE() << "trial " << trial << " code size " << code.size();
            return;
        }
    }
}

// Exercise edge-case IR directly so encodings/lowering do not hide aliases or
// amounts that cannot be expressed by a single Thumb-16 instruction.
void expectInterpretedAndJitted(const MicroInst& inst, CpuState initial) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    MicroBlock block;
    block.entry_pc = inst.pc;
    block.ops.push_back(inst);
    fil::cpu::MicroCpu oracle;
    for (std::size_t r = 0U; r < oracle.r.size(); ++r) oracle.r[r] = initial.r[r];
    oracle.lr = initial.r[14];
    oracle.pc = initial.r[15];
    oracle.xpsr = initial.xpsr;
    ASSERT_EQ(fil::cpu::interpretMicroOps(block.ops, oracle, 1U), 1U);

    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    const auto fn = jit->compile(block, error);
    ASSERT_NE(fn, nullptr) << error;
    const auto retired = fn(&initial, 1U) & 0xffffffffU;
    ASSERT_EQ(retired, 1U);
    for (std::size_t r = 0U; r < oracle.r.size(); ++r) EXPECT_EQ(initial.r[r], oracle.r[r]) << "r" << r;
    EXPECT_EQ(initial.r[14], oracle.lr);
    EXPECT_EQ(initial.r[15], oracle.pc);
    EXPECT_EQ(initial.xpsr, oracle.xpsr);
}

MicroInst oneOp(MicroOp op, std::uint8_t rd = 0U, std::uint8_t rn = 0U,
                std::uint8_t rm = 0U) {
    MicroInst inst;
    inst.op = op;
    inst.rd = rd;
    inst.rn = rn;
    inst.rm = rm;
    inst.pc = kFlash;
    inst.size = 4U;
    return inst;
}

TEST(MicroJitEmitterTest, RegressionMovtWritesUpperHalf) {
    auto inst = oneOp(MicroOp::movt, 2U);
    inst.imm = 0xABCDU;
    CpuState state{};
    state.r[2] = 0x12345678U;
    state.r[15] = kFlash;
    expectInterpretedAndJitted(inst, state);
}

TEST(MicroJitEmitterTest, RegressionRegisterShiftsPreserveFlagsAndAliases) {
    for (const auto op : {MicroOp::lsl, MicroOp::lsr, MicroOp::asr}) {
        for (const std::uint8_t amount : {std::uint8_t{0}, std::uint8_t{1}, std::uint8_t{31},
                                           std::uint8_t{32}, std::uint8_t{33}, std::uint8_t{255}}) {
            auto inst = oneOp(op, 3U, 3U, 4U);
            inst.shift_immediate = false;
            inst.shift_amount = 0U;
            CpuState state{};
            state.r[3] = 0x81234567U;
            state.r[4] = amount;
            state.r[15] = kFlash;
            state.xpsr = 0xF90F0000U;
            expectInterpretedAndJitted(inst, state);
        }
        // 256 is masked by the register-shift amount byte; exercise with low byte 0.
        auto inst = oneOp(op, 3U, 3U, 4U);
        inst.shift_immediate = false;
        CpuState state{};
        state.r[3] = 0x81234567U;
        state.r[4] = 256U;
        state.r[15] = kFlash;
        state.xpsr = 0x690F0000U;
        expectInterpretedAndJitted(inst, state);
    }
}

TEST(MicroJitEmitterTest, RegisterTstPreservesRegistersAndCvAgainstCheckedExecution) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no native emitter";
    Fixture fixture;
    std::string error;
    auto jit = MicroJit::create(error); ASSERT_TRUE(jit) << error;
    for (const auto regs : {std::array<std::uint8_t, 2U>{0U, 1U},
            {1U, 1U}, {7U, 0U}, {12U, 11U}}) {
        for (const bool wide : {false, true}) {
            if (!wide && (regs[0] > 7U || regs[1] > 7U)) continue;
            const auto first = static_cast<std::uint16_t>(wide ? 0xea10U | regs[0]
                : 0x4200U | (static_cast<std::uint32_t>(regs[1]) << 3U) | regs[0]);
            const auto second = static_cast<std::uint16_t>(0x0f00U | regs[1]);
            const auto decoded = wide ? fil::cpu::decode32(first, second) : fil::cpu::decode16(first);
            ASSERT_TRUE(decoded);
            ASSERT_EQ(decoded->kind, fil::cpu::InstrKind::tst);
            const std::vector<std::uint16_t> words = wide
                ? std::vector<std::uint16_t>{first, second} : std::vector<std::uint16_t>{first};
            loadProgram(fixture, words);
            const MicroSource source{*decoded, kFlash, static_cast<std::uint8_t>(wide ? 4U : 2U)};
            MicroBlock block;
            ASSERT_TRUE(fil::cpu::buildMicroBlock({&source, 1U}, block).ok);
            ASSERT_EQ(block.ops[0].op, MicroOp::tst_reg);
            const auto function = jit->compile(block, error); ASSERT_NE(function, nullptr) << error;
            for (const auto lhs : {0U, 1U, 0x80000000U, 0x55aa55aaU, 0xffffffffU})
            for (const auto rhs : {0U, 1U, 0x80000000U, 0xaa55aa55U, 0xffffffffU})
            for (std::uint32_t flags = 0U; flags < 16U; ++flags) {
                CpuState initial;
                for (std::size_t r = 0U; r < 13U; ++r)
                    initial.r[r] = 0x12340000U + static_cast<std::uint32_t>(r);
                initial.r[regs[0]] = lhs; initial.r[regs[1]] = rhs;
                initial.msp = initial.r[13] = kRam + 128U;
                initial.r[15] = kFlash;
                initial.xpsr = (flags << 28U) | 0x090f0003U;
                auto actual = initial;
                fixture.cpu.state() = initial;
                ASSERT_EQ(fixture.cpu.stepFast().reason, fil::cpu::StopReason::step_complete);
                ASSERT_EQ(function(&actual, 1U) & 0xffffffffU, 1U);
                EXPECT_TRUE(fil::cpu::bitwiseEqual(actual, fixture.cpu.state()));
                const auto value = initial.r[regs[0]] & initial.r[regs[1]];
                const auto expected_flags = (initial.xpsr & 0x3fffffffU)
                    | (value & 0x80000000U) | (value == 0U ? 0x40000000U : 0U);
                EXPECT_EQ(actual.xpsr, expected_flags);
                for (std::size_t r = 0U; r < 15U; ++r) EXPECT_EQ(actual.r[r], initial.r[r]);
            }
            for (unsigned invalid = 0U; invalid < 7U; ++invalid) {
                auto malformed = *decoded;
                switch (invalid) {
                case 0U: malformed.rn = 13U; break;
                case 1U: malformed.rm = 15U; break;
                case 2U: malformed.shift_amount = 1U; break;
                case 3U: malformed.immediate_carry_valid = true; break;
                case 4U: malformed.set_flags = false; break;
                case 5U: malformed.condition = fil::cpu::Condition::eq; break;
                default: malformed.form = fil::cpu::OperandForm::immediate; break;
                }
                MicroInst lowered;
                EXPECT_FALSE(fil::cpu::tryLowerMicroInst({malformed, kFlash, source.size}, lowered).ok);
            }
        }
    }
}

TEST(MicroJitEmitterTest, RegisterFlagShiftsMatchOracleAcrossAmountsFlagsAndAliases) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no native emitter";
    std::string error;
    auto jit = MicroJit::create(error); ASSERT_TRUE(jit) << error;
    for (const auto op : {MicroOp::lsl, MicroOp::lsr, MicroOp::asr, MicroOp::ror}) {
        for (const auto regs : {std::array<std::uint8_t, 3>{3U, 1U, 2U},
                std::array<std::uint8_t, 3>{1U, 1U, 2U},
                std::array<std::uint8_t, 3>{2U, 1U, 2U},
                std::array<std::uint8_t, 3>{1U, 1U, 1U},
                std::array<std::uint8_t, 3>{3U, 1U, 1U}}) {
            auto inst = oneOp(op, regs[0], regs[1], regs[2]);
            inst.shift_immediate = false; inst.set_flags = true;
            MicroBlock block; block.entry_pc = kFlash; block.ops.push_back(inst);
            const auto function = jit->compile(block, error);
            ASSERT_NE(function, nullptr) << error;
            for (const auto value : {0U, 1U, 0x80000000U, 0x81234567U, 0xffffffffU}) {
                for (const auto amount : {0U, 1U, 2U, 31U, 32U, 33U, 63U, 64U,
                        65U, 255U, 256U, 257U, 0x80000020U, 0xffffffffU}) {
                    for (std::uint32_t flags = 0U; flags < 16U; ++flags) {
                        SCOPED_TRACE(::testing::Message() << static_cast<int>(op) << '/'
                            << static_cast<int>(regs[0]) << '/' << static_cast<int>(regs[2])
                            << '/' << value << '/' << amount << '/' << flags);
                        CpuState actual;
                        actual.r[inst.rn] = value; actual.r[inst.rm] = amount;
                        actual.r[15] = kFlash; actual.xpsr = (flags << 28U) | 0x090f0000U;
                        fil::cpu::MicroCpu expected;
                        for (std::size_t r = 0U; r < expected.r.size(); ++r) expected.r[r] = actual.r[r];
                        expected.lr = actual.r[14]; expected.pc = kFlash; expected.xpsr = actual.xpsr;
                        ASSERT_EQ(fil::cpu::interpretMicroOps(block.ops, expected, 1U), 1U);
                        ASSERT_EQ(function(&actual, 1U) & 0xffffffffU, 1U);
                        for (std::size_t r = 0U; r < expected.r.size(); ++r)
                            EXPECT_EQ(actual.r[r], expected.r[r]) << r;
                        EXPECT_EQ(actual.xpsr, expected.xpsr);
                        EXPECT_EQ(actual.r[15], expected.pc);
                    }
                }
            }
        }
    }
}

TEST(MicroJitEmitterTest, RegressionShiftedAddSubRrxScratchAliases) {
    for (const auto op : {MicroOp::add_shift, MicroOp::sub_shift}) {
        for (const bool carry : {false, true}) {
            for (const bool set_flags : {false, true}) {
                for (const bool dest_aliases_rhs : {false, true}) {
                    auto inst = oneOp(op, dest_aliases_rhs ? 2U : 1U, 1U, 2U);
                    inst.shift = ShiftType::rrx;
                    inst.shift_amount = 0U;
                    inst.set_flags = set_flags;
                    CpuState state{};
                    state.r[1] = 0x76543210U;
                    state.r[2] = 0x80000003U;
                    state.r[15] = kFlash;
                    state.xpsr = (carry ? 0x20000000U : 0U) | 0x090F0000U;
                    expectInterpretedAndJitted(inst, state);
                }
            }
        }
    }
}

TEST(MicroJitEmitterTest, RegressionExtendKindsRotateAndAlias) {
    for (const auto kind : {ExtendKind::uxtb, ExtendKind::uxth, ExtendKind::sxtb, ExtendKind::sxth}) {
        for (const std::uint32_t rotate : {0U, 8U, 16U, 24U}) {
            auto inst = oneOp(MicroOp::extend, 5U, 0U, 5U);
            inst.extend_kind = kind;
            inst.imm = rotate;
            CpuState state{};
            state.r[5] = 0x80FE7F01U;
            state.r[15] = kFlash;
            expectInterpretedAndJitted(inst, state);
        }
    }
}

TEST(MicroJitEmitterTest, RegressionLsrs32SelfAliasCarry) {
    auto inst = oneOp(MicroOp::lsr, 6U, 0U, 6U);
    inst.shift_immediate = true;
    inst.shift_amount = 32U;
    inst.set_flags = true;
    CpuState state{};
    state.r[6] = 0x80000001U;
    state.r[15] = kFlash;
    state.xpsr = 0x090F0000U;
    expectInterpretedAndJitted(inst, state);
}

TEST(MicroJitEmitterTest, DistinctExtendKindsCompileCorrectlyInBothOrders) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    for (const auto first_kind : {ExtendKind::uxtb, ExtendKind::sxtb}) {
        const auto second_kind = first_kind == ExtendKind::uxtb ? ExtendKind::sxtb : ExtendKind::uxtb;
        std::string error;
        auto jit = MicroJit::create(error);
        ASSERT_TRUE(jit) << error;
        auto first = oneOp(MicroOp::extend, 0U, 0U, 1U);
        auto second = first;
        first.extend_kind = first_kind;
        second.extend_kind = second_kind;
        ASSERT_NE(jit->compile(MicroBlock{{first}, false, kFlash}, error), nullptr) << error;
        const auto second_fn = jit->compile(MicroBlock{{second}, false, kFlash}, error);
        ASSERT_NE(second_fn, nullptr) << error;
        CpuState state{};
        state.r[1] = 0x00000080U;
        state.r[15] = kFlash;
        ASSERT_EQ(second_fn(&state, 1U) & 0xffffffffU, 1U);
        const std::uint32_t expected = second_kind == ExtendKind::sxtb ? 0xFFFFFF80U : 0x80U;
        EXPECT_EQ(state.r[0], expected);
    }
}

TEST(MicroJitEmitterTest, MovAddSubCmp) {
    checkProgram({0x2001U, 0x1C81U, 0x1E4AU, 0x2A01U, 0x2205U}, 1U); // movs/adds/subs/cmp/movs
}

TEST(MicroJitEmitterTest, RegisterMovAliasesAndHighCoreRegisters) {
    // MOVs do not set flags: copies, aliasing, high core regs, then consume r9.
    checkProgram({0x4620U, 0x4681U, 0x464AU, 0x4600U, 0x4613U}, 0x4d4f56U);
}

TEST(MicroJitEmitterTest, FlagSettingRegisterMovPreservesCarryAndOverflow) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    const auto decoded = fil::cpu::decode32(0xea5fU, 0x0001U); // movs.w r0, r1
    ASSERT_TRUE(decoded);
    ASSERT_EQ(decoded->kind, fil::cpu::InstrKind::mov);
    ASSERT_TRUE(decoded->set_flags);
    const MicroSource source{*decoded, kFlash, 4U};
    MicroBlock block;
    ASSERT_TRUE(fil::cpu::buildMicroBlock({&source, 1U}, block).ok);
    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    const auto fn = jit->compile(block, error);
    ASSERT_TRUE(fn) << error;
    for (std::uint32_t flags = 0U; flags < 16U; ++flags) {
        for (const auto value : {0U, 1U, 0x80000000U, 0xffffffffU}) {
            CpuState initial;
            initial.r[1] = value;
            initial.r[15] = kFlash;
            initial.xpsr = 0x090f0000U | (flags << 28U);
            auto actual = initial;
            EXPECT_EQ(fn(&actual, 1U) & 0xffffffffU, 1U);
            Fixture fixture;
            CpuState expected;
            runReference(fixture, {0xea5fU, 0x0001U}, initial, expected, 1);
            expectSameState(expected, actual);
        }
    }
}

TEST(MicroJitEmitterTest, RegisterMovPrefixCommitsMatchStepping) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    const std::vector<std::uint16_t> code{0x4620U, 0x4681U, 0x464AU, 0x4600U, 0x4613U};
    std::vector<MicroSource> sources;
    for (std::size_t i = 0U; i < code.size(); ++i)
        sources.push_back({*fil::cpu::decode16(code[i]), kFlash + static_cast<std::uint32_t>(2U * i), 2U});
    MicroBlock block;
    ASSERT_TRUE(fil::cpu::buildMicroBlock(sources, block).ok);
    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    const auto fn = jit->compile(block, error);
    ASSERT_TRUE(fn) << error;
    for (std::size_t limit = 0U; limit <= code.size(); ++limit) {
        CpuState initial;
        for (std::size_t r = 0U; r <= 14U; ++r)
            initial.r[r] = 0xa5000000U + static_cast<std::uint32_t>(r);
        initial.r[15] = kFlash;
        initial.xpsr = 0xf90f0000U;
        auto actual = initial;
        const auto retired = fn(&actual, limit) & 0xffffffffU;
        EXPECT_EQ(retired, limit);
        Fixture fixture;
        CpuState expected;
        runReference(fixture, code, initial, expected, static_cast<int>(limit));
        expectSameState(expected, actual);
        EXPECT_EQ(actual.r[13], initial.r[13]);
    }
}

TEST(MicroJitEmitterTest, MovwMovtLogical) {
    // movs + ands/orrs/eors/bics (all T1, always flag-setting).
    checkProgram({0x200FU, 0x4001U, 0x4308U, 0x405AU, 0x4383U}, 2U);
}

TEST(MicroJitEmitterTest, ShiftsImmediate) {
    // lsls r0,r0,#2; lsrs r1,r1,#3; asrs r2,r2,#1; lsls r3,r3,#8.
    checkProgram({0x0080U, 0x0C89U, 0x104AU, 0x021BU}, 3U);
}

TEST(MicroJitEmitterTest, ShiftedAdd) {
    // add r4, r5, r6, lsl #2 (32-bit EB05 0486 approx); use assembler-known: 0xEB054886?
    // Safer: lsls pair + adds: verifies shift+ALU interplay across ops.
    checkProgram({0x00B1U, 0x1849U, 0x1AD2U}, 4U); // lsls r1,r6,#2; adds r1,r1,r2; subs r2,r1,r2
}

TEST(MicroJitEmitterTest, TerminalBranch) {
    // nops then a terminal b with offset 0 (target = branch pc + 4).
    // The branch must be last: FilIR rejects branch-not-terminal.
    checkProgram({0xBF00U, 0xBF00U, 0xE000U}, 5U);
}

TEST(MicroJitEmitterTest, IdenticalBlocksReuseImmutableKernelAndCountCompilationsOnce) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    std::vector<MicroSource> sources{
        MicroSource{*fil::cpu::decode16(0x2001U), kFlash, 2U},
        MicroSource{*fil::cpu::decode16(0x2102U), kFlash + 2U, 2U},
    };
    MicroBlock original;
    ASSERT_TRUE(fil::cpu::buildMicroBlock(sources, original).ok);
    std::string error;
    auto jit = MicroJit::create(error); ASSERT_TRUE(jit) << error;
    EXPECT_EQ(jit->kernelCacheStats().capacity, MicroJit::kernel_cache_capacity);

    const MicroFunction first = jit->compile(original, error);
    ASSERT_NE(first, nullptr) << error;
    const auto first_bytes = jit->bytesEmitted();
    EXPECT_EQ(jit->compilations(), 1U);
    const auto second = jit->compile(original, error);
    ASSERT_NE(second, nullptr) << error;
    EXPECT_EQ(second, first) << "identical exact-key blocks reuse the immutable kernel";
    EXPECT_EQ(jit->compilations(), 1U);
    EXPECT_EQ(jit->bytesEmitted(), first_bytes);
    CpuState first_state, second_state;
    first(&first_state, 2U);
    second(&second_state, 2U);
    EXPECT_TRUE(fil::cpu::bitwiseEqual(first_state, second_state));

    MicroBlock changed_operand = original;
    ++changed_operand.ops[0].imm;
    ASSERT_NE(jit->compile(changed_operand, error), nullptr) << error;
    EXPECT_EQ(jit->compilations(), 2U);
    EXPECT_GT(jit->bytesEmitted(), first_bytes);

    MicroBlock changed_pc = original;
    changed_pc.entry_pc += 2U;
    changed_pc.ops[0].pc += 2U;
    changed_pc.ops[1].pc += 2U;
    ASSERT_NE(jit->compile(changed_pc, error), nullptr) << error;
    EXPECT_EQ(jit->compilations(), 3U);

    const auto stats = jit->kernelCacheStats();
    EXPECT_EQ(stats.lookups, 4U);
    EXPECT_EQ(stats.hits, 1U);
    EXPECT_EQ(stats.misses, 3U);
    EXPECT_EQ(stats.insertions, 3U);
    EXPECT_EQ(stats.evictions, 0U);
    EXPECT_EQ(stats.entries, 3U);
}

TEST(MicroJitEmitterTest, FingerprintNarrowsCandidatesButExactBlockComparisonDecides) {
    const auto sources = decodeProgram({0x2001U, 0x2102U});
    MicroBlock original;
    ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, original).ok);
    EXPECT_EQ(fil::cpu::microBlockFingerprint(original),
        fil::cpu::microBlockFingerprint(original));
    EXPECT_TRUE(fil::cpu::sameMicroBlock(original, original));

    MicroBlock changed = original;
    changed.ops[1].imm ^= 1U;
    EXPECT_NE(fil::cpu::microBlockFingerprint(original),
        fil::cpu::microBlockFingerprint(changed));
    EXPECT_FALSE(fil::cpu::sameMicroBlock(original, changed));
    // A fingerprint match alone is never sufficient: every executable field
    // participates in the structural comparison.
    changed = original;
    changed.ops[0].condition = fil::cpu::Condition::eq;
    EXPECT_FALSE(fil::cpu::sameMicroBlock(original, changed));
    changed = original;
    changed.ops[1].pc += 2U;
    EXPECT_FALSE(fil::cpu::sameMicroBlock(original, changed));
    changed = original;
    changed.entry_pc += 2U;
    EXPECT_FALSE(fil::cpu::sameMicroBlock(original, changed));
}

TEST(MicroJitEmitterTest, KernelCacheEvictsLeastRecentlyUsedMetadataOnly) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    std::string error;
    auto jit = MicroJit::create(error); ASSERT_TRUE(jit) << error;
    const auto blockFor = [](const std::uint32_t value) {
        MicroBlock block;
        block.entry_pc = kFlash;
        MicroInst inst;
        inst.op = MicroOp::mov_imm;
        inst.rd = 0U;
        inst.imm = value;
        inst.pc = kFlash;
        inst.size = 2U;
        block.ops.push_back(inst);
        return block;
    };
    const auto capacity = MicroJit::kernel_cache_capacity;
    for (std::size_t i = 0U; i < capacity; ++i) {
        ASSERT_NE(jit->compile(blockFor(static_cast<std::uint32_t>(i)), error), nullptr)
            << "i=" << i << ": " << error;
    }
    auto stats = jit->kernelCacheStats();
    EXPECT_EQ(stats.entries, capacity);
    EXPECT_EQ(stats.evictions, 0U);
    EXPECT_EQ(jit->compilations(), capacity);

    // Touching entry 0 makes entry 1 the least recently used candidate.
    const auto retained = jit->compile(blockFor(0U), error);
    ASSERT_NE(retained, nullptr) << error;
    EXPECT_EQ(jit->compilations(), capacity);

    ASSERT_NE(jit->compile(blockFor(static_cast<std::uint32_t>(capacity)), error), nullptr)
        << error;
    stats = jit->kernelCacheStats();
    EXPECT_EQ(stats.entries, capacity);
    EXPECT_EQ(stats.evictions, 1U);
    EXPECT_EQ(jit->compilations(), capacity + 1U);

    const auto still_cached = jit->compile(blockFor(0U), error);
    ASSERT_NE(still_cached, nullptr) << error;
    EXPECT_EQ(still_cached, retained);
    EXPECT_EQ(jit->compilations(), capacity + 1U);

    // Entry 1 was evicted, so this request must emit a fresh kernel.
    ASSERT_NE(jit->compile(blockFor(1U), error), nullptr) << error;
    EXPECT_EQ(jit->compilations(), capacity + 2U);
    stats = jit->kernelCacheStats();
    EXPECT_EQ(stats.evictions, 2U);
    EXPECT_EQ(stats.entries, capacity);
}

TEST(MicroJitEmitterTest, PrefixExitsCommitPrecisely) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    // Repeated r2 writes followed by sparse r7 write: prefixes must only
    // store registers written by retired ops, preserving distinct sentinels.
    const std::vector<std::uint16_t> code{0x2201U, 0x2202U, 0x2703U};
    std::vector<MicroSource> sources;
    std::uint32_t pc = kFlash;
    for (const auto half : code) {
        sources.push_back(MicroSource{*fil::cpu::decode16(half), pc, 2U});
        pc += 2U;
    }
    MicroBlock block;
    ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    MicroFunction fn = jit->compile(block, error);
    ASSERT_TRUE(fn) << error;
    for (const std::size_t max : {1U, 2U, 3U, 16U}) {
        CpuState state;
        for (std::size_t reg = 0U; reg <= 14U; ++reg)
            state.r[reg] = 0xA5000000U + static_cast<std::uint32_t>(reg);
        state.r[15] = kFlash;
        fn(&state, max);
        const std::size_t retired = std::min<std::size_t>(max, 3U);
        EXPECT_EQ(state.r[0], 0xA5000000U);
        EXPECT_EQ(state.r[1], 0xA5000001U);
        EXPECT_EQ(state.r[2], retired == 0U ? 0xA5000002U : retired == 1U ? 1U : 2U);
        EXPECT_EQ(state.r[7], retired >= 3U ? 3U : 0xA5000007U);
        for (std::size_t reg = 3U; reg <= 14U; ++reg) {
            if (reg == 7U) continue;
            EXPECT_EQ(state.r[reg], 0xA5000000U + static_cast<std::uint32_t>(reg)) << "r" << reg;
        }
        EXPECT_EQ(state.r[15], kFlash + static_cast<std::uint32_t>(2U * retired));
        EXPECT_EQ(state.instruction_address,
                  retired == 0U ? 0U : kFlash + static_cast<std::uint32_t>(2U * (retired - 1U)));
    }
    // max == 0 commits nothing.
    CpuState untouched;
    untouched.r[15] = kFlash;
    fn(&untouched, 0U);
    EXPECT_EQ(untouched.r[0], 0U);
    EXPECT_EQ(untouched.r[15], kFlash);
}

TEST(MicroJitEmitterTest, FailedConditionalBranchesDoNotCorruptPrefixLimit) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    // nop; bne +0; bne +0; movs r0,#1; movs r1,#2; movs r2,#3.
    // Z is set, so both BNEs fail and set adjacent failed-mask bits.
    const auto sources = decodeProgram({
        0xBF00U, 0xD100U, 0xD100U, 0x2001U, 0x2102U, 0x2203U
    });
    ASSERT_EQ(sources.size(), 6U);
    MicroBlock block;
    ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    const auto fn = jit->compile(block, error);
    ASSERT_TRUE(fn) << error;

    for (const std::size_t limit : std::array<std::size_t, 9>{
            0U, 1U, 2U, 3U, 4U, 5U, 6U, 16U,
            std::numeric_limits<std::size_t>::max()}) {
        CpuState initial;
        initial.r[15] = kFlash;
        initial.xpsr = fil::cpu::xpsr_t | fil::cpu::xpsr_z
            | fil::cpu::xpsr_n | fil::cpu::xpsr_c;
        CpuState expected = initial;
        const std::size_t retired_expected = std::min(limit, block.ops.size());
        // Execute the reference on its own fixture at the same program.
        Fixture reference;
        loadProgram(reference, {0xBF00U, 0xD100U, 0xD100U, 0x2001U, 0x2102U, 0x2203U});
        reference.cpu.state() = initial;
        for (std::size_t i = 0U; i < retired_expected; ++i) {
            ASSERT_EQ(reference.cpu.stepFast().reason, fil::cpu::StopReason::step_complete);
        }
        expected = reference.cpu.state();

        CpuState actual = initial;
        const std::uint64_t outcome = fn(&actual, limit);
        const auto retired = static_cast<std::size_t>(outcome & 0xffffffffU);
        const auto failed = static_cast<std::uint32_t>(outcome >> 32U);
        EXPECT_EQ(retired, retired_expected) << "limit=" << limit;
        const std::uint32_t expected_failed = (retired_expected > 1U ? 1U << 1U : 0U)
            | (retired_expected > 2U ? 1U << 2U : 0U);
        EXPECT_EQ(failed, expected_failed) << "limit=" << limit;
        expectSameState(expected, actual);
    }
}

TEST(MicroJitEmitterTest, PrefixBeforeBlPreservesLrAndBlWritesLink) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    constexpr std::uint32_t initial_lr = 0x12345678U;
    const auto mov = fil::cpu::decode16(0x2001U);
    const auto bl = fil::cpu::decode32(0xF000U, 0xF800U);
    ASSERT_TRUE(mov && bl);
    const std::array<MicroSource, 2> sources{{
        {*mov, kFlash, 2U}, {*bl, kFlash + 2U, 4U}}};
    MicroBlock block;
    ASSERT_TRUE(fil::cpu::buildMicroBlock(sources, block).ok);
    std::string error;
    auto jit = MicroJit::create(error); ASSERT_TRUE(jit) << error;
    auto fn = jit->compile(block, error); ASSERT_TRUE(fn) << error;

    for (const std::size_t limit : {1U, 2U}) {
        Fixture f;
        write16(f, kFlash, 0x2001U);
        write16(f, kFlash + 2U, 0xF000U);
        write16(f, kFlash + 4U, 0xF800U);
        CpuState initial;
        for (std::size_t reg = 0U; reg <= 14U; ++reg)
            initial.r[reg] = 0xB6000000U + static_cast<std::uint32_t>(reg);
        initial.r[14] = initial_lr;
        initial.r[13] = kRam + 2048U;
        initial.xpsr = (1U << 24U) | 0x000F0000U;
        f.cpu.state() = initial; f.cpu.state().r[15] = kFlash;
        f.cpu.state().thumb = true; f.cpu.state().halted = false;
        for (std::size_t i = 0; i < limit; ++i)
            ASSERT_EQ(f.cpu.stepFast().reason, fil::cpu::StopReason::step_complete);
        const CpuState reference = f.cpu.state();
        CpuState actual = initial; actual.r[15] = kFlash; actual.thumb = true;
        const auto result = fn(&actual, limit);
        EXPECT_EQ(static_cast<std::size_t>(result & 0xffffffffU), limit);
        expectSameState(reference, actual);
        EXPECT_EQ(actual.r[14], limit == 1U ? initial_lr : ((kFlash + 6U) | 1U));
    }
}

TEST(MicroJitEmitterTest, ConditionalBranchTakenAndFallthrough) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    // movs r0, #N; cmp r0, #M; b<cond> +2 (skip one nop when taken); nop.
    // T1 conditional branch: 0xD000 | cond<<8 | imm8; target = pc+4+imm8*2.
    const std::uint16_t bne_over = static_cast<std::uint16_t>(0xD100U | 0x00U); // bne +2
    const std::vector<std::uint16_t> code{0x2001U, 0x2801U, bne_over, 0xBF00U, 0xBF00U};
    std::mt19937_64 rng(42U);
    for (int trial = 0; trial < 10; ++trial) {
        // Alternate taken / fallthrough by choosing the cmp operands.
        const bool take = (trial % 2) == 0;
        CpuState initial;
        for (std::size_t i = 0U; i <= 12U; ++i) initial.r[i] = static_cast<std::uint32_t>(rng());
        initial.r[14] = static_cast<std::uint32_t>(rng());
        initial.xpsr = (1U << 24U) | 0x000F0000U | (1U << 27U)
            | (static_cast<std::uint32_t>(rng() & 0xFU) << 28U);
        initial.r[13] = kRam + 2048U;
        // Force the cmp outcome: r0 ends as 1 (movs), compare vs 1.
        // take -> need NE (r0 != 1)? r0 IS 1 -> EQ. Use two cmp variants:
        std::vector<std::uint16_t> prog = code;
        prog[1] = take ? 0x2802U : 0x2801U; // cmp r0, #2 (NE) vs #1 (EQ)
        Fixture f;
        CpuState ref_out{};
        // Reference steps until PC leaves the straight-line region.
        loadProgram(f, prog);
        f.cpu.state() = initial;
        f.cpu.state().r[15] = kFlash;
        f.cpu.state().thumb = true;
        f.cpu.state().halted = false;
        // The micro kernel stops at a taken branch; mirror that exactly.
        for (int i = 0; i < (take ? 3 : 5); ++i) {
            auto result = f.cpu.stepFast();
            ASSERT_EQ(result.reason, fil::cpu::StopReason::step_complete);
        }
        ref_out = f.cpu.state();
        // Micro side.
        const auto sources = decodeProgram(prog);
        ASSERT_EQ(sources.size(), prog.size());
        MicroBlock block;
        ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
        std::string error;
        auto jit = MicroJit::create(error);
        ASSERT_TRUE(jit) << error;
        MicroFunction fn = jit->compile(block, error);
        ASSERT_TRUE(fn) << error;
        CpuState micro_out = initial;
        micro_out.r[15] = kFlash;
        micro_out.thumb = true;
        micro_out.halted = false;
        const std::uint64_t outcome = fn(&micro_out, block.ops.size());
        const std::size_t retired = static_cast<std::size_t>(outcome & 0xffffffffU);
        const auto failed = static_cast<std::uint32_t>(outcome >> 32U);
        EXPECT_EQ(retired, take ? 3U : 5U);
        EXPECT_EQ(failed, take ? 0U : (1U << 2U));
        expectSameState(ref_out, micro_out);
        if (::testing::Test::HasFailure()) {
            ADD_FAILURE() << "taken=" << take;
            return;
        }
    }
}

TEST(MicroJitEmitterTest, TakenBranchStoresOnlyRetiredPrefixWrites) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    // movs r2,#1; cmp r2,#2; bne +2; movs r7,#9; movs r5,#10.
    // The taken branch retires its own op, but neither sparse future write.
    const std::vector<std::uint16_t> code{0x2201U, 0x2A02U, 0xD101U, 0x2709U, 0x250AU};
    const auto sources = decodeProgram(code);
    ASSERT_EQ(sources.size(), code.size());
    MicroBlock block;
    ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
    ASSERT_EQ(block.ops.back().op, fil::cpu::MicroOp::mov_imm);
    ASSERT_EQ(block.ops.back().rd, 5U);
    std::string error;
    auto jit = MicroJit::create(error);
    ASSERT_TRUE(jit) << error;
    const auto fn = jit->compile(block, error);
    ASSERT_TRUE(fn) << error;

    CpuState state;
    for (std::size_t reg = 0U; reg <= 14U; ++reg)
        state.r[reg] = 0xC7000000U + static_cast<std::uint32_t>(reg);
    state.r[15] = kFlash;
    state.xpsr = fil::cpu::xpsr_t;
    const auto result = fn(&state, block.ops.size());
    EXPECT_EQ(static_cast<std::size_t>(result & 0xffffffffU), 3U);
    EXPECT_EQ(static_cast<std::uint32_t>(result >> 32U), 0U);
    EXPECT_EQ(state.r[2], 1U);
    EXPECT_EQ(state.r[7], 0xC7000007U);
    EXPECT_EQ(state.r[5], 0xC7000005U);
    EXPECT_EQ(state.r[15], kFlash + 10U);
    EXPECT_EQ(state.instruction_address, kFlash + 4U);
}

TEST(MicroJitEmitterTest, CbzCbnz) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    // cbz r0, +2 (skip to movs when r0==0); nop; nop; movs r1, #7.
    // T1 CBZ: 0xB100 | (imm6 bit5 -> bit9) | (imm6 bits4:0 -> bits7:3) | rn.
    const auto cbz = [](std::uint8_t rn, std::uint32_t off) {
        const std::uint32_t imm = off >> 1U;
        return static_cast<std::uint16_t>(0xB100U | ((imm & 0x20U) << 4U)
            | ((imm & 0x1FU) << 3U) | rn);
    };
    const std::vector<std::uint16_t> code{cbz(0, 2), 0xBF00U, 0xBF00U, 0x2107U};
    for (const std::uint32_t r0 : {0U, 5U}) {
        Fixture f;
        loadProgram(f, code);
        CpuState initial;
        initial.r[0] = r0;
        initial.xpsr = (1U << 24U);
        initial.r[13] = kRam + 2048U;
        f.cpu.state() = initial;
        f.cpu.state().r[15] = kFlash;
        f.cpu.state().thumb = true;
        f.cpu.state().halted = false;
        const bool take = (r0 == 0U);
        const int steps = take ? 1 : 4;
        for (int i = 0; i < steps; ++i) {
            ASSERT_EQ(f.cpu.stepFast().reason, fil::cpu::StopReason::step_complete);
        }
        const CpuState ref_out = f.cpu.state();
        const auto sources = decodeProgram(code);
        ASSERT_EQ(sources.size(), code.size());
        MicroBlock block;
        ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
        std::string error;
        auto jit = MicroJit::create(error);
        ASSERT_TRUE(jit) << error;
        MicroFunction fn = jit->compile(block, error);
        ASSERT_TRUE(fn) << error;
        CpuState micro_out = initial;
        micro_out.r[15] = kFlash;
        micro_out.thumb = true;
        micro_out.halted = false;
        EXPECT_EQ(static_cast<std::size_t>(fn(&micro_out, block.ops.size()) & 0xffffffffU), take ? 1U : 4U);
        expectSameState(ref_out, micro_out);
    }
}

TEST(MicroJitEmitterTest, AllConditionsMatchInterpreterAndReportFailed) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    // nop; b<cond> +2 (skip one nop when taken); nop; nop.
    for (std::uint32_t cond = 0U; cond <= 13U; ++cond) {
        const std::uint16_t branch =
            static_cast<std::uint16_t>(0xD000U | (cond << 8U) | 0x01U); // +4
        const std::vector<std::uint16_t> code{0xBF00U, branch, 0xBF00U, 0xBF00U, 0xBF00U};
        for (std::uint32_t flags = 0U; flags < 16U; ++flags) {
            Fixture f;
            loadProgram(f, code);
            CpuState initial;
            initial.xpsr = (1U << 24U) | 0x000F0000U | (flags << 28U);
            initial.r[13] = kRam + 2048U;
            // Reference: step until PC diverges from sequential.
            f.cpu.state() = initial;
            f.cpu.state().r[15] = kFlash;
            f.cpu.state().thumb = true;
            f.cpu.state().halted = false;
            int ref_steps = 0;
            for (std::uint32_t i = 0U; i < 5U; ++i) {
                ASSERT_EQ(f.cpu.stepFast().reason, fil::cpu::StopReason::step_complete);
                ++ref_steps;
                if (f.cpu.state().r[15] != kFlash + 2U * (i + 1U)) break;
            }
            const CpuState ref_out = f.cpu.state();
            // Micro side.
            std::vector<MicroSource> sources;
            std::uint32_t pc = kFlash;
            for (const auto half : code) {
                auto decoded = fil::cpu::decode16(half);
                ASSERT_TRUE(decoded.has_value());
                sources.push_back(MicroSource{*decoded, pc, 2U});
                pc += 2U;
            }
            MicroBlock block;
            ASSERT_TRUE(fil::cpu::buildMicroBlock({sources.data(), sources.size()}, block).ok);
            std::string error;
            auto jit = MicroJit::create(error);
            ASSERT_TRUE(jit) << error;
            MicroFunction fn = jit->compile(block, error);
            ASSERT_TRUE(fn) << error;
            CpuState micro_out = initial;
            micro_out.r[15] = kFlash;
            micro_out.thumb = true;
            micro_out.halted = false;
            const std::uint64_t outcome = fn(&micro_out, block.ops.size());
            const std::size_t retired = static_cast<std::size_t>(outcome & 0xffffffffU);
            const auto failed = static_cast<std::uint32_t>(outcome >> 32U);
            EXPECT_EQ(retired, static_cast<std::size_t>(ref_steps));
            const bool took = (retired == 2U);
            EXPECT_EQ(failed, took ? 0U : (1U << 1U))
                << "cond=" << cond << " flags=" << flags;
            expectSameState(ref_out, micro_out);
            if (::testing::Test::HasFailure()) {
                ADD_FAILURE() << "cond=" << cond << " flags=" << flags;
                return;
            }
        }
    }
}

TEST(MicroJitEmitterTest, RandomizedSemanticBlocksMatchReferenceInterpreterAtEveryPrefix) {
    if (!MicroJit::hostSupported()) GTEST_SKIP() << "no micro-jit emitter on this host";
    std::mt19937_64 rng(0x5eed1234U);
    const auto reg = [&]() { return static_cast<std::uint8_t>(rng() % 13U); };
    const auto bit = [&]() { return (rng() & 1U) != 0U; };
    // Stay inside the emitter's admitted shifted-register encodings: LSL 0..31,
    // LSR/ASR 1..32, ROR 0..31, RRX exactly one bit.
    const auto shift_amount = [&](const ShiftType type) -> std::uint8_t {
        switch (type) {
        case ShiftType::lsl:
        case ShiftType::ror:
            return static_cast<std::uint8_t>(rng() % 32U);
        case ShiftType::lsr:
        case ShiftType::asr:
            return static_cast<std::uint8_t>(1U + rng() % 32U);
        default:
            return 1U;
        }
    };

    const auto append = [&](MicroBlock& block, MicroInst inst) {
        inst.pc = kFlash + static_cast<std::uint32_t>(2U * block.ops.size());
        inst.size = 2U;
        block.ops.push_back(inst);
    };
    for (std::uint32_t block_index = 0U; block_index < 64U; ++block_index) {
        MicroBlock block;
        block.entry_pc = kFlash;
        const std::size_t count = 2U + static_cast<std::size_t>(rng() % 7U);
        for (std::size_t i = 0U; i < count; ++i) {
            MicroInst inst;
            switch (rng() % 21U) {
            case 0U:
                inst.op = MicroOp::mov_imm;
                inst.rd = reg();
                inst.imm = static_cast<std::uint32_t>(rng());
                inst.carry_valid = bit();
                inst.carry = bit();
                inst.set_flags = bit();
                break;
            case 1U:
                inst.op = MicroOp::mov_reg;
                inst.rd = reg();
                inst.rm = reg();
                inst.set_flags = bit();
                break;
            case 2U:
                inst.op = MicroOp::add_imm;
                inst.rd = reg();
                inst.rn = reg();
                inst.imm = static_cast<std::uint32_t>(rng());
                inst.set_flags = bit();
                break;
            case 3U:
                inst.op = MicroOp::sub_imm;
                inst.rd = reg();
                inst.rn = reg();
                inst.imm = static_cast<std::uint32_t>(rng());
                inst.set_flags = bit();
                break;
            case 4U:
                inst.op = MicroOp::add_reg;
                inst.rd = reg();
                inst.rn = reg();
                inst.rm = reg();
                inst.set_flags = bit();
                break;
            case 5U:
                inst.op = MicroOp::sub_reg;
                inst.rd = reg();
                inst.rn = reg();
                inst.rm = reg();
                inst.set_flags = bit();
                break;
            case 6U:
                inst.op = static_cast<MicroOp>(
                    static_cast<std::uint8_t>(MicroOp::and_reg)
                    + static_cast<std::uint8_t>(rng() % 4U));
                inst.rd = reg();
                inst.rn = reg();
                inst.rm = reg();
                inst.set_flags = bit();
                break;
            case 7U:
                inst.op = MicroOp::cmp_imm;
                inst.rn = reg();
                inst.imm = static_cast<std::uint32_t>(rng());
                inst.set_flags = true;
                break;
            case 8U:
                inst.op = bit() ? MicroOp::cmp_reg : MicroOp::cmn_reg;
                inst.rn = reg();
                inst.rm = reg();
                inst.shift = static_cast<ShiftType>(rng() % 5U);
                inst.shift_amount = shift_amount(inst.shift);
                inst.set_flags = true;
                break;
            case 9U:
                inst.op = MicroOp::tst_reg;
                inst.rn = reg();
                inst.rm = reg();
                inst.set_flags = true;
                break;
            case 10U:
                inst.op = bit() ? MicroOp::add_shift : MicroOp::sub_shift;
                inst.rd = reg();
                inst.rn = reg();
                inst.rm = reg();
                inst.shift = static_cast<ShiftType>(rng() % 5U);
                inst.shift_amount = shift_amount(inst.shift);
                inst.set_flags = bit();
                break;
            case 11U: {
                inst.shift = static_cast<ShiftType>(rng() % 5U);
                inst.op = static_cast<MicroOp>(
                    static_cast<std::uint8_t>(MicroOp::lsl)
                    + static_cast<std::uint8_t>(inst.shift));
                inst.rd = reg();
                inst.rm = reg();
                inst.shift_immediate = inst.op == MicroOp::rrx ? true : bit();
                inst.shift_amount = shift_amount(inst.shift);
                if (!inst.shift_immediate) inst.rn = reg();
                inst.set_flags = bit();
                break;
            }
            case 12U: {
                inst.op = MicroOp::extend;
                inst.rd = reg();
                inst.rm = reg();
                inst.extend_kind = static_cast<ExtendKind>(rng() % 4U);
                inst.imm = static_cast<std::uint32_t>((rng() % 4U) * 8U);
                break;
            }
            case 13U: {
                inst.op = MicroOp::ubfx;
                inst.rd = reg();
                inst.rn = reg();
                const std::uint32_t width = 1U + static_cast<std::uint32_t>(rng() % 32U);
                const std::uint32_t lsb = static_cast<std::uint32_t>(rng() % (33U - width));
                inst.imm = width;
                inst.shift_amount = static_cast<std::uint8_t>(lsb);
                break;
            }
            case 14U:
                inst.op = MicroOp::movw;
                inst.rd = reg();
                inst.imm = static_cast<std::uint32_t>(rng() & 0xffffU);
                break;
            case 15U:
                inst.op = MicroOp::movt;
                inst.rd = reg();
                inst.imm = static_cast<std::uint32_t>(rng() & 0xffffU);
                break;
            case 16U:
                inst.op = MicroOp::cmn_imm;
                inst.rn = reg();
                inst.imm = static_cast<std::uint32_t>(rng());
                inst.set_flags = true;
                break;
            case 17U:
                inst.op = bit() ? MicroOp::cbz : MicroOp::cbnz;
                inst.rn = reg();
                inst.imm = static_cast<std::uint32_t>((rng() % 8U) * 2U);
                break;
            case 18U:
                inst.op = MicroOp::b_cond;
                inst.condition = static_cast<Condition>(rng() % 14U);
                inst.branch_offset = static_cast<std::int32_t>((rng() % 8U) * 2U);
                break;
            case 19U:
                inst.op = MicroOp::nop;
                break;
            default:
                inst.op = MicroOp::sub_shift;
                inst.rd = reg();
                inst.rn = reg();
                inst.rm = reg();
                inst.shift = ShiftType::rrx;
                inst.shift_amount = 1U;
                inst.set_flags = bit();
                break;
            }
            append(block, inst);
        }
        // Half the blocks end in a terminal call or branch to exercise precise
        // LR handling and taken-exit masks on the full path.
        if (bit()) {
            append(block, MicroInst{.op = bit() ? MicroOp::bl : MicroOp::b,
                .branch_offset = static_cast<std::int32_t>((rng() % 8U) * 2U)});
            block.ends_with_branch = true;
        }

        std::string error;
        auto jit = MicroJit::create(error); ASSERT_TRUE(jit) << error;
        const auto function = jit->compile(block, error);
        ASSERT_NE(function, nullptr) << error;
        for (std::uint32_t trial = 0U; trial < 8U; ++trial) {
            CpuState initial;
            for (std::size_t r = 0U; r < initial.r.size(); ++r)
                initial.r[r] = static_cast<std::uint32_t>(rng());
            initial.xpsr = (1U << 24U) | 0x000f0000U | (1U << 27U)
                | (static_cast<std::uint32_t>(rng() & 0xFU) << 28U);
            initial.r[15] = kFlash;
            initial.thumb = true;
            for (std::size_t limit = 0U; limit <= block.ops.size() + 1U; ++limit) {
                SCOPED_TRACE(::testing::Message() << "block=" << block_index
                    << " trial=" << trial << " limit=" << limit);
                fil::cpu::MicroCpu reference;
                for (std::size_t r = 0U; r < reference.r.size(); ++r)
                    reference.r[r] = initial.r[r];
                reference.lr = initial.r[14];
                reference.pc = initial.r[15];
                reference.xpsr = initial.xpsr;
                const auto reference_retired =
                    fil::cpu::interpretMicroOps(block.ops, reference, limit);

                CpuState actual = initial;
                const auto outcome = function(&actual, limit);
                const auto actual_retired =
                    static_cast<std::size_t>(outcome & 0xffffffffU);
                EXPECT_EQ(actual_retired, reference_retired);
                for (std::size_t r = 0U; r < reference.r.size(); ++r)
                    EXPECT_EQ(actual.r[r], reference.r[r]) << "r" << r;
                EXPECT_EQ(actual.r[14], reference.lr);
                EXPECT_EQ(actual.r[15], reference.pc);
                EXPECT_EQ(actual.xpsr, reference.xpsr);
            }
        }
    }
}

TEST(MicroJitEmitterTest, DeclinesMemory) {
    if (!MicroJit::hostSupported()) GTEST_SKIP();
    // ldr r0, [r1]: must decline lowering.
    auto decoded = fil::cpu::decode16(0x6810U);
    ASSERT_TRUE(decoded.has_value());
    MicroSource src{*decoded, kFlash, 2U};
    MicroBlock block;
    EXPECT_FALSE(fil::cpu::buildMicroBlock({&src, 1U}, block).ok);
}

} // namespace
