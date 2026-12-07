#include "fil/cpu/decoder.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <initializer_list>
#include <ios>
#include <optional>

// Spec-backed conformance rewrite for the Thumb decoder.
//
// Source: ARM DDI 0403E.e chapter A5 (Thumb encodings, 16/32-bit instruction
// length, IT blocks) and chapter A7 (per-instruction decode/UNPREDICTABLE
// constraints). Instruction names below are RM-independent architectural
// names. Model-internal decode fields are marked MODEL CONTRACT.
// Conflicts are recorded in CONFLICTS.md.

namespace {

using namespace fil::cpu;
using enum InstrKind;

struct DecodeCase {
    std::uint32_t raw;
    std::optional<InstrKind> kind{};
    std::optional<OperandForm> form{};
    std::optional<Condition> condition{};
    std::optional<std::uint8_t> rd{}, rn{}, rm{}, ra{};
    std::optional<std::uint32_t> imm{};
    std::optional<std::int32_t> branch_offset{};
    std::optional<std::uint16_t> register_list{};
    std::optional<ShiftType> shift_type{};
    std::optional<std::uint8_t> shift_amount{};
    std::optional<std::uint8_t> access_width{};
    std::optional<bool> set_flags{}, add{}, writeback{};
};

auto decode(const std::uint32_t raw) {
    const auto low = static_cast<std::uint16_t>(raw);
    return raw <= 0xffffU ? decode16(low) : decode32(static_cast<std::uint16_t>(raw >> 16U), low);
}

void expectDecoded(std::initializer_list<DecodeCase> cases) {
    for (const auto& expected : cases) {
        SCOPED_TRACE(testing::Message{} << "encoding 0x" << std::hex << expected.raw);
        const auto decoded = decode(expected.raw);
        EXPECT_TRUE(decoded);
        if (!decoded) continue;
        const auto field = [](const auto& want, const auto got, const char* name) {
            if (want) {
                EXPECT_EQ(got, *want) << name;
            }
        };
        field(expected.kind, decoded->kind, "kind");
        field(expected.form, decoded->form, "form");
        field(expected.condition, decoded->condition, "condition");
        field(expected.rd, decoded->rd, "Rd");
        field(expected.rn, decoded->rn, "Rn");
        field(expected.rm, decoded->rm, "Rm");
        field(expected.ra, decoded->ra, "Ra");
        field(expected.imm, decoded->imm, "immediate");
        field(expected.branch_offset, decoded->branch_offset, "branch offset");
        field(expected.register_list, decoded->register_list, "register list");
        field(expected.shift_type, decoded->shift_type, "shift type");
        field(expected.shift_amount, decoded->shift_amount, "shift amount");
        field(expected.access_width, decoded->access_width, "access width");
        field(expected.set_flags, decoded->set_flags, "flag update");
        field(expected.add, decoded->add, "add");
        field(expected.writeback, decoded->writeback, "writeback");
    }
}

void expectRejected(std::initializer_list<std::uint32_t> encodings) {
    for (const auto raw : encodings) EXPECT_FALSE(decode(raw)) << "encoding 0x" << std::hex << raw;
}

// Spec: DDI0403 A5.1/A5.3: 32-bit Thumb instructions start with a halfword
// whose top five bits are 11101, 11110 or 11111; E7FF is the 16-bit B <label>
// encoding, not a wide prefix. Table-overlap freedom is a decoder invariant.
TEST(DecoderTest, IdentifiesInstructionWidthsAndValidatesTables) {
    EXPECT_FALSE(is32BitThumbPrefix(0xe7ffU)) << "E7FF remains a 16-bit branch";
    for (const auto prefix : {0xe800U, 0xf000U, 0xf800U}) {
        EXPECT_TRUE(is32BitThumbPrefix(static_cast<std::uint16_t>(prefix))) << std::hex << prefix;
    }
    EXPECT_TRUE(decoderTablesHaveNoOverlaps());
}

// Spec: DDI0403 A7.7: MOVS (A7.7.95), ADDS (A7.7.2), LDR literal (A7.7.56),
// STR immediate (A7.7.161), PUSH/POP (A7.7.104/A7.7.100), B<c> (A7.7.12),
// BX (A7.7.20), BLX register (A7.7.19).
TEST(DecoderTest, DecodesRepresentativeSixteenBitFamilies) {
    expectDecoded({
        {.raw = 0x227fU, .kind = mov, .rd = 2U, .imm = 0x7fU, .set_flags = true},
        {.raw = 0x1888U, .kind = add, .rd = 0U, .rn = 1U, .rm = 2U},
        {.raw = 0x4903U, .kind = ldr, .form = OperandForm::literal, .imm = 12U},
        {.raw = 0x60caU, .kind = str, .rd = 2U, .rn = 1U, .imm = 12U},
        {.raw = 0xb510U, .register_list = 0x4010U}, // PUSH includes LR.
        {.raw = 0xbd10U, .register_list = 0x8010U}, // POP includes PC.
        {.raw = 0xd1feU, .condition = Condition::ne, .branch_offset = -4},
        {.raw = 0x4770U, .kind = bx, .rm = 14U},
        {.raw = 0x4780U, .kind = blx, .rm = 0U}, // BLX (register), A7.7.19
    });
}

// Spec: DDI0403 A7.7: MOVW/MOVT, BL (A7.7.18), LDR immediate/literal,
// RRX (A7.7.118), BIC/EOR, PUSH/POP wide, TBB/TBH (A7.7.185), STRD
// (A7.7.166). UNPREDICTABLE source-register choices are rejected.
TEST(DecoderTest, DecodesRepresentativeThirtyTwoBitFamilies) {
    expectDecoded({
        {.raw = 0xf2412034U, .kind = movw, .imm = 0x1234U},
        {.raw = 0xf2c12034U, .kind = movt, .imm = 0x1234U},
        {.raw = 0xf000f800U, .kind = bl, .branch_offset = 0},
        {.raw = 0xf8d10020U, .kind = ldr, .rd = 0U, .rn = 1U, .imm = 32U},
        {.raw = 0xea4f0031U, .shift_type = ShiftType::rrx},
        {0xea210002U, bic},
        {0xea810002U, eor},
        {.raw = 0xf8df0010U, .form = OperandForm::literal, .add = true},
        {.raw = 0xf85f0010U, .form = OperandForm::literal, .add = false},
        {0xe92d41f0U, push},
        {0xe8bd81f0U, pop},
        {.raw = 0xe8d0f001U, .kind = tbb, .rn = 0U, .rm = 1U},
        {.raw = 0xe8d2f013U, .kind = tbh, .rn = 2U, .rm = 3U},
        {.raw = 0xe9c03303U, .kind = strd, .rd = 3U, .ra = 3U}, // STRD can repeat the source register.
    });
    expectRejected({
        0xe8d0f021U, // Reserved table-branch encoding.
        0xe8ddf001U, // SP table base.
        0xe8d0f00fU, // PC table offset.
        0xe9d03303U, // LDRD cannot repeat a destination.
    });
}

// Spec: DDI0403 A7.7 instruction semantics for the encodings emitted by STM32
// SystemInit and FreeRTOS: ORR.W, CMP.W, MOV.W, ADDW, LSL.W, UDIV, MLS, UMULL,
// MLA, CLZ, BFC, UBFX, STRD/LDRD, MRS/MSR, DSB/ISB, VSTM/VLDM, VMOV, VCVT,
// VLDR/VSTR, VADD/VMUL/VDIV/VCMP/VMRS. The model's `imm` for BFC/UBFX is the
// field width and `shift_amount` the LSB -> MODEL CONTRACT for that encoding
// of decoded fields.
TEST(DecoderTest, DecodesRealG4AndFreeRtosEncodings) {
    expectDecoded({
        {.raw = 0xf4430370U, .kind = orr, .rd = 3U, .rn = 3U, .imm = 0x00f00000U}, // SystemInit ORR.W.
        {.raw = 0xebb60fa5U, .kind = cmp, .rn = 6U, .rm = 5U, .shift_type = ShiftType::asr, .shift_amount = 2U},
        {.raw = 0xea4f0c93U, .kind = mov, .rd = 12U, .rm = 3U, .shift_type = ShiftType::lsr, .shift_amount = 2U},
        {.raw = 0xf602420cU, .kind = add, .rd = 2U, .rn = 2U, .imm = 0xc0cU},
        {.raw = 0xfa03f000U, .kind = lsl, .rd = 0U, .rn = 3U, .rm = 0U},
        {0xfbb5f2f6U, udiv},
        {0xfb065212U, mls},
        {0xfba11303U, umull},
        {0xfb013002U, mla},
        {0xfab2f282U, clz},
        {.raw = 0xf36f200fU, .kind = bfc, .imm = 8U, .shift_amount = 8U}, // Inclusive MSB.
        {.raw = 0xf3c31303U, .kind = ubfx, .imm = 4U, .shift_amount = 4U},
        {.raw = 0xe96dce04U, .kind = strd, .imm = 16U, .add = false, .writeback = true},
        {.raw = 0xe9dd2302U, .kind = ldrd, .rn = 13U, .imm = 8U},
        {.raw = 0xf3ef8305U, .kind = mrs, .imm = 5U},  // IPSR.
        {.raw = 0xf3838811U, .kind = msr, .imm = 17U}, // BASEPRI.
        {0xf3bf8f4fU, dsb},
        {0xf3bf8f6fU, isb},
        {.raw = 0xed208a10U, .kind = vstm, .rd = 16U, .imm = 16U, .writeback = true}, // FreeRTOS VSTMDB s16-s31.
        {.raw = 0xecb08a10U, .kind = vldm, .rd = 16U, .imm = 16U, .writeback = true}, // FreeRTOS VLDMIA s16-s31.
        {.raw = 0xee076a90U, .kind = vmov_core_to_single, .rd = 15U, .rn = 6U},
        {.raw = 0xee173a90U, .kind = vmov_single_to_core, .rd = 3U, .rn = 15U},
        {.raw = 0xeeb80a67U, .kind = vcvt_f32_u32, .rd = 0U, .rm = 15U},
        {0xeef87ae7U, vcvt_f32_s32},
        {0xeefd7ae7U, vcvt_s32_f32},
        {.raw = 0xed9f0a63U, .kind = vldr, .form = OperandForm::literal, .rd = 0U, .imm = 396U},
        {.raw = 0xedc27a1cU, .kind = vstr, .rd = 15U},
        {.raw = 0xed1c6a03U, .kind = vldr, .imm = 12U, .add = false}, // Negative VLDR is distinct from VLDM.
        {0xee377a20U, vadd},
        {0xee277a87U, vmul},
        {0xeec67a87U, vdiv},
        {0xeeb47ac0U, vcmp},
        {0xeef1fa10U, vmrs}, // APSR_nzcv,FPSCR.
    });
}

// Spec: DDI0403 A7.7.44/A7.7.148: ANDS with Rd=PC is the TST alias, ORR with
// Rn=PC is the MOV alias. Reserved opcode rows and Rm=PC forms are rejected.
TEST(DecoderTest, NormalizesThumb2DataProcessingAliasesConsistently) {
    expectDecoded({
        {.raw = 0xf0100f01U, .kind = tst, .set_flags = true}, // ANDS with Rd=PC, immediate.
        {.raw = 0xea100f01U, .kind = tst, .set_flags = true}, // ANDS with Rd=PC, register.
        {.raw = 0xf04f0201U, .kind = mov, .rd = 2U, .rn = 15U}, // ORR with Rn=PC, immediate.
        {.raw = 0xea4f0201U, .kind = mov, .rd = 2U, .rn = 15U}, // ORR with Rn=PC, register.
    });
    expectRejected({
        0xf0a00201U, // Reserved immediate opcode.
        0xeaa00201U, // Reserved register opcode.
        0xea4f020fU, // Rm=PC, independently of alias normalization.
    });
}

// Spec: DDI0403 A7.7.52/167 (LDREX/STREX and byte/halfword forms), A7.7.23
// CLREX, A7.7.138/194 SMLAL/UMLAL, A7.7.152/196 SSAT/USAT, A7.7.93 PKH,
// A7.7.121/122/156/190 parallel add/sub, A7.7.102/109 QADD/QSUB,
// A7.7.195 USAD8/USADA8, A7.7.130 RBIT, A7.7.14 BFI, A7.7.126 SBFX.
// MODEL CONTRACT: `imm` is the LDREX/STREX byte offset and `access_width`
// carries the transfer width (4/1/2).
TEST(DecoderTest, DecodesExclusiveDspBitfieldAndBranchAdditions) {
    expectDecoded({
        {.raw = 0xe8510f00U, .kind = ldrex, .rd = 0U, .rn = 1U, .imm = 0U,
            .access_width = 4U},
        {.raw = 0xe8510f01U, .kind = ldrex, .rd = 0U, .rn = 1U, .imm = 4U,
            .access_width = 4U},
        {.raw = 0xe8d32f4fU, .kind = ldrex, .rd = 2U, .rn = 3U, .imm = 0U,
            .access_width = 1U}, // LDREXB
        {.raw = 0xe8d54f5fU, .kind = ldrex, .rd = 4U, .rn = 5U, .imm = 0U,
            .access_width = 2U}, // LDREXH
        {.raw = 0xe8410600U, .kind = strex, .rd = 6U, .rn = 1U, .rm = 0U, .imm = 0U,
            .access_width = 4U},
        {.raw = 0xe8432001U, .kind = strex, .rd = 0U, .rn = 3U, .rm = 2U, .imm = 4U,
            .access_width = 4U},
        {.raw = 0xe8c32f47U, .kind = strex, .rd = 7U, .rn = 3U, .rm = 2U, .imm = 0U,
            .access_width = 1U},
        {.raw = 0xe8c54f58U, .kind = strex, .rd = 8U, .rn = 5U, .rm = 4U, .imm = 0U,
            .access_width = 2U},
        {0xf3bf8f2fU, clrex},
        {.raw = 0xfbc20103U, .kind = smlal, .rd = 0U, .rn = 2U, .rm = 3U, .ra = 1U},
        {.raw = 0xfbe64507U, .kind = umlal, .rd = 4U, .rn = 6U, .rm = 7U, .ra = 5U},
        {.raw = 0xf301000fU, .kind = ssat, .rd = 0U, .rn = 1U, .imm = 16U,
            .shift_type = ShiftType::lsl, .shift_amount = 0U},
        {.raw = 0xf30302c4U, .kind = ssat, .rd = 2U, .rn = 3U, .imm = 5U,
            .shift_type = ShiftType::lsl, .shift_amount = 3U},
        {.raw = 0xf32514d3U, .kind = ssat, .rd = 4U, .rn = 5U, .imm = 20U,
            .shift_type = ShiftType::asr, .shift_amount = 7U},
        {.raw = 0xf3870610U, .kind = usat, .rd = 6U, .rn = 7U, .imm = 16U},
        {.raw = 0xf3890887U, .kind = usat, .rd = 8U, .rn = 9U, .imm = 7U,
            .shift_type = ShiftType::lsl, .shift_amount = 2U},
        {.raw = 0xeac11002U, .kind = pkh, .rd = 0U, .rn = 1U, .rm = 2U,
            .shift_type = ShiftType::lsl, .shift_amount = 4U, .add = false},
        {.raw = 0xeac413a5U, .kind = pkh, .rd = 3U, .rn = 4U, .rm = 5U,
            .shift_type = ShiftType::asr, .shift_amount = 6U, .add = true},
        {0xfa81f002U, sadd8},
        {0xfa94f305U, sadd16},
        {0xfac7f608U, ssub8},
        {0xfadaf90bU, ssub16},
        {0xfa91f042U, uadd16},
        {0xfac4f345U, usub8},
        {0xfad7f648U, usub16},
        {0xfaa1f002U, sasx},
        {0xfae4f305U, ssax},
        {0xfaa7f648U, uasx},
        {0xfaeaf94bU, usax},
        {0xfa82f081U, qadd},
        {0xfa85f3a4U, qsub},
        {0xfa88f697U, qdadd},
        {0xfa8bf9baU, qdsub},
        {0xfb71f002U, usad8},
        {.raw = 0xfb746305U, .kind = usada8, .ra = 6U},
        {.raw = 0xfa91f0a1U, .kind = rbit, .rd = 0U, .rn = 1U, .rm = 1U},
        {.raw = 0xf363220fU, .kind = bfi, .rd = 2U, .rn = 3U,
            .imm = 8U, .shift_amount = 8U},
        {.raw = 0xf345140bU, .kind = sbfx, .rd = 4U, .rn = 5U,
            .imm = 12U, .shift_amount = 4U},
        {.raw = 0xf890f000U, .kind = nop}, // PLD
        {.raw = 0xf992f000U, .kind = nop}, // PLI
        {.raw = 0xeef10a10U, .kind = vmrs_core, .rd = 0U},
        {.raw = 0xeee11a10U, .kind = vmsr, .rn = 1U},
    });
    expectRejected({
        0xf000e824U, // BLX (immediate) does not exist in ARMv7-M Thumb (A7.7.19).
        0xe85f0f00U, // LDREX with Rn=PC.
        0xe8c10f00U, // STREX with Rt=PC.
        0xf3120000U, // Reserved SSAT LSR shift selector.
        0xf3180000U, // Reserved SSAT LSR shift selector with another Rn.
    });
}

// Spec: DDI0403 A7.7 additions from the conformance audit: TEQ (A7.7.180),
// IT AL (A7.7.38), DBG/CSDB hints (A7.7.28), MRS APSR/XPSR (A7.7.68),
// SSAT16/USAT16 (A7.7.153/197), LDRD literal (A7.7.53), LDREX/STREX offsets
// (A7.7.52/167), VFNMA (A7.7.234), VCVTB/VCVTT (A7.7.225) and the 64-bit
// VMOV core/FP transfers (A7.7.227).
TEST(DecoderTest, DecodesConformanceGapEncodings) {
    expectDecoded({
        {.raw = 0xea900f01U, .kind = teq, .rn = 0U, .rm = 1U, .set_flags = true},
        {.raw = 0xf0900f05U, .kind = teq, .rn = 0U, .imm = 5U, .set_flags = true},
        {.raw = 0xbfe8U, .kind = it, .condition = Condition::al},
        {.raw = 0xf3af80f0U, .kind = nop}, // DBG #0
        {.raw = 0xf3af8014U, .kind = nop}, // CSDB
        {.raw = 0xf3ef8000U, .kind = mrs, .rd = 0U, .imm = 0U}, // APSR
        {.raw = 0xf3ef8003U, .kind = mrs, .rd = 0U, .imm = 3U}, // XPSR
        {.raw = 0xf3808800U, .kind = msr, .rn = 0U, .imm = 0U}, // MSR APSR
        {.raw = 0xf3210007U, .kind = ssat16, .rd = 0U, .rn = 1U, .imm = 8U},
        {.raw = 0xf3a10008U, .kind = usat16, .rd = 0U, .rn = 1U, .imm = 8U},
        {.raw = 0xe9df0102U, .kind = ldrd, .form = OperandForm::literal,
            .rd = 0U, .ra = 1U, .imm = 8U},
        {.raw = 0xf81f0004U, .kind = ldrb, .form = OperandForm::literal, .add = false},
        {.raw = 0xf83f0004U, .kind = ldrh, .form = OperandForm::literal, .add = false},
        {.raw = 0xf91f0004U, .kind = ldrsb, .form = OperandForm::literal, .add = false},
        {.raw = 0xf93f0004U, .kind = ldrsh, .form = OperandForm::literal, .add = false},
        {.raw = 0xee900ac1U, .kind = vfnma},
        {.raw = 0xeeb20a60U, .kind = vcvtb_f32_f16, .rd = 0U, .rm = 1U},
        {.raw = 0xeeb20ae0U, .kind = vcvtt_f32_f16, .rd = 0U, .rm = 1U},
        {.raw = 0xeeb30a60U, .kind = vcvtb_f16_f32, .rd = 0U, .rm = 1U},
        {.raw = 0xeeb30ae0U, .kind = vcvtt_f16_f32, .rd = 0U, .rm = 1U},
        {.raw = 0xec410a11U, .kind = vmov_core_pair_to_fp, .rd = 2U, .rn = 0U, .ra = 1U},
        {.raw = 0xec510a11U, .kind = vmov_fp_to_core_pair, .rd = 2U, .rn = 0U, .ra = 1U},
        {0xfb213002U, dsp_multiply},
        {0xfb51f002U, dsp_multiply},
        {0xfa41f082U, extend_accumulate},
        {0xfa91f012U, dsp_parallel},
        {0xfa81f022U, dsp_parallel},
        {0xfbc20183U, dsp_long_multiply},
        {0xfa81f052U, dsp_parallel},
        {0xfa81f062U, dsp_parallel},
        {0xfa2ff081U, extend_accumulate}, // SXTB16
        {0xfa3ff081U, extend_accumulate}, // UXTB16
    });
    // VCMPE sets the E select bit, VCMP does not.
    const auto vcmpe = decode(0xeeb40ae0U);
    ASSERT_TRUE(vcmpe);
    EXPECT_TRUE(vcmpe->fp_exact);
    const auto vcmp = decode(0xeeb40a60U);
    ASSERT_TRUE(vcmp);
    EXPECT_FALSE(vcmp->fp_exact);
}


// UDF #0 is permanently undefined; empty PUSH, reserved BX low bits, and
// reserved VMRS selectors are UNPREDICTABLE/undefined. YIELD (0xBF10) is a
// valid hint (A7.7.263) and must decode, not be rejected.
TEST(DecoderTest, RejectsPrefixesAndReservedEncodings) {
    expectDecoded({
        {0xdf00U, svc},
        {0xb2f6U, uxtb},
        {.raw = 0xba5bU, .kind = rev16, .rd = 3U, .rm = 3U},
        {0xfb93f1f2U, sdiv},
        {0xfb821203U, smull},
        {0xfa85f547U, uadd8},
        {0xfaa3f587U, sel},
        {0xbf10U, nop}, // YIELD is a valid hint; model may classify it as nop.
    });
    expectRejected({
        0xf000U, // The 16-bit decoder rejects a wide prefix.
        0xde00U, // UDF #0: permanently undefined (A7.7.193).
        0xb400U, // Empty PUSH register list.
        0x4701U, // Reserved branch-exchange low bits.
        0xeef10a20U, // Unsupported general VMRS register selector.
    });
}

} // namespace
