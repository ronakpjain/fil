#pragma once

/** @file instruction.hpp
 *  @brief Semantic Thumb instruction representation and architectural helpers.
 */

#include <cstdint>

namespace fil::cpu {

/** @brief Tests whether a value is an ARMv7-M EXC_RETURN token. */
[[nodiscard]] constexpr bool isExceptionReturn(const std::uint32_t value) noexcept {
    switch (value) {
    case 0xfffffff1U:
    case 0xfffffff9U:
    case 0xfffffffdU:
    case 0xffffffe1U:
    case 0xffffffe9U:
    case 0xffffffedU:
        return true;
    default:
        return false;
    }
}

/**
 * @brief Tests whether a value is a reserved EXC_RETURN encoding.
 *
 * ARMv7-M B1.5.8 reserves every value with bits[31:5] all ones that is not one
 * of the architecturally defined EXC_RETURN tokens; loading PC with one raises
 * UsageFault INVPC.
 */
[[nodiscard]] constexpr bool isReservedExceptionReturn(const std::uint32_t value) noexcept {
    return (value & 0xffffffe0U) == 0xffffffe0U && !isExceptionReturn(value);
}

/** @brief ARM condition-code encodings. */
enum class Condition : std::uint8_t {
    eq = 0x0,
    ne = 0x1,
    cs = 0x2,
    cc = 0x3,
    mi = 0x4,
    pl = 0x5,
    vs = 0x6,
    vc = 0x7,
    hi = 0x8,
    ls = 0x9,
    ge = 0xa,
    lt = 0xb,
    gt = 0xc,
    le = 0xd,
    al = 0xe,
    nv = 0xf,
};

/** @brief Shift operations shared by decoder and executor. */
enum class ShiftType : std::uint8_t {
    lsl,
    lsr,
    asr,
    ror,
    rrx,
};

/** @brief Source form carried by a semantic decoded instruction. */
enum class OperandForm : std::uint8_t {
    none,
    immediate,
    register_value,
    literal,
    register_list,
};

/** @brief Instruction operations currently understood by the Cortex-M4 core. */
enum class InstrKind : std::uint8_t {
    undefined,
    mov,
    movw,
    movt,
    add,
    adc,
    sub,
    sbc,
    rsb,
    cmp,
    cmn,
    tst,
    and_,
    orr,
    eor,
    bic,
    mvn,
    orn,
    mul,
    mla,
    mls,
    umull,
    udiv,
    clz,
    bfc,
    ubfx,
    sxtb,
    sxth,
    uxtb,
    uxth,
    rev,
    rev16,
    revsh,
    sdiv,
    smull,
    uadd8,
    sel,
    lsl,
    lsr,
    asr,
    ror,
    rrx,
    ldr,
    str,
    ldrb,
    strb,
    ldrh,
    strh,
    ldrsb,
    ldrsh,
    ldrd,
    strd,
    ldm,
    stm,
    push,
    pop,
    b,
    bl,
    bx,
    blx,
    tbb,
    tbh,
    cbz,
    cbnz,
    it,
    nop,
    dmb,
    dsb,
    isb,
    svc,
    mrs,
    msr,
    cps,
    wfi,
    wfe,
    sev,
    vstm,
    vldm,
    vldr,
    vstr,
    vmov_core_to_single,
    vmov_single_to_core,
    vmov_single,
    vmov_immediate,
    vcvt_f32_s32,
    vcvt_f32_u32,
    vcvt_s32_f32,
    vcvt_u32_f32,
    vadd,
    vsub,
    vmul,
    vnmul,
    vdiv,
    vfma,
    vfms,
    vfnms,
    vcmp,
    vneg,
    vabs,
    vsqrt,
    vmrs,
    bkpt,
    // Exclusive access, long-multiply-accumulate, and ARMv7E-M DSP additions.
    ldrex,
    strex,
    smlal,
    umlal,
    ssat,
    usat,
    pkh,
    sadd8,
    sadd16,
    ssub8,
    ssub16,
    uadd16,
    usub8,
    usub16,
    sasx,
    ssax,
    uasx,
    usax,
    qadd,
    qsub,
    qdadd,
    qdsub,
    usad8,
    usada8,
    rbit,
    bfi,
    sbfx,
    clrex,
    vmsr,
    vmrs_core,
    // VCVTR variants use FPSCR.RMode; the non-R VCVT kinds above truncate.
    vcvtr_s32_f32,
    vcvtr_u32_f32,
    // ARMv7E-M / FPv4-SP additions from the conformance audit.
    teq,
    ssat16,
    usat16,
    vfnma,
    vcvtb_f32_f16,
    vcvtt_f32_f16,
    vcvtb_f16_f32,
    vcvtt_f16_f32,
    vmov_core_pair_to_fp,
    vmov_fp_to_core_pair,
    dsp_parallel,
    dsp_multiply,
    dsp_long_multiply,
    extend_accumulate,
};

/** @brief Decoder output with operands normalized for instruction handlers. */
struct DecodedInstruction {
    InstrKind kind{InstrKind::undefined};
    Condition condition{Condition::al};
    OperandForm form{OperandForm::none};
    std::uint8_t rd{0};
    std::uint8_t rn{0};
    std::uint8_t rm{0};
    std::uint8_t ra{0};
    std::uint32_t imm{0};
    std::int32_t branch_offset{0};
    std::uint16_t register_list{0};
    ShiftType shift_type{ShiftType::lsl};
    std::uint8_t shift_amount{0};
    bool set_flags{false};
    bool index{true};
    bool add{true};
    bool writeback{false};
    bool immediate_carry_valid{false};
    bool immediate_carry{false};
    bool fp_double{false};
    bool is_32bit{false};
    std::uint32_t raw{0};
    /** @brief Access width for exclusive transfers (1/2/4 bytes). */
    std::uint8_t access_width{4U};
    /** @brief VCMPE (exact, quiet) selector / half-conversion top selector. */
    bool fp_exact{false};
    /** @brief MSR APSR byte-mask field (bits[11:10] of the second halfword). */
    std::uint8_t msr_mask{0U};
};

/** @brief Result of an add-with-carry operation, including all APSR flags. */
struct AddResult {
    std::uint32_t value{0};
    bool n{false};
    bool z{false};
    bool c{false};
    bool v{false};
};

/** @brief Result of a shift operation and its carry output. */
struct ShiftResult {
    std::uint32_t value{0};
    bool carry{false};
};

/** @brief Performs ARM AddWithCarry without signed-overflow undefined behavior. */
[[nodiscard]] AddResult addWithCarry(
    std::uint32_t x,
    std::uint32_t y,
    bool carry_in
) noexcept;

/** @brief Performs an ARM shift and returns the resulting carry bit. */
[[nodiscard]] ShiftResult shiftC(
    std::uint32_t value,
    ShiftType type,
    std::uint32_t amount,
    bool old_carry
) noexcept;

/** @brief Evaluates one ARM condition against an xPSR value. */
[[nodiscard]] bool conditionPasses(Condition condition, std::uint32_t xpsr) noexcept;

/** @brief Returns whether an IT state denotes an active block. */
[[nodiscard]] constexpr bool inItBlock(const std::uint8_t it_state) noexcept {
    return (it_state & 0x0fU) != 0;
}

/** @brief Gets the condition applying to the current IT-block slot. */
[[nodiscard]] constexpr Condition currentItCondition(const std::uint8_t it_state) noexcept {
    return static_cast<Condition>((it_state >> 4U) & 0x0fU);
}

/** @brief Advances the compact architectural IT state by one instruction. */
[[nodiscard]] std::uint8_t advanceItState(std::uint8_t it_state) noexcept;

/**
 * @brief Base Cortex-M4 pipeline cycles for one decoded instruction.
 *
 * Models the ARM DDI0439C 3-stage pipeline without flash fetch stalls or
 * taken-branch refill (added separately). Multi-register forms scale with
 * the register-list population count; UDIV/SDIV use `divideCycles()`.
 * Condition-failed instructions always retire for 1 cycle; the caller
 * handles that case before consulting this table.
 */
[[nodiscard]] std::uint16_t basePipelineCycles(const DecodedInstruction& instruction) noexcept;

/**
 * @brief Extra pipeline-refill cycles when the program counter is
 * discontinuous after the instruction (taken branch, call, return to PC).
 *
 * Uniformly +2, except CBZ/CBNZ which pay +1 on the taken path, matching
 * the DDI0439C taken-branch refill within one cycle. Returns 0 when the
 * instruction retired sequentially (no refill).
 */
[[nodiscard]] std::uint16_t takenBranchPenalty(InstrKind kind) noexcept;

/**
 * @brief Data-dependent UDIV/SDIV timing: 2 for a zero divisor, otherwise
 * `12 - clz(divisor) * 10 / 32` (3-12 cycles), modelling early termination.
 */
[[nodiscard]] std::uint16_t divideCycles(std::uint32_t divisor) noexcept;

} // namespace fil::cpu
