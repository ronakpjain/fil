#pragma once

/** @file emit_aarch64.hpp
 *  @brief Clean, compact AArch64 machine-code emitter for fil::cpu::NativeJit.
 */

#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/native_jit.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fil::cpu::aarch64 {

// Register assignment:
//   w2..w14 : guest r0..r12
//   w15     : guest r14 (LR)
//   w19     : active guest SP (r13)
//   x20     : NativeRunContext* ctx
//   x21     : remaining instruction budget
//   x22     : remaining cycle budget
//   x23     : sram_bytes (host pointer)
//   w24     : sram_base (guest address)
//   w25     : last retired fetch packed as (pc | (size == 4)), or 0xFFFFFFFF if none
//   x26     : sram_size (zero-extended 64-bit)
//   x27     : dispatch_table (void* const*)
//   w28     : guest NZCV flags in bits [31:28]
//   x0,x1,x16 : scratch
//   w17     : nonseq_delta for current block entry (0 when sequential or nonseq_delta==0)
inline constexpr std::uint32_t kSp = 19U;
inline constexpr std::uint32_t kCtx = 20U;
inline constexpr std::uint32_t kRemIns = 21U;
inline constexpr std::uint32_t kRemCyc = 22U;
inline constexpr std::uint32_t kSramPtr = 23U;
inline constexpr std::uint32_t kSramBase = 24U;
inline constexpr std::uint32_t kLastFetch = 25U;
inline constexpr std::uint32_t kSramSize = 26U;
inline constexpr std::uint32_t kTable = 27U;
inline constexpr std::uint32_t kNzcv = 28U;
inline constexpr std::uint32_t kDelta = 17U;
inline constexpr std::uint32_t kFrameBytes = 112U;
inline constexpr std::uint32_t kSlotCpu = 96U;
inline constexpr std::uint32_t kSlotSpDirty = 104U;

[[nodiscard]] constexpr std::uint32_t guestReg(const std::uint8_t r) noexcept {
    if (r < 13U) return static_cast<std::uint32_t>(r) + 2U;
    if (r == 13U) return kSp;
    return 15U; // LR (r14)
}

class Assembler {
public:
    struct Fixup {
        std::size_t word_index;
        std::size_t label;
        std::uint8_t kind; // 0=b26, 1=bcond19, 2=cbz19
    };

    std::vector<std::uint32_t> words;
    std::vector<std::size_t> labels;
    std::vector<Fixup> fixups;

    void emit(const std::uint32_t word) { words.push_back(word); }

    std::size_t makeLabel() {
        labels.push_back(static_cast<std::size_t>(-1));
        return labels.size() - 1U;
    }

    void bind(const std::size_t label) { labels[label] = words.size(); }

    bool patch() {
        for (const auto& f : fixups) {
            const auto target = labels[f.label];
            if (target == static_cast<std::size_t>(-1)) return false;
            const auto delta = static_cast<std::int64_t>(target) - static_cast<std::int64_t>(f.word_index);
            if (f.kind == 0U) {
                if (delta < -(1LL << 25) || delta >= (1LL << 25)) return false;
                words[f.word_index] |= static_cast<std::uint32_t>(delta) & 0x03FFFFFFU;
            } else {
                if (delta < -(1LL << 18) || delta >= (1LL << 18)) return false;
                words[f.word_index] |= (static_cast<std::uint32_t>(delta) & 0x7FFFFU) << 5U;
            }
        }
        return true;
    }

    // Move immediates
    void movImm32(const std::uint32_t rd, const std::uint32_t imm) {
        emit(0x52800000U | ((imm & 0xFFFFU) << 5U) | rd);
        if ((imm >> 16U) != 0U) emit(0x72A00000U | (((imm >> 16U) & 0xFFFFU) << 5U) | rd);
    }

    void movImm64(const std::uint32_t rd, const std::uint64_t imm) {
        emit(0xD2800000U | (static_cast<std::uint32_t>(imm & 0xFFFFU) << 5U) | rd);
        for (std::uint32_t hw = 1U; hw < 4U; ++hw) {
            const auto chunk = static_cast<std::uint32_t>((imm >> (hw * 16U)) & 0xFFFFU);
            if (chunk != 0U) emit(0xF2800000U | (hw << 21U) | (chunk << 5U) | rd);
        }
    }

    void movW(const std::uint32_t rd, const std::uint32_t rn) {
        if (rd != rn) emit(0x2A0003E0U | (rn << 16U) | rd); // orr wd, wzr, wn
    }
    void movX(const std::uint32_t rd, const std::uint32_t rn) {
        if (rd != rn) emit(0xAA0003E0U | (rn << 16U) | rd); // orr xd, xzr, xn
    }

    // 32-bit ADD/SUB (op: 0=ADD, 1=ADDS, 2=SUB, 3=SUBS)
    void addSubImm32(const std::uint32_t op, const std::uint32_t rd, const std::uint32_t rn,
                     const std::uint32_t imm12) {
        emit((op << 29U) | 0x11000000U | ((imm12 & 0xFFFU) << 10U) | (rn << 5U) | rd);
    }
    void addSubReg32(const std::uint32_t op, const std::uint32_t rd, const std::uint32_t rn,
                     const std::uint32_t rm, const std::uint32_t shift = 0U, const std::uint32_t amt = 0U) {
        emit((op << 29U) | 0x0B000000U | (shift << 22U) | (rm << 16U) | ((amt & 31U) << 10U) | (rn << 5U) | rd);
    }
    void addSubImm64(const std::uint32_t op, const std::uint32_t rd, const std::uint32_t rn,
                     const std::uint32_t imm12) {
        emit((op << 29U) | 0x91000000U | ((imm12 & 0xFFFU) << 10U) | (rn << 5U) | rd);
    }
    void addSubReg64(const std::uint32_t op, const std::uint32_t rd, const std::uint32_t rn,
                     const std::uint32_t rm) {
        emit((op << 29U) | 0x8B000000U | (rm << 16U) | (rn << 5U) | rd);
    }
    void cmpW(const std::uint32_t rn, const std::uint32_t rm) { addSubReg32(3U, 31U, rn, rm); }
    void cmpImmW(const std::uint32_t rn, const std::uint32_t imm12) { addSubImm32(3U, 31U, rn, imm12); }
    void cmpX(const std::uint32_t rn, const std::uint32_t rm) { addSubReg64(3U, 31U, rn, rm); }
    void cmpImmX(const std::uint32_t rn, const std::uint32_t imm12) { addSubImm64(3U, 31U, rn, imm12); }

    void adc32(const bool sub, const bool flags, const std::uint32_t rd,
               const std::uint32_t rn, const std::uint32_t rm) {
        const std::uint32_t op = (sub ? 0x40000000U : 0U) | (flags ? 0x20000000U : 0U);
        emit(0x1A000000U | op | (rm << 16U) | (rn << 5U) | rd);
    }

    // Logical 32-bit (opc: 0=AND, 1=ORR, 2=EOR, 3=ANDS; n=invert rm)
    void logicReg32(const std::uint32_t opc, const bool invert, const std::uint32_t rd,
                    const std::uint32_t rn, const std::uint32_t rm,
                    const std::uint32_t shift = 0U, const std::uint32_t amt = 0U) {
        emit((opc << 29U) | 0x0A000000U | (shift << 22U) | (invert ? 0x00200000U : 0U)
             | (rm << 16U) | ((amt & 31U) << 10U) | (rn << 5U) | rd);
    }

    // Shifts & bitfield
    void shiftVar32(const std::uint32_t op2, const std::uint32_t rd,
                    const std::uint32_t rn, const std::uint32_t rm) {
        emit(0x1AC02000U | (op2 << 10U) | (rm << 16U) | (rn << 5U) | rd);
    }
    void ubfm32(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t immr, const std::uint32_t imms) {
        emit(0x53000000U | (immr << 16U) | (imms << 10U) | (rn << 5U) | rd);
    }
    void sbfm32(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t immr, const std::uint32_t imms) {
        emit(0x13000000U | (immr << 16U) | (imms << 10U) | (rn << 5U) | rd);
    }
    void bfm32(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t immr, const std::uint32_t imms) {
        emit(0x33000000U | (immr << 16U) | (imms << 10U) | (rn << 5U) | rd);
    }
    void extr32(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t rm, const std::uint32_t lsb) {
        emit(0x13800000U | (rm << 16U) | ((lsb & 31U) << 10U) | (rn << 5U) | rd);
    }
    void ubfm64(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t immr, const std::uint32_t imms) {
        emit(0xD3400000U | (immr << 16U) | (imms << 10U) | (rn << 5U) | rd);
    }

    // 1-source 32-bit
    void rbit32(const std::uint32_t rd, const std::uint32_t rn) { emit(0x5AC00000U | (rn << 5U) | rd); }
    void rev16_32(const std::uint32_t rd, const std::uint32_t rn) { emit(0x5AC00400U | (rn << 5U) | rd); }
    void rev32(const std::uint32_t rd, const std::uint32_t rn) { emit(0x5AC00800U | (rn << 5U) | rd); }
    void clz32(const std::uint32_t rd, const std::uint32_t rn) { emit(0x5AC01000U | (rn << 5U) | rd); }

    // Multiply / Divide
    void madd32(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t rm, const std::uint32_t ra) {
        emit(0x1B000000U | (rm << 16U) | (ra << 10U) | (rn << 5U) | rd);
    }
    void msub32(const std::uint32_t rd, const std::uint32_t rn, const std::uint32_t rm, const std::uint32_t ra) {
        emit(0x1B008000U | (rm << 16U) | (ra << 10U) | (rn << 5U) | rd);
    }
    void umull(const std::uint32_t xd, const std::uint32_t wn, const std::uint32_t wm) {
        emit(0x9BA07C00U | (wm << 16U) | (wn << 5U) | xd);
    }
    void smull(const std::uint32_t xd, const std::uint32_t wn, const std::uint32_t wm) {
        emit(0x9B207C00U | (wm << 16U) | (wn << 5U) | xd);
    }
    void udiv64(const std::uint32_t xd, const std::uint32_t xn, const std::uint32_t xm) {
        emit(0x9AC00800U | (xm << 16U) | (xn << 5U) | xd);
    }
    void msub64(const std::uint32_t xd, const std::uint32_t xn, const std::uint32_t xm, const std::uint32_t xa) {
        emit(0x9B008000U | (xm << 16U) | (xa << 10U) | (xn << 5U) | xd);
    }
    void csel64(const std::uint32_t xd, const std::uint32_t xn, const std::uint32_t xm, const std::uint32_t cond) {
        emit(0x9A800000U | (xm << 16U) | (cond << 12U) | (xn << 5U) | xd);
    }
    void csel32(const std::uint32_t wd, const std::uint32_t wn, const std::uint32_t wm, const std::uint32_t cond) {
        emit(0x1A800000U | (wm << 16U) | (cond << 12U) | (wn << 5U) | wd);
    }

    // Flags
    void mrsNzcv(const std::uint32_t rt) { emit(0xD53B4200U | rt); }
    void msrNzcv(const std::uint32_t rt) { emit(0xD51B4200U | rt); }

    // Load / Store unsigned offset
    void ldr32(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t off) {
        emit(0xB9400000U | ((off >> 2U) << 10U) | (rn << 5U) | rt);
    }
    void str32(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t off) {
        emit(0xB9000000U | ((off >> 2U) << 10U) | (rn << 5U) | rt);
    }
    void ldr64(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t off) {
        emit(0xF9400000U | ((off >> 3U) << 10U) | (rn << 5U) | rt);
    }
    void str64(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t off) {
        emit(0xF9000000U | ((off >> 3U) << 10U) | (rn << 5U) | rt);
    }
    void ldrb(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t off) {
        emit(0x39400000U | (off << 10U) | (rn << 5U) | rt);
    }

    // Load / Store with 64-bit register index [Xn, Xm]
    void ldrIndexed(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t rm,
                    const std::uint32_t width, const bool sign) {
        const std::uint32_t op = width == 1U ? (sign ? 0x38E06800U : 0x38606800U)
            : width == 2U ? (sign ? 0x78E06800U : 0x78606800U) : 0xB8606800U;
        emit(op | (rm << 16U) | (rn << 5U) | rt);
    }
    void strIndexed(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t rm,
                    const std::uint32_t width) {
        const std::uint32_t op = width == 1U ? 0x38206800U
            : width == 2U ? 0x78206800U : 0xB8206800U;
        emit(op | (rm << 16U) | (rn << 5U) | rt);
    }
    void ldr64Scaled(const std::uint32_t rt, const std::uint32_t rn, const std::uint32_t rm) {
        emit(0xF8607800U | (rm << 16U) | (rn << 5U) | rt); // ldr xt, [xn, xm, lsl #3]
    }

    // Branches
    void b(const std::size_t label) {
        fixups.push_back({words.size(), label, 0U});
        emit(0x14000000U);
    }
    void bCond(const std::uint32_t cond, const std::size_t label) {
        fixups.push_back({words.size(), label, 1U});
        emit(0x54000000U | (cond & 0xFU));
    }
    void cbzW(const std::uint32_t rt, const std::size_t label) {
        fixups.push_back({words.size(), label, 2U});
        emit(0x34000000U | rt);
    }
    void cbnzW(const std::uint32_t rt, const std::size_t label) {
        fixups.push_back({words.size(), label, 2U});
        emit(0x35000000U | rt);
    }
    void cbzX(const std::uint32_t rt, const std::size_t label) {
        fixups.push_back({words.size(), label, 2U});
        emit(0xB4000000U | rt);
    }
    void cbnzX(const std::uint32_t rt, const std::size_t label) {
        fixups.push_back({words.size(), label, 2U});
        emit(0xB5000000U | rt);
    }
    void br(const std::uint32_t rn) { emit(0xD61F0000U | (rn << 5U)); }
    void ret() { emit(0xD65F03C0U); }
};

// Emit updating N and Z in kNzcv from register `res` while preserving C and V (and optionally updating C).
inline void updateNZ(Assembler& a, const std::uint32_t res, const bool update_c = false,
                     const std::uint32_t carry_bit_reg = 31U) {
    a.cmpImmW(res, 0U);
    a.mrsNzcv(0U);
    // Keep C,V (or V only if update_c) in kNzcv, insert N,Z from w0.
    // Use w16 for masks so carry_bit_reg (typically w1) stays intact!
    a.movImm32(16U, update_c ? 0x10000000U : 0x30000000U);
    a.logicReg32(0U, false, kNzcv, kNzcv, 16U);
    a.movImm32(16U, 0xC0000000U);
    a.logicReg32(0U, false, 0U, 0U, 16U);
    a.logicReg32(1U, false, kNzcv, kNzcv, 0U);
    if (update_c) {
        // carry_bit_reg bit 0 -> bit 29 of kNzcv
        a.ubfm32(0U, carry_bit_reg, 3U, 0U);
        a.logicReg32(1U, false, kNzcv, kNzcv, 0U);
    }
}

inline void updateNZConstCarry(Assembler& a, const std::uint32_t res, const bool carry) {
    a.cmpImmW(res, 0U);
    a.mrsNzcv(0U);
    a.movImm32(1U, 0x10000000U);
    a.logicReg32(0U, false, kNzcv, kNzcv, 1U);
    a.movImm32(1U, 0xC0000000U);
    a.logicReg32(0U, false, 0U, 0U, 1U);
    a.logicReg32(1U, false, kNzcv, kNzcv, 0U);
    if (carry) {
        a.movImm32(1U, 0x20000000U);
        a.logicReg32(1U, false, kNzcv, kNzcv, 1U);
    }
}

// Compute shifted Rm into w16; if `need_carry`, sets w1 bit 0 = shifter carry.
inline void emitShiftedOperand(Assembler& a, const DecodedInstruction& d, const bool need_carry) {
    const auto rm = guestReg(d.rm);
    if (d.shift_amount == 0U) {
        a.movW(16U, rm);
        return;
    }
    const auto amt = static_cast<std::uint32_t>(d.shift_amount);
    switch (d.shift_type) {
    case ShiftType::lsl:
        if (need_carry) a.ubfm32(1U, rm, 32U - amt, 32U - amt);
        a.ubfm32(16U, rm, 32U - amt, 31U - amt);
        break;
    case ShiftType::lsr:
        if (amt == 32U) {
            if (need_carry) a.ubfm32(1U, rm, 31U, 31U);
            a.movImm32(16U, 0U);
        } else {
            if (need_carry) a.ubfm32(1U, rm, amt - 1U, amt - 1U);
            a.ubfm32(16U, rm, amt, 31U);
        }
        break;
    case ShiftType::asr:
        if (amt == 32U) {
            if (need_carry) a.ubfm32(1U, rm, 31U, 31U);
            a.sbfm32(16U, rm, 31U, 31U);
        } else {
            if (need_carry) a.ubfm32(1U, rm, amt - 1U, amt - 1U);
            a.sbfm32(16U, rm, amt, 31U);
        }
        break;
    case ShiftType::ror:
        a.extr32(16U, rm, rm, amt);
        if (need_carry) a.ubfm32(1U, 16U, 31U, 31U);
        break;
    case ShiftType::rrx:
        if (need_carry) a.ubfm32(1U, rm, 0U, 0U);
        a.ubfm32(16U, rm, 1U, 31U);
        a.ubfm32(0U, kNzcv, 29U, 29U);
        a.ubfm32(0U, 0U, 1U, 0U); // bit 0 -> bit 31
        a.logicReg32(1U, false, 16U, 16U, 0U);
        break;
    }
}

inline void emitMarkSpDirty(Assembler& a, const std::uint8_t reg) {
    if (reg == 13U) {
        a.movImm32(16U, 1U);
        a.str32(16U, 31U, kSlotSpDirty);
    }
}

inline void emitAluOp(Assembler& a, const JitBlockOp& op, bool& host_flags_live) {
    const auto& d = op.decoded;
    host_flags_live = false;
    if (op.is_literal_load) {
        a.movImm32(guestReg(d.rd), op.literal_value);
        emitMarkSpDirty(a, d.rd);
        return;
    }

    const auto rd = guestReg(d.rd);
    const auto rn = guestReg(d.rn);
    const auto rm = guestReg(d.rm);
    const bool imm = d.form == OperandForm::immediate;
    const bool has_shift = !imm && (d.shift_amount != 0U || d.shift_type == ShiftType::rrx);

    auto loadRhs = [&](const bool need_carry) -> std::uint32_t {
        if (imm) { a.movImm32(16U, d.imm); return 16U; }
        if (!has_shift) return rm;
        emitShiftedOperand(a, d, need_carry);
        return 16U;
    };

    switch (d.kind) {
    case InstrKind::nop:
    case InstrKind::wfi:
    case InstrKind::dmb:
    case InstrKind::dsb:
    case InstrKind::isb:
        return;

    case InstrKind::mov: {
        const bool need_carry = d.set_flags && has_shift;
        const auto src = loadRhs(need_carry);
        a.movW(rd, src);
        emitMarkSpDirty(a, d.rd);
        if (d.set_flags) {
            if (imm && d.immediate_carry_valid) updateNZConstCarry(a, rd, d.immediate_carry);
            else if (need_carry) updateNZ(a, rd, true, 1U);
            else updateNZ(a, rd);
        }
        return;
    }
    case InstrKind::movw:
        a.movImm32(rd, d.imm & 0xFFFFU);
        emitMarkSpDirty(a, d.rd);
        return;
    case InstrKind::movt:
        a.emit(0x72A00000U | ((d.imm & 0xFFFFU) << 5U) | rd); // movk wd, #imm16, lsl #16
        emitMarkSpDirty(a, d.rd);
        return;
    case InstrKind::mvn: {
        const bool need_carry = d.set_flags && has_shift;
        const auto src = loadRhs(need_carry);
        a.logicReg32(1U, true, rd, 31U, src); // orn wd, wzr, src
        emitMarkSpDirty(a, d.rd);
        if (d.set_flags) {
            if (imm && d.immediate_carry_valid) updateNZConstCarry(a, rd, d.immediate_carry);
            else if (need_carry) updateNZ(a, rd, true, 1U);
            else updateNZ(a, rd);
        }
        return;
    }
    case InstrKind::add:
    case InstrKind::sub: {
        const bool is_sub = d.kind == InstrKind::sub;
        const std::uint32_t op_code = (is_sub ? 2U : 0U) | (d.set_flags ? 1U : 0U);
        if (imm && d.imm <= 0xFFFU) {
            a.addSubImm32(op_code, rd, rn, d.imm);
        } else if (!imm && has_shift && d.shift_type != ShiftType::ror && d.shift_type != ShiftType::rrx
                   && d.shift_amount < 32U) {
            const std::uint32_t st = d.shift_type == ShiftType::lsl ? 0U
                : d.shift_type == ShiftType::lsr ? 1U : 2U;
            a.addSubReg32(op_code, rd, rn, rm, st, d.shift_amount);
        } else {
            const auto rhs = loadRhs(false);
            a.addSubReg32(op_code, rd, rn, rhs);
        }
        emitMarkSpDirty(a, d.rd);
        if (d.set_flags) { a.mrsNzcv(kNzcv); host_flags_live = true; }
        return;
    }
    case InstrKind::rsb: {
        const auto rhs = loadRhs(false);
        a.addSubReg32(d.set_flags ? 3U : 2U, rd, rhs, rn);
        emitMarkSpDirty(a, d.rd);
        if (d.set_flags) { a.mrsNzcv(kNzcv); host_flags_live = true; }
        return;
    }
    case InstrKind::adc:
    case InstrKind::sbc: {
        const auto rhs = loadRhs(false);
        a.msrNzcv(kNzcv);
        a.adc32(d.kind == InstrKind::sbc, d.set_flags, rd, rn, rhs);
        emitMarkSpDirty(a, d.rd);
        if (d.set_flags) { a.mrsNzcv(kNzcv); host_flags_live = true; }
        return;
    }
    case InstrKind::cmp:
    case InstrKind::cmn: {
        const std::uint32_t op_code = d.kind == InstrKind::cmp ? 3U : 1U;
        if (imm && d.imm <= 0xFFFU) a.addSubImm32(op_code, 31U, rn, d.imm);
        else {
            const auto rhs = loadRhs(false);
            a.addSubReg32(op_code, 31U, rn, rhs);
        }
        a.mrsNzcv(kNzcv);
        host_flags_live = true;
        return;
    }
    case InstrKind::and_:
    case InstrKind::orr:
    case InstrKind::eor:
    case InstrKind::bic:
    case InstrKind::orn:
    case InstrKind::tst:
    case InstrKind::teq: {
        const bool is_test = d.kind == InstrKind::tst || d.kind == InstrKind::teq;
        const bool flags = is_test || d.set_flags;
        const bool need_carry = flags && has_shift;
        const auto dst = is_test ? 0U : rd;
        const std::uint32_t opc = (d.kind == InstrKind::and_ || d.kind == InstrKind::bic || d.kind == InstrKind::tst) ? 0U
            : (d.kind == InstrKind::orr || d.kind == InstrKind::orn) ? 1U : 2U;
        const bool inv = d.kind == InstrKind::bic || d.kind == InstrKind::orn;
        if (!imm && !need_carry && has_shift && d.shift_type != ShiftType::rrx && d.shift_amount < 32U) {
            const std::uint32_t st = d.shift_type == ShiftType::lsl ? 0U
                : d.shift_type == ShiftType::lsr ? 1U
                : d.shift_type == ShiftType::asr ? 2U : 3U;
            a.logicReg32(opc, inv, dst, rn, rm, st, d.shift_amount);
        } else {
            const auto rhs = loadRhs(need_carry);
            a.logicReg32(opc, inv, dst, rn, rhs);
        }
        if (!is_test) emitMarkSpDirty(a, d.rd);
        if (flags) {
            if (imm && d.immediate_carry_valid) updateNZConstCarry(a, dst, d.immediate_carry);
            else if (need_carry) updateNZ(a, dst, true, 1U);
            else updateNZ(a, dst);
        }
        return;
    }
    case InstrKind::lsl:
    case InstrKind::lsr:
    case InstrKind::asr:
    case InstrKind::ror:
    case InstrKind::rrx: {
        if (imm || d.kind == InstrKind::rrx) {
            // Immediate shift: source is rm (for Thumb-16/32 shift imm).
            DecodedInstruction synth = d;
            synth.shift_type = d.kind == InstrKind::lsl ? ShiftType::lsl
                : d.kind == InstrKind::lsr ? ShiftType::lsr
                : d.kind == InstrKind::asr ? ShiftType::asr
                : d.kind == InstrKind::ror ? ShiftType::ror : ShiftType::rrx;
            const bool need_carry = d.set_flags && (d.shift_amount != 0U || d.kind == InstrKind::rrx);
            emitShiftedOperand(a, synth, need_carry);
            a.movW(rd, 16U);
            emitMarkSpDirty(a, d.rd);
            if (d.set_flags) {
                if (need_carry) updateNZ(a, rd, true, 1U);
                else updateNZ(a, rd);
            }
        } else {
            // Register-count shift: Thumb uses Rm & 0xFF (not masked to 31!).
            a.ubfm32(0U, rm, 0U, 7U); // shift count in w0 (0..255)
            const auto done = a.makeLabel();
            if (d.kind == InstrKind::ror) {
                const auto zero_shift = a.makeLabel();
                a.cbzW(0U, zero_shift);
                a.shiftVar32(3U, rd, rn, 0U);
                if (d.set_flags) { a.ubfm32(1U, rd, 31U, 31U); updateNZ(a, rd, true, 1U); }
                a.b(done);
                a.bind(zero_shift);
                a.movW(rd, rn);
                if (d.set_flags) updateNZ(a, rd);
                a.bind(done);
            } else {
                const auto small = a.makeLabel();
                const auto zero_shift = a.makeLabel();
                a.cbzW(0U, zero_shift);
                a.cmpImmW(0U, 32U);
                a.bCond(3U, small); // b.lo (count < 32)
                if (d.kind == InstrKind::asr) {
                    a.sbfm32(rd, rn, 31U, 31U);
                    if (d.set_flags) { a.ubfm32(1U, rn, 31U, 31U); updateNZ(a, rd, true, 1U); }
                } else {
                    if (d.set_flags) {
                        const auto over32 = a.makeLabel();
                        a.movImm32(1U, 0U);
                        a.bCond(8U, over32); // b.hi (count > 32)
                        if (d.kind == InstrKind::lsl) a.ubfm32(1U, rn, 0U, 0U);
                        else a.ubfm32(1U, rn, 31U, 31U);
                        a.bind(over32);
                    }
                    a.movImm32(rd, 0U);
                    if (d.set_flags) updateNZ(a, rd, true, 1U);
                }
                a.b(done);
                a.bind(small);
                if (d.set_flags) {
                    if (d.kind == InstrKind::lsl) {
                        a.movImm32(16U, 32U);
                        a.addSubReg32(2U, 16U, 16U, 0U);
                        a.shiftVar32(1U, 1U, rn, 16U); // lsr (32 - count)
                    } else {
                        a.addSubImm32(2U, 16U, 0U, 1U);
                        a.shiftVar32(1U, 1U, rn, 16U); // lsr (count - 1)
                    }
                    a.ubfm32(1U, 1U, 0U, 0U);
                }
                const std::uint32_t op2 = d.kind == InstrKind::lsl ? 0U
                    : d.kind == InstrKind::lsr ? 1U : 2U;
                a.shiftVar32(op2, rd, rn, 0U);
                if (d.set_flags) updateNZ(a, rd, true, 1U);
                a.b(done);
                a.bind(zero_shift);
                a.movW(rd, rn);
                if (d.set_flags) updateNZ(a, rd);
                a.bind(done);
            }
            emitMarkSpDirty(a, d.rd);
        }
        return;
    }
    case InstrKind::mul:
        a.madd32(rd, rn, rm, 31U);
        emitMarkSpDirty(a, d.rd);
        if (d.set_flags) updateNZ(a, rd);
        return;
    case InstrKind::mla:
        a.madd32(rd, rn, rm, guestReg(d.ra));
        emitMarkSpDirty(a, d.rd);
        return;
    case InstrKind::mls:
        a.msub32(rd, rn, rm, guestReg(d.ra));
        emitMarkSpDirty(a, d.rd);
        return;
    case InstrKind::umull:
    case InstrKind::smull:
        if (d.kind == InstrKind::umull) a.umull(0U, rn, rm);
        else a.smull(0U, rn, rm);
        a.movW(guestReg(d.rd), 0U);
        a.ubfm64(guestReg(d.ra), 0U, 32U, 63U);
        return;
    case InstrKind::sxtb:
    case InstrKind::sxth:
    case InstrKind::uxtb:
    case InstrKind::uxth: {
        const auto src = d.shift_amount != 0U
            ? (a.extr32(16U, rm, rm, d.shift_amount), 16U) : rm;
        const std::uint32_t top = (d.kind == InstrKind::sxtb || d.kind == InstrKind::uxtb) ? 7U : 15U;
        if (d.kind == InstrKind::sxtb || d.kind == InstrKind::sxth) a.sbfm32(rd, src, 0U, top);
        else a.ubfm32(rd, src, 0U, top);
        return;
    }
    case InstrKind::ubfx:
        a.ubfm32(rd, rn, d.shift_amount, d.shift_amount + d.imm - 1U);
        return;
    case InstrKind::sbfx:
        a.sbfm32(rd, rn, d.shift_amount, d.shift_amount + d.imm - 1U);
        return;
    case InstrKind::bfc:
        a.bfm32(rd, 31U, (32U - d.shift_amount) & 31U, d.imm - 1U);
        return;
    case InstrKind::bfi:
        a.bfm32(rd, rn, (32U - d.shift_amount) & 31U, d.imm - 1U);
        return;
    case InstrKind::rev: a.rev32(rd, rm); return;
    case InstrKind::rev16: a.rev16_32(rd, rm); return;
    case InstrKind::revsh: a.rev16_32(rd, rm); a.sbfm32(rd, rd, 0U, 15U); return;
    case InstrKind::rbit: a.rbit32(rd, rm); return;
    case InstrKind::clz: a.clz32(rd, rm); return;
    default: return;
    }
}

struct ColdMemStub {
    std::size_t entry_label;
    std::size_t resume_label;
    std::size_t fallback_label;
    std::uint32_t width;
    std::uint32_t target_reg;
    bool is_load;
    bool sign_extend;
};

struct BlockFallbackStub {
    std::size_t label;
    std::uint32_t prefix_count;
    std::uint32_t prefix_cycles;
    std::uint32_t exit_pc;
    std::uint32_t last_packed;
};

inline bool emitRegion(
    const std::vector<JitBasicBlock>& blocks,
    const std::uint32_t code_base,
    const std::uint32_t code_size,
    const std::uint32_t nonseq_delta,
    std::vector<std::uint32_t>& out_words,
    std::vector<std::size_t>& out_block_word_offsets
) {
    Assembler a;
    const auto L_dispatch = a.makeLabel();
    const auto L_publish = a.makeLabel();
    const auto L_ret = a.makeLabel();

    std::vector<std::size_t> L_block(blocks.size());
    std::vector<std::size_t> L_budget(blocks.size());
    for (std::size_t i = 0U; i < blocks.size(); ++i) {
        L_block[i] = a.makeLabel();
        L_budget[i] = a.makeLabel();
    }

    auto emitBankSp = [&](const bool store) {
        const auto msp = a.makeLabel();
        const auto done = a.makeLabel();
        a.ldr32(0U, 16U, static_cast<std::uint32_t>(offsetof(CpuState, xpsr)));
        a.movImm32(1U, xpsr_ipsr_mask);
        a.logicReg32(0U, false, 0U, 0U, 1U);
        a.cbnzW(0U, msp);
        a.ldr32(0U, 16U, static_cast<std::uint32_t>(offsetof(CpuState, control)));
        a.ubfm32(0U, 0U, 1U, 1U);
        a.cbzW(0U, msp);
        if (store) a.str32(kSp, 16U, static_cast<std::uint32_t>(offsetof(CpuState, psp)));
        else a.ldr32(kSp, 16U, static_cast<std::uint32_t>(offsetof(CpuState, psp)));
        a.b(done);
        a.bind(msp);
        if (store) a.str32(kSp, 16U, static_cast<std::uint32_t>(offsetof(CpuState, msp)));
        else a.ldr32(kSp, 16U, static_cast<std::uint32_t>(offsetof(CpuState, msp)));
        a.bind(done);
    };

    // --- Prologue (offset 0 = region entry function) ---
    a.addSubImm64(2U, 31U, 31U, kFrameBytes);
    for (std::uint32_t r = 19U; r <= 30U; ++r) a.str64(r, 31U, (r - 19U) * 8U);
    a.movX(kCtx, 0U);
    a.ldr64(16U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, cpu)));
    a.str64(16U, 31U, kSlotCpu);
    constexpr auto r_off = static_cast<std::uint32_t>(offsetof(CpuState, r));
    for (std::uint32_t r = 0U; r < 13U; ++r) a.ldr32(r + 2U, 16U, r_off + r * 4U);
    a.ldr32(15U, 16U, r_off + 14U * 4U);
    emitBankSp(false);
    a.str32(31U, 31U, kSlotSpDirty);
    a.ldr32(kNzcv, 16U, static_cast<std::uint32_t>(offsetof(CpuState, xpsr)));
    a.movImm32(0U, 0xF0000000U);
    a.logicReg32(0U, false, kNzcv, kNzcv, 0U);
    a.ldr64(kRemIns, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, instruction_budget)));
    a.ldr64(kRemCyc, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, cycle_budget)));
    a.ldr64(kSramPtr, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, sram_bytes)));
    a.ldr32(kSramBase, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, sram_base)));
    a.ldr32(kSramSize, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, sram_size)));
    a.ldr64(kTable, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, dispatch_table)));
    a.movImm32(kLastFetch, 0xFFFFFFFFU);
    if (nonseq_delta != 0U) {
        a.ldrb(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, entry_sequential)));
        a.movImm32(1U, nonseq_delta);
        a.cmpImmW(0U, 0U);
        a.csel32(kDelta, 31U, 1U, 1U); // ne -> 0, eq -> nonseq_delta
    }
    a.ldr32(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, next_pc)));
    a.b(L_dispatch);

    std::vector<ColdMemStub> cold_mem_stubs;
    std::vector<BlockFallbackStub> fallback_stubs;

    auto emitSubBudget = [&](const std::uint32_t ins_count, const std::uint32_t base_cyc, const bool add_delta) {
        if (ins_count != 0U) {
            if (ins_count <= 0xFFFU) a.addSubImm64(2U, kRemIns, kRemIns, ins_count);
            else { a.movImm32(16U, ins_count); a.addSubReg64(2U, kRemIns, kRemIns, 16U); }
        }
        if (add_delta && nonseq_delta != 0U) {
            a.addSubReg64(2U, kRemCyc, kRemCyc, kDelta);
        }
        if (base_cyc != 0U) {
            if (base_cyc <= 0xFFFU) a.addSubImm64(2U, kRemCyc, kRemCyc, base_cyc);
            else { a.movImm32(16U, base_cyc); a.addSubReg64(2U, kRemCyc, kRemCyc, 16U); }
        }
    };

    auto emitPackFetch = [&](const JitBlockOp& last_op) {
        a.movImm32(kLastFetch, last_op.pc | (last_op.size == 4U ? 1U : 0U));
    };

    // --- Emit each basic block ---
    for (std::size_t bi = 0U; bi < blocks.size(); ++bi) {
        const auto& blk = blocks[bi];
        a.bind(L_block[bi]);

        if (blk.ops.empty()) {
            a.movImm32(0U, blk.start_pc);
            a.movImm32(1U, static_cast<std::uint32_t>(NativeExitReason::fallback));
            a.b(L_publish);
            continue;
        }

        const auto n_ops = static_cast<std::uint32_t>(blk.ops.size());
        const auto& last_op = blk.ops.back();
        const std::uint32_t last_packed = last_op.pc | (last_op.size == 4U ? 1U : 0U);

        // --- O(1) pure-idle self-loop fast-forward ---
        if (blk.pure_idle_loop) {
            const std::uint32_t loop_delta = (blk.target_pc == blk.end_pc) ? 0U : nonseq_delta;
            const std::uint32_t loop_cycles = blk.taken_cycles + loop_delta;
            if (nonseq_delta != 0U) {
                // If entry nonseq_delta differs from steady-state loop_delta, retire 1 iteration first.
                const auto L_steady = a.makeLabel();
                a.cmpImmW(kDelta, loop_delta);
                a.bCond(0U, L_steady); // eq -> already steady
                a.cmpImmX(kRemIns, n_ops);
                a.bCond(3U, L_budget[bi]);
                a.addSubImm64(0U, 16U, kDelta, blk.taken_cycles);
                a.cmpX(kRemCyc, 16U);
                a.bCond(3U, L_budget[bi]);
                emitSubBudget(n_ops, blk.taken_cycles, true);
                a.movImm32(kLastFetch, last_packed);
                a.movImm32(kDelta, loop_delta);
                a.bind(L_steady);
            }
            a.movImm32(0U, n_ops);
            a.udiv64(0U, kRemIns, 0U);
            a.movImm32(1U, loop_cycles);
            a.udiv64(1U, kRemCyc, 1U);
            a.cmpX(0U, 1U);
            a.csel64(0U, 0U, 1U, 3U); // lo -> min
            a.cbzX(0U, L_budget[bi]);
            a.movImm32(1U, n_ops);
            a.msub64(kRemIns, 0U, 1U, kRemIns);
            a.movImm32(1U, loop_cycles);
            a.msub64(kRemCyc, 0U, 1U, kRemCyc);
            a.movImm32(kLastFetch, last_packed);
            a.b(L_budget[bi]);
            a.bind(L_budget[bi]);
            a.movImm32(0U, blk.start_pc);
            a.movImm32(1U, static_cast<std::uint32_t>(NativeExitReason::budget));
            a.b(L_publish);
            continue;
        }

        // --- Block-level budget check (before any architectural effect) ---
        const std::uint32_t max_cyc = blk.taken_cycles > blk.seq_cycles ? blk.taken_cycles : blk.seq_cycles;
        a.cmpImmX(kRemIns, n_ops);
        a.bCond(3U, L_budget[bi]); // b.lo
        if (nonseq_delta != 0U) {
            if (max_cyc <= 0xFFFU) a.addSubImm64(0U, 16U, kDelta, max_cyc);
            else { a.movImm32(16U, max_cyc); a.addSubReg64(0U, 16U, 16U, kDelta); }
            a.cmpX(kRemCyc, 16U);
        } else if (max_cyc <= 0xFFFU) {
            a.cmpImmX(kRemCyc, max_cyc);
        } else {
            a.movImm32(16U, max_cyc);
            a.cmpX(kRemCyc, 16U);
        }
        a.bCond(3U, L_budget[bi]); // b.lo

        // --- Emit body instructions ---
        bool host_flags_live = false;
        std::uint32_t prefix_cycles = 0U;
        for (std::size_t oi = 0U; oi < blk.ops.size(); ++oi) {
            const auto& op = blk.ops[oi];
            const auto& d = op.decoded;
            const bool is_last = (oi + 1U == blk.ops.size());

            // Control-flow terminators handled after the loop.
            if (is_last && (d.kind == InstrKind::b || d.kind == InstrKind::bl
                            || d.kind == InstrKind::cbz || d.kind == InstrKind::cbnz
                            || d.kind == InstrKind::bx || d.kind == InstrKind::blx)) {
                break;
            }

            // Memory & stack operations
            const bool is_scalar_mem = !op.is_literal_load
                && (d.kind == InstrKind::ldr || d.kind == InstrKind::str
                    || d.kind == InstrKind::ldrb || d.kind == InstrKind::strb
                    || d.kind == InstrKind::ldrh || d.kind == InstrKind::strh
                    || d.kind == InstrKind::ldrsb || d.kind == InstrKind::ldrsh);
            const bool is_stack = d.kind == InstrKind::push || d.kind == InstrKind::pop;
            const bool is_multi = d.kind == InstrKind::ldm || d.kind == InstrKind::stm;

            if (is_scalar_mem || is_stack || is_multi) {
                host_flags_live = false;
                const auto fb = a.makeLabel();
                const std::uint32_t prev_packed = oi > 0U
                    ? (blk.ops[oi - 1U].pc | (blk.ops[oi - 1U].size == 4U ? 1U : 0U)) : 0xFFFFFFFFU;
                fallback_stubs.push_back({fb, static_cast<std::uint32_t>(oi), prefix_cycles, op.pc, prev_packed});

                if (is_scalar_mem) {
                    const auto rn = guestReg(d.rn);
                    const auto rt = guestReg(d.rd);
                    const bool is_load = d.kind != InstrKind::str && d.kind != InstrKind::strb && d.kind != InstrKind::strh;
                    const std::uint32_t width = (d.kind == InstrKind::ldrb || d.kind == InstrKind::strb || d.kind == InstrKind::ldrsb) ? 1U
                        : (d.kind == InstrKind::ldrh || d.kind == InstrKind::strh || d.kind == InstrKind::ldrsh) ? 2U : 4U;
                    const bool sign_ext = d.kind == InstrKind::ldrsb || d.kind == InstrKind::ldrsh;

                    // Compute effective address in w0 (and updated base in w1 if post-indexed writeback)
                    if (d.form == OperandForm::register_value) {
                        const auto rm = guestReg(d.rm);
                        a.addSubReg32(d.add ? 0U : 2U, 0U, rn, rm, 0U, d.shift_amount);
                    } else if (d.index) {
                        if (d.imm == 0U) a.movW(0U, rn);
                        else if (d.imm <= 0xFFFU) a.addSubImm32(d.add ? 0U : 2U, 0U, rn, d.imm);
                        else { a.movImm32(16U, d.imm); a.addSubReg32(d.add ? 0U : 2U, 0U, rn, 16U); }
                    } else {
                        a.movW(0U, rn);
                    }

                    // Fast SRAM bounds check: x16 = w0 - sram_base; x1 = x16 + width <= sram_size
                    const auto slow_mem = a.makeLabel();
                    const auto done_mem = a.makeLabel();
                    a.addSubReg32(2U, 16U, 0U, kSramBase);
                    a.addSubImm64(0U, 1U, 16U, width);
                    a.cmpX(1U, kSramSize);
                    a.bCond(8U, slow_mem); // b.hi
                    if (is_load) a.ldrIndexed(rt, kSramPtr, 16U, width, sign_ext);
                    else a.strIndexed(rt, kSramPtr, 16U, width);
                    a.bind(done_mem);
                    cold_mem_stubs.push_back({slow_mem, done_mem, fb, width, rt, is_load, sign_ext});

                    if (d.writeback) {
                        if (d.index) {
                            a.movW(rn, 0U);
                        } else if (d.imm <= 0xFFFU) {
                            a.addSubImm32(d.add ? 0U : 2U, rn, rn, d.imm);
                        } else {
                            a.movImm32(16U, d.imm);
                            a.addSubReg32(d.add ? 0U : 2U, rn, rn, 16U);
                        }
                        emitMarkSpDirty(a, d.rn);
                    }
                    if (is_load) emitMarkSpDirty(a, d.rd);
                } else if (is_stack) {
                    const std::uint32_t reg_count = static_cast<std::uint32_t>(std::popcount(d.register_list));
                    const std::uint32_t bytes = reg_count * 4U;
                    const bool is_push = d.kind == InstrKind::push;
                    const bool loads_pc = !is_push && ((d.register_list & (1U << 15U)) != 0U);
                    if (is_push) {
                        a.addSubImm32(2U, 0U, kSp, bytes);
                    } else {
                        a.movW(0U, kSp);
                    }
                    a.ubfm32(1U, 0U, 0U, 1U);
                    a.cbnzW(1U, fb); // A3.2.1: PUSH/POP require word alignment
                    a.addSubReg32(2U, 16U, 0U, kSramBase);
                    a.addSubImm64(0U, 1U, 16U, bytes);
                    a.cmpX(1U, kSramSize);
                    a.bCond(8U, fb); // b.hi -> fallback (handles CCM/fault)
                    a.addSubReg64(0U, 16U, kSramPtr, 16U);
                    if (loads_pc) {
                        // Validate PC word before mutating any guest registers!
                        a.ldr32(0U, 16U, (reg_count - 1U) * 4U);
                        a.ubfm32(1U, 0U, 0U, 0U);
                        a.cbzW(1U, fb); // Thumb bit must be 1
                        a.movImm32(1U, 0xFFFFFFE0U);
                        a.logicReg32(0U, false, 1U, 0U, 1U);
                        a.movImm32(16U, 0xFFFFFFE0U);
                        a.cmpW(1U, 16U);
                        a.bCond(0U, fb); // EXC_RETURN -> fallback
                        // Recompute host ptr in x16
                        a.addSubReg32(2U, 16U, kSp, kSramBase);
                        a.addSubReg64(0U, 16U, kSramPtr, 16U);
                    }
                    std::uint32_t slot = 0U;
                    for (std::uint8_t r = 0U; r < 16U; ++r) {
                        if ((d.register_list & (1U << r)) == 0U) continue;
                        if (is_push) {
                            a.str32(guestReg(r), 16U, slot * 4U);
                        } else if (r != 15U) {
                            a.ldr32(guestReg(r), 16U, slot * 4U);
                        }
                        ++slot;
                    }
                    if (is_push) a.addSubImm32(2U, kSp, kSp, bytes);
                    else a.addSubImm32(0U, kSp, kSp, bytes);
                    emitMarkSpDirty(a, 13U);
                    if (loads_pc) {
                        // w0 holds loaded PC word (odd, non-EXC_RETURN); clear bit 0 and dispatch!
                        a.ubfm32(0U, 0U, 1U, 31U);
                        a.addSubReg32(0U, 0U, 0U, 0U);
                        const auto L_nonseq_pop = a.makeLabel();
                        a.movImm32(16U, blk.end_pc);
                        a.cmpW(0U, 16U);
                        a.bCond(1U, L_nonseq_pop);
                        emitSubBudget(n_ops, blk.seq_cycles, true);
                        a.movImm32(kLastFetch, last_packed);
                        if (nonseq_delta != 0U) a.movImm32(kDelta, 0U);
                        a.b(L_dispatch);
                        a.bind(L_nonseq_pop);
                        emitSubBudget(n_ops, blk.taken_cycles, true);
                        a.movImm32(kLastFetch, last_packed);
                        if (nonseq_delta != 0U) a.movImm32(kDelta, nonseq_delta);
                        a.b(L_dispatch);
                    }
                } else {
                    // LDM / STM (non-PC)
                    const std::uint32_t reg_count = static_cast<std::uint32_t>(std::popcount(d.register_list));
                    const std::uint32_t bytes = reg_count * 4U;
                    const auto rn = guestReg(d.rn);
                    if (d.add) a.movW(0U, rn);
                    else a.addSubImm32(2U, 0U, rn, bytes);
                    a.ubfm32(1U, 0U, 0U, 1U);
                    a.cbnzW(1U, fb); // A3.2.1: LDM/STM require word alignment
                    a.addSubReg32(2U, 16U, 0U, kSramBase);
                    a.addSubImm64(0U, 1U, 16U, bytes);
                    a.cmpX(1U, kSramSize);
                    a.bCond(8U, fb);
                    a.addSubReg64(0U, 16U, kSramPtr, 16U);
                    std::uint32_t slot = 0U;
                    for (std::uint8_t r = 0U; r < 15U; ++r) {
                        if ((d.register_list & (1U << r)) == 0U) continue;
                        if (d.kind == InstrKind::stm) a.str32(guestReg(r), 16U, slot * 4U);
                        else a.ldr32(guestReg(r), 16U, slot * 4U);
                        ++slot;
                    }
                    if (d.writeback && (d.kind == InstrKind::stm || (d.register_list & (1U << d.rn)) == 0U)) {
                        a.addSubImm32(d.add ? 0U : 2U, rn, rn, bytes);
                        emitMarkSpDirty(a, d.rn);
                    }
                    if (d.kind == InstrKind::ldm && (d.register_list & (1U << 13U)) != 0U) {
                        emitMarkSpDirty(a, 13U);
                    }
                }
            } else {
                emitAluOp(a, op, host_flags_live);
            }
            // Account prefix cycles up to this instruction (for fallback stubs of later ops).
            prefix_cycles += op.base_cycles + (oi == 0U ? 0U : (blk.seq_cycles == 0U ? 0U : 0U));
            // Note: seq_stall per op is folded into prefix_cycles below!
            // Recompute exact sequential stall from block total if needed:
            (void)prefix_cycles;
        }

        // Fix exact prefix_cycles for any fallback stubs added in this block.
        if (!fallback_stubs.empty()) {
            // Compute exact per-op seq stall from blk.seq_cycles - sum(base_cycles).
            std::uint32_t sum_base = 0U;
            for (const auto& op : blk.ops) sum_base += op.base_cycles;
            const std::uint32_t seq_stall = (blk.seq_cycles >= sum_base && n_ops > 0U)
                ? (blk.seq_cycles - sum_base) / n_ops : 0U;
            for (auto it = fallback_stubs.rbegin(); it != fallback_stubs.rend(); ++it) {
                if (it->exit_pc < blk.start_pc || it->exit_pc >= blk.end_pc) break;
                std::uint32_t pc_cyc = 0U;
                for (std::uint32_t k = 0U; k < it->prefix_count; ++k) {
                    pc_cyc += blk.ops[k].base_cycles + seq_stall;
                }
                it->prefix_cycles = pc_cyc;
            }
        }

        // --- Emit block terminator ---
        auto emitDirectJump = [&](const std::int32_t target_idx, const std::uint32_t target_pc,
                                  const bool sequential_edge) {
            if (nonseq_delta != 0U) a.movImm32(kDelta, sequential_edge ? 0U : nonseq_delta);
            if (target_idx >= 0) {
                a.b(L_block[static_cast<std::size_t>(target_idx)]);
            } else {
                a.movImm32(0U, target_pc);
                a.b(L_dispatch);
            }
        };

        switch (blk.end) {
        case JitBlockEnd::fallthrough:
        case JitBlockEnd::fallback:
            emitSubBudget(n_ops, blk.seq_cycles, true);
            emitPackFetch(last_op);
            if (blk.end == JitBlockEnd::fallback) {
                a.movImm32(0U, blk.end_pc);
                a.movImm32(1U, static_cast<std::uint32_t>(NativeExitReason::fallback));
                a.b(L_publish);
            } else {
                emitDirectJump(blk.fall_block, blk.end_pc, true);
            }
            break;

        case JitBlockEnd::jump:
            emitSubBudget(n_ops, blk.taken_cycles, true);
            emitPackFetch(last_op);
            emitDirectJump(blk.target_block, blk.target_pc, blk.target_pc == blk.end_pc);
            break;

        case JitBlockEnd::call:
            a.movImm32(15U, blk.end_pc | 1U); // LR = return_pc | 1
            emitSubBudget(n_ops, blk.taken_cycles, true);
            emitPackFetch(last_op);
            emitDirectJump(blk.target_block, blk.target_pc, blk.target_pc == blk.end_pc);
            break;

        case JitBlockEnd::conditional: {
            const auto L_taken = a.makeLabel();
            const auto& term = last_op.decoded;
            if (term.kind == InstrKind::cbz) {
                a.cbzW(guestReg(term.rn), L_taken);
            } else if (term.kind == InstrKind::cbnz) {
                a.cbnzW(guestReg(term.rn), L_taken);
            } else {
                if (!host_flags_live) a.msrNzcv(kNzcv);
                a.bCond(static_cast<std::uint32_t>(term.condition), L_taken);
            }
            // Not-taken path
            emitSubBudget(n_ops, blk.seq_cycles, true);
            emitPackFetch(last_op);
            emitDirectJump(blk.fall_block, blk.end_pc, true);
            // Taken path
            a.bind(L_taken);
            emitSubBudget(n_ops, blk.taken_cycles, true);
            emitPackFetch(last_op);
            emitDirectJump(blk.target_block, blk.target_pc, blk.target_pc == blk.end_pc);
            break;
        }

        case JitBlockEnd::indirect: {
            const auto& term = last_op.decoded;
            if (term.kind == InstrKind::pop) {
                // Already emitted inside the pop handler above!
                break;
            }
            // BX rm / BLX rm
            const auto fb = a.makeLabel();
            const std::uint32_t prev_packed = n_ops > 1U
                ? (blk.ops[n_ops - 2U].pc | (blk.ops[n_ops - 2U].size == 4U ? 1U : 0U)) : 0xFFFFFFFFU;
            std::uint32_t sum_base = 0U;
            for (const auto& op : blk.ops) sum_base += op.base_cycles;
            const std::uint32_t seq_stall = (blk.seq_cycles >= sum_base && n_ops > 0U)
                ? (blk.seq_cycles - sum_base) / n_ops : 0U;
            std::uint32_t pre_cyc = 0U;
            for (std::uint32_t k = 0U; k + 1U < n_ops; ++k) pre_cyc += blk.ops[k].base_cycles + seq_stall;
            fallback_stubs.push_back({fb, n_ops - 1U, pre_cyc, last_op.pc, prev_packed});

            a.movW(0U, guestReg(term.rm));
            a.ubfm32(1U, 0U, 0U, 0U);
            a.cbzW(1U, fb); // Thumb bit 0 -> fault/fallback
            a.movImm32(1U, 0xFFFFFFE0U);
            a.logicReg32(0U, false, 1U, 0U, 1U);
            a.movImm32(16U, 0xFFFFFFE0U);
            a.cmpW(1U, 16U);
            a.bCond(0U, fb); // EXC_RETURN -> fallback
            if (term.kind == InstrKind::blx) a.movImm32(15U, blk.end_pc | 1U);
            a.ubfm32(0U, 0U, 1U, 31U);
            a.addSubReg32(0U, 0U, 0U, 0U);
            // Check if target == fallthrough (no branch penalty)
            const auto L_nonseq_ind = a.makeLabel();
            a.movImm32(16U, blk.end_pc);
            a.cmpW(0U, 16U);
            a.bCond(1U, L_nonseq_ind); // ne -> taken penalty
            emitSubBudget(n_ops, blk.seq_cycles, true);
            emitPackFetch(last_op);
            if (nonseq_delta != 0U) a.movImm32(kDelta, 0U);
            a.b(L_dispatch);
            a.bind(L_nonseq_ind);
            emitSubBudget(n_ops, blk.taken_cycles, true);
            emitPackFetch(last_op);
            if (nonseq_delta != 0U) a.movImm32(kDelta, nonseq_delta);
            a.b(L_dispatch);
            break;
        }
        }

        // Budget exit stub for this block
        a.bind(L_budget[bi]);
        a.movImm32(0U, blk.start_pc);
        a.movImm32(1U, static_cast<std::uint32_t>(NativeExitReason::budget));
        a.b(L_publish);
    }

    // --- Cold out-of-line Flash / CCM memory stubs ---
    for (const auto& s : cold_mem_stubs) {
        a.bind(s.entry_label);
        if (s.is_load) {
            // Try Flash read-only backing
            const auto try_ccm = a.makeLabel();
            a.ldr32(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, flash_base)));
            a.addSubReg32(2U, 16U, 0U, 1U); // x16 = w0 - flash_base
            a.ldr32(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, flash_size)));
            a.cmpX(16U, 1U);
            a.bCond(2U, try_ccm); // b.hs
            a.addSubReg64(2U, 1U, 1U, 16U); // x1 = flash_size - x16
            a.cmpImmX(1U, s.width);
            a.bCond(3U, try_ccm); // b.lo
            a.ldr64(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, flash_bytes)));
            a.ldrIndexed(s.target_reg, 1U, 16U, s.width, s.sign_extend);
            a.b(s.resume_label);
            a.bind(try_ccm);
        }
        // Try CCM SRAM backing (loads and stores)
        a.ldr32(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, ccm_base)));
        a.addSubReg32(2U, 16U, 0U, 1U);
        a.ldr32(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, ccm_size)));
        a.cmpX(16U, 1U);
        a.bCond(2U, s.fallback_label); // b.hs
        a.addSubReg64(2U, 1U, 1U, 16U);
        a.cmpImmX(1U, s.width);
        a.bCond(3U, s.fallback_label); // b.lo
        a.ldr64(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, ccm_bytes)));
        if (s.is_load) a.ldrIndexed(s.target_reg, 1U, 16U, s.width, s.sign_extend);
        else a.strIndexed(s.target_reg, 1U, 16U, s.width);
        a.b(s.resume_label);
    }

    // --- Cold fallback stubs ---
    for (const auto& f : fallback_stubs) {
        a.bind(f.label);
        if (f.prefix_count != 0U) {
            emitSubBudget(f.prefix_count, f.prefix_cycles, true);
            a.movImm32(kLastFetch, f.last_packed);
        }
        a.movImm32(0U, f.exit_pc);
        a.movImm32(1U, static_cast<std::uint32_t>(NativeExitReason::fallback));
        a.b(L_publish);
    }

    // --- O(1) Indirect dispatch via flat dispatch_table[(w0 - code_base) >> 1] ---
    a.bind(L_dispatch);
    const auto L_uncompiled = a.makeLabel();
    a.movImm32(16U, code_base);
    a.addSubReg32(2U, 16U, 0U, 16U); // x16 = w0 - code_base
    a.movImm32(1U, code_size);
    a.cmpX(16U, 1U);
    a.bCond(2U, L_uncompiled); // b.hs (out of code range)
    a.ubfm32(1U, 16U, 0U, 0U);
    a.cbnzW(1U, L_uncompiled); // odd address
    a.ubfm64(16U, 16U, 1U, 31U); // index = (pc - code_base) >> 1
    a.ldr64Scaled(16U, kTable, 16U); // x16 = dispatch_table[index]
    a.cbzX(16U, L_uncompiled);
    a.br(16U);
    a.bind(L_uncompiled);
    a.movImm32(1U, static_cast<std::uint32_t>(NativeExitReason::uncompiled));
    // Fall straight into L_publish!

    // --- Publish state back to CpuState and NativeRunContext ---
    a.bind(L_publish);
    a.ldr64(16U, 31U, kSlotCpu);
    a.str32(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, next_pc)));
    a.str32(0U, 16U, r_off + 15U * 4U);
    a.emit(0x39000000U | (static_cast<std::uint32_t>(offsetof(NativeRunContext, exit_reason)) << 10U) | (kCtx << 5U) | 1U); // strb w1, [ctx, exit_reason]
    for (std::uint32_t r = 0U; r < 13U; ++r) a.str32(r + 2U, 16U, r_off + r * 4U);
    a.str32(15U, 16U, r_off + 14U * 4U);
    // Write back SP only if modified
    const auto L_sp_clean = a.makeLabel();
    a.ldr32(0U, 31U, kSlotSpDirty);
    a.cbzW(0U, L_sp_clean);
    a.str32(kSp, 16U, r_off + 13U * 4U);
    emitBankSp(true);
    a.bind(L_sp_clean);
    // Write back NZCV into xPSR[31:28]
    a.ldr32(0U, 16U, static_cast<std::uint32_t>(offsetof(CpuState, xpsr)));
    a.movImm32(1U, 0x0FFFFFFFU);
    a.logicReg32(0U, false, 0U, 0U, 1U);
    a.logicReg32(1U, false, 0U, 0U, kNzcv);
    a.str32(0U, 16U, static_cast<std::uint32_t>(offsetof(CpuState, xpsr)));
    // Retired instructions & cycles
    a.ldr64(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, instruction_budget)));
    a.addSubReg64(2U, 0U, 0U, kRemIns);
    a.str64(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, retired_instructions)));
    a.ldr64(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, cycle_budget)));
    a.addSubReg64(2U, 1U, 1U, kRemCyc);
    a.str64(1U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, retired_cycles)));
    // Unpack last_fetch if any instruction retired (kLastFetch != 0xFFFFFFFF)
    a.cbzX(0U, L_ret);
    a.movImm32(1U, ~1U);
    a.logicReg32(0U, false, 0U, kLastFetch, 1U); // last_instr_addr
    a.str32(0U, 16U, static_cast<std::uint32_t>(offsetof(CpuState, instruction_address)));
    a.str32(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, last_instr_addr)));
    a.ubfm32(1U, kLastFetch, 0U, 0U);
    a.addSubImm32(0U, 1U, 1U, 1U); // 1 or 2
    a.addSubReg32(0U, 0U, 0U, 1U, 0U, 1U); // addr + (2 or 4)
    a.str32(0U, kCtx, static_cast<std::uint32_t>(offsetof(NativeRunContext, last_fetch_end)));

    a.bind(L_ret);
    for (std::uint32_t r = 19U; r <= 30U; ++r) a.ldr64(r, 31U, (r - 19U) * 8U);
    a.addSubImm64(0U, 31U, 31U, kFrameBytes);
    a.ret();

    if (!a.patch()) return false;
    out_words = std::move(a.words);
    out_block_word_offsets.resize(blocks.size());
    for (std::size_t i = 0U; i < blocks.size(); ++i) {
        out_block_word_offsets[i] = a.labels[L_block[i]];
    }
    return true;
}

} // namespace fil::cpu::aarch64
