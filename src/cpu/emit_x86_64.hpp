#pragma once

/** @file emit_x86_64.hpp
 *  @brief Compact System V x86-64 machine-code emitter for fil::cpu::NativeJit.
 *
 *  Register convention (System V AMD64 ABI):
 *    rbx : remaining instruction budget
 *    rbp : remaining cycle budget
 *    r12 : NativeRunContext* ctx
 *    r13 : CpuState* cpu
 *    r14 : sram_bytes
 *    r15d: last_fetch_packed (pc | (size==4), or 0xFFFFFFFF if none)
 *    r8d : active guest SP (r13)
 *    r9d : guest NZCV in bits [31:28]
 *    r10d: nonseq_delta for current block entry
 *    r11 : dispatch_table
 *    rax, rcx, rdx, rsi, rdi : scratch
 *  Guest r0..r12 and r14 live in L1-cached `[r13 + offsetof(CpuState, r) + reg*4]`.
 */

#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/native_jit.hpp"
#include "transfer.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fil::cpu::x86_64 {

inline constexpr std::uint8_t kRax = 0U, kRcx = 1U, kRdx = 2U, kRbx = 3U;
inline constexpr std::uint8_t kRsp = 4U, kRbp = 5U, kRsi = 6U, kRdi = 7U;
inline constexpr std::uint8_t kR8 = 8U, kR9 = 9U, kR10 = 10U, kR11 = 11U;
inline constexpr std::uint8_t kR12 = 12U, kR13 = 13U, kR14 = 14U, kR15 = 15U;

class Assembler {
public:
    struct Fixup {
        std::size_t patch_pos;
        std::size_t next_ip;
        std::size_t label;
    };

    std::vector<std::uint8_t> bytes;
    std::vector<std::size_t> labels;
    std::vector<Fixup> fixups;

    void b(const std::uint8_t v) { bytes.push_back(v); }
    void u32(const std::uint32_t v) {
        b(static_cast<std::uint8_t>(v));
        b(static_cast<std::uint8_t>(v >> 8U));
        b(static_cast<std::uint8_t>(v >> 16U));
        b(static_cast<std::uint8_t>(v >> 24U));
    }
    void i32(const std::int32_t v) { u32(static_cast<std::uint32_t>(v)); }
    void rex(const bool w, const std::uint8_t r, const std::uint8_t x, const std::uint8_t rm) {
        const std::uint32_t v = 0x40U | (w ? 8U : 0U)
            | (static_cast<std::uint32_t>(r >> 3U) << 2U)
            | (static_cast<std::uint32_t>(x >> 3U) << 1U)
            | static_cast<std::uint32_t>(rm >> 3U);
        if (v != 0x40U) b(static_cast<std::uint8_t>(v));
    }
    void modrm(const std::uint8_t mod, const std::uint8_t reg, const std::uint8_t rm) {
        const std::uint32_t v = (static_cast<std::uint32_t>(mod) << 6U)
            | (static_cast<std::uint32_t>(reg & 7U) << 3U)
            | static_cast<std::uint32_t>(rm & 7U);
        b(static_cast<std::uint8_t>(v));
    }
    void memDisp(const std::uint8_t reg, const std::uint8_t base, const std::int32_t disp) {
        if (disp == 0 && (base & 7U) != 5U) {
            modrm(0U, reg, base);
            if ((base & 7U) == 4U) b(0x24U);
        } else if (disp >= -128 && disp <= 127) {
            modrm(1U, reg, base);
            if ((base & 7U) == 4U) b(0x24U);
            b(static_cast<std::uint8_t>(disp));
        } else {
            modrm(2U, reg, base);
            if ((base & 7U) == 4U) b(0x24U);
            i32(disp);
        }
    }

    std::size_t makeLabel() {
        labels.push_back(static_cast<std::size_t>(-1));
        return labels.size() - 1U;
    }
    void bind(const std::size_t label) { labels[label] = bytes.size(); }

    bool patch() {
        for (const auto& f : fixups) {
            if (labels[f.label] == static_cast<std::size_t>(-1)) return false;
            const auto rel = static_cast<std::int64_t>(labels[f.label]) - static_cast<std::int64_t>(f.next_ip);
            if (rel < -0x80000000LL || rel > 0x7FFFFFFFLL) return false;
            const auto u = static_cast<std::uint32_t>(static_cast<std::int32_t>(rel));
            bytes[f.patch_pos] = static_cast<std::uint8_t>(u);
            bytes[f.patch_pos + 1U] = static_cast<std::uint8_t>(u >> 8U);
            bytes[f.patch_pos + 2U] = static_cast<std::uint8_t>(u >> 16U);
            bytes[f.patch_pos + 3U] = static_cast<std::uint8_t>(u >> 24U);
        }
        return true;
    }

    void push(const std::uint8_t r) { if (r >= 8U) b(0x41U); b(static_cast<std::uint8_t>(0x50U | (r & 7U))); }
    void pop(const std::uint8_t r) { if (r >= 8U) b(0x41U); b(static_cast<std::uint8_t>(0x58U | (r & 7U))); }
    void ret() { b(0xC3U); }

    void movRR(const bool w, const std::uint8_t dst, const std::uint8_t src) {
        rex(w, src, 0U, dst); b(0x89U); modrm(3U, src, dst);
    }
    void movImm32(const std::uint8_t dst, const std::uint32_t imm) {
        if (imm == 0U) { rex(false, dst, 0U, dst); b(0x31U); modrm(3U, dst, dst); return; }
        if (dst >= 8U) b(0x41U);
        b(static_cast<std::uint8_t>(0xB8U | (dst & 7U)));
        u32(imm);
    }
    void load32(const std::uint8_t dst, const std::uint8_t base, const std::int32_t disp) {
        rex(false, dst, 0U, base); b(0x8BU); memDisp(dst, base, disp);
    }
    void store32(const std::uint8_t base, const std::int32_t disp, const std::uint8_t src) {
        rex(false, src, 0U, base); b(0x89U); memDisp(src, base, disp);
    }
    void load64(const std::uint8_t dst, const std::uint8_t base, const std::int32_t disp) {
        rex(true, dst, 0U, base); b(0x8BU); memDisp(dst, base, disp);
    }
    void store64(const std::uint8_t base, const std::int32_t disp, const std::uint8_t src) {
        rex(true, src, 0U, base); b(0x89U); memDisp(src, base, disp);
    }
    void load8u(const std::uint8_t dst, const std::uint8_t base, const std::int32_t disp) {
        rex(false, dst, 0U, base); b(0x0FU); b(0xB6U); memDisp(dst, base, disp);
    }
    void store8(const std::uint8_t base, const std::int32_t disp, const std::uint8_t src) {
        const std::uint32_t v = 0x40U | (static_cast<std::uint32_t>(src >> 3U) << 2U)
            | static_cast<std::uint32_t>(base >> 3U);
        if (v != 0x40U || src >= 4U) b(static_cast<std::uint8_t>(v));
        b(0x88U); memDisp(src, base, disp);
    }

    // ALU reg-reg: op = 0x01(ADD), 0x29(SUB), 0x39(CMP), 0x21(AND), 0x09(OR), 0x31(XOR)
    void aluRR(const bool w, const std::uint8_t op, const std::uint8_t dst, const std::uint8_t src) {
        rex(w, src, 0U, dst); b(op); modrm(3U, src, dst);
    }
    // ALU reg-imm32: ext = 0(ADD), 4(AND), 1(OR), 6(XOR), 5(SUB), 7(CMP)
    void aluRI(const bool w, const std::uint8_t ext, const std::uint8_t dst, const std::int32_t imm) {
        rex(w, 0U, 0U, dst);
        if (imm >= -128 && imm <= 127) { b(0x83U); modrm(3U, ext, dst); b(static_cast<std::uint8_t>(imm)); }
        else { b(0x81U); modrm(3U, ext, dst); i32(imm); }
    }
    void shiftImm32(const std::uint8_t ext, const std::uint8_t dst, const std::uint8_t amt) {
        // ext: 4=SHL, 5=SHR, 7=SAR, 1=ROR
        rex(false, 0U, 0U, dst); b(0xC1U); modrm(3U, ext, dst); b(amt);
    }
    void shiftCL32(const std::uint8_t ext, const std::uint8_t dst) {
        // ext: 4=SHL, 5=SHR, 7=SAR, 1=ROR. x86 masks CL to five bits.
        rex(false, 0U, 0U, dst); b(0xD3U); modrm(3U, ext, dst);
    }
    void not32(const std::uint8_t dst) { rex(false, 0U, 0U, dst); b(0xF7U); modrm(3U, 2U, dst); }
    void imul32(const std::uint8_t dst, const std::uint8_t src) {
        rex(false, dst, 0U, src); b(0x0FU); b(0xAFU); modrm(3U, dst, src);
    }
    void div64(const std::uint8_t divisor) { // rdx:rax / divisor -> rax
        rex(true, 0U, 0U, divisor); b(0xF7U); modrm(3U, 6U, divisor);
    }
    void imul64(const std::uint8_t dst, const std::uint8_t src) {
        rex(true, dst, 0U, src); b(0x0FU); b(0xAFU); modrm(3U, dst, src);
    }
    void jmp(const std::size_t label) {
        b(0xE9U);
        const auto pos = bytes.size();
        i32(0);
        fixups.push_back({pos, bytes.size(), label});
    }
    void jcc(const std::uint8_t cc, const std::size_t label) {
        // cc: 0x84=E, 0x85=NE, 0x82=B/C, 0x83=AE/NC, 0x86=BE, 0x87=A, 0x8C=L, 0x8D=GE, 0x8E=LE, 0x8F=G, 0x88=S, 0x89=NS, 0x80=O, 0x81=NO
        b(0x0FU); b(cc);
        const auto pos = bytes.size();
        i32(0);
        fixups.push_back({pos, bytes.size(), label});
    }
    void jmpReg(const std::uint8_t r) { rex(false, 0U, 0U, r); b(0xFFU); modrm(3U, 4U, r); }
    void setcc(const std::uint8_t cc, const std::uint8_t dst) {
        // cc: 0x90..0x9F
        if (dst >= 4U) b(static_cast<std::uint8_t>(0x40U | (dst >> 3U)));
        b(0x0FU); b(cc); modrm(3U, 0U, dst);
    }
    void testRR(const std::uint8_t a, const std::uint8_t reg_b) {
        rex(false, reg_b, 0U, a); b(0x85U); modrm(3U, reg_b, a);
    }
    void loadIndexed(const std::uint8_t dst, const std::uint8_t base, const std::uint8_t idx,
                     const std::uint32_t width, const bool sign) {
        if (width == 1U) {
            rex(false, dst, idx, base); b(0x0FU); b(sign ? 0xBEU : 0xB6U);
        } else if (width == 2U) {
            rex(false, dst, idx, base); b(0x0FU); b(sign ? 0xBFU : 0xB7U);
        } else {
            rex(false, dst, idx, base); b(0x8BU);
        }
        modrm(0U, dst, 4U);
        b(static_cast<std::uint8_t>(((idx & 7U) << 3U) | (base & 7U)));
        if ((base & 7U) == 5U) { bytes[bytes.size() - 2U] |= 0x40U; b(0U); }
    }
    void storeIndexed(const std::uint8_t base, const std::uint8_t idx, const std::uint8_t src,
                      const std::uint32_t width) {
        if (width == 2U) b(0x66U);
        const std::uint32_t rx = 0x40U | (static_cast<std::uint32_t>(src >> 3U) << 2U)
            | (static_cast<std::uint32_t>(idx >> 3U) << 1U)
            | static_cast<std::uint32_t>(base >> 3U);
        if (rx != 0x40U || (width == 1U && src >= 4U)) b(static_cast<std::uint8_t>(rx));
        b(width == 1U ? 0x88U : 0x89U);
        modrm(0U, src, 4U);
        b(static_cast<std::uint8_t>(((idx & 7U) << 3U) | (base & 7U)));
        if ((base & 7U) == 5U) { bytes[bytes.size() - 2U] |= 0x40U; b(0U); }
    }
    void loadTable(const std::uint8_t dst, const std::uint8_t base, const std::uint8_t idx) {
        // mov dst, [base + idx*8]
        rex(true, dst, idx, base); b(0x8BU);
        modrm(0U, dst, 4U);
        b(static_cast<std::uint8_t>(0xC0U | ((idx & 7U) << 3U) | (base & 7U)));
        if ((base & 7U) == 5U) { bytes[bytes.size() - 2U] |= 0x40U; b(0U); }
    }
};

/**
 * @brief Returns true when the x86-64 emitter can lower a Thumb shift exactly.
 *
 * Standalone LSL/LSR/ASR/ROR/RRX instructions are supported in both the
 * immediate and register-count forms.  For immediate forms Rm is the source;
 * for register-count forms Rn is the value and the low byte of Rm is the
 * count.  Rm may hold any count 0..255: the emitter reproduces the ARM
 * zero/32/above-32 behaviour rather than relying on x86's five-bit masking.
 */
[[nodiscard]] inline bool supportsShift(const DecodedInstruction& d) noexcept {
    if (d.kind != InstrKind::lsl && d.kind != InstrKind::lsr
        && d.kind != InstrKind::asr && d.kind != InstrKind::ror
        && d.kind != InstrKind::rrx) {
        return false;
    }
    if (d.rd >= 15U || d.rd == 13U) return false;
    if (d.kind == InstrKind::rrx) {
        // No current decoder emits a standalone RRX; accept the immediate
        // encoding (Rm source) and let any other form fall back.
        return d.form == OperandForm::immediate && d.rm < 15U && d.rm != 13U;
    }
    if (d.form == OperandForm::immediate) {
        if (d.rm >= 15U || d.rm == 13U) return false;
        switch (d.kind) {
        case InstrKind::lsl: return d.shift_amount <= 31U;
        case InstrKind::lsr: return d.shift_amount <= 32U;
        case InstrKind::asr: return d.shift_amount <= 32U;
        default: return d.shift_amount <= 31U; // ROR
        }
    }
    if (d.form == OperandForm::register_value) {
        return d.rn < 15U && d.rn != 13U && d.rm < 15U && d.rm != 13U;
    }
    return false;
}

/**
 * @brief Returns true when a shifted register operand can be emitted exactly.
 *
 * MOV/logical forms consume the shifter carry for N,Z,C; ADD/SUB/CMP derive
 * their flags from the arithmetic result.  A zero LSL amount is a plain
 * register read; RRX always reads Rm and takes the old carry from APSR.C.
 */
[[nodiscard]] inline bool supportsShiftedOperand(const DecodedInstruction& d) noexcept {
    if (d.form != OperandForm::register_value) return true;
    if (d.shift_type == ShiftType::rrx) {
        return d.shift_amount == 0U && d.rm < 15U && d.rm != 13U;
    }
    if (d.shift_amount == 0U) return d.shift_type == ShiftType::lsl;
    if (d.rm >= 15U || d.rm == 13U) return false;
    switch (d.shift_type) {
    case ShiftType::lsl: return d.shift_amount <= 31U;
    case ShiftType::lsr: return d.shift_amount >= 1U && d.shift_amount <= 32U;
    case ShiftType::asr: return d.shift_amount >= 1U && d.shift_amount <= 32U;
    case ShiftType::ror: return d.shift_amount >= 1U && d.shift_amount <= 31U;
    default: return false;
    }
}

// The region builder stops before an operation this backend cannot emit,
// retaining the supported prefix and resuming after the checked step.
[[nodiscard]] inline bool canEmit(const DecodedInstruction& d) noexcept {
    if (detail::scalarTransfer(d.kind).width != 0U || supportsShift(d)) return true;
    switch (d.kind) {
    case InstrKind::nop: case InstrKind::wfi: case InstrKind::dmb: case InstrKind::dsb: case InstrKind::isb:
    case InstrKind::b: case InstrKind::bl: case InstrKind::cbz: case InstrKind::cbnz: case InstrKind::bx:
        return true;
    case InstrKind::mov: case InstrKind::movw: case InstrKind::add: case InstrKind::sub:
    case InstrKind::cmp: case InstrKind::and_: case InstrKind::orr: case InstrKind::eor:
    case InstrKind::mul:
        if (d.form == OperandForm::register_value) return supportsShiftedOperand(d);
        return !d.set_flags || !d.immediate_carry_valid;
    case InstrKind::push:
        return d.register_list != 0U
            && (d.register_list & ((1U << 13U) | (1U << 15U))) == 0U;
    case InstrKind::pop:
        return d.register_list != 0U && (d.register_list & (1U << 13U)) == 0U;
    case InstrKind::ldm: case InstrKind::stm:
        return d.register_list != 0U && d.rn < 15U
            && (d.register_list & (1U << 15U)) == 0U
            && !(d.writeback && (d.register_list & (1U << d.rn)) != 0U);
    default:
        return false;
    }
}

// Emit a complete x86-64 region with checked scalar memory access.
inline bool emitRegion(
    const std::vector<JitBasicBlock>& blocks,
    const std::uint32_t code_base,
    const std::uint32_t code_size,
    const std::uint32_t seq_stall,
    const std::uint32_t nonseq_delta,
    std::vector<std::uint8_t>& out_bytes,
    std::vector<std::size_t>& out_block_byte_offsets
) {
    Assembler a;
    constexpr auto r_off = static_cast<std::int32_t>(offsetof(CpuState, r));
    const auto L_dispatch = a.makeLabel();
    const auto L_publish = a.makeLabel();
    const auto L_ret = a.makeLabel();

    std::vector<std::size_t> L_block(blocks.size());
    std::vector<std::size_t> L_budget(blocks.size());
    for (std::size_t i = 0U; i < blocks.size(); ++i) {
        L_block[i] = a.makeLabel();
        L_budget[i] = a.makeLabel();
    }

    // L_publish reads the resumed PC from eax and the exit reason from edx.
    auto publish = [&](const std::uint32_t pc, const NativeExitReason reason) {
        a.movImm32(kRax, pc);
        a.movImm32(kRdx, static_cast<std::uint32_t>(reason));
        a.jmp(L_publish);
    };

    auto loadGuest = [&](const std::uint8_t dst, const std::uint8_t reg) {
        if (reg == 13U) a.movRR(false, dst, kR8);
        else a.load32(dst, kR13, r_off + static_cast<std::int32_t>(reg) * 4);
    };
    auto storeGuest = [&](const std::uint8_t reg, const std::uint8_t src) {
        if (reg == 13U) {
            a.movRR(false, kR8, src);
            a.movImm32(kRdi, 1U);
            a.store8(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, sp_dirty)), kRdi);
        } else {
            a.store32(kR13, r_off + static_cast<std::int32_t>(reg) * 4, src);
        }
    };
    auto bankSp = [&](const bool store) {
        const auto msp = a.makeLabel(), done = a.makeLabel();
        a.load32(kRax, kR13, static_cast<std::int32_t>(offsetof(CpuState, xpsr)));
        a.aluRI(false, 4U, kRax, static_cast<std::int32_t>(xpsr_ipsr_mask));
        a.jcc(0x85U, msp);
        a.load32(kRax, kR13, static_cast<std::int32_t>(offsetof(CpuState, control)));
        a.aluRI(false, 4U, kRax, 2);
        a.jcc(0x84U, msp);
        if (store) a.store32(kR13, static_cast<std::int32_t>(offsetof(CpuState, psp)), kR8);
        else a.load32(kR8, kR13, static_cast<std::int32_t>(offsetof(CpuState, psp)));
        a.jmp(done);
        a.bind(msp);
        if (store) a.store32(kR13, static_cast<std::int32_t>(offsetof(CpuState, msp)), kR8);
        else a.load32(kR8, kR13, static_cast<std::int32_t>(offsetof(CpuState, msp)));
        a.bind(done);
    };

    // Merge x86 EFLAGS into guest NZCV in r9d (31=N, 30=Z, 29=C, 28=V).
    //
    // SETcc reads EFLAGS, but every merge step (AND/SHL/OR) rewrites EFLAGS.
    // All four flags must therefore be latched into byte registers by four
    // back-to-back SETcc instructions before any shift or OR happens; merging
    // one flag at a time would let the previous merge clobber the flags the
    // next SETcc still has to read.  Additionally the "zero a register" idiom
    // (movImm32(reg, 0)) lowers to XOR, which also destroys EFLAGS, so nothing
    // in this sequence may touch EFLAGS until all four SETcc have retired.
    //
    // Scratch is ecx/edx/esi/edi: eax can still hold the ALU result the caller
    // stores after the capture, and r9d is the accumulator.
    auto captureAllFlags = [&](const bool invert_c) {
        a.setcc(0x98U, kRcx);                    // SF -> N
        a.setcc(0x94U, kRdx);                    // ZF -> Z
        a.setcc(invert_c ? 0x93U : 0x92U, kRsi); // !CF (SUB/CMP) or CF (ADD) -> C
        a.setcc(0x90U, kRdi);                    // OF -> V
        a.aluRI(false, 4U, kRcx, 1); a.shiftImm32(4U, kRcx, 31U);
        a.aluRI(false, 4U, kRdx, 1); a.shiftImm32(4U, kRdx, 30U);
        a.aluRI(false, 4U, kRsi, 1); a.shiftImm32(4U, kRsi, 29U);
        a.aluRI(false, 4U, kRdi, 1); a.shiftImm32(4U, kRdi, 28U);
        a.aluRR(false, 0x09U, kRdx, kRsi);
        a.aluRR(false, 0x09U, kRdi, kRcx);
        a.aluRR(false, 0x09U, kRdx, kRdi);
        a.movRR(false, kR9, kRdx);
    };

    // Logical/MOV/MUL flags: N and Z from `val`, C and V untouched.
    auto updateNZ = [&](const std::uint8_t val) {
        a.aluRI(false, 4U, kR9, 0x30000000);
        a.testRR(val, val);                      // SF/ZF from val ...
        a.setcc(0x98U, kRcx);                    // ... latched before any clobber
        a.setcc(0x94U, kRdx);
        a.aluRI(false, 4U, kRcx, 1); a.shiftImm32(4U, kRcx, 31U);
        a.aluRI(false, 4U, kRdx, 1); a.shiftImm32(4U, kRdx, 30U);
        a.aluRR(false, 0x09U, kR9, kRdx);
        a.aluRR(false, 0x09U, kR9, kRcx);
    };

    // Shift instructions set N,Z and C from the shifted result and shifter
    // carry while leaving V untouched. `carry_bit` must hold the carry in bit
    // 0; it is consumed (clobbered) by the merge.
    auto updateNZC = [&](const std::uint8_t val, const std::uint8_t carry_bit) {
        updateNZ(val);                                              // N,Z; keep C,V
        a.aluRI(false, 4U, kR9, static_cast<std::int32_t>(0xDFFFFFFFU)); // clear C
        a.aluRI(false, 4U, carry_bit, 1U);
        a.shiftImm32(4U, carry_bit, 29U);
        a.aluRR(false, 0x09U, kR9, carry_bit);
    };

    // Old shifter carry (guest C, bit 29) -> bit 0 of `dst`.
    auto loadOldCarry = [&](const std::uint8_t dst) {
        a.movRR(false, dst, kR9);
        a.shiftImm32(5U, dst, 29U);
        a.aluRI(false, 4U, dst, 1U);
    };
    // Bit 31 of `src` -> bit 0 of `dst` (dst may equal src).
    auto loadSignBit = [&](const std::uint8_t dst, const std::uint8_t src) {
        a.movRR(false, dst, src);
        a.shiftImm32(5U, dst, 31U);
    };
    // RRX in place: eax = (guest C << 31) | (eax >> 1). When requested, esi
    // bit 0 receives the new carry (the old eax bit 0).
    auto emitRrx = [&](const bool need_carry) {
        if (need_carry) {
            a.movRR(false, kRsi, kRax);
            a.aluRI(false, 4U, kRsi, 1U);
        }
        a.movRR(false, kRdx, kR9);
        a.shiftImm32(5U, kRdx, 29U);
        a.aluRI(false, 4U, kRdx, 1U);
        a.shiftImm32(4U, kRdx, 31U);             // old C -> bit 31
        a.shiftImm32(5U, kRax, 1U);
        a.aluRR(false, 0x09U, kRax, kRdx);
    };

    // Immediate amounts 1..31 map directly onto x86's exact CF. ARM defines
    // 0 as "no shift, keep C" and 32 as "result zero/sign, C = bit 31".
    auto emitImmShift = [&](const std::uint8_t ext, const InstrKind kind,
                            const std::uint32_t amt, const bool need_carry) {
        if (amt == 0U) {
            if (need_carry) loadOldCarry(kRsi);
        } else if (amt >= 32U) {
            if (need_carry) loadSignBit(kRsi, kRax);
            if (kind == InstrKind::asr) a.shiftImm32(7U, kRax, 31U);
            else a.movImm32(kRax, 0U);
        } else {
            a.shiftImm32(ext, kRax, static_cast<std::uint8_t>(amt));
            if (need_carry) a.setcc(0x92U, kRsi);
        }
    };

    // Compute a shifted register operand into edx; when requested, the
    // shifter carry is left in esi bit 0.  Immediate shift fields cover the
    // operand forms too (LSR/ASR #0 arrives as 32 from the decoder).
    auto emitShiftedOperand = [&](const DecodedInstruction& d, const bool need_carry) {
        loadGuest(kRax, d.rm);
        if (d.shift_type == ShiftType::rrx) {
            emitRrx(need_carry);
        } else {
            const std::uint8_t ext = d.shift_type == ShiftType::lsl ? 4U
                : d.shift_type == ShiftType::lsr ? 5U
                : d.shift_type == ShiftType::asr ? 7U : 1U;
            const InstrKind kind = d.shift_type == ShiftType::lsl ? InstrKind::lsl
                : d.shift_type == ShiftType::lsr ? InstrKind::lsr
                : d.shift_type == ShiftType::asr ? InstrKind::asr : InstrKind::ror;
            emitImmShift(ext, kind, d.shift_amount, need_carry);
        }
        a.movRR(false, kRdx, kRax);
    };

    // Register counts are Rm<7:0>. x86's CF is exact for 1..31; the shared
    // 0/32/above-32 skeleton handles the ARM-specific cases without relying on
    // x86's five-bit count masking.
    auto emitRegShift = [&](const std::uint8_t ext, const InstrKind kind,
                            const bool need_carry) {
        const bool asr = kind == InstrKind::asr;
        const auto L_small = a.makeLabel(), L_done = a.makeLabel();
        a.aluRI(false, 7U, kRcx, 32);
        a.jcc(0x82U, L_small);                          // count < 32
        if (asr) {
            if (need_carry) loadSignBit(kRsi, kRax);
            a.shiftImm32(7U, kRax, 31U);
        } else {
            if (need_carry) {
                const auto L_above = a.makeLabel(), L_wide = a.makeLabel();
                a.jcc(0x87U, L_above);                  // count > 32
                if (kind == InstrKind::lsl) {
                    a.movRR(false, kRsi, kRax);
                    a.aluRI(false, 4U, kRsi, 1U);       // count 32: C = Rm<0>
                } else {
                    loadSignBit(kRsi, kRax);            // count 32: C = Rm<31>
                }
                a.jmp(L_wide);
                a.bind(L_above);
                a.movImm32(kRsi, 0U);
                a.bind(L_wide);
            }
            a.movImm32(kRax, 0U);
        }
        a.jmp(L_done);
        a.bind(L_small);
        if (need_carry) {
            const auto L_zero = a.makeLabel();
            a.testRR(kRcx, kRcx);
            a.jcc(0x84U, L_zero);                       // count 0 keeps old C
            a.shiftCL32(ext, kRax);
            a.setcc(0x92U, kRsi);
            a.jmp(L_done);
            a.bind(L_zero);
            loadOldCarry(kRsi);
        } else {
            a.shiftCL32(ext, kRax);                     // count 0 is a no-op
        }
        a.bind(L_done);
        if (need_carry) updateNZC(kRax, kRsi);
    };

    // Thumb shift instructions. Immediate forms read Rm; register forms read
    // Rn and use Rm<7:0> as the count.
    auto emitShiftInstruction = [&](const DecodedInstruction& d) {
        const bool imm_form = d.form == OperandForm::immediate || d.kind == InstrKind::rrx;
        const bool need_carry = d.set_flags;
        loadGuest(kRax, imm_form ? d.rm : d.rn);
        if (imm_form) {
            if (d.kind == InstrKind::rrx) {
                emitRrx(need_carry);
                if (need_carry) updateNZC(kRax, kRsi);
            } else {
                const std::uint8_t ext = d.kind == InstrKind::lsl ? 4U
                    : d.kind == InstrKind::lsr ? 5U : d.kind == InstrKind::asr ? 7U : 1U;
                emitImmShift(ext, d.kind, d.shift_amount, need_carry);
                if (need_carry) updateNZC(kRax, kRsi);
            }
            storeGuest(d.rd, kRax);
            return;
        }

        loadGuest(kRcx, d.rm);
        a.aluRI(false, 4U, kRcx, 0xFF);              // count = Rm<7:0>
        if (d.kind == InstrKind::ror) {
            a.shiftCL32(1U, kRax);
            if (need_carry) {
                const auto L_done = a.makeLabel();
                loadOldCarry(kRsi);                  // count 0 keeps old C
                a.testRR(kRcx, kRcx);
                a.jcc(0x84U, L_done);
                loadSignBit(kRsi, kRax);             // else C = result<31>
                a.bind(L_done);
                updateNZC(kRax, kRsi);
            }
        } else {
            const std::uint8_t ext = d.kind == InstrKind::lsl ? 4U
                : d.kind == InstrKind::lsr ? 5U : 7U;
            emitRegShift(ext, d.kind, need_carry);
        }
        storeGuest(d.rd, kRax);
    };

    // Prologue
    for (const auto r : {kRbx, kRbp, kR12, kR13, kR14, kR15}) a.push(r);
    a.movRR(true, kR12, kRdi);
    a.load64(kR13, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, cpu)));
    a.load64(kRbx, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, instruction_budget)));
    a.load64(kRbp, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, cycle_budget)));
    a.load64(kR14, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, sram_bytes)));
    a.load64(kR11, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, dispatch_table)));
    bankSp(false);
    a.movImm32(kRax, 0U);
    a.store8(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, sp_dirty)), kRax);
    a.load32(kR9, kR13, static_cast<std::int32_t>(offsetof(CpuState, xpsr)));
    a.aluRI(false, 4U, kR9, static_cast<std::int32_t>(0xF0000000U));
    a.movImm32(kR15, 0xFFFFFFFFU);
    if (nonseq_delta != 0U) {
        a.load8u(kRax, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, entry_sequential)));
        a.movImm32(kR10, nonseq_delta);
        a.testRR(kRax, kRax);
        const auto L_ns = a.makeLabel();
        a.jcc(0x84U, L_ns);
        a.movImm32(kR10, 0U);
        a.bind(L_ns);
    } else {
        a.movImm32(kR10, 0U);
    }
    a.load32(kRax, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, next_pc)));
    a.jmp(L_dispatch);

    auto emitSubBudget = [&](const std::uint32_t ins, const std::uint32_t cyc, const bool add_delta) {
        if (ins != 0U) a.aluRI(true, 5U, kRbx, static_cast<std::int32_t>(ins));
        if (add_delta && nonseq_delta != 0U) a.aluRR(true, 0x29U, kRbp, kR10);
        if (cyc != 0U) a.aluRI(true, 5U, kRbp, static_cast<std::int32_t>(cyc));
    };

    struct MemoryWindow {
        std::int32_t pointer;
        std::int32_t base;
        std::int32_t size;
    };
    constexpr MemoryWindow sram{offsetof(NativeRunContext, sram_bytes),
                                offsetof(NativeRunContext, sram_base),
                                offsetof(NativeRunContext, sram_size)};
    constexpr MemoryWindow flash{offsetof(NativeRunContext, flash_bytes),
                                 offsetof(NativeRunContext, flash_base),
                                 offsetof(NativeRunContext, flash_size)};
    constexpr MemoryWindow ccm{offsetof(NativeRunContext, ccm_bytes),
                               offsetof(NativeRunContext, ccm_base),
                               offsetof(NativeRunContext, ccm_size)};
    struct MemorySlowPath {
        std::size_t label;
        std::size_t done;
        detail::ScalarTransfer access;
        std::uint8_t data_reg;
        std::uint32_t pc;
        std::uint32_t prefix_count;
        std::uint32_t prefix_cycles;
        std::uint32_t last_fetch;
    };
    std::vector<MemorySlowPath> memory_slow_paths;

    // Stack/multi-register accesses only take the direct SRAM window; an
    // out-of-window address (CCM, Flash area, fault, MMIO) resumes in the
    // checked interpreter after the exact retired prefix.
    struct StackFallback {
        std::size_t label;
        std::uint32_t pc;
        std::uint32_t prefix_count;
        std::uint32_t prefix_cycles;
        std::uint32_t last_fetch;
    };
    std::vector<StackFallback> stack_fallbacks;

    // eax holds the guest address; ecx receives the offset. Subtracting the
    // base in 32 bits and adding the width in 64 bits rejects both an address
    // below the window and an access whose last byte would cross its end.
    auto checkWindow = [&](const MemoryWindow window, const std::uint32_t width,
                           const std::size_t miss) {
        a.movRR(false, kRcx, kRax);
        a.load32(kRdx, kR12, window.base);
        a.aluRR(false, 0x29U, kRcx, kRdx);
        a.movRR(false, kRdi, kRcx);
        a.aluRI(true, 0U, kRdi, static_cast<std::int32_t>(width));
        a.load32(kRdx, kR12, window.size);
        a.aluRR(true, 0x39U, kRdi, kRdx);
        a.jcc(0x87U, miss); // ja: offset + width > size
    };
    auto accessWindow = [&](const detail::ScalarTransfer access, const std::uint8_t host_base,
                            const std::uint8_t guest_reg) {
        if (access.load) {
            a.loadIndexed(kRdx, host_base, kRcx, access.width, access.sign_extend);
        } else {
            loadGuest(kRdx, guest_reg);
            a.storeIndexed(host_base, kRcx, kRdx, access.width);
        }
    };
    auto retirePrefix = [&](const std::uint32_t count, const std::uint32_t cycles,
                            const std::uint32_t last_fetch) {
        if (count == 0U) return;
        emitSubBudget(count, cycles, true);
        a.movImm32(kR15, last_fetch);
    };

    // Emit blocks
    for (std::size_t bi = 0U; bi < blocks.size(); ++bi) {
        const auto& blk = blocks[bi];
        a.bind(L_block[bi]);
        if (blk.ops.empty()) {
            publish(blk.start_pc, NativeExitReason::fallback);
            continue;
        }
        const auto n_ops = static_cast<std::uint32_t>(blk.ops.size());
        const auto& last_op = blk.ops.back();
        const std::uint32_t last_packed = last_op.pc | (last_op.size == 4U ? 1U : 0U);

        // Charge this block's cycles plus the entry fetch delta and record
        // the last fetch so the exit can report the exact retired boundary.
        auto retire = [&](const std::uint32_t cycles) {
            emitSubBudget(n_ops, cycles, true);
            a.movImm32(kR15, last_packed);
        };

        // O(1) pure-idle self-loop fast-forward
        if (blk.pure_idle_loop) {
            const std::uint32_t loop_delta = (blk.target_pc == blk.end_pc) ? 0U : nonseq_delta;
            const std::uint32_t loop_cycles = blk.taken_cycles + loop_delta;
            if (nonseq_delta != 0U) {
                const auto L_steady = a.makeLabel();
                a.aluRI(false, 7U, kR10, static_cast<std::int32_t>(loop_delta));
                a.jcc(0x84U, L_steady);
                a.aluRI(true, 7U, kRbx, static_cast<std::int32_t>(n_ops));
                a.jcc(0x82U, L_budget[bi]);
                a.movRR(true, kRcx, kR10);
                a.aluRI(true, 0U, kRcx, static_cast<std::int32_t>(blk.taken_cycles));
                a.aluRR(true, 0x39U, kRbp, kRcx);
                a.jcc(0x82U, L_budget[bi]);
                retire(blk.taken_cycles);
                a.movImm32(kR10, loop_delta);
                a.bind(L_steady);
            }
            a.movRR(true, kRax, kRbx); a.movImm32(kRdx, 0U); a.movImm32(kRcx, n_ops); a.div64(kRcx);
            a.movRR(true, kRsi, kRax);
            a.movRR(true, kRax, kRbp); a.movImm32(kRdx, 0U); a.movImm32(kRcx, loop_cycles); a.div64(kRcx);
            a.aluRR(true, 0x39U, kRsi, kRax);
            const auto L_min = a.makeLabel();
            a.jcc(0x82U, L_min);
            a.movRR(true, kRsi, kRax);
            a.bind(L_min);
            a.aluRR(true, 0x09U, kRsi, kRsi);
            a.jcc(0x84U, L_budget[bi]);
            a.movRR(true, kRax, kRsi); a.movImm32(kRcx, n_ops); a.imul64(kRax, kRcx); a.aluRR(true, 0x29U, kRbx, kRax);
            a.movRR(true, kRax, kRsi); a.movImm32(kRcx, loop_cycles); a.imul64(kRax, kRcx); a.aluRR(true, 0x29U, kRbp, kRax);
            a.movImm32(kR15, last_packed);
            a.bind(L_budget[bi]);
            publish(blk.start_pc, NativeExitReason::budget);
            continue;
        }

        const std::uint32_t max_cyc = blk.taken_cycles > blk.seq_cycles ? blk.taken_cycles : blk.seq_cycles;
        a.aluRI(true, 7U, kRbx, static_cast<std::int32_t>(n_ops));
        a.jcc(0x82U, L_budget[bi]);
        a.movRR(true, kRcx, kR10);
        a.aluRI(true, 0U, kRcx, static_cast<std::int32_t>(max_cyc));
        a.aluRR(true, 0x39U, kRbp, kRcx);
        a.jcc(0x82U, L_budget[bi]);

        std::uint32_t prefix_cycles = 0U;
        std::uint32_t prefix_last_fetch = 0U;
        for (std::size_t oi = 0U; oi < blk.ops.size(); ++oi) {
            const auto& op = blk.ops[oi];
            const auto& d = op.decoded;
            const bool is_last = (oi + 1U == blk.ops.size());
            if (is_last && (d.kind == InstrKind::b || d.kind == InstrKind::bl
                            || d.kind == InstrKind::cbz || d.kind == InstrKind::cbnz
                            || d.kind == InstrKind::bx)) break;
            const auto completed_cycles = prefix_cycles;
            const auto completed_fetch = prefix_last_fetch;
            prefix_cycles += op.base_cycles + seq_stall;
            prefix_last_fetch = op.pc | (op.size == 4U ? 1U : 0U);
            if (const auto access = detail::scalarTransfer(d.kind);
                access.width != 0U && !op.is_literal_load) {
                loadGuest(kRax, d.rn);
                const auto adjusted = d.index ? kRax : kRsi;
                if (!d.index) a.movRR(false, adjusted, kRax);
                if (d.form == OperandForm::register_value) {
                    loadGuest(kRdx, d.rm);
                    if (d.shift_amount != 0U) a.shiftImm32(4U, kRdx, d.shift_amount);
                    a.aluRR(false, d.add ? 0x01U : 0x29U, adjusted, kRdx);
                } else if (d.imm != 0U) {
                    a.aluRI(false, d.add ? 0U : 5U, adjusted, static_cast<std::int32_t>(d.imm));
                }
                const auto slow = a.makeLabel();
                const auto done = a.makeLabel();
                checkWindow(sram, access.width, slow);
                accessWindow(access, kR14, d.rd);
                a.bind(done);
                memory_slow_paths.push_back({slow, done, access, d.rd, op.pc,
                    static_cast<std::uint32_t>(oi), completed_cycles, completed_fetch});
                // Both windows converge here only after a successful access.
                if (access.load) storeGuest(d.rd, kRdx);
                if (d.writeback) storeGuest(d.rn, adjusted);
                continue;
            }
            if (op.is_literal_load) {
                a.movImm32(kRax, op.literal_value);
                storeGuest(d.rd, kRax);
                continue;
            }

            // PUSH/POP and LDM/STM share one SRAM fast path.  Word alignment
            // and the full [start, start + bytes) span are verified before any
            // guest register or memory is touched; anything outside the direct
            // SRAM window (CCM, Flash area, faults, MMIO) exits through an
            // exact-prefix fallback stub so the checked interpreter retries
            // this instruction.  Stack ops never update r9d.
            if (d.kind == InstrKind::push || d.kind == InstrKind::pop) {
                const auto fb = a.makeLabel();
                const std::uint32_t reg_count = static_cast<std::uint32_t>(
                    std::popcount(d.register_list));
                const std::uint32_t bytes = reg_count * 4U;
                const bool is_push = d.kind == InstrKind::push;
                const bool loads_pc = !is_push
                    && (d.register_list & (1U << 15U)) != 0U;
                stack_fallbacks.push_back({fb, op.pc, static_cast<std::uint32_t>(oi),
                    completed_cycles, completed_fetch});

                if (is_push) {
                    // new_sp = SP - bytes (PUSH stores low-to-high from there)
                    a.movRR(false, kRsi, kR8);
                    a.aluRI(false, 5U, kRsi, static_cast<std::int32_t>(bytes));
                    a.movRR(false, kRax, kRsi);
                } else {
                    a.movRR(false, kRax, kR8);
                }
                a.movRR(false, kRcx, kRax);
                a.aluRI(false, 4U, kRcx, 3U);
                a.jcc(0x85U, fb); // A3.2.1: unaligned SP -> fallback
                checkWindow(sram, bytes, fb);
                a.movRR(true, kRdx, kR14);
                a.aluRR(true, 0x01U, kRdx, kRcx); // host ptr = sram_bytes + offset

                if (loads_pc) {
                    // Validate the PC word before mutating any guest register.
                    a.load32(kRsi, kRdx,
                        static_cast<std::int32_t>((reg_count - 1U) * 4U));
                    a.movRR(false, kRax, kRsi);
                    a.aluRI(false, 4U, kRax, 1U);
                    a.jcc(0x84U, fb); // Thumb bit must be set
                    a.movRR(false, kRax, kRsi);
                    a.aluRI(false, 4U, kRax, -32);
                    a.aluRI(false, 7U, kRax, -32);
                    a.jcc(0x84U, fb); // all-ones [31:5]: EXC_RETURN/reserved
                }

                std::uint32_t slot = 0U;
                for (std::uint8_t r = 0U; r < 16U; ++r) {
                    if ((d.register_list & (1U << r)) == 0U) continue;
                    if (is_push) {
                        loadGuest(kRax, r);
                        a.store32(kRdx, static_cast<std::int32_t>(slot * 4U), kRax);
                    } else if (r != 15U) {
                        a.load32(kRax, kRdx, static_cast<std::int32_t>(slot * 4U));
                        storeGuest(r, kRax);
                    }
                    ++slot;
                }
                if (is_push) {
                    storeGuest(13U, kRsi); // commit SP + sp_dirty
                } else {
                    a.movRR(false, kRax, kR8);
                    a.aluRI(false, 0U, kRax, static_cast<std::int32_t>(bytes));
                    storeGuest(13U, kRax); // commit SP + sp_dirty
                }
                if (loads_pc) {
                    // Dispatch like the indirect terminator: seq vs taken.
                    a.movRR(false, kRax, kRsi);
                    a.aluRI(false, 4U, kRax, -2); // clear the Thumb bit
                    const auto L_nonseq_pop = a.makeLabel();
                    a.movImm32(kRdx, blk.end_pc);
                    a.aluRR(false, 0x39U, kRax, kRdx);
                    a.jcc(0x85U, L_nonseq_pop);
                    retire(blk.seq_cycles);
                    if (nonseq_delta != 0U) a.movImm32(kR10, 0U);
                    a.jmp(L_dispatch);
                    a.bind(L_nonseq_pop);
                    retire(blk.taken_cycles);
                    if (nonseq_delta != 0U) a.movImm32(kR10, nonseq_delta);
                    a.jmp(L_dispatch);
                }
                continue;
            }
            if (d.kind == InstrKind::ldm || d.kind == InstrKind::stm) {
                const auto fb = a.makeLabel();
                const std::uint32_t reg_count = static_cast<std::uint32_t>(
                    std::popcount(d.register_list));
                const std::uint32_t bytes = reg_count * 4U;
                stack_fallbacks.push_back({fb, op.pc, static_cast<std::uint32_t>(oi),
                    completed_cycles, completed_fetch});

                loadGuest(kRax, d.rn);
                if (!d.add) a.aluRI(false, 5U, kRax, static_cast<std::int32_t>(bytes));
                a.movRR(false, kRcx, kRax);
                a.aluRI(false, 4U, kRcx, 3U);
                a.jcc(0x85U, fb); // unaligned base -> fallback
                checkWindow(sram, bytes, fb);
                a.movRR(false, kRsi, kRax); // keep start for writeback
                a.movRR(true, kRdx, kR14);
                a.aluRR(true, 0x01U, kRdx, kRcx);

                std::uint32_t slot = 0U;
                for (std::uint8_t r = 0U; r < 15U; ++r) {
                    if ((d.register_list & (1U << r)) == 0U) continue;
                    if (d.kind == InstrKind::stm) {
                        loadGuest(kRax, r);
                        a.store32(kRdx, static_cast<std::int32_t>(slot * 4U), kRax);
                    } else {
                        a.load32(kRax, kRdx, static_cast<std::int32_t>(slot * 4U));
                        storeGuest(r, kRax); // r == 13 updates SP and marks dirty
                    }
                    ++slot;
                }
                if (d.writeback) {
                    if (d.add) a.aluRI(false, 0U, kRsi, static_cast<std::int32_t>(bytes));
                    storeGuest(d.rn, kRsi);
                }
                continue;
            }

            const bool imm = d.form == OperandForm::immediate;
            const bool has_shift = !imm && (d.shift_amount != 0U || d.shift_type == ShiftType::rrx);
            switch (d.kind) {
            case InstrKind::nop: case InstrKind::wfi: case InstrKind::dmb: case InstrKind::dsb: case InstrKind::isb:
                break;
            case InstrKind::mov:
            case InstrKind::movw:
                if (has_shift) {
                    emitShiftedOperand(d, d.set_flags);
                    a.movRR(false, kRax, kRdx);
                    storeGuest(d.rd, kRax);
                    if (d.set_flags) updateNZC(kRax, kRsi);
                } else {
                    if (imm || d.kind == InstrKind::movw) a.movImm32(kRax, d.imm);
                    else loadGuest(kRax, d.rm);
                    storeGuest(d.rd, kRax);
                    if (d.set_flags) updateNZ(kRax);
                }
                break;
            case InstrKind::add:
            case InstrKind::sub:
                if (has_shift) emitShiftedOperand(d, false);
                else if (imm) a.movImm32(kRdx, d.imm);
                else loadGuest(kRdx, d.rm);
                loadGuest(kRax, d.rn);
                a.aluRR(false, d.kind == InstrKind::add ? 0x01U : 0x29U, kRax, kRdx);
                if (d.set_flags) captureAllFlags(d.kind == InstrKind::sub);
                storeGuest(d.rd, kRax);
                break;
            case InstrKind::cmp:
                if (has_shift) emitShiftedOperand(d, false);
                else if (imm) a.movImm32(kRdx, d.imm);
                else loadGuest(kRdx, d.rm);
                loadGuest(kRax, d.rn);
                a.aluRR(false, 0x39U, kRax, kRdx);
                captureAllFlags(true);
                break;
            case InstrKind::and_:
            case InstrKind::orr:
            case InstrKind::eor: {
                if (has_shift) emitShiftedOperand(d, d.set_flags);
                else if (imm) a.movImm32(kRdx, d.imm);
                else loadGuest(kRdx, d.rm);
                loadGuest(kRax, d.rn);
                const std::uint8_t opc = d.kind == InstrKind::and_ ? 0x21U
                    : d.kind == InstrKind::orr ? 0x09U : 0x31U;
                a.aluRR(false, opc, kRax, kRdx);
                storeGuest(d.rd, kRax);
                if (d.set_flags) {
                    if (has_shift) updateNZC(kRax, kRsi);
                    else updateNZ(kRax);
                }
                break;
            }
            case InstrKind::mul:
                loadGuest(kRax, d.rn);
                loadGuest(kRdx, d.rm);
                a.imul32(kRax, kRdx);
                storeGuest(d.rd, kRax);
                if (d.set_flags) updateNZ(kRax);
                break;
            case InstrKind::lsl:
            case InstrKind::lsr:
            case InstrKind::asr:
            case InstrKind::ror:
            case InstrKind::rrx:
                emitShiftInstruction(d);
                break;
            default: break;
            }
        }

        auto emitJump = [&](const std::int32_t target_idx, const std::uint32_t target_pc, const bool seq) {
            if (nonseq_delta != 0U) a.movImm32(kR10, seq ? 0U : nonseq_delta);
            if (target_idx >= 0) a.jmp(L_block[static_cast<std::size_t>(target_idx)]);
            else { a.movImm32(kRax, target_pc); a.jmp(L_dispatch); }
        };

        switch (blk.end) {
        case JitBlockEnd::fallthrough:
        case JitBlockEnd::fallback:
            retire(blk.seq_cycles);
            if (blk.end == JitBlockEnd::fallback) publish(blk.end_pc, NativeExitReason::fallback);
            else emitJump(blk.fall_block, blk.end_pc, true);
            break;
        case JitBlockEnd::jump:
            retire(blk.taken_cycles);
            emitJump(blk.target_block, blk.target_pc, blk.target_pc == blk.end_pc);
            break;
        case JitBlockEnd::call:
            a.movImm32(kRax, blk.end_pc | 1U);
            storeGuest(14U, kRax);
            retire(blk.taken_cycles);
            emitJump(blk.target_block, blk.target_pc, blk.target_pc == blk.end_pc);
            break;
        case JitBlockEnd::conditional: {
            const auto L_taken = a.makeLabel();
            const auto& term = last_op.decoded;
            if (term.kind == InstrKind::cbz || term.kind == InstrKind::cbnz) {
                loadGuest(kRax, term.rn);
                a.testRR(kRax, kRax);
                a.jcc(term.kind == InstrKind::cbz ? 0x84U : 0x85U, L_taken);
            } else {
                // Evaluate ARM condition from NZCV bits in r9d (31=N,30=Z,29=C,28=V)
                const auto cond = static_cast<std::uint32_t>(term.condition);
                const bool inv = (cond & 1U) != 0U;
                switch (cond >> 1U) {
                case 0U: // EQ/NE: Z==1
                    a.movRR(false, kRax, kR9); a.aluRI(false, 4U, kRax, 0x40000000);
                    a.jcc(inv ? 0x84U : 0x85U, L_taken);
                    break;
                case 1U: // CS/CC: C==1
                    a.movRR(false, kRax, kR9); a.aluRI(false, 4U, kRax, 0x20000000);
                    a.jcc(inv ? 0x84U : 0x85U, L_taken);
                    break;
                case 2U: // MI/PL: N==1
                    a.testRR(kR9, kR9);
                    a.jcc(inv ? 0x89U : 0x88U, L_taken);
                    break;
                case 3U: // VS/VC: V==1
                    a.movRR(false, kRax, kR9); a.aluRI(false, 4U, kRax, 0x10000000);
                    a.jcc(inv ? 0x84U : 0x85U, L_taken);
                    break;
                case 4U: // HI/LS: C==1 && Z==0
                    a.movRR(false, kRax, kR9); a.aluRI(false, 4U, kRax, 0x60000000);
                    a.aluRI(false, 7U, kRax, 0x20000000);
                    a.jcc(inv ? 0x85U : 0x84U, L_taken);
                    break;
                case 5U: // GE/LT: N==V
                    a.movRR(false, kRax, kR9); a.shiftImm32(5U, kRax, 3U);
                    a.aluRR(false, 0x31U, kRax, kR9); a.aluRI(false, 4U, kRax, 0x10000000);
                    a.jcc(inv ? 0x85U : 0x84U, L_taken);
                    break;
                case 6U: { // GT/LE: Z==0 && N==V
                    const auto L_false = a.makeLabel();
                    a.movRR(false, kRax, kR9); a.aluRI(false, 4U, kRax, 0x40000000);
                    a.jcc(0x85U, inv ? L_taken : L_false);
                    a.movRR(false, kRax, kR9); a.shiftImm32(5U, kRax, 3U);
                    a.aluRR(false, 0x31U, kRax, kR9); a.aluRI(false, 4U, kRax, 0x10000000);
                    a.jcc(inv ? 0x85U : 0x84U, L_taken);
                    a.bind(L_false);
                    break;
                }
                default: a.jmp(L_taken); break;
                }
            }
            retire(blk.seq_cycles);
            emitJump(blk.fall_block, blk.end_pc, true);
            a.bind(L_taken);
            retire(blk.taken_cycles);
            emitJump(blk.target_block, blk.target_pc, blk.target_pc == blk.end_pc);
            break;
        }
        case JitBlockEnd::indirect: {
            const auto& term = last_op.decoded;
            if (term.kind == InstrKind::pop) break; // emitted in the body above
            const auto L_fb = a.makeLabel();
            loadGuest(kRax, term.rm);
            a.movRR(false, kRcx, kRax); a.aluRI(false, 4U, kRcx, 1); a.jcc(0x84U, L_fb);
            a.movRR(false, kRcx, kRax); a.aluRI(false, 4U, kRcx, static_cast<std::int32_t>(0xFFFFFFE0U));
            a.aluRI(false, 7U, kRcx, static_cast<std::int32_t>(0xFFFFFFE0U)); a.jcc(0x84U, L_fb);
            a.aluRI(false, 4U, kRax, -2);
            const auto L_ns_ind = a.makeLabel();
            a.aluRI(false, 7U, kRax, static_cast<std::int32_t>(blk.end_pc));
            a.jcc(0x85U, L_ns_ind);
            retire(blk.seq_cycles);
            if (nonseq_delta != 0U) a.movImm32(kR10, 0U);
            a.jmp(L_dispatch);
            a.bind(L_ns_ind);
            retire(blk.taken_cycles);
            if (nonseq_delta != 0U) a.movImm32(kR10, nonseq_delta);
            a.jmp(L_dispatch);
            a.bind(L_fb);
            retirePrefix(n_ops - 1U, prefix_cycles, prefix_last_fetch);
            publish(last_op.pc, NativeExitReason::fallback);
            break;
        }
        }

        a.bind(L_budget[bi]);
        publish(blk.start_pc, NativeExitReason::budget);
    }

    // Slow accesses resolve the other direct windows; faults and MMIO return
    // to the checked interpreter without committing the failed instruction.
    for (const auto& path : memory_slow_paths) {
        a.bind(path.label);
        if (path.access.load) {
            const auto not_flash = a.makeLabel();
            checkWindow(flash, path.access.width, not_flash);
            a.load64(kRdi, kR12, flash.pointer);
            accessWindow(path.access, kRdi, path.data_reg);
            a.jmp(path.done);
            a.bind(not_flash);
        }
        const auto fallback = a.makeLabel();
        checkWindow(ccm, path.access.width, fallback);
        a.load64(kRdi, kR12, ccm.pointer);
        accessWindow(path.access, kRdi, path.data_reg);
        a.jmp(path.done);
        a.bind(fallback);
        retirePrefix(path.prefix_count, path.prefix_cycles, path.last_fetch);
        publish(path.pc, NativeExitReason::fallback);
    }

    // Stack/multi-register accesses outside the direct SRAM window resume in
    // the checked interpreter after the exact retired prefix.
    for (const auto& stub : stack_fallbacks) {
        a.bind(stub.label);
        retirePrefix(stub.prefix_count, stub.prefix_cycles, stub.last_fetch);
        publish(stub.pc, NativeExitReason::fallback);
    }

    // O(1) indirect dispatch
    a.bind(L_dispatch);
    const auto L_uncompiled = a.makeLabel();
    a.movRR(false, kRcx, kRax);
    a.aluRI(false, 5U, kRcx, static_cast<std::int32_t>(code_base));
    a.aluRI(false, 7U, kRcx, static_cast<std::int32_t>(code_size));
    a.jcc(0x83U, L_uncompiled);
    a.movRR(false, kRdx, kRcx); a.aluRI(false, 4U, kRdx, 1); a.jcc(0x85U, L_uncompiled);
    a.shiftImm32(5U, kRcx, 1U);
    a.loadTable(kRcx, kR11, kRcx);
    a.aluRR(true, 0x09U, kRcx, kRcx);
    a.jcc(0x84U, L_uncompiled);
    a.jmpReg(kRcx);
    a.bind(L_uncompiled);
    a.movImm32(kRdx, static_cast<std::uint32_t>(NativeExitReason::uncompiled));

    // Publish
    a.bind(L_publish);
    a.store32(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, next_pc)), kRax);
    a.store32(kR13, r_off + 15 * 4, kRax);
    a.store8(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, exit_reason)), kRdx);
    const auto L_sp_clean = a.makeLabel();
    a.load8u(kRax, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, sp_dirty)));
    a.testRR(kRax, kRax);
    a.jcc(0x84U, L_sp_clean);
    a.store32(kR13, r_off + 13 * 4, kR8);
    bankSp(true);
    a.bind(L_sp_clean);
    a.load32(kRax, kR13, static_cast<std::int32_t>(offsetof(CpuState, xpsr)));
    a.aluRI(false, 4U, kRax, 0x0FFFFFFF);
    a.aluRR(false, 0x09U, kRax, kR9);
    a.store32(kR13, static_cast<std::int32_t>(offsetof(CpuState, xpsr)), kRax);
    a.load64(kRax, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, instruction_budget)));
    a.aluRR(true, 0x29U, kRax, kRbx);
    a.store64(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, retired_instructions)), kRax);
    a.load64(kRcx, kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, cycle_budget)));
    a.aluRR(true, 0x29U, kRcx, kRbp);
    a.store64(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, retired_cycles)), kRcx);
    a.aluRR(true, 0x09U, kRax, kRax);
    a.jcc(0x84U, L_ret);
    a.movRR(false, kRax, kR15); a.aluRI(false, 4U, kRax, -2);
    a.store32(kR13, static_cast<std::int32_t>(offsetof(CpuState, instruction_address)), kRax);
    a.store32(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, last_instr_addr)), kRax);
    a.movRR(false, kRcx, kR15); a.aluRI(false, 4U, kRcx, 1); a.aluRI(false, 0U, kRcx, 1); a.shiftImm32(4U, kRcx, 1U);
    a.aluRR(false, 0x01U, kRax, kRcx);
    a.store32(kR12, static_cast<std::int32_t>(offsetof(NativeRunContext, last_fetch_end)), kRax);

    a.bind(L_ret);
    for (const auto r : {kR15, kR14, kR13, kR12, kRbp, kRbx}) a.pop(r);
    a.ret();

    if (!a.patch()) return false;
    out_bytes = std::move(a.bytes);
    out_block_byte_offsets.resize(blocks.size());
    for (std::size_t i = 0U; i < blocks.size(); ++i) {
        out_block_byte_offsets[i] = a.labels[L_block[i]];
    }
    return true;
}

} // namespace fil::cpu::x86_64
