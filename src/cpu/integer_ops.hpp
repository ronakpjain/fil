#pragma once

#include "fil/cpu/cortex_m4.hpp"

#include <bit>
#include <limits>

namespace fil::cpu::detail {

[[nodiscard]] inline bool carryFlag(const CpuState& s) noexcept { return (s.xpsr & xpsr_c) != 0U; }

inline void setNz(CpuState& s, const std::uint32_t v) noexcept {
    s.xpsr = (s.xpsr & ~(xpsr_n | xpsr_z)) | (v & xpsr_n) | (v == 0U ? xpsr_z : 0U);
}

inline void setNzc(CpuState& s, const std::uint32_t v, const bool c) noexcept {
    s.xpsr = (s.xpsr & ~(xpsr_n | xpsr_z | xpsr_c)) | (v & xpsr_n) | (v == 0U ? xpsr_z : 0U) | (c ? xpsr_c : 0U);
}

[[nodiscard]] inline ShiftResult shiftedRegister(const CpuState& s, const DecodedInstruction& op) noexcept {
    return shiftC(s.readRegister(op.rm), op.shift_type, op.shift_amount, carryFlag(s));
}

[[nodiscard]] inline ShiftResult shiftInstruction(const CpuState& s, const DecodedInstruction& op) noexcept {
    return op.form == OperandForm::immediate
        ? shiftedRegister(s, op)
        : shiftC(s.readRegister(op.rn), op.shift_type, s.readRegister(op.rm) & 0xffU, carryFlag(s));
}

[[nodiscard]] constexpr std::uint32_t logicResult(const InstrKind k, const std::uint32_t a, const std::uint32_t b) noexcept {
    switch (k) {
    case InstrKind::and_: return a & b;
    case InstrKind::orr: return a | b;
    case InstrKind::eor: return a ^ b;
    case InstrKind::bic: return a & ~b;
    case InstrKind::mvn: return ~b;
    case InstrKind::orn: return a | ~b;
    default: return 0U;
    }
}

[[nodiscard]] inline std::uint64_t mul64(const std::uint32_t a, const std::uint32_t b, const bool sgn) noexcept {
    return sgn
        ? static_cast<std::uint64_t>(static_cast<std::int64_t>(std::bit_cast<std::int32_t>(a)) * std::bit_cast<std::int32_t>(b))
        : static_cast<std::uint64_t>(a) * b;
}

inline void multiplyAccumulate(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto p = s.readRegister(op.rn) * s.readRegister(op.rm);
    const auto a = s.readRegister(op.ra);
    s.writeRegister(op.rd, op.kind == InstrKind::mla ? p + a : a - p);
}

inline void multiplyWide(CpuState& s, const DecodedInstruction& op, const bool sgn) noexcept {
    const auto p = mul64(s.readRegister(op.rn), s.readRegister(op.rm), sgn);
    s.writeRegister(op.rd, static_cast<std::uint32_t>(p));
    s.writeRegister(op.ra, static_cast<std::uint32_t>(p >> 32U));
}

inline void multiplyLongAccumulate(CpuState& s, const DecodedInstruction& op, const bool sgn) noexcept {
    const auto acc = (static_cast<std::uint64_t>(s.readRegister(op.ra)) << 32U) | s.readRegister(op.rd);
    const auto sum = acc + mul64(s.readRegister(op.rn), s.readRegister(op.rm), sgn);
    s.writeRegister(op.rd, static_cast<std::uint32_t>(sum));
    s.writeRegister(op.ra, static_cast<std::uint32_t>(sum >> 32U));
}

inline void divide(CpuState& s, const DecodedInstruction& op, const bool sgn) noexcept {
    const auto d = s.readRegister(op.rm);
    std::uint32_t q = 0U;
    if (d != 0U) {
        const auto n = s.readRegister(op.rn);
        if (sgn) {
            const auto ln = std::bit_cast<std::int32_t>(n), ld = std::bit_cast<std::int32_t>(d);
            q = (ln == std::numeric_limits<std::int32_t>::min() && ld == -1) ? n : static_cast<std::uint32_t>(ln / ld);
        } else {
            q = n / d;
        }
    }
    s.writeRegister(op.rd, q);
}

inline void addPackedBytes(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto a = s.readRegister(op.rn), b = s.readRegister(op.rm);
    std::uint32_t out = 0U, ge = 0U;
    for (std::uint32_t i = 0U; i < 4U; ++i) {
        const auto sh = i * 8U;
        const auto sum = ((a >> sh) & 0xffU) + ((b >> sh) & 0xffU);
        out |= (sum & 0xffU) << sh;
        if (sum >= 0x100U) ge |= 1U << (16U + i);
    }
    s.writeRegister(op.rd, out);
    s.xpsr = (s.xpsr & ~xpsr_ge_mask) | ge;
}

inline void selectPackedBytes(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto a = s.readRegister(op.rn), b = s.readRegister(op.rm);
    std::uint32_t out = 0U;
    for (std::uint32_t i = 0U; i < 4U; ++i) {
        const auto sh = i * 8U;
        out |= ((((s.xpsr & (1U << (16U + i))) != 0U ? a : b) >> sh) & 0xffU) << sh;
    }
    s.writeRegister(op.rd, out);
}

inline void reverseRegister(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto v = s.readRegister(op.rm);
    std::uint32_t out = v;
    if (op.kind == InstrKind::rev) {
        out = ((v & 0x000000ffU) << 24U) | ((v & 0x0000ff00U) << 8U)
            | ((v & 0x00ff0000U) >> 8U) | ((v & 0xff000000U) >> 24U);
    } else if (op.kind == InstrKind::rev16) {
        out = ((v & 0x00ff00ffU) << 8U) | ((v & 0xff00ff00U) >> 8U);
    } else {
        out = ((v & 0xffU) << 8U) | ((v >> 8U) & 0xffU);
        if ((out & 0x8000U) != 0U) out |= 0xffff0000U;
    }
    s.writeRegister(op.rd, out);
}

inline void extendRegister(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto rot = std::rotr(s.readRegister(op.rm), static_cast<std::int32_t>(op.shift_amount));
    const bool byte = op.kind == InstrKind::uxtb || op.kind == InstrKind::sxtb;
    const bool sgn = op.kind == InstrKind::sxtb || op.kind == InstrKind::sxth;
    std::uint32_t v = rot & (byte ? 0xffU : 0xffffU);
    if (sgn && (v & (byte ? 0x80U : 0x8000U)) != 0U) v |= byte ? 0xffffff00U : 0xffff0000U;
    s.writeRegister(op.rd, v);
}

inline void clearBitfield(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t m = op.imm == 32U ? 0xffffffffU : ((std::uint32_t{1} << op.imm) - 1U) << op.shift_amount;
    s.writeRegister(op.rd, s.readRegister(op.rd) & ~m);
}

inline void extractBitfield(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t m = op.imm == 32U ? 0xffffffffU : (std::uint32_t{1} << op.imm) - 1U;
    s.writeRegister(op.rd, (s.readRegister(op.rn) >> op.shift_amount) & m);
}

inline void signExtractBitfield(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t m = op.imm == 32U ? 0xffffffffU : (std::uint32_t{1} << op.imm) - 1U;
    std::uint32_t v = (s.readRegister(op.rn) >> op.shift_amount) & m;
    if (op.imm < 32U && (v & (std::uint32_t{1} << (op.imm - 1U))) != 0U) v |= ~m;
    s.writeRegister(op.rd, v);
}

inline void insertBitfield(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t m = op.imm == 32U ? 0xffffffffU : ((std::uint32_t{1} << op.imm) - 1U) << op.shift_amount;
    s.writeRegister(op.rd, (s.readRegister(op.rd) & ~m) | ((s.readRegister(op.rn) << op.shift_amount) & m));
}

[[nodiscard]] inline std::uint32_t saturateVal(
    const std::int64_t v, const std::uint32_t bits, const bool sgn, bool* sat = nullptr) noexcept {
    const std::int64_t lo = sgn ? (bits >= 32U ? std::numeric_limits<std::int32_t>::min() : -(std::int64_t{1} << (bits - 1U))) : 0;
    const std::int64_t hi = sgn ? (bits >= 32U ? std::numeric_limits<std::int32_t>::max() : (std::int64_t{1} << (bits - 1U)) - 1)
                                : (bits >= 32U ? static_cast<std::int64_t>(0xffffffffU) : (std::int64_t{1} << bits) - 1);
    if (v > hi) { if (sat) *sat = true; return static_cast<std::uint32_t>(hi); }
    if (v < lo) { if (sat) *sat = true; return static_cast<std::uint32_t>(lo); }
    return static_cast<std::uint32_t>(v);
}

inline void saturateRegister(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::int64_t v = std::bit_cast<std::int32_t>(
        shiftC(s.readRegister(op.rn), op.shift_type, op.shift_amount, carryFlag(s)).value);
    bool sat = false;
    s.writeRegister(op.rd, saturateVal(v, op.imm, op.kind == InstrKind::ssat, &sat));
    if (sat) s.xpsr |= xpsr_q;
}

inline void saturateRegister16(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t src = s.readRegister(op.rn);
    const bool sgn = op.kind == InstrKind::ssat16;
    bool sat = false;
    const std::uint32_t lo = saturateVal(static_cast<std::int16_t>(src & 0xffffU), op.imm, sgn, &sat) & 0xffffU;
    const std::uint32_t hi = saturateVal(static_cast<std::int16_t>(src >> 16U), op.imm, sgn, &sat) & 0xffffU;
    s.writeRegister(op.rd, lo | (hi << 16U));
    if (sat) s.xpsr |= xpsr_q;
}

inline void packHalfwords(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t sh = op.shift_amount == 32U
        ? static_cast<std::uint32_t>(std::bit_cast<std::int32_t>(s.readRegister(op.rm)) >> 31)
        : shiftC(s.readRegister(op.rm), op.shift_type, op.shift_amount, carryFlag(s)).value;
    const std::uint32_t rn = s.readRegister(op.rn);
    s.writeRegister(op.rd, op.add ? ((rn & 0xffff0000U) | (sh & 0x0000ffffU))
                                  : ((rn & 0x0000ffffU) | (sh & 0xffff0000U)));
}

inline void setGeLane(CpuState& s, const std::uint32_t lane, const bool ge) noexcept {
    const std::uint32_t bit = 1U << (16U + lane);
    s.xpsr = ge ? (s.xpsr | bit) : (s.xpsr & ~bit);
}

inline std::int64_t laneVal(const std::uint32_t w, const std::uint32_t sh, const std::uint32_t bits, const bool sgn) noexcept {
    const std::uint32_t raw = (w >> sh) & (bits == 8U ? 0xffU : 0xffffU);
    if (!sgn) return static_cast<std::int64_t>(raw);
    return bits == 8U ? static_cast<std::int64_t>(static_cast<std::int8_t>(raw))
                      : static_cast<std::int64_t>(static_cast<std::int16_t>(raw));
}

inline void parallelAddSubtract(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto a = s.readRegister(op.rn), b = s.readRegister(op.rm);
    const bool sub = op.kind == InstrKind::ssub8 || op.kind == InstrKind::ssub16
        || op.kind == InstrKind::usub8 || op.kind == InstrKind::usub16;
    const bool uns = op.kind == InstrKind::uadd16 || op.kind == InstrKind::usub8
        || op.kind == InstrKind::usub16 || op.kind == InstrKind::uasx || op.kind == InstrKind::usax;
    const bool exch = op.kind == InstrKind::sasx || op.kind == InstrKind::ssax
        || op.kind == InstrKind::uasx || op.kind == InstrKind::usax;
    const bool hw = exch || op.kind == InstrKind::sadd16 || op.kind == InstrKind::ssub16
        || op.kind == InstrKind::uadd16 || op.kind == InstrKind::usub16;
    const std::uint32_t bits = hw ? 16U : 8U;
    const std::uint32_t lanes = hw ? 2U : 4U;
    const std::uint32_t mask = hw ? 0xffffU : 0xffU;
    const std::int64_t carry_lim = hw ? 0x10000 : 0x100;
    const bool asx = op.kind == InstrKind::sasx || op.kind == InstrKind::uasx;
    std::uint32_t out = 0U;
    for (std::uint32_t i = 0U; i < lanes; ++i) {
        const std::uint32_t sh = i * bits;
        const std::uint32_t b_sh = exch ? ((1U - i) * 16U) : sh;
        const bool is_sub = exch ? (asx ? (i == 0U) : (i == 1U)) : sub;
        const std::int64_t va = laneVal(a, sh, bits, !uns), vb = laneVal(b, b_sh, bits, !uns);
        const std::int64_t r = is_sub ? va - vb : va + vb;
        out |= (static_cast<std::uint32_t>(r) & mask) << sh;
        const bool ge = uns ? (is_sub ? r >= 0 : r >= carry_lim) : (r >= 0);
        if (hw) { setGeLane(s, i * 2U, ge); setGeLane(s, i * 2U + 1U, ge); }
        else setGeLane(s, i, ge);
    }
    s.writeRegister(op.rd, out);
}

[[nodiscard]] inline std::uint32_t sumAbsoluteDifferences(const std::uint32_t a, const std::uint32_t b) noexcept {
    std::uint32_t sum = 0U;
    for (std::uint32_t i = 0U; i < 4U; ++i) {
        const auto va = static_cast<std::int32_t>((a >> (i * 8U)) & 0xffU);
        const auto vb = static_cast<std::int32_t>((b >> (i * 8U)) & 0xffU);
        sum += static_cast<std::uint32_t>(va > vb ? va - vb : vb - va);
    }
    return sum;
}

inline void saturatedAddSubtract(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::int64_t rn = std::bit_cast<std::int32_t>(s.readRegister(op.rn));
    const std::int64_t rm = std::bit_cast<std::int32_t>(s.readRegister(op.rm));
    bool sat = false;
    const bool doubled = op.kind == InstrKind::qdadd || op.kind == InstrKind::qdsub;
    const bool sub = op.kind == InstrKind::qsub || op.kind == InstrKind::qdsub;
    const std::int64_t rhs = doubled ? static_cast<std::int64_t>(std::bit_cast<std::int32_t>(saturateVal(2 * rn, 32U, true, &sat))) : rn;
    const std::uint32_t res = saturateVal(sub ? rm - rhs : rm + rhs, 32U, true, &sat);
    if (sat) s.xpsr |= xpsr_q;
    s.writeRegister(op.rd, res);
}

inline void parallelSaturatingHalving(CpuState& s, const DecodedInstruction& op) noexcept {
    const std::uint32_t fam = op.imm / 6U, code = op.imm % 6U;
    const bool sgn = fam < 2U, sat = (fam == 0U || fam == 2U), halv = (fam == 1U || fam == 3U);
    const bool byte = (code == 0U || code == 3U), exch = (code == 2U || code == 5U);
    const bool asx = (code == 2U), sub = (code == 3U || code == 4U);
    const std::uint32_t bits = byte ? 8U : 16U, lanes = byte ? 4U : 2U, mask = byte ? 0xffU : 0xffffU;
    const auto a = s.readRegister(op.rn), b = s.readRegister(op.rm);
    std::uint32_t out = 0U;
    for (std::uint32_t i = 0U; i < lanes; ++i) {
        const std::uint32_t sh = i * bits, b_sh = exch ? ((1U - i) * 16U) : sh;
        const bool is_sub = exch ? (asx ? (i == 0U) : (i == 1U)) : sub;
        const std::int64_t r = is_sub ? (laneVal(a, sh, bits, sgn) - laneVal(b, b_sh, bits, sgn))
                                      : (laneVal(a, sh, bits, sgn) + laneVal(b, b_sh, bits, sgn));
        std::uint32_t v = static_cast<std::uint32_t>(r);
        if (halv) v = static_cast<std::uint32_t>(sgn ? static_cast<std::uint64_t>(r >> 1) : (static_cast<std::uint64_t>(r) >> 1));
        else if (sat) v = saturateVal(r, bits, sgn);
        out |= (v & mask) << sh;
    }
    s.writeRegister(op.rd, out);
}

[[nodiscard]] inline std::int64_t halfword(const std::uint32_t v, const bool hi) noexcept {
    return hi ? static_cast<std::int16_t>(v >> 16U) : static_cast<std::int16_t>(v & 0xffffU);
}

inline void dspMultiply(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto rnw = s.readRegister(op.rn), rmw = s.readRegister(op.rm);
    const std::int64_t rn = std::bit_cast<std::int32_t>(rnw), rm = std::bit_cast<std::int32_t>(rmw);
    const std::uint32_t code = op.imm;
    std::uint32_t res = 0U;
    auto check_q = [&](const std::int64_t wide, const std::uint32_t narrow) {
        if (wide != static_cast<std::int64_t>(std::bit_cast<std::int32_t>(narrow))) s.xpsr |= xpsr_q;
    };
    if (code <= 7U) {
        const std::uint32_t sel = code >= 4U ? code - 4U : code;
        const std::int64_t p = halfword(rnw, (sel >> 1U) != 0U) * halfword(rmw, (sel & 1U) != 0U);
        if (code >= 4U) res = static_cast<std::uint32_t>(p);
        else {
            const std::int64_t sum = static_cast<std::int64_t>(std::bit_cast<std::int32_t>(s.readRegister(op.ra))) + p;
            res = static_cast<std::uint32_t>(sum);
            check_q(sum, res);
        }
    } else if (code <= 11U) {
        const std::int64_t p = rn * halfword(rmw, (code & 1U) != 0U);
        if (code <= 9U) {
            const std::int64_t sum = (static_cast<std::int64_t>(std::bit_cast<std::int32_t>(s.readRegister(op.ra))) << 16U) + p;
            res = static_cast<std::uint32_t>(sum >> 16U);
            check_q(sum >> 16U, res);
        } else res = static_cast<std::uint32_t>(p >> 16U);
    } else if (code <= 19U) {
        const bool mul_only = (code == 14U || code == 15U || code >= 18U);
        const std::uint32_t sw = (code & 1U) != 0U ? ((rmw << 16U) | (rmw >> 16U)) : rmw;
        const std::int64_t p0 = halfword(rnw, false) * halfword(sw, false);
        const std::int64_t p1 = halfword(rnw, true) * halfword(sw, true);
        const std::int64_t v = (code >= 16U ? p0 - p1 : p0 + p1)
            + (mul_only ? 0 : static_cast<std::int64_t>(std::bit_cast<std::int32_t>(s.readRegister(op.ra))));
        res = static_cast<std::uint32_t>(v);
        check_q(v, res);
    } else if (code <= 25U) {
        const std::int64_t acc = op.ra == 15U ? 0 : (static_cast<std::int64_t>(std::bit_cast<std::int32_t>(s.readRegister(op.ra))) << 32U);
        std::int64_t sum = code >= 24U ? acc - rn * rm : acc + rn * rm;
        if ((code & 1U) != 0U) sum += std::int64_t{1} << 31U;
        res = static_cast<std::uint32_t>(sum >> 32U);
    }
    s.writeRegister(op.rd, res);
}

inline void dspLongMultiply(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto rnw = s.readRegister(op.rn), rmw = s.readRegister(op.rm);
    const std::uint64_t acc = (static_cast<std::uint64_t>(s.readRegister(op.ra)) << 32U) | s.readRegister(op.rd);
    std::int64_t v = 0;
    if (op.imm <= 3U) {
        v = halfword(rnw, (op.imm >> 1U) != 0U) * halfword(rmw, (op.imm & 1U) != 0U);
    } else {
        const std::uint32_t sw = (op.imm & 1U) != 0U ? ((rmw << 16U) | (rmw >> 16U)) : rmw;
        const std::int64_t p0 = halfword(rnw, false) * halfword(sw, false);
        const std::int64_t p1 = halfword(rnw, true) * halfword(sw, true);
        v = op.imm >= 6U ? p0 - p1 : p0 + p1;
    }
    const std::uint64_t sum = acc + static_cast<std::uint64_t>(v);
    s.writeRegister(op.rd, static_cast<std::uint32_t>(sum));
    s.writeRegister(op.ra, static_cast<std::uint32_t>(sum >> 32U));
}

inline void extendAccumulate(CpuState& s, const DecodedInstruction& op) noexcept {
    const auto rot = std::rotr(s.readRegister(op.rm), static_cast<std::int32_t>(op.shift_amount));
    const auto addend = op.rn == 15U ? 0U : s.readRegister(op.rn);
    if (op.imm == 2U || op.imm == 3U) {
        const bool sgn = op.imm == 2U;
        std::uint32_t lo = rot & 0xffU, hi = (rot >> 16U) & 0xffU;
        if (sgn && (lo & 0x80U)) lo |= 0xffffff00U;
        if (sgn && (hi & 0x80U)) hi |= 0xffffff00U;
        s.writeRegister(op.rd, addend + ((lo & 0xffffU) | (hi << 16U)));
        return;
    }
    const bool byte = op.imm == 4U || op.imm == 5U;
    std::uint32_t v = rot & (byte ? 0xffU : 0xffffU);
    if ((op.imm == 0U || op.imm == 4U) && (v & (byte ? 0x80U : 0x8000U))) v |= byte ? 0xffffff00U : 0xffff0000U;
    s.writeRegister(op.rd, addend + v);
}

[[nodiscard]] inline std::uint32_t reverseBits(const std::uint32_t v) noexcept {
    std::uint32_t r = 0U;
    for (std::uint32_t b = 0U; b < 32U; ++b) r |= ((v >> b) & 1U) << (31U - b);
    return r;
}

} // namespace fil::cpu::detail
