#include "fil/cpu/decoder.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fil::cpu {
namespace {

template <std::uint32_t Bits>
constexpr std::int32_t signExtend(const std::uint32_t v) noexcept {
    constexpr std::uint32_t sign = 1U << (Bits - 1U), mask = (1U << Bits) - 1U;
    const std::uint32_t n = v & mask;
    return (n & sign) ? static_cast<std::int32_t>(static_cast<std::int64_t>(n) - (std::int64_t{1} << Bits))
                      : static_cast<std::int32_t>(n);
}

DecodedInstruction base16(const std::uint16_t raw, const InstrKind kind, const OperandForm form = OperandForm::none) noexcept {
    DecodedInstruction r;
    r.kind = kind; r.form = form; r.raw = raw;
    return r;
}

DecodedInstruction base32(const std::uint16_t f, const std::uint16_t s, const InstrKind kind,
                          const OperandForm form = OperandForm::none) noexcept {
    DecodedInstruction r = base16(f, kind, form);
    r.is_32bit = true;
    r.raw = (static_cast<std::uint32_t>(f) << 16U) | s;
    return r;
}

struct ExpandedImm { std::uint32_t value{0}; bool carry_valid{false}; bool carry{false}; };

std::optional<ExpandedImm> thumbExpandImm(const std::uint16_t imm12) noexcept {
    const std::uint32_t imm8 = imm12 & 0xffU;
    if ((imm12 & 0xc00U) == 0U) {
        switch ((imm12 >> 8U) & 3U) {
        case 0U: return ExpandedImm{imm8, false, false};
        case 1U: return imm8 ? std::optional<ExpandedImm>{{(imm8 << 16U) | imm8, false, false}} : std::nullopt;
        case 2U: return imm8 ? std::optional<ExpandedImm>{{(imm8 << 24U) | (imm8 << 8U), false, false}} : std::nullopt;
        case 3U: return imm8 ? std::optional<ExpandedImm>{{imm8 * 0x01010101U, false, false}} : std::nullopt;
        default: return std::nullopt;
        }
    }
    const std::uint32_t v = std::rotr(0x80U | (imm12 & 0x7fU), static_cast<std::int32_t>((imm12 >> 7U) & 0x1fU));
    return ExpandedImm{v, true, (v & 0x80000000U) != 0U};
}

std::optional<DecodedInstruction> decodeShiftImm16(const std::uint16_t raw) {
    static constexpr std::array<InstrKind, 3> kKinds{InstrKind::lsl, InstrKind::lsr, InstrKind::asr};
    static constexpr std::array<ShiftType, 3> kTypes{ShiftType::lsl, ShiftType::lsr, ShiftType::asr};
    const auto sel = static_cast<std::uint8_t>((raw >> 11U) & 3U);
    if (sel > 2U) return std::nullopt;
    auto r = base16(raw, kKinds[sel], OperandForm::immediate);
    r.rd = static_cast<std::uint8_t>(raw & 7U);
    r.rm = static_cast<std::uint8_t>((raw >> 3U) & 7U);
    r.shift_type = kTypes[sel];
    r.shift_amount = static_cast<std::uint8_t>((raw >> 6U) & 0x1fU);
    if (sel != 0U && r.shift_amount == 0U) r.shift_amount = 32U;
    r.set_flags = true;
    return r;
}

std::optional<DecodedInstruction> decodeAddSub16(const std::uint16_t raw) {
    const bool imm = (raw & 0x0400U) != 0U;
    auto r = base16(raw, (raw & 0x0200U) ? InstrKind::sub : InstrKind::add,
                    imm ? OperandForm::immediate : OperandForm::register_value);
    r.rd = static_cast<std::uint8_t>(raw & 7U);
    r.rn = static_cast<std::uint8_t>((raw >> 3U) & 7U);
    if (imm) r.imm = (raw >> 6U) & 7U; else r.rm = static_cast<std::uint8_t>((raw >> 6U) & 7U);
    r.set_flags = true;
    return r;
}

std::optional<DecodedInstruction> decodeImm8(const std::uint16_t raw) {
    static constexpr std::array<InstrKind, 4> kOps{InstrKind::mov, InstrKind::cmp, InstrKind::add, InstrKind::sub};
    auto r = base16(raw, kOps[(raw >> 11U) & 3U], OperandForm::immediate);
    r.rd = r.rn = static_cast<std::uint8_t>((raw >> 8U) & 7U);
    r.imm = raw & 0xffU;
    r.set_flags = true;
    return r;
}

std::optional<DecodedInstruction> decodeDataProc16(const std::uint16_t raw) {
    static constexpr std::array<InstrKind, 16> kOps{
        InstrKind::and_, InstrKind::eor, InstrKind::lsl, InstrKind::lsr,
        InstrKind::asr, InstrKind::adc, InstrKind::sbc, InstrKind::ror,
        InstrKind::tst, InstrKind::rsb, InstrKind::cmp, InstrKind::cmn,
        InstrKind::orr, InstrKind::mul, InstrKind::bic, InstrKind::mvn};
    const InstrKind k = kOps[(raw >> 6U) & 0xfU];
    auto r = base16(raw, k, OperandForm::register_value);
    r.rd = r.rn = static_cast<std::uint8_t>(raw & 7U);
    r.rm = static_cast<std::uint8_t>((raw >> 3U) & 7U);
    r.set_flags = true;
    r.shift_type = k == InstrKind::lsr ? ShiftType::lsr : k == InstrKind::asr ? ShiftType::asr
                 : k == InstrKind::ror ? ShiftType::ror : ShiftType::lsl;
    return r;
}

std::optional<DecodedInstruction> decodeSpecial16(const std::uint16_t raw) {
    const auto op = static_cast<std::uint8_t>((raw >> 8U) & 3U);
    const auto rm = static_cast<std::uint8_t>((raw >> 3U) & 0xfU);
    if (op == 3U) {
        if (raw & 7U) return std::nullopt;
        auto r = base16(raw, (raw & 0x80U) ? InstrKind::blx : InstrKind::bx, OperandForm::register_value);
        r.rm = rm;
        return r;
    }
    auto r = base16(raw, op == 0U ? InstrKind::add : op == 1U ? InstrKind::cmp : InstrKind::mov, OperandForm::register_value);
    r.rd = r.rn = static_cast<std::uint8_t>((raw & 7U) | ((raw >> 4U) & 8U));
    r.rm = rm;
    r.set_flags = (op == 1U);
    return r;
}

std::optional<DecodedInstruction> decodeLitLoad16(const std::uint16_t raw) {
    auto r = base16(raw, InstrKind::ldr, OperandForm::literal);
    r.rd = static_cast<std::uint8_t>((raw >> 8U) & 7U); r.rn = 15U; r.imm = (raw & 0xffU) << 2U;
    return r;
}

std::optional<DecodedInstruction> decodeRegXfer16(const std::uint16_t raw) {
    static constexpr std::array<InstrKind, 8> kOps{
        InstrKind::str, InstrKind::strh, InstrKind::strb, InstrKind::ldrsb,
        InstrKind::ldr, InstrKind::ldrh, InstrKind::ldrb, InstrKind::ldrsh};
    auto r = base16(raw, kOps[(raw >> 9U) & 7U], OperandForm::register_value);
    r.rd = static_cast<std::uint8_t>(raw & 7U);
    r.rn = static_cast<std::uint8_t>((raw >> 3U) & 7U);
    r.rm = static_cast<std::uint8_t>((raw >> 6U) & 7U);
    return r;
}

std::optional<DecodedInstruction> decodeImmXfer16(const std::uint16_t raw) {
    const std::uint16_t fam = raw & 0xf000U;
    const bool load = (raw & 0x0800U) != 0U;
    const InstrKind k = fam == 0x7000U ? (load ? InstrKind::ldrb : InstrKind::strb)
                      : fam == 0x8000U ? (load ? InstrKind::ldrh : InstrKind::strh)
                                       : (load ? InstrKind::ldr : InstrKind::str);
    const std::uint32_t scale = fam == 0x7000U ? 1U : fam == 0x8000U ? 2U : 4U;
    auto r = base16(raw, k, OperandForm::immediate);
    r.rd = static_cast<std::uint8_t>(raw & 7U);
    r.rn = static_cast<std::uint8_t>((raw >> 3U) & 7U);
    r.imm = ((raw >> 6U) & 0x1fU) * scale;
    return r;
}

std::optional<DecodedInstruction> decodeSpOrAddr16(const std::uint16_t raw) {
    const bool addr = (raw & 0xf000U) == 0xa000U;
    auto r = base16(raw, addr ? InstrKind::add : ((raw & 0x0800U) ? InstrKind::ldr : InstrKind::str), OperandForm::immediate);
    r.rd = static_cast<std::uint8_t>((raw >> 8U) & 7U);
    r.rn = addr ? ((raw & 0x0800U) ? 13U : 15U) : 13U;
    r.imm = (raw & 0xffU) << 2U;
    return r;
}

std::optional<DecodedInstruction> decodeMisc16(const std::uint16_t raw) {
    if ((raw & 0xff00U) == 0xba00U || (raw & 0xff00U) == 0xb200U) {
        static constexpr std::array<InstrKind, 4> kRev{InstrKind::rev, InstrKind::rev16, InstrKind::undefined, InstrKind::revsh};
        static constexpr std::array<InstrKind, 4> kExt{InstrKind::sxth, InstrKind::sxtb, InstrKind::uxth, InstrKind::uxtb};
        const InstrKind k = ((raw & 0xff00U) == 0xba00U ? kRev : kExt)[(raw >> 6U) & 3U];
        if (k == InstrKind::undefined) return std::nullopt;
        auto r = base16(raw, k, OperandForm::register_value);
        r.rd = static_cast<std::uint8_t>(raw & 7U); r.rm = static_cast<std::uint8_t>((raw >> 3U) & 7U);
        return r;
    }
    if ((raw & 0xff00U) == 0xbe00U) { auto r = base16(raw, InstrKind::bkpt, OperandForm::immediate); r.imm = raw & 0xffU; return r; }
    if ((raw & 0xff00U) == 0xbf00U) {
        if (raw == 0xbf00U || raw == 0xbf10U) return base16(raw, InstrKind::nop);
        if (raw == 0xbf20U) return base16(raw, InstrKind::wfe);
        if (raw == 0xbf30U) return base16(raw, InstrKind::wfi);
        if (raw == 0xbf40U) return base16(raw, InstrKind::sev);
        const auto mask = static_cast<std::uint8_t>(raw & 0xfU), fc = static_cast<std::uint8_t>((raw >> 4U) & 0xfU);
        if (mask == 0U || fc > static_cast<std::uint8_t>(Condition::al)
            || (fc == static_cast<std::uint8_t>(Condition::al) && (mask & (mask - 1U)) != 0U)) return std::nullopt;
        auto r = base16(raw, InstrKind::it, OperandForm::immediate);
        r.condition = static_cast<Condition>(fc); r.imm = raw & 0xffU;
        return r;
    }
    if ((raw & 0xffe8U) == 0xb660U) {
        const auto aff = static_cast<std::uint8_t>(raw & 7U);
        if (aff == 0U || (aff & 4U)) return std::nullopt;
        auto r = base16(raw, InstrKind::cps, OperandForm::immediate);
        r.imm = aff; r.add = (raw & 0x10U) == 0U;
        return r;
    }
    if ((raw & 0xf500U) == 0xb100U) {
        auto r = base16(raw, (raw & 0x0800U) ? InstrKind::cbnz : InstrKind::cbz, OperandForm::immediate);
        r.rn = static_cast<std::uint8_t>(raw & 7U);
        r.imm = (((raw >> 3U) & 0x1fU) << 1U) | (((raw >> 9U) & 1U) << 6U);
        return r;
    }
    if ((raw & 0xfe00U) == 0xb400U || (raw & 0xfe00U) == 0xbc00U) {
        const bool pop = (raw & 0x0800U) != 0U;
        auto r = base16(raw, pop ? InstrKind::pop : InstrKind::push, OperandForm::register_list);
        r.register_list = static_cast<std::uint16_t>((raw & 0xffU) | ((raw & 0x100U) ? (1U << (pop ? 15U : 14U)) : 0U));
        if (r.register_list == 0U) return std::nullopt;
        r.rn = 13U; r.writeback = true; r.add = pop; r.index = !pop;
        return r;
    }
    if ((raw & 0xff00U) == 0xb000U) {
        auto r = base16(raw, (raw & 0x80U) ? InstrKind::sub : InstrKind::add, OperandForm::immediate);
        r.rd = r.rn = 13U; r.imm = (raw & 0x7fU) << 2U;
        return r;
    }
    return std::nullopt;
}

std::optional<DecodedInstruction> decodeMult16(const std::uint16_t raw) {
    const bool load = (raw & 0x0800U) != 0U;
    auto r = base16(raw, load ? InstrKind::ldm : InstrKind::stm, OperandForm::register_list);
    r.rn = static_cast<std::uint8_t>((raw >> 8U) & 7U);
    r.register_list = static_cast<std::uint16_t>(raw & 0xffU);
    if (r.register_list == 0U) return std::nullopt;
    r.writeback = !load || (r.register_list & (1U << r.rn)) == 0U;
    r.add = true; r.index = false;
    return r;
}

std::optional<DecodedInstruction> decodeBranch16(const std::uint16_t raw) {
    if ((raw & 0xf800U) == 0xe000U) {
        auto r = base16(raw, InstrKind::b, OperandForm::immediate);
        r.branch_offset = signExtend<12>((raw & 0x7ffU) << 1U);
        return r;
    }
    const auto c = static_cast<std::uint8_t>((raw >> 8U) & 0xfU);
    if (c == static_cast<std::uint8_t>(Condition::nv)) {
        auto r = base16(raw, InstrKind::svc, OperandForm::immediate); r.imm = raw & 0xffU; return r;
    }
    if (c >= static_cast<std::uint8_t>(Condition::al)) return std::nullopt;
    auto r = base16(raw, InstrKind::b, OperandForm::immediate);
    r.condition = static_cast<Condition>(c);
    r.branch_offset = signExtend<9>((raw & 0xffU) << 1U);
    return r;
}

std::optional<DecodedInstruction> decodeMovWide(const std::uint16_t f, const std::uint16_t s) {
    auto r = base32(f, s, (f & 0x80U) ? InstrKind::movt : InstrKind::movw, OperandForm::immediate);
    r.rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    r.imm = (static_cast<std::uint32_t>(f & 0xfU) << 12U) | (static_cast<std::uint32_t>((f >> 10U) & 1U) << 11U)
          | (static_cast<std::uint32_t>((s >> 12U) & 7U) << 8U) | (s & 0xffU);
    return r.rd == 15U ? std::nullopt : std::optional{r};
}

std::optional<DecodedInstruction> decodeAddSubWideImm(const std::uint16_t f, const std::uint16_t s) {
    auto r = base32(f, s, (f & 0x80U) ? InstrKind::sub : InstrKind::add, OperandForm::immediate);
    r.rn = static_cast<std::uint8_t>(f & 0xfU);
    r.rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    r.imm = ((f & 0x400U) << 1U) | ((s & 0x7000U) >> 4U) | (s & 0xffU);
    return r.rd == 15U ? std::nullopt : std::optional{r};
}

std::optional<InstrKind> normDataProc(const std::uint8_t op, const bool flags, const std::uint8_t rn, const std::uint8_t rd) noexcept {
    static constexpr std::array<InstrKind, 16> kMap{
        InstrKind::and_, InstrKind::bic, InstrKind::orr, InstrKind::orn, InstrKind::eor, InstrKind::undefined,
        InstrKind::undefined, InstrKind::undefined, InstrKind::add, InstrKind::undefined, InstrKind::adc,
        InstrKind::sbc, InstrKind::undefined, InstrKind::sub, InstrKind::rsb, InstrKind::undefined};
    InstrKind k = kMap[op & 0xfU];
    if (k == InstrKind::undefined) return std::nullopt;
    if (flags && rd == 15U) {
        if (k == InstrKind::and_) k = InstrKind::tst;
        else if (k == InstrKind::add) k = InstrKind::cmn;
        else if (k == InstrKind::sub) k = InstrKind::cmp;
        else if (k == InstrKind::eor) k = InstrKind::teq;
        else return std::nullopt;
    } else if (rn == 15U) {
        if (k == InstrKind::orr) k = InstrKind::mov;
        else if (k == InstrKind::orn) k = InstrKind::mvn;
        else return std::nullopt;
    }
    if (rd == 15U && k != InstrKind::tst && k != InstrKind::cmp && k != InstrKind::cmn && k != InstrKind::teq) return std::nullopt;
    if (rn == 15U && k != InstrKind::mov && k != InstrKind::mvn) return std::nullopt;
    return k;
}

std::optional<DecodedInstruction> decodeDpImm32(const std::uint16_t f, const std::uint16_t s) {
    const auto op = static_cast<std::uint8_t>((f >> 5U) & 0xfU), rn = static_cast<std::uint8_t>(f & 0xfU),
               rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    const bool flags = (f & 0x10U) != 0U;
    const auto exp = thumbExpandImm(static_cast<std::uint16_t>(((f & 0x400U) << 1U) | ((s & 0x7000U) >> 4U) | (s & 0xffU)));
    const auto k = normDataProc(op, flags, rn, rd);
    if (!exp || !k) return std::nullopt;
    auto r = base32(f, s, *k, OperandForm::immediate);
    r.rd = rd; r.rn = rn; r.imm = exp->value; r.set_flags = flags;
    r.immediate_carry_valid = exp->carry_valid; r.immediate_carry = exp->carry;
    return r;
}

std::optional<DecodedInstruction> decodeDpReg32(const std::uint16_t f, const std::uint16_t s) {
    const auto op = static_cast<std::uint8_t>((f >> 5U) & 0xfU), rn = static_cast<std::uint8_t>(f & 0xfU),
               rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU), rm = static_cast<std::uint8_t>(s & 0xfU);
    const auto sh_enc = static_cast<std::uint8_t>((s >> 4U) & 3U);
    const auto amt = static_cast<std::uint8_t>(((s >> 10U) & 0x1cU) | ((s >> 6U) & 3U));
    if (op == 6U) {
        if (rn == 15U || rd == 15U || rm == 15U) return std::nullopt;
        const bool top = (s & 0x20U) != 0U;
        auto r = base32(f, s, InstrKind::pkh, OperandForm::register_value);
        r.rd = rd; r.rn = rn; r.rm = rm; r.add = top;
        r.shift_type = top ? ShiftType::asr : ShiftType::lsl;
        r.shift_amount = (top && amt == 0U) ? 32U : amt;
        return r;
    }
    const bool flags = (f & 0x10U) != 0U;
    const auto k = normDataProc(op, flags, rn, rd);
    if (!k || rm == 15U) return std::nullopt;
    auto r = base32(f, s, *k, OperandForm::register_value);
    r.rd = rd; r.rn = rn; r.rm = rm; r.set_flags = flags; r.shift_amount = amt;
    r.shift_type = sh_enc == 0U ? ShiftType::lsl : sh_enc == 1U ? ShiftType::lsr
                 : sh_enc == 2U ? ShiftType::asr : (amt == 0U ? ShiftType::rrx : ShiftType::ror);
    if (amt == 0U && (r.shift_type == ShiftType::lsr || r.shift_type == ShiftType::asr)) r.shift_amount = 32U;
    return r;
}

std::optional<DecodedInstruction> decodeRegShift32(const std::uint16_t f, const std::uint16_t s) {
    static constexpr std::array<InstrKind, 4> kK{InstrKind::lsl, InstrKind::lsr, InstrKind::asr, InstrKind::ror};
    static constexpr std::array<ShiftType, 4> kS{ShiftType::lsl, ShiftType::lsr, ShiftType::asr, ShiftType::ror};
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU),
               rm = static_cast<std::uint8_t>(s & 0xfU), op = static_cast<std::uint8_t>((f >> 5U) & 3U);
    if (rn == 15U || rd == 15U || rm == 15U) return std::nullopt;
    auto r = base32(f, s, kK[op], OperandForm::register_value);
    r.rd = rd; r.rn = rn; r.rm = rm; r.shift_type = kS[op];
    return r;
}

std::optional<DecodedInstruction> decodeExtend32(const std::uint16_t f, const std::uint16_t s) {
    const auto op = static_cast<std::uint8_t>((f >> 4U) & 7U), rn = static_cast<std::uint8_t>(f & 0xfU);
    if (op > 5U) return std::nullopt;
    auto r = base32(f, s, InstrKind::extend_accumulate, OperandForm::register_value);
    r.rn = rn; r.rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU); r.rm = static_cast<std::uint8_t>(s & 0xfU);
    r.imm = op; r.shift_amount = static_cast<std::uint8_t>(((s >> 4U) & 3U) * 8U);
    if (r.rd == 15U || r.rm == 15U) return std::nullopt;
    if (rn == 15U) {
        if (op == 0U) r.kind = InstrKind::sxth; else if (op == 1U) r.kind = InstrKind::uxth;
        else if (op == 4U) r.kind = InstrKind::sxtb; else if (op == 5U) r.kind = InstrKind::uxtb;
    }
    return r;
}

std::optional<DecodedInstruction> decodeMul32(const std::uint16_t f, const std::uint16_t s) {
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rm = static_cast<std::uint8_t>(s & 0xfU),
               rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU), ra = static_cast<std::uint8_t>((s >> 12U) & 0xfU);
    const bool sub = (s & 0x10U) != 0U;
    if (rn == 15U || rm == 15U || rd == 15U || (sub && ra == 15U)) return std::nullopt;
    auto r = base32(f, s, sub ? InstrKind::mls : (ra == 15U ? InstrKind::mul : InstrKind::mla), OperandForm::register_value);
    r.rd = rd; r.rn = rn; r.rm = rm; r.ra = ra;
    return r;
}

std::optional<DecodedInstruction> decodeMulLong32(const std::uint16_t f, const std::uint16_t s) {
    static constexpr std::array<InstrKind, 4> kK{InstrKind::smull, InstrKind::umull, InstrKind::smlal, InstrKind::umlal};
    auto r = base32(f, s, kK[(f >> 5U) & 3U], OperandForm::register_value);
    r.rn = static_cast<std::uint8_t>(f & 0xfU); r.rm = static_cast<std::uint8_t>(s & 0xfU);
    r.rd = static_cast<std::uint8_t>((s >> 12U) & 0xfU); r.ra = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    if (r.rn == 15U || r.rm == 15U || r.rd == 15U || r.ra == 15U || r.rd == r.ra) return std::nullopt;
    return r;
}

std::optional<DecodedInstruction> decodeDiv32(const std::uint16_t f, const std::uint16_t s) {
    auto r = base32(f, s, (f & 0x20U) ? InstrKind::udiv : InstrKind::sdiv, OperandForm::register_value);
    r.rn = static_cast<std::uint8_t>(f & 0xfU); r.rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU); r.rm = static_cast<std::uint8_t>(s & 0xfU);
    return (r.rn == 15U || r.rd == 15U || r.rm == 15U) ? std::nullopt : std::optional{r};
}

std::optional<DecodedInstruction> decodeBitfield32(const std::uint16_t f, const std::uint16_t s) {
    const auto lsb = static_cast<std::uint8_t>(((s >> 10U) & 0x1cU) | ((s >> 6U) & 3U));
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    const std::uint16_t op = f & 0xfff0U;
    if (rd == 15U) return std::nullopt;
    if (op == 0xf360U) {
        const auto msb = static_cast<std::uint8_t>(s & 0x1fU);
        if (msb < lsb) return std::nullopt;
        auto r = base32(f, s, rn == 15U ? InstrKind::bfc : InstrKind::bfi, OperandForm::immediate);
        r.rn = rn; r.rd = rd; r.shift_amount = lsb; r.imm = static_cast<std::uint32_t>(msb - lsb + 1U);
        return r;
    }
    const auto width = static_cast<std::uint8_t>((s & 0x1fU) + 1U);
    if (rn == 15U || static_cast<std::uint32_t>(lsb) + width > 32U) return std::nullopt;
    auto r = base32(f, s, op == 0xf340U ? InstrKind::sbfx : InstrKind::ubfx, OperandForm::immediate);
    r.rn = rn; r.rd = rd; r.shift_amount = lsb; r.imm = width;
    return r;
}

std::optional<DecodedInstruction> decodeSaturate32(const std::uint16_t f, const std::uint16_t s) {
    const bool uns = (f & 0x80U) != 0U;
    const auto sh_enc = static_cast<std::uint8_t>((f >> 4U) & 3U);
    if (sh_enc == 1U || sh_enc == 3U) return std::nullopt;
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    const auto amt = static_cast<std::uint8_t>(((s >> 10U) & 0x1cU) | ((s >> 6U) & 3U));
    if (rn == 15U || rd == 15U) return std::nullopt;
    const bool sat16 = (sh_enc == 2U && amt == 0U);
    auto r = base32(f, s, sat16 ? (uns ? InstrKind::usat16 : InstrKind::ssat16)
                                : (uns ? InstrKind::usat : InstrKind::ssat), OperandForm::immediate);
    r.rn = rn; r.rd = rd; r.shift_type = sh_enc == 2U ? ShiftType::asr : ShiftType::lsl;
    r.shift_amount = amt; r.imm = (s & 0x1fU) + (uns ? 0U : 1U);
    return r;
}

std::optional<DecodedInstruction> decodeDspMisc32(const std::uint16_t f, const std::uint16_t s) {
    const auto op1 = static_cast<std::uint8_t>((f >> 4U) & 0x1fU), op2 = static_cast<std::uint8_t>((s >> 4U) & 0xfU);
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU),
               rm = static_cast<std::uint8_t>(s & 0xfU);
    if (rn == 15U || rd == 15U || rm == 15U) return std::nullopt;
    if (op1 == 9U && op2 == 10U) { auto r = base32(f, s, InstrKind::rbit, OperandForm::register_value); r.rn = rn; r.rd = rd; r.rm = rm; return r; }
    if (op1 == 10U && op2 == 8U) { auto r = base32(f, s, InstrKind::sel, OperandForm::register_value); r.rn = rn; r.rd = rd; r.rm = rm; return r; }
    if (op1 == 11U && op2 == 8U) {
        if (rn != rm) return std::nullopt;
        auto r = base32(f, s, InstrKind::clz, OperandForm::register_value); r.rd = rd; r.rm = rm; return r;
    }
    const auto idx = [](const std::uint8_t sel) -> std::uint32_t {
        switch (sel) { case 8U: return 0U; case 9U: return 1U; case 10U: return 2U; case 12U: return 3U; case 13U: return 4U; case 14U: return 5U; default: return 0xffU; }
    }(op1);
    InstrKind k = InstrKind::undefined;
    std::uint32_t imm = 0U;
    if ((op2 == 1U || op2 == 2U || op2 == 5U || op2 == 6U) && idx != 0xffU) {
        imm = (op2 == 1U ? 0U : op2 == 2U ? 1U : op2 == 5U ? 2U : 3U) * 6U + idx;
        k = InstrKind::dsp_parallel;
    } else if (op1 == 8U && op2 >= 8U && op2 <= 11U) {
        static constexpr std::array<InstrKind, 4> kQ{InstrKind::qadd, InstrKind::qdadd, InstrKind::qsub, InstrKind::qdsub};
        k = kQ[op2 - 8U];
    } else if (idx != 0xffU && (op2 == 0U || op2 == 4U)) {
        static constexpr std::array<InstrKind, 6> kS{InstrKind::sadd8, InstrKind::sadd16, InstrKind::sasx, InstrKind::ssub8, InstrKind::ssub16, InstrKind::ssax};
        static constexpr std::array<InstrKind, 6> kU{InstrKind::uadd8, InstrKind::uadd16, InstrKind::uasx, InstrKind::usub8, InstrKind::usub16, InstrKind::usax};
        k = (op2 == 0U ? kS : kU)[idx];
    }
    if (k == InstrKind::undefined) return std::nullopt;
    auto r = base32(f, s, k, OperandForm::register_value);
    r.rn = rn; r.rd = rd; r.rm = rm; r.imm = imm;
    return r;
}

std::optional<DecodedInstruction> decodeDspMul32(const std::uint16_t f, const std::uint16_t s) {
    const std::uint16_t grp = f & 0xfff0U;
    const auto nib = static_cast<std::uint8_t>((s >> 4U) & 0xfU);
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rm = static_cast<std::uint8_t>(s & 0xfU),
               rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU), ra = static_cast<std::uint8_t>((s >> 12U) & 0xfU);
    if (rn == 15U || rd == 15U || rm == 15U) return std::nullopt;
    if (grp == 0xfb70U) {
        if (nib != 0U) return std::nullopt;
        auto r = base32(f, s, ra == 15U ? InstrKind::usad8 : InstrKind::usada8, OperandForm::register_value);
        r.rn = rn; r.rd = rd; r.ra = ra; r.rm = rm; return r;
    }
    std::uint32_t op = 0U;
    if (grp == 0xfb10U && nib <= 3U) op = (ra == 15U ? 4U : 0U) + nib;
    else if (grp == 0xfb20U && nib <= 1U) op = (ra == 15U ? 14U : 12U) + nib;
    else if (grp == 0xfb30U && nib <= 1U) op = (ra == 15U ? 10U : 8U) + nib;
    else if (grp == 0xfb40U && nib <= 1U) op = (ra == 15U ? 18U : 16U) + nib;
    else if (grp == 0xfb50U && nib <= 1U) op = (ra == 15U ? 22U : 20U) + nib;
    else if (grp == 0xfb60U && nib <= 1U) op = 24U + nib;
    else return std::nullopt;
    auto r = base32(f, s, InstrKind::dsp_multiply, OperandForm::register_value);
    r.rn = rn; r.rm = rm; r.rd = rd; r.ra = ra; r.imm = op;
    return r;
}

std::optional<DecodedInstruction> decodeDspLongMul32(const std::uint16_t f, const std::uint16_t s) {
    const std::uint16_t grp = f & 0xfff0U;
    const auto nib = static_cast<std::uint8_t>((s >> 4U) & 0xfU);
    const auto rn = static_cast<std::uint8_t>(f & 0xfU), rm = static_cast<std::uint8_t>(s & 0xfU),
               rd = static_cast<std::uint8_t>((s >> 12U) & 0xfU), ra = static_cast<std::uint8_t>((s >> 8U) & 0xfU);
    if (rn == 15U || rm == 15U || rd == 15U || ra == 15U || rd == ra) return std::nullopt;
    std::uint32_t op = 0U;
    if (grp == 0xfbc0U && nib >= 8U && nib <= 13U) op = nib - 8U;
    else if (grp == 0xfbd0U && (nib == 12U || nib == 13U)) op = nib - 6U;
    else return std::nullopt;
    auto r = base32(f, s, InstrKind::dsp_long_multiply, OperandForm::register_value);
    r.rn = rn; r.rm = rm; r.rd = rd; r.ra = ra; r.imm = op;
    return r;
}

std::optional<DecodedInstruction> decodeBranchWide(const std::uint16_t f, const std::uint16_t s) {
    const bool link = (s & 0x4000U) != 0U, cond = (s & 0x1000U) == 0U;
    auto r = base32(f, s, link ? InstrKind::bl : InstrKind::b, OperandForm::immediate);
    const std::uint32_t sb = (f >> 10U) & 1U, j1 = (s >> 13U) & 1U, j2 = (s >> 11U) & 1U;
    if (cond) {
        const auto c = static_cast<std::uint8_t>((f >> 6U) & 0xfU);
        if (c >= static_cast<std::uint8_t>(Condition::al) || link) return std::nullopt;
        r.condition = static_cast<Condition>(c);
        r.branch_offset = signExtend<21>((sb << 20U) | (j2 << 19U) | (j1 << 18U)
            | (static_cast<std::uint32_t>(f & 0x3fU) << 12U) | (static_cast<std::uint32_t>(s & 0x7ffU) << 1U));
        return r;
    }
    const std::uint32_t i1 = (~(j1 ^ sb)) & 1U, i2 = (~(j2 ^ sb)) & 1U;
    r.branch_offset = signExtend<25>((sb << 24U) | (i1 << 23U) | (i2 << 22U)
        | (static_cast<std::uint32_t>(f & 0x3ffU) << 12U) | (static_cast<std::uint32_t>(s & 0x7ffU) << 1U));
    return r;
}

std::optional<DecodedInstruction> decodeBranchOrSys32(const std::uint16_t f, const std::uint16_t s) {
    const std::uint32_t raw = (static_cast<std::uint32_t>(f) << 16U) | s;
    const auto validSysm = [](const std::uint32_t m) { return m <= 3U || (m >= 5U && m <= 9U) || (m >= 16U && m <= 20U); };
    if ((raw & 0xfffff000U) == 0xf3ef8000U) {
        auto r = base32(f, s, InstrKind::mrs, OperandForm::immediate);
        r.rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU); r.imm = s & 0xffU;
        return (r.rd == 15U || !validSysm(r.imm)) ? std::nullopt : std::optional{r};
    }
    if ((raw & 0xfff0f300U) == 0xf3808000U) {
        auto r = base32(f, s, InstrKind::msr, OperandForm::register_value);
        r.rn = static_cast<std::uint8_t>(f & 0xfU); r.imm = s & 0xffU; r.msr_mask = static_cast<std::uint8_t>((s >> 10U) & 3U);
        return (r.rn == 15U || !validSysm(r.imm)) ? std::nullopt : std::optional{r};
    }
    if ((raw & 0xffffffc0U) == 0xf3bf8f40U && (s & 0x30U) <= 0x20U) {
        static constexpr std::array<InstrKind, 3> kB{InstrKind::dsb, InstrKind::dmb, InstrKind::isb};
        auto r = base32(f, s, kB[(s >> 4U) & 3U], OperandForm::immediate); r.imm = s & 0xfU; return r;
    }
    if (raw == 0xf3af8000U || raw == 0xf3af80f0U || raw == 0xf3af8014U) return base32(f, s, InstrKind::nop);
    if (raw == 0xf3bf8f2fU) return base32(f, s, InstrKind::clrex);
    return decodeBranchWide(f, s);
}

std::optional<DecodedInstruction> decodeWideXfer(const std::uint16_t f, const std::uint16_t s) {
    const std::uint16_t op = f & 0xfff0U;
    InstrKind k = InstrKind::undefined;
    switch (op & 0xff70U) {
    case 0xf800U: k = InstrKind::strb; break; case 0xf810U: k = InstrKind::ldrb; break;
    case 0xf820U: k = InstrKind::strh; break; case 0xf830U: k = InstrKind::ldrh; break;
    case 0xf840U: k = InstrKind::str;  break; case 0xf850U: k = InstrKind::ldr;  break;
    case 0xf910U: k = InstrKind::ldrsb; break; case 0xf930U: k = InstrKind::ldrsh; break;
    default: return std::nullopt;
    }
    if ((s & 0xf000U) == 0xf000U && (k == InstrKind::ldrb || k == InstrKind::ldrsb)) return base32(f, s, InstrKind::nop);
    const bool store = k == InstrKind::str || k == InstrKind::strb || k == InstrKind::strh;
    auto r = base32(f, s, k, OperandForm::immediate);
    r.rn = static_cast<std::uint8_t>(f & 0xfU); r.rd = static_cast<std::uint8_t>((s >> 12U) & 0xfU); r.imm = s & 0xfffU;
    if (r.rn == 15U && !store) { r.form = OperandForm::literal; r.add = (f & 0x80U) != 0U; }
    else if ((f & 0x80U) == 0U) {
        if (s & 0x800U) {
            r.index = (s & 0x400U) != 0U; r.add = (s & 0x200U) != 0U; r.writeback = (s & 0x100U) != 0U; r.imm = s & 0xffU;
            if (!r.index && !r.writeback) return std::nullopt;
        } else {
            if (s & 0xfc0U) return std::nullopt;
            r.form = OperandForm::register_value; r.rm = static_cast<std::uint8_t>(s & 0xfU);
            r.shift_type = ShiftType::lsl; r.shift_amount = static_cast<std::uint8_t>((s >> 4U) & 3U); r.imm = 0U;
        }
    }
    if ((store && (r.rn == 15U || r.rd == 15U)) || (!store && r.rd == 15U && k != InstrKind::ldr)) return std::nullopt;
    return r;
}

std::optional<DecodedInstruction> decodeWideMult(const std::uint16_t f, const std::uint16_t s) {
    const std::uint32_t raw = (static_cast<std::uint32_t>(f) << 16U) | s;
    const bool is_ldrex = (raw & 0xfff00f00U) == 0xe8500f00U || (raw & 0xfff00fffU) == 0xe8d00f4fU || (raw & 0xfff00fffU) == 0xe8d00f5fU;
    const bool is_strex = (raw & 0xfff00000U) == 0xe8400000U || (raw & 0xfff000f0U) == 0xe8c00040U || (raw & 0xfff000f0U) == 0xe8c00050U;
    if (is_ldrex || is_strex) {
        auto r = base32(f, s, is_strex ? InstrKind::strex : InstrKind::ldrex, OperandForm::immediate);
        r.rn = static_cast<std::uint8_t>(f & 0xfU); r.access_width = 4U;
        if (is_strex) {
            r.rm = static_cast<std::uint8_t>((s >> 12U) & 0xfU);
            if ((raw & 0xfff000e0U) == 0xe8c00040U) { r.rd = static_cast<std::uint8_t>(s & 0xfU); r.access_width = (s & 0x10U) ? 2U : 1U; }
            else { r.rd = static_cast<std::uint8_t>((s >> 8U) & 0xfU); r.imm = (s & 0xffU) << 2U; }
            if (r.rm == 15U) return std::nullopt;
        } else {
            r.rd = static_cast<std::uint8_t>((s >> 12U) & 0xfU);
            if ((raw & 0xfff00fffU) == 0xe8d00f4fU) r.access_width = 1U;
            else if ((raw & 0xfff00fffU) == 0xe8d00f5fU) r.access_width = 2U;
            else r.imm = (s & 0xffU) << 2U;
        }
        return (r.rn == 15U || r.rd == 15U) ? std::nullopt : std::optional{r};
    }
    if ((f & 0xfff0U) == 0xe8d0U && ((s & 0xffe0U) == 0xf000U)) {
        const auto rn = static_cast<std::uint8_t>(f & 0xfU), rm = static_cast<std::uint8_t>(s & 0xfU);
        if (rn == 13U || rm == 13U || rm == 15U) return std::nullopt;
        auto r = base32(f, s, (s & 0x10U) ? InstrKind::tbh : InstrKind::tbb, OperandForm::register_value);
        r.rn = rn; r.rm = rm; return r;
    }
    if ((f & 0xfe40U) == 0xe840U) {
        const bool load = (f & 0x10U) != 0U;
        auto r = base32(f, s, load ? InstrKind::ldrd : InstrKind::strd, OperandForm::immediate);
        r.rn = static_cast<std::uint8_t>(f & 0xfU); r.rd = static_cast<std::uint8_t>((s >> 12U) & 0xfU);
        r.ra = static_cast<std::uint8_t>((s >> 8U) & 0xfU); r.imm = (s & 0xffU) << 2U;
        r.index = (f & 0x100U) != 0U; r.add = (f & 0x80U) != 0U; r.writeback = (f & 0x20U) != 0U;
        if (r.rn == 15U) { if (!load || !r.index || r.writeback) return std::nullopt; r.form = OperandForm::literal; }
        else if ((!r.index && !r.writeback) || r.rd == 15U || r.ra == 15U || (load && r.rd == r.ra)
                 || (r.writeback && (r.rn == r.rd || r.rn == r.ra))) return std::nullopt;
        return r;
    }
    const std::uint16_t op = f & 0xffd0U;
    if (op != 0xe880U && op != 0xe890U && op != 0xe900U && op != 0xe910U) return std::nullopt;
    const bool load = (op & 0x10U) != 0U, dec = (op & 0x100U) != 0U, wb = (f & 0x20U) != 0U;
    const auto rn = static_cast<std::uint8_t>(f & 0xfU);
    if (rn == 15U || s == 0U || (s & (1U << 13U)) || (!load && (s & (1U << 15U)))) return std::nullopt;
    InstrKind k = load ? InstrKind::ldm : InstrKind::stm;
    if (rn == 13U && wb && dec && !load) k = InstrKind::push;
    if (rn == 13U && wb && !dec && load) k = InstrKind::pop;
    auto r = base32(f, s, k, OperandForm::register_list);
    r.rn = rn; r.register_list = s; r.writeback = wb; r.add = !dec; r.index = dec;
    return r;
}

std::uint8_t vfpSd(const std::uint16_t f, const std::uint16_t s) noexcept { return static_cast<std::uint8_t>((((s >> 12U) & 0xfU) << 1U) | ((f >> 6U) & 1U)); }
std::uint8_t vfpSn(const std::uint16_t f, const std::uint16_t s) noexcept { return static_cast<std::uint8_t>(((f & 0xfU) << 1U) | ((s >> 7U) & 1U)); }
std::uint8_t vfpSm(const std::uint16_t s) noexcept { return static_cast<std::uint8_t>(((s & 0xfU) << 1U) | ((s >> 5U) & 1U)); }

std::optional<DecodedInstruction> decodeVfpMult(const std::uint16_t f, const std::uint16_t s) {
    const std::uint32_t raw = (static_cast<std::uint32_t>(f) << 16U) | s;
    if ((raw & 0xffe00ff0U) == 0xec400a10U) {
        auto r = base32(f, s, (f & 0x10U) ? InstrKind::vmov_fp_to_core_pair : InstrKind::vmov_core_pair_to_fp, OperandForm::register_value);
        r.rn = static_cast<std::uint8_t>((s >> 12U) & 0xfU); r.ra = static_cast<std::uint8_t>(f & 0xfU);
        r.rd = static_cast<std::uint8_t>((s & 0xfU) * 2U);
        return (r.rn == 15U || r.ra == 15U || r.rd + 1U >= 32U) ? std::nullopt : std::optional{r};
    }
    const bool sp = (s & 0xf00U) == 0xa00U, dp = (s & 0xf00U) == 0xb00U;
    if (!sp && !dp) return std::nullopt;
    const bool d_bit = (f & 0x40U) != 0U;
    if (dp && d_bit) return std::nullopt;
    const auto rd = static_cast<std::uint8_t>((((s >> 12U) & 0xfU) << 1U) | (sp && d_bit ? 1U : 0U));
    const bool load = (f & 0x10U) != 0U, pre = (f & 0x100U) != 0U, wb = (f & 0x20U) != 0U;
    if (pre && !wb) {
        auto r = base32(f, s, load ? InstrKind::vldr : InstrKind::vstr, OperandForm::immediate);
        r.rn = static_cast<std::uint8_t>(f & 0xfU); r.rd = rd; r.add = (f & 0x80U) != 0U;
        r.imm = (s & 0xffU) << 2U; r.fp_double = dp;
        if (r.rn == 15U) r.form = OperandForm::literal;
        return r.rd + (dp ? 2U : 1U) > 32U ? std::nullopt : std::optional{r};
    }
    const bool ia = (f & 0x180U) == 0x80U, db = (f & 0x180U) == 0x100U;
    if (!ia && !db) return std::nullopt;
    auto r = base32(f, s, load ? InstrKind::vldm : InstrKind::vstm, OperandForm::register_list);
    r.rn = static_cast<std::uint8_t>(f & 0xfU); r.rd = rd; r.fp_double = dp;
    r.imm = s & 0xffU; r.add = ia; r.index = db; r.writeback = wb;
    if ((dp && (r.imm & 1U)) || r.rn == 15U || r.imm == 0U || r.rd + r.imm > 32U) return std::nullopt;
    return r;
}

std::optional<DecodedInstruction> decodeVfpDp(const std::uint16_t f, const std::uint16_t s) {
    if ((f & 0xffe0U) == 0xee00U && (s & 0x0f7fU) == 0x0a10U) {
        const bool to_core = (f & 0x10U) != 0U;
        const auto cr = static_cast<std::uint8_t>((s >> 12U) & 0xfU), sr = vfpSn(f, s);
        if (cr == 15U) return std::nullopt;
        auto r = base32(f, s, to_core ? InstrKind::vmov_single_to_core : InstrKind::vmov_core_to_single, OperandForm::register_value);
        r.rd = to_core ? cr : sr; r.rn = to_core ? sr : cr; return r;
    }
    if ((f == 0xeef1U || f == 0xeee1U) && (s & 0xfffU) == 0x0a10U) {
        const auto rt = static_cast<std::uint8_t>((s >> 12U) & 0xfU);
        if (f == 0xeef1U && rt == 15U) return base32(f, s, InstrKind::vmrs);
        if (rt == 15U) return std::nullopt;
        auto r = base32(f, s, f == 0xeef1U ? InstrKind::vmrs_core : InstrKind::vmsr, OperandForm::register_value);
        if (f == 0xeef1U) r.rd = rt; else r.rn = rt;
        return r;
    }
    if ((f & 0xffbeU) == 0xeeb2U && (s & 0x0f70U) == 0x0a60U) {
        const bool to_h = (f & 1U) != 0U, top = (s & 0x80U) != 0U;
        auto r = base32(f, s, to_h ? (top ? InstrKind::vcvtt_f16_f32 : InstrKind::vcvtb_f16_f32)
                                   : (top ? InstrKind::vcvtt_f32_f16 : InstrKind::vcvtb_f32_f16), OperandForm::register_value);
        r.rd = vfpSd(f, s); r.rm = vfpSm(s); r.fp_exact = top; return r;
    }
    const std::uint16_t nf = f & 0xffbfU, bf = f & 0xffb0U;
    if (bf == 0xeeb0U && (s & 0x0ff0U) == 0x0a00U) {
        const auto i8 = static_cast<std::uint8_t>(((f & 0xfU) << 4U) | (s & 0xfU));
        auto r = base32(f, s, InstrKind::vmov_immediate, OperandForm::immediate);
        r.rd = vfpSd(f, s);
        r.imm = (static_cast<std::uint32_t>(i8 & 0x80U) << 24U) | ((i8 & 0x40U) ? 0x3e000000U : 0x40000000U)
              | (static_cast<std::uint32_t>(i8 & 0x3fU) << 19U);
        return r;
    }
    const std::uint16_t u = s & 0x0fd0U;
    if (u == 0x0a40U || u == 0x0ac0U) {
        const bool hi = u == 0x0ac0U;
        if (nf == 0xeeb4U || nf == 0xeeb5U) {
            auto r = base32(f, s, InstrKind::vcmp, nf == 0xeeb5U ? OperandForm::immediate : OperandForm::register_value);
            r.rn = vfpSd(f, s); r.rm = vfpSm(s); r.fp_exact = hi; return r;
        }
        InstrKind k = InstrKind::undefined;
        if (nf == 0xeeb0U) k = hi ? InstrKind::vabs : InstrKind::vmov_single;
        else if (nf == 0xeeb1U) k = hi ? InstrKind::vsqrt : InstrKind::vneg;
        else if (nf == 0xeeb8U) k = hi ? InstrKind::vcvt_f32_s32 : InstrKind::vcvt_f32_u32;
        else if (nf == 0xeebcU) k = hi ? InstrKind::vcvt_u32_f32 : InstrKind::vcvtr_u32_f32;
        else if (nf == 0xeebdU) k = hi ? InstrKind::vcvt_s32_f32 : InstrKind::vcvtr_s32_f32;
        if (k != InstrKind::undefined) {
            auto r = base32(f, s, k, OperandForm::register_value); r.rd = vfpSd(f, s); r.rm = vfpSm(s); return r;
        }
    }
    InstrKind bk = InstrKind::undefined;
    if (bf == 0xee30U) bk = (s & 0x40U) ? InstrKind::vsub : InstrKind::vadd;
    else if (bf == 0xee20U) bk = (s & 0x40U) ? InstrKind::vnmul : InstrKind::vmul;
    else if (bf == 0xee80U) bk = InstrKind::vdiv;
    else if (bf == 0xeea0U) bk = (s & 0x40U) ? InstrKind::vfms : InstrKind::vfma;
    else if (bf == 0xee90U) bk = (s & 0x40U) ? InstrKind::vfnma : InstrKind::vfnms;
    if (bk != InstrKind::undefined && (s & 0x0f10U) == 0x0a00U) {
        auto r = base32(f, s, bk, OperandForm::register_value);
        r.rd = vfpSd(f, s); r.rn = vfpSn(f, s); r.rm = vfpSm(s); return r;
    }
    return std::nullopt;
}

constexpr std::array<DecodePattern16, 16> kPatterns16 = {{
    {0xf000U, 0x0000U, decodeShiftImm16},
    {0xf800U, 0x1000U, decodeShiftImm16},
    {0xf800U, 0x1800U, decodeAddSub16},
    {0xe000U, 0x2000U, decodeImm8},
    {0xfc00U, 0x4000U, decodeDataProc16},
    {0xfc00U, 0x4400U, decodeSpecial16},
    {0xf800U, 0x4800U, decodeLitLoad16},
    {0xf000U, 0x5000U, decodeRegXfer16},
    {0xe000U, 0x6000U, decodeImmXfer16},
    {0xf000U, 0x8000U, decodeImmXfer16},
    {0xf000U, 0x9000U, decodeSpOrAddr16},
    {0xf000U, 0xa000U, decodeSpOrAddr16},
    {0xf000U, 0xb000U, decodeMisc16},
    {0xf000U, 0xc000U, decodeMult16},
    {0xf000U, 0xd000U, decodeBranch16},
    {0xf800U, 0xe000U, decodeBranch16},
}};

constexpr std::array<DecodePattern32, 37> kAllPatterns32 = {{
    {0xfbf08000U, 0xf2000000U, decodeAddSubWideImm},
    {0xfbf08000U, 0xf2a00000U, decodeAddSubWideImm},
    {0xfbf08000U, 0xf2400000U, decodeMovWide},
    {0xfbf08000U, 0xf2c00000U, decodeMovWide},
    {0xff408000U, 0xf3000000U, decodeSaturate32},
    {0xfff08020U, 0xf3400000U, decodeBitfield32},
    {0xfff08020U, 0xf3600000U, decodeBitfield32},
    {0xfff08020U, 0xf3c00000U, decodeBitfield32},
    {0xfa008000U, 0xf0000000U, decodeDpImm32},
    {0xf800d000U, 0xf0008000U, decodeBranchOrSys32},
    {0xf800d000U, 0xf0009000U, decodeBranchWide},
    {0xf800d000U, 0xf000d000U, decodeBranchWide},
    {0xfe008000U, 0xea000000U, decodeDpReg32},
    {0xff80f0f0U, 0xfa00f000U, decodeRegShift32},
    {0xff80f0c0U, 0xfa00f080U, decodeExtend32},
    {0xff80f0b0U, 0xfa80f000U, decodeDspMisc32},
    {0xff80f0b0U, 0xfa80f010U, decodeDspMisc32},
    {0xff80f0b0U, 0xfa80f020U, decodeDspMisc32},
    {0xfff0f0c0U, 0xfa80f080U, decodeDspMisc32},
    {0xfff0f0f0U, 0xfa90f0a0U, decodeDspMisc32},
    {0xffe0f0f0U, 0xfaa0f080U, decodeDspMisc32},
    {0xfff000e0U, 0xfb000000U, decodeMul32},
    {0xfff000c0U, 0xfb100000U, decodeDspMul32},
    {0xfff000e0U, 0xfb200000U, decodeDspMul32},
    {0xfff000e0U, 0xfb300000U, decodeDspMul32},
    {0xfff000e0U, 0xfb400000U, decodeDspMul32},
    {0xfff000e0U, 0xfb500000U, decodeDspMul32},
    {0xfff000e0U, 0xfb600000U, decodeDspMul32},
    {0xfff000f0U, 0xfb700000U, decodeDspMul32},
    {0xff9000f0U, 0xfb800000U, decodeMulLong32},
    {0xffd0f0f0U, 0xfb90f0f0U, decodeDiv32},
    {0xfff000c0U, 0xfbc00080U, decodeDspLongMul32},
    {0xffe000e0U, 0xfbc000c0U, decodeDspLongMul32},
    {0xfe000000U, 0xf8000000U, decodeWideXfer},
    {0xfe000000U, 0xe8000000U, decodeWideMult},
    {0xfe000000U, 0xec000000U, decodeVfpMult},
    {0xff000000U, 0xee000000U, decodeVfpDp},
}};

template <typename Pattern>
bool tableHasNoOverlaps(const std::span<const Pattern> table) noexcept {
    for (std::size_t i = 0U; i < table.size(); ++i) {
        if ((table[i].value & table[i].mask) != table[i].value || !table[i].decode) return false;
        for (std::size_t j = i + 1U; j < table.size(); ++j) {
            const auto common = table[i].mask & table[j].mask;
            if ((table[i].value & common) == (table[j].value & common)) return false;
        }
    }
    return true;
}

} // namespace

std::optional<DecodedInstruction> decode16(const std::uint16_t hw) noexcept {
    if (is32BitThumbPrefix(hw)) return std::nullopt;
    for (const auto& p : kPatterns16) if ((hw & p.mask) == p.value) return p.decode(hw);
    return std::nullopt;
}

std::optional<DecodedInstruction> decode32(const std::uint16_t f, const std::uint16_t s) noexcept {
    if (!is32BitThumbPrefix(f)) return std::nullopt;
    const std::uint32_t raw = (static_cast<std::uint32_t>(f) << 16U) | s;
    for (const auto& p : kAllPatterns32) if ((raw & p.mask) == p.value) return p.decode(f, s);
    return std::nullopt;
}

bool decoderTablesHaveNoOverlaps() noexcept {
    return tableHasNoOverlaps<DecodePattern16>(kPatterns16)
        && tableHasNoOverlaps<DecodePattern32>(kAllPatterns32);
}

} // namespace fil::cpu
