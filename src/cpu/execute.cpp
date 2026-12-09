#include "fil/cpu/cortex_m4.hpp"

#include "fil/cortexm/system_control.hpp"
#include "fil/mem/memory_bus.hpp"

#include "instruction_info.hpp"
#include "integer_ops.hpp"
#include "transfer.hpp"

#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string_view>

namespace fil::cpu {
namespace {

using detail::carryFlag;
using detail::setNz;
using detail::setNzc;

void setNzcv(CpuState& s, const AddResult& r) noexcept {
    s.xpsr = (s.xpsr & ~(xpsr_n | xpsr_z | xpsr_c | xpsr_v))
        | (r.n ? xpsr_n : 0U) | (r.z ? xpsr_z : 0U) | (r.c ? xpsr_c : 0U) | (r.v ? xpsr_v : 0U);
}

std::uint32_t branchTarget(const CpuState& s, const std::int32_t off) noexcept {
    return static_cast<std::uint32_t>(static_cast<std::int64_t>(s.currentInstrAddr()) + 4 + off);
}

namespace fpscr {
constexpr std::uint32_t ioc = 1U << 0U, dzc = 1U << 1U, ofc = 1U << 2U, ufc = 1U << 3U, ixc = 1U << 4U;
constexpr std::uint32_t rmode_mask = 3U << 22U, fz = 1U << 24U, dn = 1U << 25U, default_nan = 0x7fc00000U;
}

int hostRounding(const std::uint32_t v) noexcept {
    constexpr std::array<int, 4> kModes{FE_TONEAREST, FE_UPWARD, FE_DOWNWARD, FE_TOWARDZERO};
    return kModes[(v & fpscr::rmode_mask) >> 22U];
}

struct HostRoundingGuard {
    int prev;
    explicit HostRoundingGuard(const std::uint32_t f) noexcept : prev(std::fegetround()) {
        if (const int req = hostRounding(f); prev != req) std::fesetround(req);
    }
    ~HostRoundingGuard() { if (std::fegetround() != prev) std::fesetround(prev); }
};

bool isSubnormal(const float v) noexcept {
    const auto b = std::bit_cast<std::uint32_t>(v);
    return (b & 0x7f800000U) == 0U && (b & 0x007fffffU) != 0U;
}

template <typename Op>
float evaluateFloat(CpuState& s, Op op) {
    const HostRoundingGuard rg(s.fpscr);
    std::feclearexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW | FE_UNDERFLOW | FE_INEXACT);
    float r = op();
    const int raised = std::fetestexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW | FE_UNDERFLOW | FE_INEXACT);
    if (raised & FE_INVALID) s.fpscr |= fpscr::ioc;
    if (raised & FE_DIVBYZERO) s.fpscr |= fpscr::dzc;
    if (raised & FE_OVERFLOW) s.fpscr |= fpscr::ofc;
    if (raised & FE_UNDERFLOW) s.fpscr |= fpscr::ufc;
    if (raised & FE_INEXACT) s.fpscr |= fpscr::ixc;
    if ((s.fpscr & fpscr::fz) && isSubnormal(r)) {
        r = std::copysign(0.0F, r);
        s.fpscr |= fpscr::ufc | fpscr::ixc;
    }
    if ((s.fpscr & fpscr::dn) && std::isnan(r)) r = std::bit_cast<float>(fpscr::default_nan);
    return r;
}

template <typename Op>
float evaluateFloatNearest(CpuState& s, Op op) {
    const std::uint32_t orig = s.fpscr;
    s.fpscr = orig & ~fpscr::rmode_mask;
    const float r = evaluateFloat(s, op);
    s.fpscr = orig | (s.fpscr & ~orig);
    return r;
}

double convertTowardInt(const double v, const std::uint32_t f, const bool use_rmode) noexcept {
    if (!use_rmode) return std::trunc(v);
    switch ((f & fpscr::rmode_mask) >> 22U) {
    case 0U: return std::nearbyint(v);
    case 1U: return std::ceil(v);
    case 2U: return std::floor(v);
    default: return std::trunc(v);
    }
}

std::uint32_t floatToIntBits(
    const float v, const std::uint32_t f, const bool use_rmode, const bool sgn, std::uint32_t& flags) noexcept {
    if (std::isnan(v)) { flags |= fpscr::ioc; return 0U; }
    const double hi_lim = sgn ? 2147483648.0 : 4294967296.0;
    const double lo_lim = sgn ? -2147483648.0 : 0.0;
    const std::uint32_t hi_sat = sgn ? 0x7fffffffU : 0xffffffffU;
    const std::uint32_t lo_sat = sgn ? 0x80000000U : 0U;
    if (v >= static_cast<float>(hi_lim)) { flags |= fpscr::ioc; return hi_sat; }
    if (sgn && v <= -2147483904.0F) { flags |= fpscr::ioc; return lo_sat; }
    const double rounded = convertTowardInt(static_cast<double>(v), f, use_rmode);
    if (rounded >= hi_lim) { flags |= fpscr::ioc; return hi_sat; }
    if (rounded < lo_lim) {
        flags |= fpscr::ioc;
        if (!sgn && rounded != static_cast<double>(v)) flags |= fpscr::ixc;
        return lo_sat;
    }
    if (rounded != static_cast<double>(v)) flags |= fpscr::ixc;
    return sgn ? std::bit_cast<std::uint32_t>(static_cast<std::int32_t>(rounded))
               : static_cast<std::uint32_t>(rounded);
}

std::uint16_t floatToHalfBits(const float v, std::uint32_t& flags) noexcept {
    const std::uint32_t bits = std::bit_cast<std::uint32_t>(v);
    const auto sign = static_cast<std::uint16_t>((bits >> 16U) & 0x8000U);
    const std::uint32_t exp = (bits >> 23U) & 0xffU, mant = bits & 0x7fffffU;
    if (exp == 0xffU) return static_cast<std::uint16_t>(sign | (mant ? 0x7e00U : 0x7c00U));
    if (exp == 0U) { if (mant) flags |= fpscr::ufc | fpscr::ixc; return sign; }
    const std::int32_t unb = static_cast<std::int32_t>(exp) - 127;
    if (unb > 15) { flags |= fpscr::ofc | fpscr::ixc; return static_cast<std::uint16_t>(sign | 0x7c00U); }
    if (unb >= -14) {
        std::uint32_t he = static_cast<std::uint32_t>(unb + 15), hm = mant >> 13U;
        const std::uint32_t rem = mant & 0x1fffU;
        if (rem > 0x1000U || (rem == 0x1000U && (hm & 1U))) {
            if (++hm == 0x400U) {
                hm = 0U;
                if (++he >= 31U) { flags |= fpscr::ofc | fpscr::ixc; return static_cast<std::uint16_t>(sign | 0x7c00U); }
            }
        }
        if (rem) flags |= fpscr::ixc;
        return static_cast<std::uint16_t>(sign | (he << 10U) | hm);
    }
    const std::uint32_t sh = static_cast<std::uint32_t>(-unb - 1);
    if (sh > 24U) { flags |= fpscr::ufc | fpscr::ixc; return sign; }
    const std::uint32_t sig = mant | 0x800000U, drop = 1U << sh, rem = sig & (drop - 1U);
    std::uint32_t hm = sig >> sh;
    if (rem > (drop >> 1U) || (rem == (drop >> 1U) && (hm & 1U))) ++hm;
    if (rem) flags |= fpscr::ixc;
    if (hm == 0U) flags |= fpscr::ufc;
    return static_cast<std::uint16_t>(sign | hm);
}

float halfBitsToFloat(const std::uint16_t h) noexcept {
    const std::uint32_t sign = static_cast<std::uint32_t>(h & 0x8000U) << 16U;
    const std::uint32_t exp = (h >> 10U) & 0x1fU, mant = h & 0x3ffU;
    if (exp == 0x1fU) return std::bit_cast<float>(sign | 0x7f800000U | (mant << 13U));
    if (exp == 0U) {
        if (mant == 0U) return std::bit_cast<float>(sign);
        std::uint32_t norm = mant;
        std::int32_t sh = 0;
        while ((norm & 0x400U) == 0U) { norm <<= 1U; ++sh; }
        return std::bit_cast<float>(sign | (static_cast<std::uint32_t>(112 - sh) << 23U) | ((norm & 0x3ffU) << 13U));
    }
    return std::bit_cast<float>(sign | ((exp + 112U) << 23U) | (mant << 13U));
}

} // namespace

AddResult addWithCarry(const std::uint32_t x, const std::uint32_t y, const bool c) noexcept {
    const std::uint64_t sum = static_cast<std::uint64_t>(x) + y + (c ? 1U : 0U);
    const auto v = static_cast<std::uint32_t>(sum);
    return {v, (v & 0x80000000U) != 0U, v == 0U, (sum >> 32U) != 0U, ((~(x ^ y) & (x ^ v)) & 0x80000000U) != 0U};
}

ShiftResult shiftC(const std::uint32_t v, const ShiftType t, const std::uint32_t n, const bool c) noexcept {
    if (n == 0U && t != ShiftType::rrx) return {v, c};
    switch (t) {
    case ShiftType::lsl:
        if (n < 32U) return {v << n, ((v >> (32U - n)) & 1U) != 0U};
        return {0U, n == 32U && (v & 1U) != 0U};
    case ShiftType::lsr:
        if (n < 32U) return {v >> n, ((v >> (n - 1U)) & 1U) != 0U};
        return {0U, n == 32U && (v & 0x80000000U) != 0U};
    case ShiftType::asr:
        if (n < 32U) return {(v >> n) | ((v & 0x80000000U) ? (~0U << (32U - n)) : 0U), ((v >> (n - 1U)) & 1U) != 0U};
        return {(v & 0x80000000U) ? 0xffffffffU : 0U, (v & 0x80000000U) != 0U};
    case ShiftType::ror: {
        const std::uint32_t r = n & 31U;
        const std::uint32_t s = r == 0U ? v : ((v >> r) | (v << (32U - r)));
        return {s, (s & 0x80000000U) != 0U};
    }
    case ShiftType::rrx: return {(c ? 0x80000000U : 0U) | (v >> 1U), (v & 1U) != 0U};
    }
    return {v, c};
}

bool conditionPasses(const Condition cond, const std::uint32_t xpsr) noexcept {
    const bool n = (xpsr & xpsr_n) != 0U, z = (xpsr & xpsr_z) != 0U, c = (xpsr & xpsr_c) != 0U, v = (xpsr & xpsr_v) != 0U;
    switch (cond) {
    case Condition::eq: return z;       case Condition::ne: return !z;
    case Condition::cs: return c;       case Condition::cc: return !c;
    case Condition::mi: return n;       case Condition::pl: return !n;
    case Condition::vs: return v;       case Condition::vc: return !v;
    case Condition::hi: return c && !z; case Condition::ls: return !c || z;
    case Condition::ge: return n == v;  case Condition::lt: return n != v;
    case Condition::gt: return !z && n == v; case Condition::le: return z || n != v;
    case Condition::al: return true;    case Condition::nv: return false;
    }
    return false;
}

std::uint8_t advanceItState(const std::uint8_t it) noexcept {
    return (it & 0x07U) == 0U ? 0U : static_cast<std::uint8_t>((it & 0xe0U) | ((static_cast<std::uint32_t>(it) << 1U) & 0x1fU));
}

std::uint16_t divideCycles(const std::uint32_t d) noexcept {
    return d == 0U ? 2U : static_cast<std::uint16_t>(12U - (static_cast<std::uint32_t>(std::countl_zero(d)) * 10U) / 32U);
}

std::uint16_t takenBranchPenalty(const InstrKind k) noexcept {
    return (k == InstrKind::cbz || k == InstrKind::cbnz) ? 1U : 2U;
}

std::uint16_t basePipelineCycles(const DecodedInstruction& d) noexcept {
    const auto c = detail::instructionInfo(d.kind).cycles;
    return c == detail::register_list_cycles ? static_cast<std::uint16_t>(1 + std::popcount(d.register_list)) : c;
}

StopReason CortexM4::execute(const DecodedInstruction& d, DiagnosticSnapshot& diag) {
    auto failInvalid = [&](const std::string_view msg) {
        state_.halted = true; diag.bus_fault.reset(); diag.message = msg; return StopReason::invalid_state;
    };
    auto failBus = [&](const mem::BusFault& f, const std::string_view msg) {
        diag.bus_fault = f; diag.message = msg;
        return f.reason == mem::BusFaultReason::synchronization_required ? StopReason::synchronization_required : StopReason::bus_fault;
    };
    auto shiftedOp = [&]() {
        return d.form == OperandForm::immediate
            ? ShiftResult{d.imm, d.immediate_carry_valid ? d.immediate_carry : carryFlag(state_)}
            : detail::shiftedRegister(state_, d);
    };
    const bool unalign_trp = system_ && (system_->ccr() & (1U << 3U)) != 0U;
    auto alignFault = [&](const std::uint32_t addr, const std::uint32_t mask) {
        if ((addr & mask) == 0U) return false;
        raiseUsageFault(cortexm::SystemControl::cfsr_unaligned, state_.currentInstrAddr());
        return true;
    };
    auto loadPc = [&](const std::uint32_t v, const std::string_view msg) {
        if (isReservedExceptionReturn(v)) { raiseUsageFault(cortexm::SystemControl::cfsr_invpc, state_.currentInstrAddr()); return StopReason::step_complete; }
        if (isExceptionReturn(v)) { state_.pending_exc_return = v; return StopReason::step_complete; }
        return state_.branchWritePc(v) ? StopReason::step_complete : failInvalid(msg);
    };
    auto readMem = [&](const std::uint32_t addr, const std::uint32_t w, const mem::AccessContext& ctx,
                       std::uint32_t& out, const std::string_view msg) -> std::optional<StopReason> {
        if (w == 1U) { const auto r = memory_.read8(addr, ctx); if (!r) return failBus(r.fault(), msg); out = r.value(); }
        else if (w == 2U) { const auto r = memory_.read16(addr, ctx); if (!r) return failBus(r.fault(), msg); out = r.value(); }
        else { const auto r = memory_.read32(addr, ctx); if (!r) return failBus(r.fault(), msg); out = r.value(); }
        return std::nullopt;
    };
    auto writeMem = [&](const std::uint32_t addr, const std::uint32_t w, const std::uint32_t val,
                        const mem::AccessContext& ctx, const std::string_view msg) -> std::optional<StopReason> {
        if (w == 1U) { if (const auto r = memory_.write8(addr, static_cast<std::uint8_t>(val), ctx); !r) return failBus(r.fault(), msg); }
        else if (w == 2U) { if (const auto r = memory_.write16(addr, static_cast<std::uint16_t>(val), ctx); !r) return failBus(r.fault(), msg); }
        else { if (const auto r = memory_.write32(addr, val, ctx); !r) return failBus(r.fault(), msg); }
        return std::nullopt;
    };

    const bool is_fpu = detail::isFpRegisterAccess(d.kind) || d.kind == InstrKind::vmrs
        || d.kind == InstrKind::vmrs_core || d.kind == InstrKind::vmsr;
    if (is_fpu && system_ && !system_->fpuAccessAllowed()) {
        raiseUsageFault(cortexm::SystemControl::cfsr_nocp, state_.currentInstrAddr());
        return StopReason::step_complete;
    }
    if (is_fpu) {
        if (state_.inHandlerMode() && state_.fp_lazy_active) {
            const mem::AccessContext ctx{mem::AccessType::data_write, state_.currentInstrAddr(), true};
            for (std::uint32_t i = 0U; i < 16U; ++i) {
                if (const auto w = memory_.write32(state_.fp_lazy_base + i * 4U, std::bit_cast<std::uint32_t>(state_.s[i]), ctx); !w) {
                    return failBus(w.fault(), "unable to stack floating-point exception frame");
                }
            }
            if (const auto w = memory_.write32(state_.fp_lazy_base + 64U, state_.fpscr, ctx); !w) return failBus(w.fault(), "unable to stack FPSCR");
            if (const auto w = memory_.write32(state_.fp_lazy_base + 68U, 0U, ctx); !w) return failBus(w.fault(), "unable to stack floating-point reserved word");
            state_.fp_lazy_active = false;
            if (system_) system_->setLspact(false);
        }
        if (!system_ || (system_->fpccr() & cortexm::SystemControl::fpccr_aspen)) {
            if ((state_.control & 4U) == 0U && system_) {
                state_.fpscr = (state_.fpscr & ~(0x1fU << 22U)) | (system_->fpdcsr() & (0x1fU << 22U));
                system_->setFpccrThread(state_.inHandlerMode());
            }
            state_.control |= 4U;
        }
    }

    switch (d.kind) {
    case InstrKind::mov: {
        const auto sh = shiftedOp();
        if (d.rd == 15U) { if (!state_.branchWritePc(sh.value)) return failInvalid("MOV to PC selected non-Thumb state"); }
        else state_.writeRegister(d.rd, sh.value);
        if (d.set_flags) setNzc(state_, sh.value, sh.carry);
        return StopReason::step_complete;
    }
    case InstrKind::movw: state_.writeRegister(d.rd, d.imm); return StopReason::step_complete;
    case InstrKind::movt: state_.writeRegister(d.rd, (state_.readRegister(d.rd) & 0xffffU) | (d.imm << 16U)); return StopReason::step_complete;
    case InstrKind::add: case InstrKind::adc: case InstrKind::sub: case InstrKind::sbc: {
        std::uint32_t l = state_.readRegister(d.rn);
        if (d.rn == 15U && d.form == OperandForm::immediate) l &= ~3U;
        const std::uint32_t r = shiftedOp().value;
        const bool sub = d.kind == InstrKind::sub || d.kind == InstrKind::sbc;
        const bool cin = (d.kind == InstrKind::adc || d.kind == InstrKind::sbc) ? carryFlag(state_) : sub;
        const auto res = addWithCarry(l, sub ? ~r : r, cin);
        if (d.rd == 15U) state_.r[15] = res.value & ~1U; else state_.writeRegister(d.rd, res.value);
        if (d.set_flags) setNzcv(state_, res);
        return StopReason::step_complete;
    }
    case InstrKind::rsb: {
        const std::uint32_t l = d.form == OperandForm::immediate ? d.imm : (d.is_32bit ? shiftedOp().value : 0U);
        const std::uint32_t r = state_.readRegister((d.form == OperandForm::immediate || d.is_32bit) ? d.rn : d.rm);
        const auto res = addWithCarry(l, ~r, true);
        state_.writeRegister(d.rd, res.value);
        if (d.set_flags) setNzcv(state_, res);
        return StopReason::step_complete;
    }
    case InstrKind::cmp: case InstrKind::cmn: {
        const auto l = state_.readRegister(d.rn), r = shiftedOp().value;
        setNzcv(state_, d.kind == InstrKind::cmp ? addWithCarry(l, ~r, true) : addWithCarry(l, r, false));
        return StopReason::step_complete;
    }
    case InstrKind::tst: case InstrKind::teq: {
        const auto sh = shiftedOp();
        const auto rn = state_.readRegister(d.rn);
        setNzc(state_, d.kind == InstrKind::tst ? (rn & sh.value) : (rn ^ sh.value), sh.carry);
        return StopReason::step_complete;
    }
    case InstrKind::and_: case InstrKind::orr: case InstrKind::eor:
    case InstrKind::bic: case InstrKind::mvn: case InstrKind::orn: {
        const auto sh = shiftedOp();
        const auto v = detail::logicResult(d.kind, state_.readRegister(d.rn), sh.value);
        state_.writeRegister(d.rd, v);
        if (d.set_flags) setNzc(state_, v, sh.carry);
        return StopReason::step_complete;
    }
    case InstrKind::mul: {
        const auto v = state_.readRegister(d.rn) * state_.readRegister(d.rm);
        state_.writeRegister(d.rd, v);
        if (d.set_flags) setNz(state_, v);
        return StopReason::step_complete;
    }
    case InstrKind::mla: case InstrKind::mls: detail::multiplyAccumulate(state_, d); return StopReason::step_complete;
    case InstrKind::umull: case InstrKind::smull: detail::multiplyWide(state_, d, d.kind == InstrKind::smull); return StopReason::step_complete;
    case InstrKind::umlal: case InstrKind::smlal: detail::multiplyLongAccumulate(state_, d, d.kind == InstrKind::smlal); return StopReason::step_complete;
    case InstrKind::udiv: case InstrKind::sdiv:
        if (system_ && (system_->ccr() & (1U << 4U)) && state_.readRegister(d.rm) == 0U) {
            raiseUsageFault(cortexm::SystemControl::cfsr_divbyzero, state_.currentInstrAddr());
            return StopReason::step_complete;
        }
        detail::divide(state_, d, d.kind == InstrKind::sdiv);
        return StopReason::step_complete;
    case InstrKind::uadd8: detail::addPackedBytes(state_, d); return StopReason::step_complete;
    case InstrKind::sel: detail::selectPackedBytes(state_, d); return StopReason::step_complete;
    case InstrKind::sadd8: case InstrKind::sadd16: case InstrKind::ssub8: case InstrKind::ssub16:
    case InstrKind::uadd16: case InstrKind::usub8: case InstrKind::usub16:
    case InstrKind::sasx: case InstrKind::ssax: case InstrKind::uasx: case InstrKind::usax:
        detail::parallelAddSubtract(state_, d); return StopReason::step_complete;
    case InstrKind::qadd: case InstrKind::qsub: case InstrKind::qdadd: case InstrKind::qdsub:
        detail::saturatedAddSubtract(state_, d); return StopReason::step_complete;
    case InstrKind::usad8: case InstrKind::usada8:
        state_.writeRegister(d.rd, (d.kind == InstrKind::usada8 ? state_.readRegister(d.ra) : 0U)
            + detail::sumAbsoluteDifferences(state_.readRegister(d.rn), state_.readRegister(d.rm)));
        return StopReason::step_complete;
    case InstrKind::ssat: case InstrKind::usat: detail::saturateRegister(state_, d); return StopReason::step_complete;
    case InstrKind::ssat16: case InstrKind::usat16: detail::saturateRegister16(state_, d); return StopReason::step_complete;
    case InstrKind::dsp_parallel: detail::parallelSaturatingHalving(state_, d); return StopReason::step_complete;
    case InstrKind::dsp_multiply: detail::dspMultiply(state_, d); return StopReason::step_complete;
    case InstrKind::dsp_long_multiply: detail::dspLongMultiply(state_, d); return StopReason::step_complete;
    case InstrKind::extend_accumulate: detail::extendAccumulate(state_, d); return StopReason::step_complete;
    case InstrKind::pkh: detail::packHalfwords(state_, d); return StopReason::step_complete;
    case InstrKind::clz: state_.writeRegister(d.rd, static_cast<std::uint32_t>(std::countl_zero(state_.readRegister(d.rm)))); return StopReason::step_complete;
    case InstrKind::bfc: detail::clearBitfield(state_, d); return StopReason::step_complete;
    case InstrKind::bfi: detail::insertBitfield(state_, d); return StopReason::step_complete;
    case InstrKind::ubfx: detail::extractBitfield(state_, d); return StopReason::step_complete;
    case InstrKind::sbfx: detail::signExtractBitfield(state_, d); return StopReason::step_complete;
    case InstrKind::rbit: state_.writeRegister(d.rd, detail::reverseBits(state_.readRegister(d.rm))); return StopReason::step_complete;
    case InstrKind::uxtb: case InstrKind::uxth: case InstrKind::sxtb: case InstrKind::sxth:
        detail::extendRegister(state_, d); return StopReason::step_complete;
    case InstrKind::rev: case InstrKind::rev16: case InstrKind::revsh:
        detail::reverseRegister(state_, d); return StopReason::step_complete;
    case InstrKind::lsl: case InstrKind::lsr: case InstrKind::asr: case InstrKind::ror: case InstrKind::rrx: {
        const auto r = detail::shiftInstruction(state_, d);
        state_.writeRegister(d.rd, r.value);
        if (d.set_flags) setNzc(state_, r.value, r.carry);
        return StopReason::step_complete;
    }
    case InstrKind::ldrex: {
        const std::uint32_t addr = state_.readRegister(d.rn) + d.imm, w = d.access_width;
        if (alignFault(addr, w - 1U)) return StopReason::step_complete;
        std::uint32_t val = 0U;
        if (const auto err = readMem(addr, w, {mem::AccessType::data_read, state_.currentInstrAddr(), true}, val, "exclusive load failed")) return *err;
        state_.exclusive_valid = true; state_.exclusive_address = addr; state_.exclusive_size = static_cast<std::uint8_t>(w);
        state_.writeRegister(d.rd, val);
        return StopReason::step_complete;
    }
    case InstrKind::strex: {
        const std::uint32_t addr = state_.readRegister(d.rn) + d.imm, w = d.access_width;
        if (alignFault(addr, w - 1U)) return StopReason::step_complete;
        const bool ok = state_.exclusive_valid && state_.exclusive_address == addr && state_.exclusive_size == w;
        if (ok) {
            if (const auto err = writeMem(addr, w, state_.readRegister(d.rm),
                {mem::AccessType::data_write, state_.currentInstrAddr(), true}, "exclusive store failed")) return *err;
        }
        state_.exclusive_valid = false;
        state_.writeRegister(d.rd, ok ? 0U : 1U);
        return StopReason::step_complete;
    }
    case InstrKind::clrex: state_.exclusive_valid = false; return StopReason::step_complete;
    case InstrKind::ldr: case InstrKind::str: case InstrKind::ldrb: case InstrKind::strb:
    case InstrKind::ldrh: case InstrKind::strh: case InstrKind::ldrsb: case InstrKind::ldrsh: {
        const auto [addr, wb] = detail::singleTransferAddress(state_, d);
        const bool store = d.kind == InstrKind::str || d.kind == InstrKind::strb || d.kind == InstrKind::strh;
        const std::uint32_t w = (d.kind == InstrKind::ldr || d.kind == InstrKind::str) ? 4U
            : (d.kind == InstrKind::ldrh || d.kind == InstrKind::strh || d.kind == InstrKind::ldrsh) ? 2U : 1U;
        if (unalign_trp && w > 1U && alignFault(addr, w - 1U)) return StopReason::step_complete;
        const mem::AccessContext ctx{store ? mem::AccessType::data_write : mem::AccessType::data_read, state_.currentInstrAddr(), true};
        if (store) {
            if (const auto err = writeMem(addr, w, state_.readRegister(d.rd), ctx, "store failed")) return *err;
        } else {
            std::uint32_t val = 0U;
            if (const auto err = readMem(addr, w, ctx, val, "load failed")) return *err;
            if (d.kind == InstrKind::ldrsb && (val & 0x80U)) val |= 0xffffff00U;
            if (d.kind == InstrKind::ldrsh && (val & 0x8000U)) val |= 0xffff0000U;
            if (d.rd == 15U) {
                const auto stop = d.kind == InstrKind::ldr
                    ? loadPc(val, "load to PC selected non-Thumb state")
                    : (state_.branchWritePc(val) ? StopReason::step_complete : failInvalid("load to PC selected non-Thumb state"));
                if (stop != StopReason::step_complete) return stop;
            } else state_.writeRegister(d.rd, val);
        }
        if (d.writeback) state_.writeRegister(d.rn, wb);
        return StopReason::step_complete;
    }
    case InstrKind::ldrd: case InstrKind::strd: {
        const bool load = d.kind == InstrKind::ldrd;
        const std::uint32_t base = d.form == OperandForm::literal
            ? (state_.architecturalPcForRead() & ~3U) : state_.readRegister(d.rn);
        const auto [addr, wb] = detail::indexedAddress(d, base, d.imm);
        if (alignFault(addr, 3U)) return StopReason::step_complete;
        const mem::AccessContext ctx{load ? mem::AccessType::data_read : mem::AccessType::data_write, state_.currentInstrAddr(), true};
        if (load) {
            const auto a = memory_.read32(addr, ctx); if (!a) return failBus(a.fault(), "first doubleword load failed");
            const auto b = memory_.read32(addr + 4U, ctx); if (!b) return failBus(b.fault(), "second doubleword load failed");
            state_.writeRegister(d.rd, a.value()); state_.writeRegister(d.ra, b.value());
        } else {
            if (const auto a = memory_.write32(addr, state_.readRegister(d.rd), ctx); !a) return failBus(a.fault(), "first doubleword store failed");
            if (const auto b = memory_.write32(addr + 4U, state_.readRegister(d.ra), ctx); !b) return failBus(b.fault(), "second doubleword store failed");
        }
        if (d.writeback) state_.writeRegister(d.rn, wb);
        return StopReason::step_complete;
    }
    case InstrKind::push: case InstrKind::pop: case InstrKind::ldm: case InstrKind::stm: {
        const bool load = d.kind == InstrKind::pop || d.kind == InstrKind::ldm;
        const auto [start, wb] = detail::registerListAddress(state_, d, static_cast<std::uint32_t>(std::popcount(d.register_list)));
        if (alignFault(start, 3U)) return StopReason::step_complete;
        const mem::AccessContext ctx{load ? mem::AccessType::data_read : mem::AccessType::data_write, state_.currentInstrAddr(), true};
        std::array<std::uint32_t, 16> loaded{};
        std::uint32_t addr = start;
        for (std::uint8_t reg = 0U; reg < 16U; ++reg) {
            if ((d.register_list & (std::uint16_t{1} << reg)) == 0U) continue;
            if (load) {
                const auto v = memory_.read32(addr, ctx); if (!v) return failBus(v.fault(), "multiple-register load failed");
                loaded[reg] = v.value();
            } else {
                if (const auto w = memory_.write32(addr, state_.readRegister(reg), ctx); !w) return failBus(w.fault(), "multiple-register store failed");
            }
            addr += 4U;
        }
        if (load) for (std::uint8_t reg = 0U; reg < 15U; ++reg) if (d.register_list & (std::uint16_t{1} << reg)) state_.writeRegister(reg, loaded[reg]);
        if (d.writeback) state_.writeRegister(d.rn, wb);
        if (load && (d.register_list & (1U << 15U))) return loadPc(loaded[15], "POP/LDM selected non-Thumb state");
        return StopReason::step_complete;
    }
    case InstrKind::b: state_.r[15] = branchTarget(state_, d.branch_offset) & ~1U; return StopReason::step_complete;
    case InstrKind::bl:
        state_.r[14] = state_.r[15] | 1U;
        state_.r[15] = branchTarget(state_, d.branch_offset) & ~1U;
        return StopReason::step_complete;
    case InstrKind::bx: case InstrKind::blx: {
        const std::uint32_t target = (d.kind == InstrKind::blx && d.form == OperandForm::immediate)
            ? (branchTarget(state_, d.branch_offset) | 1U) : state_.readRegister(d.rm);
        if (d.kind == InstrKind::blx) state_.r[14] = state_.r[15] | 1U;
        if (d.kind == InstrKind::bx) return loadPc(target, "branch exchange selected non-Thumb state");
        return state_.branchWritePc(target) ? StopReason::step_complete : failInvalid("branch exchange selected non-Thumb state");
    }
    case InstrKind::tbb: case InstrKind::tbh: {
        const bool h = d.kind == InstrKind::tbh;
        const std::uint32_t addr = state_.readRegister(d.rn) + state_.readRegister(d.rm) * (h ? 2U : 1U);
        if (h && unalign_trp && alignFault(addr, 1U)) return StopReason::step_complete;
        std::uint32_t entry = 0U;
        if (const auto err = readMem(addr, h ? 2U : 1U, {mem::AccessType::data_read, state_.currentInstrAddr(), true}, entry, "table branch load failed")) return *err;
        state_.r[15] = state_.architecturalPcForRead() + entry * 2U;
        return StopReason::step_complete;
    }
    case InstrKind::cbz: case InstrKind::cbnz:
        if ((state_.readRegister(d.rn) == 0U) == (d.kind == InstrKind::cbz)) {
            state_.r[15] = (state_.architecturalPcForRead() + d.imm) & ~1U;
        }
        return StopReason::step_complete;
    case InstrKind::vldr: case InstrKind::vstr: case InstrKind::vldm: case InstrKind::vstm: {
        const bool load = d.kind == InstrKind::vldr || d.kind == InstrKind::vldm;
        const bool mult = d.kind == InstrKind::vldm || d.kind == InstrKind::vstm;
        const std::uint32_t base = (!mult && d.rn == 15U) ? (state_.architecturalPcForRead() & ~3U) : state_.readRegister(d.rn);
        const std::uint32_t count = mult ? d.imm : (d.fp_double ? 2U : 1U);
        const bool dec_before = mult && !d.add && d.index;
        const std::uint32_t start = mult ? (dec_before ? base - count * 4U : base)
                                         : (d.add ? base + d.imm : base - d.imm);
        if (alignFault(start, 3U)) return StopReason::step_complete;
        const mem::AccessContext ctx{load ? mem::AccessType::data_read : mem::AccessType::data_write, state_.currentInstrAddr(), true};
        for (std::uint32_t i = 0U; i < count; ++i) {
            const std::size_t reg = static_cast<std::size_t>(d.rd) + i;
            if (load) {
                const auto v = memory_.read32(start + i * 4U, ctx); if (!v) return failBus(v.fault(), "VFP load failed");
                state_.s[reg] = std::bit_cast<float>(v.value());
            } else {
                if (const auto w = memory_.write32(start + i * 4U, std::bit_cast<std::uint32_t>(state_.s[reg]), ctx); !w) return failBus(w.fault(), "VFP store failed");
            }
        }
        if (mult && d.writeback) state_.writeRegister(d.rn, dec_before ? start : base + count * 4U);
        return StopReason::step_complete;
    }
    case InstrKind::vmov_core_to_single: state_.s[d.rd] = std::bit_cast<float>(state_.readRegister(d.rn)); return StopReason::step_complete;
    case InstrKind::vmov_single_to_core: state_.writeRegister(d.rd, std::bit_cast<std::uint32_t>(state_.s[d.rn])); return StopReason::step_complete;
    case InstrKind::vmov_single: state_.s[d.rd] = state_.s[d.rm]; return StopReason::step_complete;
    case InstrKind::vmov_immediate: state_.s[d.rd] = std::bit_cast<float>(d.imm); return StopReason::step_complete;
    case InstrKind::vmov_core_pair_to_fp:
        state_.s[d.rd] = std::bit_cast<float>(state_.readRegister(d.rn));
        state_.s[d.rd + 1U] = std::bit_cast<float>(state_.readRegister(d.ra));
        return StopReason::step_complete;
    case InstrKind::vmov_fp_to_core_pair:
        state_.writeRegister(d.rn, std::bit_cast<std::uint32_t>(state_.s[d.rd]));
        state_.writeRegister(d.ra, std::bit_cast<std::uint32_t>(state_.s[d.rd + 1U]));
        return StopReason::step_complete;
    case InstrKind::vcvtb_f32_f16: case InstrKind::vcvtt_f32_f16: {
        const auto src = std::bit_cast<std::uint32_t>(state_.s[d.rm]);
        state_.s[d.rd] = halfBitsToFloat(static_cast<std::uint16_t>(d.fp_exact ? (src >> 16U) : (src & 0xffffU)));
        return StopReason::step_complete;
    }
    case InstrKind::vcvtb_f16_f32: case InstrKind::vcvtt_f16_f32: {
        std::uint32_t flags = 0U;
        const auto h = floatToHalfBits(state_.s[d.rm], flags);
        auto dst = std::bit_cast<std::uint32_t>(state_.s[d.rd]);
        dst = d.fp_exact ? ((dst & 0xffffU) | (static_cast<std::uint32_t>(h) << 16U)) : ((dst & 0xffff0000U) | h);
        state_.s[d.rd] = std::bit_cast<float>(dst);
        state_.fpscr |= flags;
        return StopReason::step_complete;
    }
    case InstrKind::vcvt_f32_s32: case InstrKind::vcvt_f32_u32: {
        const auto raw = std::bit_cast<std::uint32_t>(state_.s[d.rm]);
        const bool sgn = d.kind == InstrKind::vcvt_f32_s32;
        const double exact = sgn ? static_cast<double>(std::bit_cast<std::int32_t>(raw)) : static_cast<double>(raw);
        const float conv = evaluateFloatNearest(state_, [&] {
            return sgn ? static_cast<float>(std::bit_cast<std::int32_t>(raw)) : static_cast<float>(raw);
        });
        if (static_cast<double>(conv) != exact) state_.fpscr |= fpscr::ixc;
        state_.s[d.rd] = conv;
        return StopReason::step_complete;
    }
    case InstrKind::vcvt_s32_f32: case InstrKind::vcvt_u32_f32:
    case InstrKind::vcvtr_s32_f32: case InstrKind::vcvtr_u32_f32: {
        std::uint32_t flags = 0U;
        const bool sgn = d.kind == InstrKind::vcvt_s32_f32 || d.kind == InstrKind::vcvtr_s32_f32;
        const bool rmode = d.kind == InstrKind::vcvtr_s32_f32 || d.kind == InstrKind::vcvtr_u32_f32;
        state_.s[d.rd] = std::bit_cast<float>(floatToIntBits(state_.s[d.rm], state_.fpscr, rmode, sgn, flags));
        state_.fpscr |= flags;
        return StopReason::step_complete;
    }
    case InstrKind::vadd: state_.s[d.rd] = evaluateFloat(state_, [&] { return state_.s[d.rn] + state_.s[d.rm]; }); return StopReason::step_complete;
    case InstrKind::vsub: state_.s[d.rd] = evaluateFloat(state_, [&] { return state_.s[d.rn] - state_.s[d.rm]; }); return StopReason::step_complete;
    case InstrKind::vmul: state_.s[d.rd] = evaluateFloat(state_, [&] { return state_.s[d.rn] * state_.s[d.rm]; }); return StopReason::step_complete;
    case InstrKind::vnmul: state_.s[d.rd] = evaluateFloat(state_, [&] { return -(state_.s[d.rn] * state_.s[d.rm]); }); return StopReason::step_complete;
    case InstrKind::vdiv:
        if (state_.s[d.rm] == 0.0F) state_.fpscr |= (state_.s[d.rn] == 0.0F || std::isnan(state_.s[d.rn])) ? fpscr::ioc : fpscr::dzc;
        else if (std::isinf(state_.s[d.rn]) && std::isinf(state_.s[d.rm])) state_.fpscr |= fpscr::ioc;
        state_.s[d.rd] = evaluateFloat(state_, [&] { return state_.s[d.rn] / state_.s[d.rm]; });
        return StopReason::step_complete;
    case InstrKind::vfma: state_.s[d.rd] = evaluateFloat(state_, [&] { return std::fma(state_.s[d.rn], state_.s[d.rm], state_.s[d.rd]); }); return StopReason::step_complete;
    case InstrKind::vfms: state_.s[d.rd] = evaluateFloat(state_, [&] { return std::fma(-state_.s[d.rn], state_.s[d.rm], state_.s[d.rd]); }); return StopReason::step_complete;
    case InstrKind::vfnma: state_.s[d.rd] = evaluateFloat(state_, [&] { return std::fma(state_.s[d.rn], state_.s[d.rm], -state_.s[d.rd]); }); return StopReason::step_complete;
    case InstrKind::vfnms: state_.s[d.rd] = evaluateFloat(state_, [&] { return std::fma(-state_.s[d.rn], state_.s[d.rm], -state_.s[d.rd]); }); return StopReason::step_complete;
    case InstrKind::vneg: state_.s[d.rd] = evaluateFloat(state_, [&] { return -state_.s[d.rm]; }); return StopReason::step_complete;
    case InstrKind::vabs: state_.s[d.rd] = evaluateFloat(state_, [&] { return std::fabs(state_.s[d.rm]); }); return StopReason::step_complete;
    case InstrKind::vsqrt: state_.s[d.rd] = evaluateFloat(state_, [&] { return std::sqrt(state_.s[d.rm]); }); return StopReason::step_complete;
    case InstrKind::vcmp: {
        const float l = state_.s[d.rn], r = d.form == OperandForm::immediate ? 0.0F : state_.s[d.rm];
        state_.fpscr &= 0x0fffffffU;
        auto snan = [](const float x) { return std::isnan(x) && (std::bit_cast<std::uint32_t>(x) & 0x00400000U) == 0U; };
        if (std::isnan(l) || std::isnan(r)) {
            state_.fpscr |= xpsr_c | xpsr_v;
            if (d.fp_exact || snan(l) || snan(r)) state_.fpscr |= fpscr::ioc;
        } else if (l == r) state_.fpscr |= xpsr_z | xpsr_c;
        else if (l < r) state_.fpscr |= xpsr_n;
        else state_.fpscr |= xpsr_c;
        return StopReason::step_complete;
    }
    case InstrKind::vmrs:
        state_.xpsr = (state_.xpsr & ~(xpsr_n | xpsr_z | xpsr_c | xpsr_v)) | (state_.fpscr & (xpsr_n | xpsr_z | xpsr_c | xpsr_v));
        return StopReason::step_complete;
    case InstrKind::vmrs_core: state_.writeRegister(d.rd, state_.fpscr); return StopReason::step_complete;
    case InstrKind::vmsr: state_.fpscr = state_.readRegister(d.rn); return StopReason::step_complete;
    case InstrKind::mrs: {
        const std::uint32_t apsr = state_.xpsr & (xpsr_n | xpsr_z | xpsr_c | xpsr_v | xpsr_q | xpsr_ge_mask);
        const std::uint32_t epsr = state_.xpsr & (xpsr_t | xpsr_it_mask);
        std::uint32_t v = 0U;
        switch (d.imm) {
        case 0U: v = apsr; break;               case 1U: v = apsr | state_.ipsr(); break;
        case 2U: v = apsr | epsr; break;        case 3U: v = state_.xpsr; break;
        case 5U: v = state_.ipsr(); break;      case 6U: v = epsr; break;
        case 7U: v = state_.ipsr() | epsr; break; case 8U: v = state_.msp; break;
        case 9U: v = state_.psp; break;         case 16U: v = state_.primask & 1U; break;
        case 17U: case 18U: v = state_.basepri & 0xf0U; break;
        case 19U: v = state_.faultmask & 1U; break; case 20U: v = state_.control & 7U; break;
        default: diag.bus_fault.reset(); diag.message = "unsupported MRS special register"; return StopReason::undefined_instruction;
        }
        state_.writeRegister(d.rd, v);
        return StopReason::step_complete;
    }
    case InstrKind::msr: {
        const std::uint32_t v = state_.readRegister(d.rn);
        switch (d.imm) {
        case 0U: case 1U: case 2U: case 3U: {
            const std::uint32_t w = (((d.msr_mask & 2U) ? 0xff000000U : 0U) | ((d.msr_mask & 1U) ? 0x0000ff00U : 0U))
                & ~(xpsr_t | xpsr_it_mask);
            state_.xpsr = (state_.xpsr & ~w) | (v & w);
            break;
        }
        case 5U: case 6U: case 7U: break;
        case 8U: state_.msp = v & ~3U; if (&state_.activeSp() == &state_.msp) state_.r[13] = state_.msp; break;
        case 9U: state_.psp = v & ~3U; if (&state_.activeSp() == &state_.psp) state_.r[13] = state_.psp; break;
        case 16U: state_.primask = v & 1U; break;
        case 17U: state_.basepri = v & 0xf0U; break;
        case 18U: if (const auto req = v & 0xf0U; req && (state_.basepri == 0U || req < state_.basepri)) state_.basepri = req; break;
        case 19U: if ((v & 1U) == 0U || (state_.ipsr() != 2U && state_.ipsr() != 3U)) state_.faultmask = v & 1U; break;
        case 20U: state_.control = v & 7U; break;
        default: diag.bus_fault.reset(); diag.message = "unsupported MSR special register"; return StopReason::undefined_instruction;
        }
        return StopReason::step_complete;
    }
    case InstrKind::cps:
        if (d.imm & 2U) state_.primask = d.add ? 0U : 1U;
        if ((d.imm & 1U) && (d.add || (state_.ipsr() != 2U && state_.ipsr() != 3U))) state_.faultmask = d.add ? 0U : 1U;
        return StopReason::step_complete;
    case InstrKind::svc: state_.pending_exception = 11U; return StopReason::step_complete;
    case InstrKind::it:
        if (inItBlock(state_.it_state)) return failInvalid("nested IT block is invalid");
        state_.setItState(static_cast<std::uint8_t>(d.imm));
        return StopReason::step_complete;
    case InstrKind::nop: case InstrKind::dmb: case InstrKind::dsb: case InstrKind::isb: case InstrKind::wfi:
        return StopReason::step_complete;
    case InstrKind::sev: state_.event_register = true; return StopReason::step_complete;
    case InstrKind::wfe: state_.event_register = false; return StopReason::step_complete;
    case InstrKind::bkpt:
        state_.halted = true; diag.bus_fault.reset(); diag.message = "BKPT #" + std::to_string(d.imm);
        return StopReason::breakpoint;
    case InstrKind::undefined:
        diag.bus_fault.reset(); diag.message = "decoded instruction has no executor"; return StopReason::undefined_instruction;
    }
    diag.bus_fault.reset(); diag.message = "decoded instruction kind is outside executor table";
    return StopReason::undefined_instruction;
}

} // namespace fil::cpu
