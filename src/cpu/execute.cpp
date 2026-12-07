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

void setNzcv(CpuState& state, const AddResult& result) noexcept {
    state.xpsr &= ~(xpsr_n | xpsr_z | xpsr_c | xpsr_v);
    if (result.n) state.xpsr |= xpsr_n;
    if (result.z) state.xpsr |= xpsr_z;
    if (result.c) state.xpsr |= xpsr_c;
    if (result.v) state.xpsr |= xpsr_v;
}

[[nodiscard]] bool isStore(const InstrKind kind) noexcept {
    return kind == InstrKind::str || kind == InstrKind::strb || kind == InstrKind::strh
        || kind == InstrKind::strd;
}

[[nodiscard]] std::uint32_t branchTarget(
    const CpuState& state,
    const std::int32_t offset
) noexcept {
    const auto wide = static_cast<std::int64_t>(state.currentInstrAddr()) + 4 + offset;
    return static_cast<std::uint32_t>(wide);
}

namespace fpscr {
constexpr std::uint32_t ioc = 1U << 0U;
constexpr std::uint32_t dzc = 1U << 1U;
constexpr std::uint32_t ofc = 1U << 2U;
constexpr std::uint32_t ufc = 1U << 3U;
constexpr std::uint32_t ixc = 1U << 4U;
constexpr std::uint32_t rmode_mask = 3U << 22U;
constexpr std::uint32_t fz = 1U << 24U;
constexpr std::uint32_t dn = 1U << 25U;
constexpr std::uint32_t default_nan = 0x7fc00000U;
} // namespace fpscr

[[nodiscard]] int hostRounding(const std::uint32_t value) noexcept {
    switch ((value & fpscr::rmode_mask) >> 22U) {
    case 0U: return FE_TONEAREST;
    case 1U: return FE_UPWARD;
    case 2U: return FE_DOWNWARD;
    default: return FE_TOWARDZERO;
    }
}

class HostRoundingGuard {
public:
    explicit HostRoundingGuard(const std::uint32_t fpscr_value) noexcept
        : previous_(std::fegetround()) {
        const int requested = hostRounding(fpscr_value);
        if (previous_ != requested) std::fesetround(requested);
    }
    ~HostRoundingGuard() {
        if (std::fegetround() != previous_) std::fesetround(previous_);
    }
    HostRoundingGuard(const HostRoundingGuard&) = delete;
    HostRoundingGuard& operator=(const HostRoundingGuard&) = delete;

private:
    int previous_;
};

[[nodiscard]] bool isSubnormal(const float value) noexcept {
    const std::uint32_t bits = std::bit_cast<std::uint32_t>(value);
    return (bits & 0x7f800000U) == 0U && (bits & 0x007fffffU) != 0U;
}

void accumulateHostExceptions(CpuState& state) noexcept {
    const int raised = std::fetestexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW
        | FE_UNDERFLOW | FE_INEXACT);
    std::uint32_t flags = 0U;
    if ((raised & FE_INVALID) != 0) flags |= fpscr::ioc;
    if ((raised & FE_DIVBYZERO) != 0) flags |= fpscr::dzc;
    if ((raised & FE_OVERFLOW) != 0) flags |= fpscr::ofc;
    if ((raised & FE_UNDERFLOW) != 0) flags |= fpscr::ufc;
    if ((raised & FE_INEXACT) != 0) flags |= fpscr::ixc;
    state.fpscr |= flags;
}

template <typename Operation>
[[nodiscard]] float evaluateFloat(CpuState& state, Operation operation) {
    const HostRoundingGuard rounding(state.fpscr);
    std::feclearexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW
        | FE_UNDERFLOW | FE_INEXACT);
    float result = operation();
    accumulateHostExceptions(state);
    std::uint32_t bits = std::bit_cast<std::uint32_t>(result);
    if ((state.fpscr & fpscr::fz) != 0U) {
        if (isSubnormal(result)) {
            result = std::copysign(0.0F, result);
            state.fpscr |= fpscr::ufc | fpscr::ixc;
            bits = std::bit_cast<std::uint32_t>(result);
        } else if (std::isnan(result)) {
            // fall through to default-NaN handling below
        }
    }
    if ((state.fpscr & fpscr::dn) != 0U && std::isnan(result)) {
        bits = fpscr::default_nan;
        result = std::bit_cast<float>(bits);
    }
    return result;
}

// Integer-to-float conversion always uses round-to-nearest regardless of
// FPSCR.RMode (A7.7.228 VCVT.F32.S32/U32 passes round_to_nearest=TRUE).
template <typename Operation>
[[nodiscard]] float evaluateFloatRoundNearest(CpuState& state, Operation operation) {
    const std::uint32_t original = state.fpscr;
    state.fpscr = original & ~fpscr::rmode_mask;
    const float result = evaluateFloat(state, operation);
    const std::uint32_t updated = state.fpscr;
    state.fpscr = original | (updated & ~original);
    return result;
}

[[nodiscard]] double roundTowardInteger(
    const double value, const std::uint32_t fpscr_value
) noexcept {
    switch ((fpscr_value & fpscr::rmode_mask) >> 22U) {
    case 0U: return std::nearbyint(value);
    case 1U: return std::ceil(value);
    case 2U: return std::floor(value);
    default: return std::trunc(value);
    }
}

// A7.7.228: VCVT (no R suffix) always truncates; VCVTR applies FPSCR.RMode.
[[nodiscard]] double convertTowardInteger(
    const double value, const std::uint32_t fpscr_value, const bool use_fpscr_rounding
) noexcept {
    return use_fpscr_rounding ? roundTowardInteger(value, fpscr_value) : std::trunc(value);
}

[[nodiscard]] std::uint32_t floatToSignedIntegerBits(
    const float value, const std::uint32_t fpscr_value, const bool use_fpscr_rounding,
    std::uint32_t& flags
) noexcept {
    // A2.7.5 FPToFixed: NaN converts to zero with IOC; out-of-range values
    // saturate to the signed limits with IOC; in-range inexact conversions
    // set IXC.
    if (std::isnan(value)) {
        flags |= fpscr::ioc;
        return 0U;
    }
    if (value >= 2147483648.0F) { // +2^31 or +inf
        flags |= fpscr::ioc;
        return 0x7fffffffU;
    }
    if (value <= -2147483904.0F) { // below INT32_MIN after any rounding
        flags |= fpscr::ioc;
        return 0x80000000U;
    }
    const double rounded = convertTowardInteger(
        static_cast<double>(value), fpscr_value, use_fpscr_rounding);
    if (rounded >= 2147483648.0) {
        flags |= fpscr::ioc;
        return 0x7fffffffU;
    }
    if (rounded < -2147483648.0) {
        flags |= fpscr::ioc;
        return 0x80000000U;
    }
    if (rounded != static_cast<double>(value)) flags |= fpscr::ixc;
    return std::bit_cast<std::uint32_t>(static_cast<std::int32_t>(rounded));
}

[[nodiscard]] std::uint32_t floatToUnsignedIntegerBits(
    const float value, const std::uint32_t fpscr_value, const bool use_fpscr_rounding,
    std::uint32_t& flags
) noexcept {
    if (std::isnan(value)) {
        flags |= fpscr::ioc;
        return 0U;
    }
    if (value >= 4294967296.0F) { // +2^32 or +inf
        flags |= fpscr::ioc;
        return 0xffffffffU;
    }
    if (value <= -1.0F) {
        // Any value whose rounded result is negative saturates to zero.
        const double rounded = convertTowardInteger(
            static_cast<double>(value), fpscr_value, use_fpscr_rounding);
        if (rounded < 0.0) {
            flags |= fpscr::ioc;
            if (rounded != static_cast<double>(value)) flags |= fpscr::ixc;
            return 0U;
        }
    }
    const double rounded = convertTowardInteger(
        static_cast<double>(value), fpscr_value, use_fpscr_rounding);
    if (rounded < 0.0) {
        flags |= fpscr::ioc;
        if (rounded != static_cast<double>(value)) flags |= fpscr::ixc;
        return 0U;
    }
    if (rounded >= 4294967296.0) {
        flags |= fpscr::ioc;
        return 0xffffffffU;
    }
    if (rounded != static_cast<double>(value)) flags |= fpscr::ixc;
    return static_cast<std::uint32_t>(rounded);
}

// IEEE-754 binary16 <-> binary32 helpers for VCVTB/VCVTT (FPSCR.AHP=0).
[[nodiscard]] std::uint16_t floatToHalfBits(const float value, std::uint32_t& flags) noexcept {
    const std::uint32_t bits = std::bit_cast<std::uint32_t>(value);
    const std::uint16_t sign = static_cast<std::uint16_t>((bits >> 16U) & 0x8000U);
    const std::uint32_t exponent = (bits >> 23U) & 0xffU;
    std::uint32_t mantissa = bits & 0x7fffffU;
    if (exponent == 0xffU) {
        if (mantissa != 0U) return static_cast<std::uint16_t>(sign | 0x7e00U);
        return static_cast<std::uint16_t>(sign | 0x7c00U);
    }
    if (exponent == 0U) {
        // binary32 subnormal is far below the binary16 subnormal range.
        if (mantissa != 0U) {
            flags |= fpscr::ufc | fpscr::ixc;
            return sign;
        }
        return sign;
    }
    const std::int32_t unbiased = static_cast<std::int32_t>(exponent) - 127;
    if (unbiased > 15) {
        flags |= fpscr::ofc | fpscr::ixc;
        return static_cast<std::uint16_t>(sign | 0x7c00U);
    }
    if (unbiased >= -14) {
        std::uint32_t half_exponent = static_cast<std::uint32_t>(unbiased + 15);
        std::uint32_t half_mantissa = mantissa >> 13U;
        const std::uint32_t remainder = mantissa & 0x1fffU;
        const std::uint32_t halfway = 0x1000U;
        if (remainder > halfway || (remainder == halfway && (half_mantissa & 1U) != 0U)) {
            ++half_mantissa;
            if (half_mantissa == 0x400U) {
                half_mantissa = 0U;
                ++half_exponent;
                if (half_exponent >= 31U) {
                    flags |= fpscr::ofc | fpscr::ixc;
                    return static_cast<std::uint16_t>(sign | 0x7c00U);
                }
            }
        }
        if (remainder != 0U) flags |= fpscr::ixc;
        return static_cast<std::uint16_t>(
            sign | (half_exponent << 10U) | half_mantissa);
    }
    // Binary16 subnormal: half_mantissa = significand * 2^(exponent+1).
    const std::uint32_t shift = static_cast<std::uint32_t>(-unbiased - 1);
    const std::uint32_t significand = mantissa | 0x800000U;
    if (shift > 24U) {
        flags |= fpscr::ufc | fpscr::ixc;
        return sign;
    }
    std::uint32_t half_mantissa = significand >> shift;
    const std::uint32_t dropped = std::uint32_t{1} << shift;
    const std::uint32_t remainder = significand & (dropped - 1U);
    if (remainder > (dropped >> 1U)
        || (remainder == (dropped >> 1U) && (half_mantissa & 1U) != 0U)) {
        ++half_mantissa;
    }
    if (remainder != 0U) flags |= fpscr::ixc;
    if (half_mantissa == 0U) flags |= fpscr::ufc;
    return static_cast<std::uint16_t>(sign | half_mantissa);
}

[[nodiscard]] float halfBitsToFloat(const std::uint16_t half) noexcept {
    const std::uint32_t sign = static_cast<std::uint32_t>(half & 0x8000U) << 16U;
    const std::uint32_t exponent = (half >> 10U) & 0x1fU;
    const std::uint32_t mantissa = half & 0x3ffU;
    if (exponent == 0x1fU) {
        const std::uint32_t bits = sign | 0x7f800000U | (mantissa << 13U);
        return std::bit_cast<float>(bits);
    }
    if (exponent == 0U) {
        if (mantissa == 0U) return std::bit_cast<float>(sign);
        // Normalize the binary16 subnormal.
        std::uint32_t normalized = mantissa;
        std::int32_t shift = 0;
        while ((normalized & 0x400U) == 0U) {
            normalized <<= 1U;
            ++shift;
        }
        normalized &= 0x3ffU;
        const std::uint32_t bits = sign
            | (static_cast<std::uint32_t>(127 - 15 - shift) << 23U)
            | (normalized << 13U);
        return std::bit_cast<float>(bits);
    }
    const std::uint32_t bits = sign
        | ((exponent + (127U - 15U)) << 23U)
        | (mantissa << 13U);
    return std::bit_cast<float>(bits);
}

} // namespace

AddResult addWithCarry(
    const std::uint32_t x,
    const std::uint32_t y,
    const bool carry_in
) noexcept {
    const std::uint64_t unsigned_sum = static_cast<std::uint64_t>(x)
        + static_cast<std::uint64_t>(y) + (carry_in ? 1U : 0U);
    const std::uint32_t value = static_cast<std::uint32_t>(unsigned_sum);
    const bool overflow = ((~(x ^ y) & (x ^ value)) & 0x80000000U) != 0;
    return AddResult{
        value,
        (value & 0x80000000U) != 0,
        value == 0,
        (unsigned_sum >> 32U) != 0,
        overflow,
    };
}

ShiftResult shiftC(
    const std::uint32_t value,
    const ShiftType type,
    const std::uint32_t amount,
    const bool old_carry
) noexcept {
    switch (type) {
    case ShiftType::lsl:
        if (amount == 0U) return {value, old_carry};
        if (amount < 32U) return {value << amount, ((value >> (32U - amount)) & 1U) != 0};
        if (amount == 32U) return {0, (value & 1U) != 0};
        return {0, false};
    case ShiftType::lsr:
        if (amount == 0U) return {value, old_carry};
        if (amount < 32U) return {value >> amount, ((value >> (amount - 1U)) & 1U) != 0};
        if (amount == 32U) return {0, (value & 0x80000000U) != 0};
        return {0, false};
    case ShiftType::asr:
        if (amount == 0U) return {value, old_carry};
        if (amount < 32U) {
            const std::uint32_t shifted = value >> amount;
            const std::uint32_t fill = (value & 0x80000000U) != 0
                ? (~std::uint32_t{0} << (32U - amount)) : 0U;
            return {shifted | fill, ((value >> (amount - 1U)) & 1U) != 0};
        }
        return {
            (value & 0x80000000U) != 0 ? 0xffffffffU : 0U,
            (value & 0x80000000U) != 0,
        };
    case ShiftType::ror: {
        if (amount == 0U) return {value, old_carry};
        const std::uint32_t rotation = amount & 31U;
        if (rotation == 0U) return {value, (value & 0x80000000U) != 0};
        const std::uint32_t shifted = (value >> rotation) | (value << (32U - rotation));
        return {shifted, (shifted & 0x80000000U) != 0};
    }
    case ShiftType::rrx:
        return {
            (old_carry ? 0x80000000U : 0U) | (value >> 1U),
            (value & 1U) != 0,
        };
    }
    return {value, old_carry};
}

bool conditionPasses(const Condition condition, const std::uint32_t xpsr) noexcept {
    const bool n = (xpsr & xpsr_n) != 0;
    const bool z = (xpsr & xpsr_z) != 0;
    const bool c = (xpsr & xpsr_c) != 0;
    const bool v = (xpsr & xpsr_v) != 0;
    switch (condition) {
    case Condition::eq: return z;
    case Condition::ne: return !z;
    case Condition::cs: return c;
    case Condition::cc: return !c;
    case Condition::mi: return n;
    case Condition::pl: return !n;
    case Condition::vs: return v;
    case Condition::vc: return !v;
    case Condition::hi: return c && !z;
    case Condition::ls: return !c || z;
    case Condition::ge: return n == v;
    case Condition::lt: return n != v;
    case Condition::gt: return !z && n == v;
    case Condition::le: return z || n != v;
    case Condition::al: return true;
    case Condition::nv: return false;
    }
    return false;
}

std::uint8_t advanceItState(const std::uint8_t it_state) noexcept {
    if ((it_state & 0x07U) == 0U) return 0;
    const std::uint32_t widened = it_state;
    return static_cast<std::uint8_t>((widened & 0xe0U) | ((widened << 1U) & 0x1fU));
}

std::uint16_t divideCycles(const std::uint32_t divisor) noexcept {
    if (divisor == 0U) return 2U;
    const auto leading = static_cast<std::uint32_t>(std::countl_zero(divisor));
    return static_cast<std::uint16_t>(12U - (leading * 10U) / 32U);
}

std::uint16_t takenBranchPenalty(const InstrKind kind) noexcept {
    switch (kind) {
    case InstrKind::cbz:
    case InstrKind::cbnz:
        return 1U;
    default:
        return 2U;
    }
}

std::uint16_t basePipelineCycles(const DecodedInstruction& instruction) noexcept {
    const auto cycles = detail::instructionInfo(instruction.kind).cycles;
    if (cycles != detail::register_list_cycles) return cycles;
    return static_cast<std::uint16_t>(1 + std::popcount(instruction.register_list));
}

StopReason CortexM4::execute(
    const DecodedInstruction& instruction,
    DiagnosticSnapshot& diagnostic
) {
    const auto failInvalid = [&](const std::string_view message) {
        state_.halted = true;
        diagnostic.bus_fault.reset();
        diagnostic.message = message;
        return StopReason::invalid_state;
    };
    const auto failBus = [&](const mem::BusFault& fault, const std::string_view message) {
        diagnostic.bus_fault = fault;
        diagnostic.message = message;
        return fault.reason == mem::BusFaultReason::synchronization_required
            ? StopReason::synchronization_required : StopReason::bus_fault;
    };
    const auto writeAluResult = [&](const std::uint8_t rd, const std::uint32_t value) {
        if (rd == 15U) {
            state_.r[15] = value & ~std::uint32_t{1};
        } else {
            state_.writeRegister(rd, value);
        }
    };
    const auto shiftedOperand = [&]() {
        if (instruction.form == OperandForm::immediate) {
            return ShiftResult{
                instruction.imm,
                instruction.immediate_carry_valid
                    ? instruction.immediate_carry : carryFlag(state_),
            };
        }
        return detail::shiftedRegister(state_, instruction);
    };
    const auto operand2 = [&]() {
        return shiftedOperand().value;
    };
    const bool unaligned_trap = system_ != nullptr
        && (system_->ccr() & (1U << 3U)) != 0U;
    const auto alignmentFault = [&](const std::uint32_t address,
                                    const std::uint32_t mask) -> bool {
        if ((address & mask) == 0U) return false;
        raiseUsageFault(
            cortexm::SystemControl::cfsr_unaligned, state_.currentInstrAddr());
        return true;
    };

    const bool fpu_instruction = detail::isFpRegisterAccess(instruction.kind)
        || instruction.kind == InstrKind::vmrs
        || instruction.kind == InstrKind::vmrs_core
        || instruction.kind == InstrKind::vmsr;
    // CPACR gates CP10/CP11. With no SCB attached (unit tests) the model
    // keeps the permissive interpreter behavior.
    if (fpu_instruction && system_ != nullptr && !system_->fpuAccessAllowed()) {
        raiseUsageFault(cortexm::SystemControl::cfsr_nocp, state_.currentInstrAddr());
        return StopReason::step_complete;
    }

    if (fpu_instruction) {
        // ExecuteFPCheck(): every FPU instruction, including VMRS/VMSR,
        // materializes a pending lazy frame and then claims a new FP context
        // when ASPEN is set and CONTROL.FPCA was clear.
        const bool aspen = system_ == nullptr
            || (system_->fpccr() & cortexm::SystemControl::fpccr_aspen) != 0U;
        if (state_.inHandlerMode() && state_.fp_lazy_active) {
            const mem::AccessContext context{
                mem::AccessType::data_write, state_.currentInstrAddr(), true
            };
            for (std::uint32_t index = 0U; index < 16U; ++index) {
                auto written = memory_.write32(
                    state_.fp_lazy_base + index * 4U,
                    std::bit_cast<std::uint32_t>(state_.s[index]), context
                );
                if (!written) {
                    return failBus(
                        written.fault(), "unable to stack floating-point exception frame"
                    );
                }
            }
            auto fpscr_written =
                memory_.write32(state_.fp_lazy_base + 64U, state_.fpscr, context);
            if (!fpscr_written) {
                return failBus(fpscr_written.fault(), "unable to stack FPSCR");
            }
            auto reserved_written =
                memory_.write32(state_.fp_lazy_base + 68U, 0U, context);
            if (!reserved_written) {
                return failBus(
                    reserved_written.fault(),
                    "unable to stack floating-point reserved word"
                );
            }
            state_.fp_lazy_active = false;
            if (system_ != nullptr) system_->setLspact(false);
        }
        if (aspen) {
            if ((state_.control & 4U) == 0U && system_ != nullptr) {
                // New FP context: FPSCR[26:22] (AHP, DN, FZ, RMode) comes from
                // FPDSCR.
                state_.fpscr = (state_.fpscr & ~(0x1fU << 22U))
                    | (system_->fpdcsr() & (0x1fU << 22U));
                system_->setFpccrThread(state_.inHandlerMode());
            }
            state_.control |= 4U;
        }
    }

    switch (instruction.kind) {
    case InstrKind::mov: {
        const ShiftResult shifted = shiftedOperand();
        const std::uint32_t value = shifted.value;
        if (instruction.rd == 15U) {
            if (!state_.branchWritePc(value)) return failInvalid("MOV to PC selected non-Thumb state");
        } else {
            state_.writeRegister(instruction.rd, value);
        }
        if (instruction.set_flags) setNzc(state_, value, shifted.carry);
        return StopReason::step_complete;
    }
    case InstrKind::movw:
        state_.writeRegister(instruction.rd, instruction.imm);
        return StopReason::step_complete;
    case InstrKind::movt: {
        const std::uint32_t value = (state_.readRegister(instruction.rd) & 0x0000ffffU)
            | (instruction.imm << 16U);
        state_.writeRegister(instruction.rd, value);
        return StopReason::step_complete;
    }
    case InstrKind::add:
    case InstrKind::adc:
    case InstrKind::sub:
    case InstrKind::sbc: {
        std::uint32_t left = state_.readRegister(instruction.rn);
        if (instruction.rn == 15U && instruction.form == OperandForm::immediate) {
            left &= ~std::uint32_t{3};
        }
        const std::uint32_t right = operand2();
        const bool subtract = instruction.kind == InstrKind::sub || instruction.kind == InstrKind::sbc;
        const bool carry_in = instruction.kind == InstrKind::adc
            ? carryFlag(state_) : instruction.kind == InstrKind::sbc ? carryFlag(state_) : subtract;
        const AddResult result = addWithCarry(left, subtract ? ~right : right, carry_in);
        writeAluResult(instruction.rd, result.value);
        if (instruction.set_flags) setNzcv(state_, result);
        return StopReason::step_complete;
    }
    case InstrKind::rsb: {
        const std::uint32_t left = instruction.form == OperandForm::immediate
            ? instruction.imm : instruction.is_32bit ? operand2() : 0U;
        const std::uint32_t right = instruction.form == OperandForm::immediate
            ? state_.readRegister(instruction.rn)
            : instruction.is_32bit ? state_.readRegister(instruction.rn)
                                   : state_.readRegister(instruction.rm);
        const AddResult result = addWithCarry(left, ~right, true);
        state_.writeRegister(instruction.rd, result.value);
        if (instruction.set_flags) setNzcv(state_, result);
        return StopReason::step_complete;
    }
    case InstrKind::cmp:
    case InstrKind::cmn: {
        const std::uint32_t left = state_.readRegister(instruction.rn);
        const std::uint32_t right = operand2();
        const AddResult result = instruction.kind == InstrKind::cmp
            ? addWithCarry(left, ~right, true) : addWithCarry(left, right, false);
        setNzcv(state_, result);
        return StopReason::step_complete;
    }
    case InstrKind::tst: {
        const ShiftResult shifted = shiftedOperand();
        const std::uint32_t value = state_.readRegister(instruction.rn) & shifted.value;
        setNzc(state_, value, shifted.carry);
        return StopReason::step_complete;
    }
    case InstrKind::teq: {
        const ShiftResult shifted = shiftedOperand();
        const std::uint32_t value = state_.readRegister(instruction.rn) ^ shifted.value;
        setNzc(state_, value, shifted.carry);
        return StopReason::step_complete;
    }
    case InstrKind::and_:
    case InstrKind::orr:
    case InstrKind::eor:
    case InstrKind::bic:
    case InstrKind::mvn:
    case InstrKind::orn: {
        const std::uint32_t left = state_.readRegister(instruction.rn);
        const ShiftResult shifted = shiftedOperand();
        const auto value = detail::logicResult(instruction.kind, left, shifted.value);
        state_.writeRegister(instruction.rd, value);
        if (instruction.set_flags) setNzc(state_, value, shifted.carry);
        return StopReason::step_complete;
    }
    case InstrKind::mul: {
        const std::uint64_t product = static_cast<std::uint64_t>(state_.readRegister(instruction.rn))
            * state_.readRegister(instruction.rm);
        const std::uint32_t value = static_cast<std::uint32_t>(product);
        state_.writeRegister(instruction.rd, value);
        if (instruction.set_flags) setNz(state_, value);
        return StopReason::step_complete;
    }
    case InstrKind::mla:
    case InstrKind::mls:
        detail::multiplyAccumulate(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::umull:
        detail::multiplyWide(state_, instruction, false);
        return StopReason::step_complete;
    case InstrKind::smull:
        detail::multiplyWide(state_, instruction, true);
        return StopReason::step_complete;
    case InstrKind::smlal:
        detail::multiplyLongAccumulate(state_, instruction, true);
        return StopReason::step_complete;
    case InstrKind::umlal:
        detail::multiplyLongAccumulate(state_, instruction, false);
        return StopReason::step_complete;
    case InstrKind::udiv:
    case InstrKind::sdiv:
        if (system_ != nullptr && (system_->ccr() & (1U << 4U)) != 0U
            && state_.readRegister(instruction.rm) == 0U) {
            raiseUsageFault(
                cortexm::SystemControl::cfsr_divbyzero, state_.currentInstrAddr());
            return StopReason::step_complete;
        }
        detail::divide(state_, instruction, instruction.kind == InstrKind::sdiv);
        return StopReason::step_complete;
    case InstrKind::uadd8:
        detail::addPackedBytes(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::sel:
        detail::selectPackedBytes(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::sadd8:
    case InstrKind::sadd16:
    case InstrKind::ssub8:
    case InstrKind::ssub16:
    case InstrKind::uadd16:
    case InstrKind::usub8:
    case InstrKind::usub16:
    case InstrKind::sasx:
    case InstrKind::ssax:
    case InstrKind::uasx:
    case InstrKind::usax:
        detail::parallelAddSubtract(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::qadd:
    case InstrKind::qsub:
    case InstrKind::qdadd:
    case InstrKind::qdsub:
        detail::saturatedAddSubtract(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::usad8:
    case InstrKind::usada8: {
        const auto sum = detail::sumAbsoluteDifferences(
            state_.readRegister(instruction.rn), state_.readRegister(instruction.rm));
        const std::uint32_t addend = instruction.kind == InstrKind::usada8
            ? state_.readRegister(instruction.ra) : 0U;
        state_.writeRegister(instruction.rd, addend + sum);
        return StopReason::step_complete;
    }
    case InstrKind::ssat:
    case InstrKind::usat:
        detail::saturateRegister(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::ssat16:
    case InstrKind::usat16:
        detail::saturateRegister16(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::dsp_parallel:
        detail::parallelSaturatingHalving(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::dsp_multiply:
        detail::dspMultiply(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::dsp_long_multiply:
        detail::dspLongMultiply(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::extend_accumulate:
        detail::extendAccumulate(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::pkh:
        detail::packHalfwords(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::clz:
        state_.writeRegister(
            instruction.rd,
            static_cast<std::uint32_t>(std::countl_zero(state_.readRegister(instruction.rm)))
        );
        return StopReason::step_complete;
    case InstrKind::bfc:
        detail::clearBitfield(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::bfi:
        detail::insertBitfield(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::ubfx:
        detail::extractBitfield(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::sbfx:
        detail::signExtractBitfield(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::rbit:
        state_.writeRegister(instruction.rd,
            detail::reverseBits(state_.readRegister(instruction.rm)));
        return StopReason::step_complete;
    case InstrKind::uxtb:
    case InstrKind::uxth:
    case InstrKind::sxtb:
    case InstrKind::sxth:
        detail::extendRegister(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::rev:
    case InstrKind::rev16:
    case InstrKind::revsh:
        detail::reverseRegister(state_, instruction);
        return StopReason::step_complete;
    case InstrKind::lsl:
    case InstrKind::lsr:
    case InstrKind::asr:
    case InstrKind::ror:
    case InstrKind::rrx: {
        const ShiftResult result = detail::shiftInstruction(state_, instruction);
        state_.writeRegister(instruction.rd, result.value);
        if (instruction.set_flags) setNzc(state_, result.value, result.carry);
        return StopReason::step_complete;
    }
    case InstrKind::ldrex: {
        const std::uint32_t address = state_.readRegister(instruction.rn) + instruction.imm;
        const std::uint32_t width = instruction.access_width;
        if ((width == 4U && (address & 3U) != 0U)
            || (width == 2U && (address & 1U) != 0U)) {
            raiseUsageFault(
                cortexm::SystemControl::cfsr_unaligned, state_.currentInstrAddr());
            return StopReason::step_complete;
        }
        const mem::AccessContext context{
            mem::AccessType::data_read, state_.currentInstrAddr(), true
        };
        std::uint32_t value = 0U;
        if (width == 1U) {
            const auto loaded = memory_.read8(address, context);
            if (!loaded) return failBus(loaded.fault(), "exclusive byte load failed");
            value = loaded.value();
        } else if (width == 2U) {
            const auto loaded = memory_.read16(address, context);
            if (!loaded) return failBus(loaded.fault(), "exclusive halfword load failed");
            value = loaded.value();
        } else {
            const auto loaded = memory_.read32(address, context);
            if (!loaded) return failBus(loaded.fault(), "exclusive word load failed");
            value = loaded.value();
        }
        state_.exclusive_valid = true;
        state_.exclusive_address = address;
        state_.exclusive_size = static_cast<std::uint8_t>(width);
        state_.writeRegister(instruction.rd, value);
        return StopReason::step_complete;
    }
    case InstrKind::strex: {
        const std::uint32_t address = state_.readRegister(instruction.rn) + instruction.imm;
        const std::uint32_t width = instruction.access_width;
        if ((width == 4U && (address & 3U) != 0U)
            || (width == 2U && (address & 1U) != 0U)) {
            raiseUsageFault(
                cortexm::SystemControl::cfsr_unaligned, state_.currentInstrAddr());
            return StopReason::step_complete;
        }
        const mem::AccessContext context{
            mem::AccessType::data_write, state_.currentInstrAddr(), true
        };
        const bool success = state_.exclusive_valid
            && state_.exclusive_address == address
            && state_.exclusive_size == width;
        if (success) {
            const std::uint32_t value = state_.readRegister(instruction.rm);
            if (width == 1U) {
                const auto stored = memory_.write8(
                    address, static_cast<std::uint8_t>(value), context);
                if (!stored) return failBus(stored.fault(), "exclusive byte store failed");
            } else if (width == 2U) {
                const auto stored = memory_.write16(
                    address, static_cast<std::uint16_t>(value), context);
                if (!stored) return failBus(stored.fault(), "exclusive halfword store failed");
            } else {
                const auto stored = memory_.write32(address, value, context);
                if (!stored) return failBus(stored.fault(), "exclusive word store failed");
            }
        }
        state_.exclusive_valid = false;
        state_.writeRegister(instruction.rd, success ? 0U : 1U);
        return StopReason::step_complete;
    }
    case InstrKind::clrex:
        state_.exclusive_valid = false;
        return StopReason::step_complete;
    case InstrKind::ldr: {
        const auto [address, writeback] = detail::singleTransferAddress(state_, instruction);
        if (unaligned_trap && alignmentFault(address, 3U)) {
            return StopReason::step_complete;
        }
        const mem::AccessContext context{
            mem::AccessType::data_read, state_.currentInstrAddr(), true
        };
        const auto result = memory_.read32(address, context);
        if (!result) return failBus(result.fault(), "word load failed");
        if (instruction.rd == 15U) {
            // Interrupt epilogues may restore EXC_RETURN with LDR PC rather
            // than BX/POP. Pend the return before the scheduler unpacks the
            // exception frame, retaining this instruction's base writeback.
            if (isReservedExceptionReturn(result.value())) {
                raiseUsageFault(
                    cortexm::SystemControl::cfsr_invpc, state_.currentInstrAddr());
                return StopReason::step_complete;
            }
            if (isExceptionReturn(result.value())) {
                state_.pending_exc_return = result.value();
            } else if (!state_.branchWritePc(result.value())) {
                return failInvalid("load to PC selected non-Thumb state");
            }
        } else {
            state_.writeRegister(instruction.rd, result.value());
        }
        if (instruction.writeback) {
            state_.writeRegister(instruction.rn, writeback);
        }
        return StopReason::step_complete;
    }
    case InstrKind::str:
    case InstrKind::ldrb:
    case InstrKind::strb:
    case InstrKind::ldrh:
    case InstrKind::strh:
    case InstrKind::ldrsb:
    case InstrKind::ldrsh: {
        const auto [address, writeback] = detail::singleTransferAddress(state_, instruction);
        const bool halfword = instruction.kind == InstrKind::ldrh
            || instruction.kind == InstrKind::strh
            || instruction.kind == InstrKind::ldrsh;
        if (unaligned_trap && halfword && alignmentFault(address, 1U)) {
            return StopReason::step_complete;
        }
        const mem::AccessContext context{
            isStore(instruction.kind) ? mem::AccessType::data_write : mem::AccessType::data_read,
            state_.currentInstrAddr(), true,
        };

        if (isStore(instruction.kind)) {
            const std::uint32_t value = state_.readRegister(instruction.rd);
            if (instruction.kind == InstrKind::str) {
                const auto result = memory_.write32(address, value, context);
                if (!result) return failBus(result.fault(), "word store failed");
            } else if (instruction.kind == InstrKind::strb) {
                const auto result = memory_.write8(address, static_cast<std::uint8_t>(value), context);
                if (!result) return failBus(result.fault(), "byte store failed");
            } else {
                const auto result = memory_.write16(address, static_cast<std::uint16_t>(value), context);
                if (!result) return failBus(result.fault(), "halfword store failed");
            }
        } else {
            std::uint32_t value = 0;
            if (instruction.kind == InstrKind::ldrb
                || instruction.kind == InstrKind::ldrsb) {
                const auto result = memory_.read8(address, context);
                if (!result) return failBus(result.fault(), "byte load failed");
                value = result.value();
                if (instruction.kind == InstrKind::ldrsb && (value & 0x80U) != 0) value |= 0xffffff00U;
            } else {
                const auto result = memory_.read16(address, context);
                if (!result) return failBus(result.fault(), "halfword load failed");
                value = result.value();
                if (instruction.kind == InstrKind::ldrsh && (value & 0x8000U) != 0) value |= 0xffff0000U;
            }

            if (instruction.rd == 15U) {
                if (!state_.branchWritePc(value)) return failInvalid("load to PC selected non-Thumb state");
            } else {
                state_.writeRegister(instruction.rd, value);
            }
        }
        if (instruction.writeback) state_.writeRegister(instruction.rn, writeback);
        return StopReason::step_complete;
    }
    case InstrKind::ldrd:
    case InstrKind::strd: {
        const bool load = instruction.kind == InstrKind::ldrd;
        const std::uint32_t base = instruction.form == OperandForm::literal
            ? (state_.architecturalPcForRead() & ~std::uint32_t{3})
            : state_.readRegister(instruction.rn);
        const auto [address, writeback] =
            detail::indexedAddress(instruction, base, instruction.imm);
        // A3.2.1: LDRD/STRD always require word alignment, independent of
        // CCR.UNALIGN_TRP.
        if (alignmentFault(address, 3U)) return StopReason::step_complete;
        const mem::AccessContext context{
            load ? mem::AccessType::data_read : mem::AccessType::data_write,
            state_.currentInstrAddr(), true,
        };
        if (load) {
            const auto first = memory_.read32(address, context);
            if (!first) return failBus(first.fault(), "first doubleword load failed");
            const auto second = memory_.read32(address + 4U, context);
            if (!second) return failBus(second.fault(), "second doubleword load failed");
            state_.writeRegister(instruction.rd, first.value());
            state_.writeRegister(instruction.ra, second.value());
        } else {
            const auto first = memory_.write32(
                address, state_.readRegister(instruction.rd), context
            );
            if (!first) return failBus(first.fault(), "first doubleword store failed");
            const auto second = memory_.write32(
                address + 4U, state_.readRegister(instruction.ra), context
            );
            if (!second) return failBus(second.fault(), "second doubleword store failed");
        }
        if (instruction.writeback) state_.writeRegister(instruction.rn, writeback);
        return StopReason::step_complete;
    }
    case InstrKind::push:
    case InstrKind::pop:
    case InstrKind::ldm:
    case InstrKind::stm: {
        const bool load = instruction.kind == InstrKind::pop || instruction.kind == InstrKind::ldm;
        const std::uint32_t count = static_cast<std::uint32_t>(std::popcount(instruction.register_list));
        const auto [start, writeback] = detail::registerListAddress(state_, instruction, count);
        // A3.2.1: LDM/STM/PUSH/POP require word alignment.
        if (alignmentFault(start, 3U)) return StopReason::step_complete;
        const mem::AccessContext context{
            load ? mem::AccessType::data_read : mem::AccessType::data_write,
            state_.currentInstrAddr(), true,
        };
        std::array<std::uint32_t, 16> loaded{};
        std::uint32_t address = start;
        for (std::uint8_t reg = 0; reg < 16U; ++reg) {
            if ((instruction.register_list & (std::uint16_t{1} << reg)) == 0U) continue;
            if (load) {
                const auto value = memory_.read32(address, context);
                if (!value) return failBus(value.fault(), "multiple-register load failed");
                loaded[reg] = value.value();
            } else {
                const auto stored = memory_.write32(address, state_.readRegister(reg), context);
                if (!stored) return failBus(stored.fault(), "multiple-register store failed");
            }
            address += 4U;
        }

        if (load) {
            for (std::uint8_t reg = 0; reg < 15U; ++reg) {
                if ((instruction.register_list & (std::uint16_t{1} << reg)) != 0U) {
                    state_.writeRegister(reg, loaded[reg]);
                }
            }
        }
        if (instruction.writeback) state_.writeRegister(instruction.rn, writeback);
        if (load && (instruction.register_list & (std::uint16_t{1} << 15U)) != 0U) {
            if (isReservedExceptionReturn(loaded[15])) {
                raiseUsageFault(
                    cortexm::SystemControl::cfsr_invpc, state_.currentInstrAddr());
                return StopReason::step_complete;
            }
            if (isExceptionReturn(loaded[15])) {
                state_.pending_exc_return = loaded[15];
            } else if (!state_.branchWritePc(loaded[15])) {
                return failInvalid("POP/LDM selected non-Thumb state");
            }
        }
        return StopReason::step_complete;
    }
    case InstrKind::b:
        state_.r[15] = branchTarget(state_, instruction.branch_offset) & ~std::uint32_t{1};
        return StopReason::step_complete;
    case InstrKind::bl:
        state_.r[14] = state_.r[15] | 1U;
        state_.r[15] = branchTarget(state_, instruction.branch_offset) & ~std::uint32_t{1};
        return StopReason::step_complete;
    case InstrKind::bx:
    case InstrKind::blx: {
        const bool immediate = instruction.kind == InstrKind::blx
            && instruction.form == OperandForm::immediate;
        const std::uint32_t target = immediate
            ? (branchTarget(state_, instruction.branch_offset) | 1U)
            : state_.readRegister(instruction.rm);
        if (instruction.kind == InstrKind::blx) state_.r[14] = state_.r[15] | 1U;
        if (instruction.kind == InstrKind::bx && isReservedExceptionReturn(target)) {
            raiseUsageFault(
                cortexm::SystemControl::cfsr_invpc, state_.currentInstrAddr());
            return StopReason::step_complete;
        }
        if (instruction.kind == InstrKind::bx && isExceptionReturn(target)) {
            state_.pending_exc_return = target;
            return StopReason::step_complete;
        }
        if (!state_.branchWritePc(target)) return failInvalid("branch exchange selected non-Thumb state");
        return StopReason::step_complete;
    }
    case InstrKind::tbb:
    case InstrKind::tbh: {
        const std::uint32_t base = state_.readRegister(instruction.rn);
        const std::uint32_t offset = state_.readRegister(instruction.rm);
        const std::uint32_t address = base
            + (instruction.kind == InstrKind::tbh ? offset * 2U : offset);
        if (instruction.kind == InstrKind::tbh && unaligned_trap
            && alignmentFault(address, 1U)) {
            return StopReason::step_complete;
        }
        const mem::AccessContext context{
            mem::AccessType::data_read, state_.currentInstrAddr(), true
        };
        std::uint32_t entry = 0U;
        if (instruction.kind == InstrKind::tbb) {
            const auto loaded = memory_.read8(address, context);
            if (!loaded) return failBus(loaded.fault(), "TBB table byte load failed");
            entry = loaded.value();
        } else {
            const auto loaded = memory_.read16(address, context);
            if (!loaded) return failBus(loaded.fault(), "TBH table halfword load failed");
            entry = loaded.value();
        }
        state_.r[15] = state_.architecturalPcForRead() + entry * 2U;
        return StopReason::step_complete;
    }
    case InstrKind::cbz:
    case InstrKind::cbnz: {
        const bool zero = state_.readRegister(instruction.rn) == 0U;
        const bool take = instruction.kind == InstrKind::cbz ? zero : !zero;
        if (take) {
            state_.r[15] = state_.architecturalPcForRead() + instruction.imm;
            state_.r[15] &= ~std::uint32_t{1};
        }
        return StopReason::step_complete;
    }
    case InstrKind::vldr:
    case InstrKind::vstr: {
        const bool load = instruction.kind == InstrKind::vldr;
        const std::uint32_t base = instruction.rn == 15U
            ? state_.architecturalPcForRead() & ~std::uint32_t{3}
            : state_.readRegister(instruction.rn);
        const std::uint32_t address = instruction.add
            ? base + instruction.imm : base - instruction.imm;
        // A3.2.1: VLDR/VSTR always require word alignment.
        if (alignmentFault(address, 3U)) return StopReason::step_complete;
        const std::uint32_t words = instruction.fp_double ? 2U : 1U;
        const mem::AccessContext context{
            load ? mem::AccessType::data_read : mem::AccessType::data_write,
            state_.currentInstrAddr(), true,
        };
        for (std::uint32_t word = 0; word < words; ++word) {
            const auto fp_register = static_cast<std::size_t>(instruction.rd) + word;
            if (load) {
                const auto value = memory_.read32(address + word * 4U, context);
                if (!value) return failBus(value.fault(), "VFP scalar load failed");
                state_.s[fp_register] = std::bit_cast<float>(value.value());
            } else {
                const auto stored = memory_.write32(
                    address + word * 4U,
                    std::bit_cast<std::uint32_t>(state_.s[fp_register]), context
                );
                if (!stored) return failBus(stored.fault(), "VFP scalar store failed");
            }
        }
        return StopReason::step_complete;
    }
    case InstrKind::vmov_core_to_single:
        state_.s[instruction.rd] = std::bit_cast<float>(state_.readRegister(instruction.rn));
        return StopReason::step_complete;
    case InstrKind::vmov_single_to_core:
        state_.writeRegister(
            instruction.rd, std::bit_cast<std::uint32_t>(state_.s[instruction.rn])
        );
        return StopReason::step_complete;
    case InstrKind::vmov_single:
        state_.s[instruction.rd] = state_.s[instruction.rm];
        return StopReason::step_complete;
    case InstrKind::vmov_immediate:
        state_.s[instruction.rd] = std::bit_cast<float>(instruction.imm);
        return StopReason::step_complete;
    case InstrKind::vmov_core_pair_to_fp:
        state_.s[instruction.rd] = std::bit_cast<float>(state_.readRegister(instruction.rn));
        state_.s[instruction.rd + 1U] = std::bit_cast<float>(state_.readRegister(instruction.ra));
        return StopReason::step_complete;
    case InstrKind::vmov_fp_to_core_pair:
        state_.writeRegister(instruction.rn,
            std::bit_cast<std::uint32_t>(state_.s[instruction.rd]));
        state_.writeRegister(instruction.ra,
            std::bit_cast<std::uint32_t>(state_.s[instruction.rd + 1U]));
        return StopReason::step_complete;
    case InstrKind::vcvtb_f32_f16:
    case InstrKind::vcvtt_f32_f16: {
        const std::uint32_t source =
            std::bit_cast<std::uint32_t>(state_.s[instruction.rm]);
        const std::uint16_t half = static_cast<std::uint16_t>(
            instruction.fp_exact ? (source >> 16U) : (source & 0xffffU));
        state_.s[instruction.rd] = halfBitsToFloat(half);
        return StopReason::step_complete;
    }
    case InstrKind::vcvtb_f16_f32:
    case InstrKind::vcvtt_f16_f32: {
        std::uint32_t flags = 0U;
        const std::uint16_t half = floatToHalfBits(state_.s[instruction.rm], flags);
        std::uint32_t destination =
            std::bit_cast<std::uint32_t>(state_.s[instruction.rd]);
        if (instruction.fp_exact) {
            destination = (destination & 0x0000ffffU)
                | (static_cast<std::uint32_t>(half) << 16U);
        } else {
            destination = (destination & 0xffff0000U) | half;
        }
        state_.s[instruction.rd] = std::bit_cast<float>(destination);
        state_.fpscr |= flags;
        return StopReason::step_complete;
    }
    case InstrKind::vcvt_f32_s32: {
        const std::int32_t value = std::bit_cast<std::int32_t>(
            std::bit_cast<std::uint32_t>(state_.s[instruction.rm])
        );
        const float converted = evaluateFloatRoundNearest(state_, [value] {
            return static_cast<float>(value);
        });
        // Host fenv may hoist conversions across feclearexcept under the
        // default FP model, so record integer-conversion inexactness exactly.
        if (static_cast<double>(converted) != static_cast<double>(value)) {
            state_.fpscr |= fpscr::ixc;
        }
        state_.s[instruction.rd] = converted;
        return StopReason::step_complete;
    }
    case InstrKind::vcvt_f32_u32: {
        const std::uint32_t value = std::bit_cast<std::uint32_t>(state_.s[instruction.rm]);
        const float converted = evaluateFloatRoundNearest(state_, [value] {
            return static_cast<float>(value);
        });
        if (static_cast<double>(converted) != static_cast<double>(value)) {
            state_.fpscr |= fpscr::ixc;
        }
        state_.s[instruction.rd] = converted;
        return StopReason::step_complete;
    }
    case InstrKind::vcvt_s32_f32: {
        std::uint32_t flags = 0U;
        const std::uint32_t bits = floatToSignedIntegerBits(
            state_.s[instruction.rm], state_.fpscr, false, flags);
        state_.fpscr |= flags;
        state_.s[instruction.rd] = std::bit_cast<float>(bits);
        return StopReason::step_complete;
    }
    case InstrKind::vcvt_u32_f32: {
        std::uint32_t flags = 0U;
        const std::uint32_t bits = floatToUnsignedIntegerBits(
            state_.s[instruction.rm], state_.fpscr, false, flags);
        state_.fpscr |= flags;
        state_.s[instruction.rd] = std::bit_cast<float>(bits);
        return StopReason::step_complete;
    }
    case InstrKind::vcvtr_s32_f32: {
        std::uint32_t flags = 0U;
        const std::uint32_t bits = floatToSignedIntegerBits(
            state_.s[instruction.rm], state_.fpscr, true, flags);
        state_.fpscr |= flags;
        state_.s[instruction.rd] = std::bit_cast<float>(bits);
        return StopReason::step_complete;
    }
    case InstrKind::vcvtr_u32_f32: {
        std::uint32_t flags = 0U;
        const std::uint32_t bits = floatToUnsignedIntegerBits(
            state_.s[instruction.rm], state_.fpscr, true, flags);
        state_.fpscr |= flags;
        state_.s[instruction.rd] = std::bit_cast<float>(bits);
        return StopReason::step_complete;
    }
    case InstrKind::vadd:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return state_.s[instruction.rn] + state_.s[instruction.rm];
        });
        return StopReason::step_complete;
    case InstrKind::vsub:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return state_.s[instruction.rn] - state_.s[instruction.rm];
        });
        return StopReason::step_complete;
    case InstrKind::vmul:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return state_.s[instruction.rn] * state_.s[instruction.rm];
        });
        return StopReason::step_complete;
    case InstrKind::vnmul:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return -(state_.s[instruction.rn] * state_.s[instruction.rm]);
        });
        return StopReason::step_complete;
    case InstrKind::vdiv:
        if (state_.s[instruction.rm] == 0.0F) {
            if (state_.s[instruction.rn] == 0.0F
                || std::isnan(state_.s[instruction.rn])) {
                state_.fpscr |= fpscr::ioc;
            } else {
                state_.fpscr |= fpscr::dzc;
            }
        } else if (std::isinf(state_.s[instruction.rn])
            && std::isinf(state_.s[instruction.rm])) {
            state_.fpscr |= fpscr::ioc;
        }
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return state_.s[instruction.rn] / state_.s[instruction.rm];
        });
        return StopReason::step_complete;
    case InstrKind::vfma:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return std::fma(state_.s[instruction.rn], state_.s[instruction.rm],
                state_.s[instruction.rd]);
        });
        return StopReason::step_complete;
    case InstrKind::vfms:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return std::fma(-state_.s[instruction.rn], state_.s[instruction.rm],
                state_.s[instruction.rd]);
        });
        return StopReason::step_complete;
    case InstrKind::vfnma:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return std::fma(state_.s[instruction.rn], state_.s[instruction.rm],
                -state_.s[instruction.rd]);
        });
        return StopReason::step_complete;
    case InstrKind::vfnms:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return std::fma(-state_.s[instruction.rn], state_.s[instruction.rm],
                -state_.s[instruction.rd]);
        });
        return StopReason::step_complete;
    case InstrKind::vneg:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return -state_.s[instruction.rm];
        });
        return StopReason::step_complete;
    case InstrKind::vabs:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return std::fabs(state_.s[instruction.rm]);
        });
        return StopReason::step_complete;
    case InstrKind::vsqrt:
        state_.s[instruction.rd] = evaluateFloat(state_, [this, &instruction] {
            return std::sqrt(state_.s[instruction.rm]);
        });
        return StopReason::step_complete;
    case InstrKind::vcmp: {
        const float left = state_.s[instruction.rn];
        const float right = instruction.form == OperandForm::immediate
            ? 0.0F : state_.s[instruction.rm];
        state_.fpscr &= 0x0fffffffU;
        const auto signaling_nan = [](const float value) {
            if (!std::isnan(value)) return false;
            return (std::bit_cast<std::uint32_t>(value) & 0x00400000U) == 0U;
        };
        if (std::isnan(left) || std::isnan(right)) {
            state_.fpscr |= xpsr_c | xpsr_v;
            // VCMP (signaling compare) raises IOC for a signaling NaN;
            // VCMPE (quiet compare) raises IOC for any NaN operand.
            if (instruction.fp_exact || signaling_nan(left) || signaling_nan(right)) {
                state_.fpscr |= fpscr::ioc;
            }
        } else if (left == right) {
            state_.fpscr |= xpsr_z | xpsr_c;
        } else if (left < right) {
            state_.fpscr |= xpsr_n;
        } else {
            state_.fpscr |= xpsr_c;
        }
        return StopReason::step_complete;
    }
    case InstrKind::vmrs:
        state_.xpsr = (state_.xpsr & ~(xpsr_n | xpsr_z | xpsr_c | xpsr_v))
            | (state_.fpscr & (xpsr_n | xpsr_z | xpsr_c | xpsr_v));
        return StopReason::step_complete;
    case InstrKind::vmrs_core:
        state_.writeRegister(instruction.rd, state_.fpscr);
        return StopReason::step_complete;
    case InstrKind::vmsr:
        state_.fpscr = state_.readRegister(instruction.rn);
        return StopReason::step_complete;
    case InstrKind::vstm:
    case InstrKind::vldm: {
        const bool load = instruction.kind == InstrKind::vldm;
        const std::uint32_t count = instruction.imm;
        const std::uint32_t original_base = state_.readRegister(instruction.rn);
        const bool decrement_before = !instruction.add && instruction.index;
        const std::uint32_t start = decrement_before
            ? original_base - count * 4U : original_base;
        // A3.2.1: VLDM/VSTM/VPUSH/VPOP always require word alignment.
        if (alignmentFault(start, 3U)) return StopReason::step_complete;
        const mem::AccessContext context{
            load ? mem::AccessType::data_read : mem::AccessType::data_write,
            state_.currentInstrAddr(), true,
        };
        std::uint32_t address = start;
        for (std::uint32_t offset = 0; offset < count; ++offset) {
            const auto fp_register = static_cast<std::size_t>(instruction.rd) + offset;
            if (load) {
                const auto value = memory_.read32(address, context);
                if (!value) return failBus(value.fault(), "VFP multiple load failed");
                state_.s[fp_register] = std::bit_cast<float>(value.value());
            } else {
                const auto stored = memory_.write32(
                    address, std::bit_cast<std::uint32_t>(state_.s[fp_register]), context
                );
                if (!stored) return failBus(stored.fault(), "VFP multiple store failed");
            }
            address += 4U;
        }
        if (instruction.writeback) {
            state_.writeRegister(
                instruction.rn,
                decrement_before ? start : original_base + count * 4U
            );
        }
        return StopReason::step_complete;
    }
    case InstrKind::mrs: {
        std::uint32_t value = 0U;
        const std::uint32_t apsr = state_.xpsr & (xpsr_n | xpsr_z | xpsr_c | xpsr_v
            | xpsr_q | xpsr_ge_mask);
        const std::uint32_t epsr = state_.xpsr & (xpsr_t | xpsr_it_mask);
        switch (instruction.imm) {
        case 0U: value = apsr; break;
        case 1U: value = apsr | state_.ipsr(); break;
        case 2U: value = apsr | epsr; break;
        case 3U: value = state_.xpsr; break;
        case 5U: value = state_.ipsr(); break;
        case 6U: value = epsr; break;
        case 7U: value = state_.ipsr() | epsr; break;
        case 8U: value = state_.msp; break;
        case 9U: value = state_.psp; break;
        case 16U: value = state_.primask & 1U; break;
        case 17U:
        case 18U: value = state_.basepri & 0xf0U; break;
        case 19U: value = state_.faultmask & 1U; break;
        case 20U: value = state_.control & 0x7U; break;
        default:
            diagnostic.bus_fault.reset();
            diagnostic.message = "unsupported MRS special register";
            return StopReason::undefined_instruction;
        }
        state_.writeRegister(instruction.rd, value);
        return StopReason::step_complete;
    }
    case InstrKind::msr: {
        const std::uint32_t value = state_.readRegister(instruction.rn);
        switch (instruction.imm) {
        case 0U:
        case 1U:
        case 2U:
        case 3U: {
            // MSR APSR/IAPSR/EAPSR/XPSR: only the APSR flag bytes selected by
            // the mask field are writable; EPSR.T/IT are not writable.
            std::uint32_t writable = 0U;
            if ((instruction.msr_mask & 2U) != 0U) writable |= 0xff000000U;
            if ((instruction.msr_mask & 1U) != 0U) writable |= 0x0000ff00U;
            writable &= ~(xpsr_t | xpsr_it_mask);
            state_.xpsr = (state_.xpsr & ~writable) | (value & writable);
            break;
        }
        case 5U:
        case 6U:
        case 7U:
            // IPSR/EPSR/IEPSR are read-only through MSR.
            break;
        case 8U:
            state_.msp = value & ~std::uint32_t{3};
            if (&state_.activeSp() == &state_.msp) state_.r[13] = state_.msp;
            break;
        case 9U:
            state_.psp = value & ~std::uint32_t{3};
            if (&state_.activeSp() == &state_.psp) state_.r[13] = state_.psp;
            break;
        case 16U: state_.primask = value & 1U; break;
        case 17U: state_.basepri = value & 0xf0U; break;
        case 18U: {
            const std::uint32_t requested = value & 0xf0U;
            if (requested != 0U && (state_.basepri == 0U || requested < state_.basepri)) {
                state_.basepri = requested;
            }
            break;
        }
        case 19U:
            // FAULTMASK can only be set when execution priority is >= 0
            // (not in NMI or HardFault).
            if ((value & 1U) == 0U || (state_.ipsr() != 2U && state_.ipsr() != 3U)) {
                state_.faultmask = value & 1U;
            }
            break;
        case 20U: state_.control = value & 0x7U; break;
        default:
            diagnostic.bus_fault.reset();
            diagnostic.message = "unsupported MSR special register";
            return StopReason::undefined_instruction;
        }
        return StopReason::step_complete;
    }
    case InstrKind::cps:
        if ((instruction.imm & 0x2U) != 0U) state_.primask = instruction.add ? 0U : 1U;
        if ((instruction.imm & 0x1U) != 0U) {
            if (instruction.add
                || (state_.ipsr() != 2U && state_.ipsr() != 3U)) {
                state_.faultmask = instruction.add ? 0U : 1U;
            }
        }
        return StopReason::step_complete;
    case InstrKind::svc:
        state_.pending_exception = 11U;
        return StopReason::step_complete;
    case InstrKind::it:
        if (inItBlock(state_.it_state)) return failInvalid("nested IT block is invalid");
        state_.setItState(static_cast<std::uint8_t>(instruction.imm));
        return StopReason::step_complete;
    case InstrKind::nop:
    case InstrKind::dmb:
    case InstrKind::dsb:
    case InstrKind::isb:
    case InstrKind::wfi:
        return StopReason::step_complete;
    case InstrKind::sev:
        state_.event_register = true;
        return StopReason::step_complete;
    case InstrKind::wfe: {
        // A set event register lets WFE complete immediately and is
        // consumed. Without one this single-threaded model has no scheduler
        // wait state, so the instruction retires as a deterministic no-op;
        // the board can set the register through setEventRegister().
        state_.event_register = false;
        return StopReason::step_complete;
    }
    case InstrKind::bkpt:
        state_.halted = true;
        diagnostic.bus_fault.reset();
        diagnostic.message = "BKPT #" + std::to_string(instruction.imm);
        return StopReason::breakpoint;
    case InstrKind::undefined:
        diagnostic.bus_fault.reset();
        diagnostic.message = "decoded instruction has no executor";
        return StopReason::undefined_instruction;
    }
    diagnostic.bus_fault.reset();
    diagnostic.message = "decoded instruction kind is outside executor table";
    return StopReason::undefined_instruction;
}

} // namespace fil::cpu
