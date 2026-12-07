#pragma once

#include "fil/cpu/instruction.hpp"

#include <array>
#include <cstddef>
#include <string_view>

namespace fil::cpu::detail {

enum class InstructionRole : std::uint8_t {
    unsupported, integer, pc_destination, transfer, load_list,
    branch, system, fp_register, fp_status,
};

inline constexpr std::uint8_t register_list_cycles = 0;

struct InstructionInfo {
    std::uint8_t cycles{1};
    InstructionRole role{InstructionRole::unsupported};
};

struct InstructionSpec {
    InstrKind kind;
    std::string_view mnemonic;
    InstructionInfo info;
};

// Zero base cycles delegates to 1 + register count. Divide's fallback cost
// lives here; the stepper uses the actual divisor when it can.
inline constexpr auto instruction_specs = [] {
    using enum InstrKind;
    using enum InstructionRole;
    return std::to_array<InstructionSpec>({
        {undefined, "undefined", {1, unsupported}},
        {mov, "mov", {1, pc_destination}},
        {movw, "movw", {1, pc_destination}},
        {movt, "movt", {1, pc_destination}},
        {add, "add", {1, pc_destination}},
        {adc, "adc", {1, pc_destination}},
        {sub, "sub", {1, pc_destination}},
        {sbc, "sbc", {1, pc_destination}},
        {rsb, "rsb", {1, integer}},
        {cmp, "cmp", {1, integer}},
        {cmn, "cmn", {1, integer}},
        {tst, "tst", {1, integer}},
        {and_, "and", {1, integer}},
        {orr, "orr", {1, integer}},
        {eor, "eor", {1, integer}},
        {bic, "bic", {1, integer}},
        {mvn, "mvn", {1, integer}},
        {orn, "orn", {1, integer}},
        {mul, "mul", {1, integer}},
        {mla, "mla", {2, integer}},
        {mls, "mls", {2, integer}},
        {umull, "umull", {5, integer}},
        {udiv, "udiv", {7, integer}},
        {clz, "clz", {1, integer}},
        {bfc, "bfc", {1, integer}},
        {ubfx, "ubfx", {1, integer}},
        {sxtb, "sxtb", {1, integer}},
        {sxth, "sxth", {1, integer}},
        {uxtb, "uxtb", {1, integer}},
        {uxth, "uxth", {1, integer}},
        {rev, "rev", {1, integer}},
        {rev16, "rev16", {1, integer}},
        {revsh, "revsh", {1, integer}},
        {sdiv, "sdiv", {7, integer}},
        {smull, "smull", {5, integer}},
        {uadd8, "uadd8", {1, integer}},
        {sel, "sel", {1, integer}},
        {lsl, "lsl", {1, integer}},
        {lsr, "lsr", {1, integer}},
        {asr, "asr", {1, integer}},
        {ror, "ror", {1, integer}},
        {rrx, "rrx", {1, integer}},
        {ldr, "ldr", {2, transfer}},
        {str, "str", {2, transfer}},
        {ldrb, "ldrb", {2, transfer}},
        {strb, "strb", {2, transfer}},
        {ldrh, "ldrh", {2, transfer}},
        {strh, "strh", {2, transfer}},
        {ldrsb, "ldrsb", {2, transfer}},
        {ldrsh, "ldrsh", {2, transfer}},
        {ldrd, "ldrd", {3, transfer}},
        {strd, "strd", {3, transfer}},
        {ldm, "ldm", {register_list_cycles, load_list}},
        {stm, "stm", {register_list_cycles, transfer}},
        {push, "push", {register_list_cycles, transfer}},
        {pop, "pop", {register_list_cycles, load_list}},
        {b, "b", {2, branch}},
        {bl, "bl", {2, branch}},
        {bx, "bx", {2, branch}},
        {blx, "blx", {2, branch}},
        {tbb, "tbb", {2, system}},
        {tbh, "tbh", {2, system}},
        {cbz, "cbz", {1, branch}},
        {cbnz, "cbnz", {1, branch}},
        {it, "it", {1, system}},
        {nop, "nop", {1, integer}},
        {dmb, "dmb", {2, system}},
        {dsb, "dsb", {2, system}},
        {isb, "isb", {2, system}},
        {svc, "svc", {2, system}},
        {mrs, "mrs", {2, system}},
        {msr, "msr", {2, system}},
        {cps, "cps", {1, system}},
        {wfi, "wfi", {1, system}},
        {wfe, "wfe", {1, system}},
        {sev, "sev", {1, system}},
        {vstm, "vstm", {register_list_cycles, fp_register}},
        {vldm, "vldm", {register_list_cycles, fp_register}},
        {vldr, "vldr", {2, fp_register}},
        {vstr, "vstr", {2, fp_register}},
        {vmov_core_to_single, "vmov", {1, fp_register}},
        {vmov_single_to_core, "vmov", {1, fp_register}},
        {vmov_single, "vmov", {1, fp_register}},
        {vmov_immediate, "vmov", {1, fp_register}},
        {vcvt_f32_s32, "vcvt.f32.s32", {2, fp_register}},
        {vcvt_f32_u32, "vcvt.f32.u32", {2, fp_register}},
        {vcvt_s32_f32, "vcvt.s32.f32", {2, fp_register}},
        {vcvt_u32_f32, "vcvt.u32.f32", {2, fp_register}},
        {vadd, "vadd.f32", {1, fp_register}},
        {vsub, "vsub.f32", {1, fp_register}},
        {vmul, "vmul.f32", {1, fp_register}},
        {vnmul, "vnmul.f32", {1, fp_register}},
        {vdiv, "vdiv.f32", {14, fp_register}},
        {vfma, "vfma.f32", {3, fp_register}},
        {vfms, "vfms.f32", {3, fp_register}},
        {vfnms, "vfnms.f32", {3, fp_register}},
        {vcmp, "vcmp.f32", {1, fp_register}},
        {vneg, "vneg.f32", {1, fp_register}},
        {vabs, "vabs.f32", {1, fp_register}},
        {vsqrt, "vsqrt.f32", {14, fp_register}},
        {vmrs, "vmrs", {2, fp_status}},
        {bkpt, "bkpt", {1, system}},
        {ldrex, "ldrex", {2, transfer}},
        {strex, "strex", {2, transfer}},
        {smlal, "smlal", {5, integer}},
        {umlal, "umlal", {5, integer}},
        {ssat, "ssat", {1, pc_destination}},
        {usat, "usat", {1, pc_destination}},
        {pkh, "pkh", {1, pc_destination}},
        {sadd8, "sadd8", {1, integer}},
        {sadd16, "sadd16", {1, integer}},
        {ssub8, "ssub8", {1, integer}},
        {ssub16, "ssub16", {1, integer}},
        {uadd16, "uadd16", {1, integer}},
        {usub8, "usub8", {1, integer}},
        {usub16, "usub16", {1, integer}},
        {sasx, "sasx", {1, integer}},
        {ssax, "ssax", {1, integer}},
        {uasx, "uasx", {1, integer}},
        {usax, "usax", {1, integer}},
        {qadd, "qadd", {1, pc_destination}},
        {qsub, "qsub", {1, pc_destination}},
        {qdadd, "qdadd", {1, pc_destination}},
        {qdsub, "qdsub", {1, pc_destination}},
        {usad8, "usad8", {1, integer}},
        {usada8, "usada8", {1, integer}},
        {rbit, "rbit", {1, integer}},
        {bfi, "bfi", {1, pc_destination}},
        {sbfx, "sbfx", {1, pc_destination}},
        {clrex, "clrex", {1, system}},
        {vmsr, "vmsr", {2, fp_status}},
        {vmrs_core, "vmrs", {2, fp_status}},
        {vcvtr_s32_f32, "vcvtr.s32.f32", {2, fp_register}},
        {vcvtr_u32_f32, "vcvtr.u32.f32", {2, fp_register}},
        {teq, "teq", {1, integer}},
        {ssat16, "ssat16", {1, pc_destination}},
        {usat16, "usat16", {1, pc_destination}},
        {vfnma, "vfnma.f32", {3, fp_register}},
        {vcvtb_f32_f16, "vcvtb.f32.f16", {2, fp_register}},
        {vcvtt_f32_f16, "vcvtt.f32.f16", {2, fp_register}},
        {vcvtb_f16_f32, "vcvtb.f16.f32", {2, fp_register}},
        {vcvtt_f16_f32, "vcvtt.f16.f32", {2, fp_register}},
        {vmov_core_pair_to_fp, "vmov", {1, fp_register}},
        {vmov_fp_to_core_pair, "vmov", {1, fp_register}},
        {dsp_parallel, "dsp-parallel", {1, integer}},
        {dsp_multiply, "dsp-multiply", {2, integer}},
        {dsp_long_multiply, "dsp-long-multiply", {4, integer}},
        {extend_accumulate, "extend-accumulate", {1, pc_destination}},
    });
}();

// VMRS accesses FPSCR, not the FP register file. Keep the hot interpreter
// check cheap while covering the appended VCVTR/FPv4-SP kinds.
[[nodiscard]] constexpr bool isFpRegisterAccess(const InstrKind kind) noexcept {
    return (kind >= InstrKind::vstm && kind <= InstrKind::vsqrt)
        || kind == InstrKind::vcvtr_s32_f32 || kind == InstrKind::vcvtr_u32_f32
        || kind == InstrKind::vfnma
        || kind == InstrKind::vcvtb_f32_f16 || kind == InstrKind::vcvtt_f32_f16
        || kind == InstrKind::vcvtb_f16_f32 || kind == InstrKind::vcvtt_f16_f32
        || kind == InstrKind::vmov_core_pair_to_fp
        || kind == InstrKind::vmov_fp_to_core_pair;
}

static_assert(instruction_specs.size() == static_cast<std::size_t>(InstrKind::extend_accumulate) + 1U);
static_assert([] {
    for (std::size_t i = 0; i < instruction_specs.size(); ++i) {
        const auto& spec = instruction_specs[i];
        if (static_cast<std::size_t>(spec.kind) != i
            || isFpRegisterAccess(spec.kind) != (spec.info.role == InstructionRole::fp_register)) {
            return false;
        }
    }
    return true;
}());

// Keep execution metadata densely packed, separate from disassembly strings.
inline constexpr auto instruction_info = [] {
    std::array<InstructionInfo, instruction_specs.size()> table{};
    for (std::size_t i = 0; i < table.size(); ++i) table[i] = instruction_specs[i].info;
    return table;
}();

[[nodiscard]] constexpr InstructionInfo instructionInfo(const InstrKind kind) noexcept {
    const auto index = static_cast<std::size_t>(kind);
    return index < instruction_info.size() ? instruction_info[index] : InstructionInfo{};
}

[[nodiscard]] constexpr std::string_view instructionName(const InstrKind kind) noexcept {
    const auto index = static_cast<std::size_t>(kind);
    return index < instruction_specs.size() ? instruction_specs[index].mnemonic : "unknown";
}

} // namespace fil::cpu::detail
