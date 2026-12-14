#include "thumb_disasm.hpp"

#include "cpu/instruction_info.hpp"
#include "fil/common/format.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/cpu/decoder.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cstdint>
#include <string>
#include <string_view>

namespace fil::gui {
namespace {

std::string hexCompact(std::uint32_t value, int min_digits = 1) {
    if (value < 10U && min_digits <= 1) return std::to_string(value);
    return hexValue(value, static_cast<std::uint32_t>(min_digits));
}

std::string hexFixed(std::uint32_t value, int digits) {
    std::string full = hexValue(value, static_cast<std::uint32_t>(digits));
    return full.size() > 2U ? full.substr(2U) : full;
}

std::string regName(std::uint8_t r) {
    switch (r) {
    case 13U: return "sp";
    case 14U: return "lr";
    case 15U: return "pc";
    default: return "r" + std::to_string(r);
    }
}

std::string fpRegName(std::uint8_t r, bool dbl) {
    return (dbl ? "d" : "s") + std::to_string(r);
}

std::string_view shiftName(cpu::ShiftType type) noexcept {
    switch (type) {
    case cpu::ShiftType::lsl: return "lsl";
    case cpu::ShiftType::lsr: return "lsr";
    case cpu::ShiftType::asr: return "asr";
    case cpu::ShiftType::ror: return "ror";
    case cpu::ShiftType::rrx: return "rrx";
    }
    return "lsl";
}

std::string formatShift(cpu::ShiftType type, std::uint8_t amount) {
    if (type == cpu::ShiftType::rrx) return ", rrx";
    if (amount == 0U) return {};
    return ", " + std::string(shiftName(type)) + " #" + std::to_string(amount);
}

std::string formatRegisterList(std::uint16_t mask) {
    std::string out = "{";
    bool first = true;
    for (int i = 0; i < 16; ++i) {
        if ((mask & (1U << i)) == 0U) continue;
        int end = i;
        if (i < 13) {
            while (end + 1 < 13 && (mask & (1U << (end + 1))) != 0U) ++end;
        }
        if (!first) out += ", ";
        first = false;
        out += regName(static_cast<std::uint8_t>(i));
        if (end >= i + 2) {
            out += '-';
            out += regName(static_cast<std::uint8_t>(end));
            i = end;
        } else if (end == i + 1) {
            out += ", " + regName(static_cast<std::uint8_t>(end));
            i = end;
        }
    }
    out += '}';
    return out;
}

std::string_view specialRegName(std::uint32_t sysm) noexcept {
    switch (sysm) {
    case 0U: return "apsr";
    case 1U: return "iapsr";
    case 2U: return "eapsr";
    case 3U: return "xpsr";
    case 5U: return "ipsr";
    case 6U: return "epsr";
    case 7U: return "iepsr";
    case 8U: return "msp";
    case 9U: return "psp";
    case 16U: return "primask";
    case 17U: return "basepri";
    case 18U: return "basepri_max";
    case 19U: return "faultmask";
    case 20U: return "control";
    default: return {};
    }
}

bool readBacked16(const mem::MemoryBus* memory, const elf::ElfImage* image, std::uint32_t address,
                  std::uint16_t& out) noexcept {
    if (memory != nullptr) {
        mem::MemoryBus::DirectReadWindow win;
        if (memory->directFetchWindow(address, win) && address >= win.begin &&
            address - win.begin + 2U <= win.size) {
            const auto off = address - win.begin;
            out = static_cast<std::uint16_t>(win.bytes[off]) |
                  static_cast<std::uint16_t>(static_cast<std::uint16_t>(win.bytes[off + 1U]) << 8U);
            return true;
        }
        if (memory->directReadWindow(address, win) && address >= win.begin &&
            address - win.begin + 2U <= win.size) {
            const auto off = address - win.begin;
            out = static_cast<std::uint16_t>(win.bytes[off]) |
                  static_cast<std::uint16_t>(static_cast<std::uint16_t>(win.bytes[off + 1U]) << 8U);
            return true;
        }
    }
    if (image != nullptr) {
        auto bytes = image->readLoadImage(address, 2U);
        if (bytes && bytes.value().size() == 2U) {
            out = static_cast<std::uint16_t>(bytes.value()[0]) |
                  static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes.value()[1]) << 8U);
            return true;
        }
    }
    return false;
}

bool readBacked32(const mem::MemoryBus* memory, const elf::ElfImage* image, std::uint32_t address,
                  std::uint32_t& out) noexcept {
    std::uint16_t lo = 0U, hi = 0U;
    if (!readBacked16(memory, image, address, lo) || !readBacked16(memory, image, address + 2U, hi)) return false;
    out = static_cast<std::uint32_t>(lo) | (static_cast<std::uint32_t>(hi) << 16U);
    return true;
}

DisasmCategory categoryFor(cpu::InstrKind kind) noexcept {
    using enum cpu::detail::InstructionRole;
    switch (cpu::detail::instructionInfo(kind).role) {
    case unsupported: return DisasmCategory::unknown;
    case integer:
    case pc_destination: return DisasmCategory::alu;
    case transfer:
    case load_list: return DisasmCategory::memory;
    case branch: return DisasmCategory::branch;
    case system: return DisasmCategory::system;
    case fp_register:
    case fp_status: return DisasmCategory::fp;
    }
    return DisasmCategory::unknown;
}

bool isLoadStoreSingle(cpu::InstrKind k) noexcept {
    using enum cpu::InstrKind;
    switch (k) {
    case ldr: case str: case ldrb: case strb: case ldrh: case strh: case ldrsb: case ldrsh:
        return true;
    default: return false;
    }
}

bool isCompareKind(cpu::InstrKind k) noexcept {
    using enum cpu::InstrKind;
    return k == cmp || k == cmn || k == tst || k == teq;
}

bool isUnaryKind(cpu::InstrKind k) noexcept {
    using enum cpu::InstrKind;
    switch (k) {
    case mov: case mvn: case clz: case rev: case rev16: case revsh: case rbit:
    case sxtb: case sxth: case uxtb: case uxth:
        return true;
    default: return false;
    }
}

} // namespace

std::string_view conditionSuffix(const cpu::Condition cond) noexcept {
    switch (cond) {
    case cpu::Condition::eq: return "eq";
    case cpu::Condition::ne: return "ne";
    case cpu::Condition::cs: return "cs";
    case cpu::Condition::cc: return "cc";
    case cpu::Condition::mi: return "mi";
    case cpu::Condition::pl: return "pl";
    case cpu::Condition::vs: return "vs";
    case cpu::Condition::vc: return "vc";
    case cpu::Condition::hi: return "hi";
    case cpu::Condition::ls: return "ls";
    case cpu::Condition::ge: return "ge";
    case cpu::Condition::lt: return "lt";
    case cpu::Condition::gt: return "gt";
    case cpu::Condition::le: return "le";
    case cpu::Condition::al: return {};
    case cpu::Condition::nv: return "nv";
    }
    return {};
}

std::string formatItState(const std::uint8_t it_state) {
    if (!cpu::inItBlock(it_state)) return {};
    const auto cond = static_cast<cpu::Condition>((it_state >> 4U) & 0x0fU);
    const std::uint8_t mask = it_state & 0x0fU;
    std::string text = "it";
    const int trailing = std::countr_zero(static_cast<unsigned>(mask));
    const int count = 4 - trailing;
    const unsigned cond0 = (it_state >> 4U) & 1U;
    for (int i = 1; i < count; ++i) {
        const unsigned bit = (mask >> (4 - i)) & 1U;
        text.push_back(bit == cond0 ? 't' : 'e');
    }
    const auto suffix = conditionSuffix(cond);
    if (!suffix.empty()) {
        text.push_back(' ');
        text.append(suffix);
    }
    return text;
}

std::string_view currentFunctionName(const elf::ElfImage& image, const std::uint32_t pc) noexcept {
    const auto& symbols = image.symbols();
    const auto it = std::upper_bound(symbols.begin(), symbols.end(), pc,
        [](const std::uint32_t value, const elf::ElfSymbol& symbol) { return value < symbol.address; });
    for (auto sym = it; sym != symbols.begin();) {
        --sym;
        if (!sym->function) continue;
        if (sym->size != 0U && pc - sym->address >= sym->size) return {};
        return sym->name;
    }
    return {};
}

std::string symbolizeAddress(const elf::ElfImage& image, const std::uint32_t address, const bool require_function) {
    const std::uint32_t aligned = address & ~std::uint32_t{1U};
    const auto& symbols = image.symbols();
    const auto it = std::upper_bound(symbols.begin(), symbols.end(), aligned,
        [](const std::uint32_t value, const elf::ElfSymbol& symbol) { return value < symbol.address; });
    for (auto sym = it; sym != symbols.begin();) {
        --sym;
        if (require_function && !sym->function) continue;
        const std::uint32_t offset = aligned - sym->address;
        if (sym->size != 0U && offset >= sym->size) {
            if (require_function) return {};
            continue;
        }
        if (offset > 0x10000U) return {};
        if (offset == 0U) return sym->name;
        return sym->name + "+" + hexValue(offset, 1U);
    }
    return {};
}

DisasmLine formatInstruction(const std::uint32_t address, const std::uint16_t first, const std::uint16_t second,
                             const bool wide, const std::optional<cpu::DecodedInstruction>& decoded,
                             const mem::MemoryBus* memory, const elf::ElfImage* image) {
    DisasmLine line;
    line.address = address;
    line.width = wide ? 4U : 2U;
    line.raw = wide ? ((static_cast<std::uint32_t>(first) << 16U) | second) : first;
    line.bytes_hex = wide ? (hexFixed(first, 4) + " " + hexFixed(second, 4)) : hexFixed(first, 4);
    if (!decoded) {
        line.width = 2U;
        line.raw = first;
        line.bytes_hex = hexFixed(first, 4);
        line.mnemonic = ".half";
        line.operands = hexValue(first, 4U);
        line.category = DisasmCategory::unknown;
        return line;
    }
    const auto& ins = *decoded;
    line.category = categoryFor(ins.kind);
    line.base_cycles = cpu::basePipelineCycles(ins);
    if (ins.condition != cpu::Condition::al) line.condition = ins.condition;

    using enum cpu::InstrKind;
    std::string mnem(cpu::detail::instructionName(ins.kind));
    if (ins.kind == b && ins.condition != cpu::Condition::al) {
        mnem = "b." + std::string(conditionSuffix(ins.condition));
    } else if (ins.set_flags && !isCompareKind(ins.kind) && ins.kind != movw && ins.kind != movt &&
               ins.kind != it && ins.kind != nop) {
        mnem.push_back('s');
    }

    switch (ins.kind) {
    case nop:
    case wfi:
    case wfe:
    case sev:
    case clrex:
        break;
    case dmb:
    case dsb:
    case isb:
        line.operands = "sy";
        break;
    case bkpt:
    case svc:
        line.operands = "#" + hexCompact(ins.imm);
        break;
    case cps:
        mnem = ins.add ? "cpsie" : "cpsid";
        if ((ins.imm & 2U) != 0U) line.operands += 'i';
        if ((ins.imm & 1U) != 0U) line.operands += 'f';
        break;
    case it: {
        const auto text = formatItState(static_cast<std::uint8_t>(ins.imm & 0xffU));
        if (const auto sp = text.find(' '); sp != std::string::npos) {
            mnem = text.substr(0U, sp);
            line.operands = text.substr(sp + 1U);
        } else {
            mnem = text;
        }
        break;
    }
    case b:
    case bl: {
        const std::uint32_t target = static_cast<std::uint32_t>(
            static_cast<std::int64_t>(address) + 4 + static_cast<std::int64_t>(ins.branch_offset));
        line.branch_target = target;
        line.operands = hex32(target);
        if (image != nullptr) {
            const auto sym = symbolizeAddress(*image, target, true);
            if (!sym.empty()) line.annotation = "→ " + sym;
        }
        break;
    }
    case cbz:
    case cbnz: {
        const std::uint32_t target = address + 4U + ins.imm;
        line.branch_target = target;
        line.operands = regName(ins.rn) + ", " + hex32(target);
        if (image != nullptr) {
            const auto sym = symbolizeAddress(*image, target, true);
            if (!sym.empty()) line.annotation = "→ " + sym;
        }
        break;
    }
    case bx:
    case blx:
        line.operands = regName(ins.rm);
        break;
    case push:
    case pop:
        line.operands = formatRegisterList(ins.register_list);
        break;
    case ldm:
    case stm:
        mnem += ins.add ? "ia" : "db";
        line.operands = regName(ins.rn) + (ins.writeback ? "!, " : ", ") + formatRegisterList(ins.register_list);
        break;
    case ldrd:
    case strd: {
        std::string off = ins.imm != 0U ? (", #" + std::string(ins.add ? "" : "-") + hexCompact(ins.imm)) : "";
        line.operands = regName(ins.rd) + ", " + regName(ins.ra) + ", [" + regName(ins.rn) + off + "]" +
                        (ins.writeback && ins.index ? "!" : "");
        break;
    }
    case movw:
    case movt:
        line.operands = regName(ins.rd) + ", #" + hexCompact(ins.imm, 4);
        break;
    case mrs: {
        const auto sr = specialRegName(ins.imm);
        line.operands = regName(ins.rd) + ", " + (sr.empty() ? hexCompact(ins.imm) : std::string(sr));
        break;
    }
    case msr: {
        const auto sr = specialRegName(ins.imm);
        line.operands = (sr.empty() ? hexCompact(ins.imm) : std::string(sr)) + ", " + regName(ins.rn);
        break;
    }
    case ubfx:
    case sbfx:
    case bfi:
        line.operands = regName(ins.rd) + ", " + regName(ins.rn) + ", #" + std::to_string(ins.shift_amount) + ", #" +
                        std::to_string(ins.imm);
        break;
    case bfc:
        line.operands = regName(ins.rd) + ", #" + std::to_string(ins.shift_amount) + ", #" + std::to_string(ins.imm);
        break;
    case mla:
    case mls:
        line.operands = regName(ins.rd) + ", " + regName(ins.rn) + ", " + regName(ins.rm) + ", " + regName(ins.ra);
        break;
    case umull:
    case smull:
    case umlal:
    case smlal:
        line.operands = regName(ins.rd) + ", " + regName(ins.ra) + ", " + regName(ins.rn) + ", " + regName(ins.rm);
        break;
    case vldr:
    case vstr: {
        const std::string sign = ins.add ? "" : "-";
        line.operands = fpRegName(ins.rd, ins.fp_double) + ", [" + regName(ins.rn) +
                        (ins.imm != 0U ? ", #" + sign + hexCompact(ins.imm) : "") + "]";
        break;
    }
    case vadd: case vsub: case vmul: case vnmul: case vdiv:
    case vfma: case vfms: case vfnma: case vfnms:
        line.operands = fpRegName(ins.rd, ins.fp_double) + ", " + fpRegName(ins.rn, ins.fp_double) + ", " +
                        fpRegName(ins.rm, ins.fp_double);
        break;
    case vneg: case vabs: case vsqrt:
    case vcvt_f32_s32: case vcvt_f32_u32: case vcvt_s32_f32: case vcvt_u32_f32:
    case vcvtr_s32_f32: case vcvtr_u32_f32:
    case vmov_single:
        line.operands = fpRegName(ins.rd, ins.fp_double) + ", " + fpRegName(ins.rm, ins.fp_double);
        break;
    case vmov_core_to_single:
        line.operands = fpRegName(ins.rd, false) + ", " + regName(ins.rn);
        break;
    case vmov_single_to_core:
        line.operands = regName(ins.rd) + ", " + fpRegName(ins.rn, false);
        break;
    case vmov_immediate:
        line.operands = fpRegName(ins.rd, ins.fp_double) + ", #" + hexCompact(ins.imm, 2);
        break;
    case vcmp:
        line.operands = fpRegName(ins.rd, ins.fp_double) + ", " +
                        (ins.form == cpu::OperandForm::immediate ? "#0.0" : fpRegName(ins.rm, ins.fp_double));
        break;
    case vmrs:
        line.operands = "apsr_nzcv, fpscr";
        break;
    case vmrs_core:
        line.operands = regName(ins.rd) + ", fpscr";
        break;
    case vmsr:
        line.operands = "fpscr, " + regName(ins.rn);
        break;
    default:
        if (isLoadStoreSingle(ins.kind)) {
            if (ins.form == cpu::OperandForm::literal) {
                const std::uint32_t base = (address + 4U) & ~std::uint32_t{3U};
                const std::uint32_t target = ins.add ? base + ins.imm : base - ins.imm;
                line.operands = regName(ins.rd) + ", [pc, #" + std::string(ins.add ? "" : "-") +
                                hexCompact(ins.imm) + "]";
                std::uint32_t value = 0U;
                if (readBacked32(memory, image, target, value)) {
                    line.annotation = "=" + hex32(value);
                } else {
                    line.annotation = "@" + hex32(target);
                }
            } else if (ins.form == cpu::OperandForm::register_value) {
                line.operands = regName(ins.rd) + ", [" + regName(ins.rn) + ", " + regName(ins.rm) +
                                formatShift(ins.shift_type, ins.shift_amount) + "]";
            } else {
                const std::string sign = ins.add ? "" : "-";
                const std::string imm_str = "#" + sign + hexCompact(ins.imm);
                if (!ins.index && ins.writeback) {
                    line.operands = regName(ins.rd) + ", [" + regName(ins.rn) + "], " + imm_str;
                } else if (ins.imm != 0U) {
                    line.operands = regName(ins.rd) + ", [" + regName(ins.rn) + ", " + imm_str + "]" +
                                    (ins.writeback ? "!" : "");
                } else {
                    line.operands = regName(ins.rd) + ", [" + regName(ins.rn) + "]";
                }
            }
        } else if (isCompareKind(ins.kind)) {
            if (ins.form == cpu::OperandForm::immediate) {
                line.operands = regName(ins.rn) + ", #" + hexCompact(ins.imm);
            } else {
                line.operands = regName(ins.rn) + ", " + regName(ins.rm) +
                                formatShift(ins.shift_type, ins.shift_amount);
            }
        } else if (isUnaryKind(ins.kind)) {
            if (ins.form == cpu::OperandForm::immediate) {
                line.operands = regName(ins.rd) + ", #" + hexCompact(ins.imm);
            } else {
                line.operands = regName(ins.rd) + ", " + regName(ins.rm) +
                                formatShift(ins.shift_type, ins.shift_amount);
            }
        } else if (ins.kind == lsl || ins.kind == lsr || ins.kind == asr || ins.kind == ror || ins.kind == rrx) {
            if (ins.form == cpu::OperandForm::immediate) {
                line.operands = regName(ins.rd) + ", " + regName(ins.rm) + ", #" + std::to_string(ins.shift_amount);
            } else if (ins.kind == rrx) {
                line.operands = regName(ins.rd) + ", " + regName(ins.rm);
            } else {
                line.operands = regName(ins.rd) + ", " + regName(ins.rn) + ", " + regName(ins.rm);
            }
        } else if (ins.form == cpu::OperandForm::immediate) {
            if (ins.rd == ins.rn) {
                line.operands = regName(ins.rd) + ", #" + hexCompact(ins.imm);
            } else {
                line.operands = regName(ins.rd) + ", " + regName(ins.rn) + ", #" + hexCompact(ins.imm);
            }
        } else if (ins.form == cpu::OperandForm::register_value) {
            line.operands = regName(ins.rd) + ", " + regName(ins.rn) + ", " + regName(ins.rm) +
                            formatShift(ins.shift_type, ins.shift_amount);
        }
        break;
    }

    line.mnemonic = std::move(mnem);
    return line;
}

std::vector<DisasmLine> disassembleWindow(const mem::MemoryBus& memory, const elf::ElfImage& image,
                                          const std::uint32_t pc, const std::size_t before_count,
                                          const std::size_t after_count) {
    const std::uint32_t aligned_pc = pc & ~std::uint32_t{1U};
    std::vector<DisasmLine> before;

    // Walk forward from the containing function start (bounded to 512 bytes) so
    // variable-length 16/32-bit Thumb boundaries before PC stay synchronized.
    std::uint32_t scan = aligned_pc;
    if (const elf::ElfSymbol* sym = image.symbolAtOrBefore(aligned_pc);
        sym != nullptr && sym->function && aligned_pc >= sym->address && aligned_pc - sym->address <= 512U) {
        scan = sym->address & ~std::uint32_t{1U};
    } else if (before_count > 0U && aligned_pc >= before_count * 2U) {
        scan = aligned_pc - static_cast<std::uint32_t>(before_count * 2U);
    }

    std::vector<DisasmLine> prefix;
    bool synced = false;
    for (std::uint32_t cur = scan; cur < aligned_pc;) {
        std::uint16_t first = 0U;
        if (!readBacked16(&memory, &image, cur, first)) break;
        const bool wide = cpu::is32BitThumbPrefix(first);
        std::uint16_t second = 0U;
        if (wide && (cur + 2U >= aligned_pc || !readBacked16(&memory, &image, cur + 2U, second))) break;
        const auto decoded = wide ? cpu::decode32(first, second) : cpu::decode16(first);
        prefix.push_back(formatInstruction(cur, first, second, wide, decoded, &memory, &image));
        cur += wide ? 4U : 2U;
        if (cur == aligned_pc) synced = true;
    }
    if (synced && !prefix.empty()) {
        const std::size_t drop = prefix.size() > before_count ? prefix.size() - before_count : 0U;
        before.assign(prefix.begin() + static_cast<std::ptrdiff_t>(drop), prefix.end());
    }

    std::vector<DisasmLine> result = std::move(before);
    result.reserve(result.size() + 1U + after_count);
    std::uint32_t cur = aligned_pc;
    unsigned erased_run = 0U;
    for (std::size_t index = 0U; index <= after_count; ++index) {
        std::uint16_t first = 0U;
        if (!readBacked16(&memory, &image, cur, first)) break;
        if (index > 0U && first == 0xffffU) {
            if (++erased_run > 1U) break;
        } else {
            erased_run = 0U;
        }
        const bool wide = cpu::is32BitThumbPrefix(first);
        std::uint16_t second = 0U;
        if (wide && !readBacked16(&memory, &image, cur + 2U, second)) {
            auto line = formatInstruction(cur, first, 0U, false, std::nullopt, &memory, &image);
            line.is_pc = (index == 0U);
            result.push_back(std::move(line));
            break;
        }
        const auto decoded = wide ? cpu::decode32(first, second) : cpu::decode16(first);
        auto line = formatInstruction(cur, first, second, wide, decoded, &memory, &image);
        line.is_pc = (index == 0U);
        const std::uint32_t step = line.width;
        result.push_back(std::move(line));
        if (cur > 0xffffffffU - step) break;
        cur += step;
    }
    return result;
}

std::string_view stm32g4IrqName(const std::uint16_t irq) noexcept {
    switch (irq) {
    case 0U: return "WWDG";
    case 1U: return "PVD_PVM";
    case 2U: return "RTC_TAMP";
    case 3U: return "RTC_WKUP";
    case 4U: return "FLASH";
    case 5U: return "RCC";
    case 6U: return "EXTI0";
    case 7U: return "EXTI1";
    case 8U: return "EXTI2";
    case 9U: return "EXTI3";
    case 10U: return "EXTI4";
    case 11U: return "DMA1_CH1";
    case 12U: return "DMA1_CH2";
    case 13U: return "DMA1_CH3";
    case 14U: return "DMA1_CH4";
    case 15U: return "DMA1_CH5";
    case 16U: return "DMA1_CH6";
    case 17U: return "DMA1_CH7";
    case 18U: return "ADC1_2";
    case 19U: return "USB_HP";
    case 20U: return "USB_LP";
    case 21U: return "FDCAN1_IT0";
    case 22U: return "FDCAN1_IT1";
    case 23U: return "EXTI9_5";
    case 24U: return "TIM1_BRK_TIM15";
    case 25U: return "TIM1_UP_TIM16";
    case 26U: return "TIM1_TRG_TIM17";
    case 27U: return "TIM1_CC";
    case 28U: return "TIM2";
    case 29U: return "TIM3";
    case 30U: return "TIM4";
    case 31U: return "I2C1_EV";
    case 32U: return "I2C1_ER";
    case 33U: return "I2C2_EV";
    case 34U: return "I2C2_ER";
    case 35U: return "SPI1";
    case 36U: return "SPI2";
    case 37U: return "USART1";
    case 38U: return "USART2";
    case 39U: return "USART3";
    case 40U: return "EXTI15_10";
    case 43U: return "TIM8_BRK";
    case 44U: return "TIM8_UP";
    case 45U: return "TIM8_TRG";
    case 46U: return "TIM8_CC";
    case 47U: return "ADC3";
    case 50U: return "TIM5";
    case 51U: return "SPI3";
    case 54U: return "TIM6_DAC";
    case 55U: return "TIM7_DAC";
    case 56U: return "DMA2_CH1";
    case 57U: return "DMA2_CH2";
    case 58U: return "DMA2_CH3";
    case 59U: return "DMA2_CH4";
    case 60U: return "DMA2_CH5";
    case 61U: return "ADC4";
    case 62U: return "ADC5";
    case 67U: return "HRTIM1_Master";
    case 68U: return "HRTIM1_TIMA";
    case 69U: return "HRTIM1_TIMB";
    case 70U: return "HRTIM1_TIMC";
    case 71U: return "HRTIM1_TIMD";
    case 72U: return "HRTIM1_TIME";
    case 73U: return "HRTIM1_FLT";
    case 78U: return "TIM20_UP";
    case 82U: return "I2C4_EV";
    case 83U: return "I2C4_ER";
    case 86U: return "FDCAN2_IT0";
    case 87U: return "FDCAN2_IT1";
    case 88U: return "FDCAN3_IT0";
    case 89U: return "FDCAN3_IT1";
    case 92U: return "I2C3_EV";
    case 93U: return "I2C3_ER";
    case 97U: return "DMA1_CH8";
    case 98U: return "DMA2_CH6";
    case 99U: return "DMA2_CH7";
    case 100U: return "DMA2_CH8";
    case 103U: return "HRTIM1_TIMF";
    default: return {};
    }
}

std::string formatExceptionName(const std::uint16_t exception_number) {
    switch (exception_number) {
    case 0U: return "Thread";
    case 1U: return "Reset";
    case 2U: return "NMI";
    case 3U: return "HardFault";
    case 4U: return "MemManage";
    case 5U: return "BusFault";
    case 6U: return "UsageFault";
    case 11U: return "SVCall";
    case 12U: return "DebugMon";
    case 14U: return "PendSV";
    case 15U: return "SysTick";
    default:
        if (exception_number >= 16U) {
            const auto irq = static_cast<std::uint16_t>(exception_number - 16U);
            const auto name = stm32g4IrqName(irq);
            if (!name.empty()) return std::string(name) + " (#" + std::to_string(irq) + ")";
            return "IRQ " + std::to_string(irq);
        }
        return "EXC " + std::to_string(exception_number);
    }
}

std::string_view describeExcReturn(const std::uint32_t value) noexcept {
    switch (value) {
    case 0xfffffff1U: return "EXC_RETURN → Handler / MSP";
    case 0xfffffff9U: return "EXC_RETURN → Thread / MSP";
    case 0xfffffffdU: return "EXC_RETURN → Thread / PSP";
    case 0xffffffe1U: return "EXC_RETURN → Handler / MSP+FP";
    case 0xffffffe9U: return "EXC_RETURN → Thread / MSP+FP";
    case 0xffffffedU: return "EXC_RETURN → Thread / PSP+FP";
    default: return {};
    }
}

std::string formatCfsrFlags(const std::uint32_t cfsr) {
    if (cfsr == 0U) return {};
    using Sc = cortexm::SystemControl;
    constexpr std::array<std::pair<std::uint32_t, std::string_view>, 15> bits{{
        {Sc::cfsr_iaccviol, "IACCVIOL"},
        {1U << 1U, "DACCVIOL"},
        {Sc::cfsr_mmarvalid, "MMARVALID"},
        {Sc::cfsr_ibuserr, "IBUSERR"},
        {Sc::cfsr_preciserr, "PRECISERR"},
        {Sc::cfsr_impreciserr, "IMPRECISERR"},
        {Sc::cfsr_unstkerr, "UNSTKERR"},
        {Sc::cfsr_stkerr, "STKERR"},
        {Sc::cfsr_lsperr, "LSPERR"},
        {Sc::cfsr_bfarvalid, "BFARVALID"},
        {Sc::cfsr_undefinstr, "UNDEFINSTR"},
        {Sc::cfsr_invstate, "INVSTATE"},
        {Sc::cfsr_invpc, "INVPC"},
        {Sc::cfsr_nocp, "NOCP"},
        {Sc::cfsr_unaligned, "UNALIGNED"},
    }};
    std::string out;
    for (const auto& [mask, label] : bits) {
        if ((cfsr & mask) == 0U) continue;
        if (!out.empty()) out += ' ';
        out.append(label);
    }
    if ((cfsr & Sc::cfsr_divbyzero) != 0U) {
        if (!out.empty()) out += ' ';
        out += "DIVBYZERO";
    }
    return out;
}

std::string formatHfsrFlags(const std::uint32_t hfsr) {
    if (hfsr == 0U) return {};
    std::string out;
    if ((hfsr & cortexm::SystemControl::hfsr_vecttbl) != 0U) out += "VECTTBL";
    if ((hfsr & cortexm::SystemControl::hfsr_forced) != 0U) {
        if (!out.empty()) out += ' ';
        out += "FORCED";
    }
    return out;
}

} // namespace fil::gui
