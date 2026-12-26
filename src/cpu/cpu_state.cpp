#include "fil/cpu/cpu_state.hpp"

#include "fil/common/format.hpp"
#include "fil/cpu/cortex_a53.hpp"
#include "fil/cpu/cortex_m4.hpp"

#include <algorithm>
#include <bit>
#include <cctype>
#include <iomanip>
#include <sstream>
#include <utility>

namespace fil::cpu {
namespace {
std::string lower(std::string_view text) {
    std::string out(text);
    std::transform(out.begin(), out.end(), out.begin(),
                   [](const unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return out;
}

std::string_view groupName(const CpuRegisterGroup group) {
    switch (group) {
    case CpuRegisterGroup::general: return "general";
    case CpuRegisterGroup::stack: return "stack";
    case CpuRegisterGroup::control: return "control";
    case CpuRegisterGroup::status: return "status";
    case CpuRegisterGroup::floating_point: return "floating_point";
    case CpuRegisterGroup::vector: return "vector";
    case CpuRegisterGroup::system: return "system";
    }
    return "general";
}

void add(CpuStateSnapshot& snapshot, std::string name, const CpuRegisterGroup group, const std::uint64_t value,
         const unsigned bits = 32U, const std::uint64_t high = 0U) {
    snapshot.registers.push_back(CpuRegister{std::move(name), group, value, high, bits});
}

std::string hexValue(const std::uint64_t value, const unsigned digits) {
    std::ostringstream out;
    out << "0x" << std::hex << std::setfill('0') << std::setw(static_cast<int>(digits)) << value;
    return out.str();
}
} // namespace

const CpuRegister* CpuStateSnapshot::find(const std::string_view name) const noexcept {
    const auto wanted = lower(name);
    std::string alias = wanted;
    if (wanted == "r13")
        alias = "sp";
    else if (wanted == "r14")
        alias = kind == CoreKind::cortex_m ? "lr" : "x30";
    else if (wanted == "r15")
        alias = "pc";
    else if (wanted == "psr")
        alias = "xpsr";
    else if (wanted == "cpsr")
        alias = "pstate";
    for (const auto& reg : registers) {
        if (reg.name == alias) return &reg;
    }
    return nullptr;
}

std::optional<std::uint64_t> CpuStateSnapshot::read(const std::string_view name) const noexcept {
    const auto* reg = find(name);
    return reg ? std::optional<std::uint64_t>{reg->value} : std::nullopt;
}

CpuStateSnapshot snapshotCortexM(const CortexM4& core, const std::string_view core_name) {
    const auto& state = core.state();
    const auto profile = mcuProfile(core.profile());
    CpuStateSnapshot snapshot;
    snapshot.core_name = std::string(core_name);
    snapshot.profile = std::string(profile.name);
    snapshot.architecture = std::string(profile.architecture);
    snapshot.kind = CoreKind::cortex_m;
    snapshot.halted = state.halted;
    snapshot.pc = state.r[15] & ~std::uint32_t{1U};
    snapshot.registers.reserve(64U);
    for (unsigned index = 0; index < 13U; ++index) {
        add(snapshot, "r" + std::to_string(index), CpuRegisterGroup::general, state.r[index]);
    }
    add(snapshot, "sp", CpuRegisterGroup::stack, state.readRegister(13U));
    add(snapshot, "lr", CpuRegisterGroup::stack, state.r[14]);
    add(snapshot, "pc", CpuRegisterGroup::control, snapshot.pc);
    add(snapshot, "msp", CpuRegisterGroup::stack, state.msp);
    add(snapshot, "psp", CpuRegisterGroup::stack, state.psp);
    add(snapshot, "xpsr", CpuRegisterGroup::status, state.xpsr);
    add(snapshot, "control", CpuRegisterGroup::control, state.control);
    add(snapshot, "primask", CpuRegisterGroup::status, state.primask);
    add(snapshot, "basepri", CpuRegisterGroup::status, state.basepri);
    add(snapshot, "faultmask", CpuRegisterGroup::status, state.faultmask);
    add(snapshot, "fpscr", CpuRegisterGroup::floating_point, state.fpscr);
    for (unsigned index = 0; index < state.s.size(); ++index) {
        add(snapshot, "s" + std::to_string(index), CpuRegisterGroup::floating_point,
            std::bit_cast<std::uint32_t>(state.s[index]));
    }
    return snapshot;
}

CpuStateSnapshot snapshotCortexA(const CortexA53& core, const std::string_view core_name, const bool halted) {
    const auto profile = aProfile(core.system.profile);
    CpuStateSnapshot snapshot;
    snapshot.core_name = std::string(core_name);
    snapshot.profile = std::string(profile.name);
    snapshot.architecture = std::string(profile.architecture);
    snapshot.kind = CoreKind::cortex_a;
    snapshot.halted = halted;
    snapshot.pc = core.regs.pc;
    snapshot.registers.reserve(96U);
    for (unsigned index = 0; index < core.regs.x.size(); ++index) {
        add(snapshot, "x" + std::to_string(index), CpuRegisterGroup::general, core.regs.x[index], 64U);
    }
    add(snapshot, "sp", CpuRegisterGroup::stack, core.regs.sp, 64U);
    add(snapshot, "pc", CpuRegisterGroup::control, core.regs.pc, 64U);
    add(snapshot, "pstate", CpuRegisterGroup::status, core.regs.pstate, 32U);
    const auto addSystem = [&](const std::string& name, const std::uint64_t value) {
        add(snapshot, name, CpuRegisterGroup::system, value, 64U);
    };
    addSystem("vbar", core.system.vbar);
    addSystem("elr", core.system.elr);
    addSystem("spsr", core.system.spsr);
    addSystem("esr", core.system.esr);
    addSystem("far", core.system.far);
    addSystem("sp0", core.system.sp0);
    addSystem("sp1", core.system.sp1);
    addSystem("sctlr", core.system.mmu.sctlr);
    addSystem("ttbr0", core.system.mmu.ttbr0);
    addSystem("ttbr1", core.system.mmu.ttbr1);
    addSystem("tcr", core.system.mmu.tcr);
    addSystem("mair", core.system.mmu.mair);
    addSystem("cpacr", core.system.cpacr);
    addSystem("tpidr", core.system.tpidr);
    addSystem("tpidrro", core.system.tpidrro);
    addSystem("cntkctl", core.system.cntkctl);
    for (unsigned index = 0; index < core.simd.v.size(); ++index) {
        add(snapshot, "q" + std::to_string(index), CpuRegisterGroup::vector, core.simd.v[index].lo, 128U,
            core.simd.v[index].hi);
    }
    return snapshot;
}

std::string formatRegisterValue(const CpuRegister& reg) {
    if (reg.bits > 64U) {
        std::string out = hexValue(reg.high, (reg.bits - 64U) / 4U);
        out += hexValue(reg.value, 64U / 4U).substr(2U);
        return out;
    }
    return hexValue(reg.value, reg.bits / 4U);
}

std::string formatCpuState(const CpuStateSnapshot& snapshot) {
    std::ostringstream out;
    out << "core: " << snapshot.core_name << '\n'
        << "profile: " << snapshot.profile << " (" << snapshot.architecture << ")\n"
        << "state: " << (snapshot.halted ? "halted" : "running") << '\n'
        << "pc: " << hexValue(snapshot.pc, snapshot.kind == CoreKind::cortex_a ? 16U : 8U) << '\n';
    const CpuRegisterGroup order[]{
        CpuRegisterGroup::general, CpuRegisterGroup::stack,  CpuRegisterGroup::control,
        CpuRegisterGroup::status,  CpuRegisterGroup::system, CpuRegisterGroup::floating_point,
        CpuRegisterGroup::vector,
    };
    for (const auto group : order) {
        std::vector<const CpuRegister*> regs;
        for (const auto& reg : snapshot.registers) {
            if (reg.group == group) regs.push_back(&reg);
        }
        if (regs.empty()) continue;
        out << '[' << groupName(group) << "]\n";
        std::size_t max_cell = 0U;
        for (const auto* reg : regs) {
            max_cell = std::max(max_cell, reg->name.size() + 3U + formatRegisterValue(*reg).size() + 2U);
        }
        const std::size_t columns = std::clamp<std::size_t>(96U / std::max<std::size_t>(max_cell, 1U), 1U, 4U);
        for (std::size_t i = 0; i < regs.size(); ++i) {
            const auto* reg = regs[i];
            const std::string value = formatRegisterValue(*reg);
            out << "  " << reg->name << std::string(max_cell - reg->name.size() - value.size() - 2U, ' ') << " = "
                << value;
            if ((i + 1U) % columns == 0U || i + 1U == regs.size()) out << '\n';
        }
    }
    return out.str();
}

std::string formatCpuStateJson(const CpuStateSnapshot& snapshot) {
    std::ostringstream out;
    out << "{\"core\":\"";
    writeJsonEscaped(out, snapshot.core_name);
    out << "\",\"profile\":\"";
    writeJsonEscaped(out, snapshot.profile);
    out << "\",\"architecture\":\"";
    writeJsonEscaped(out, snapshot.architecture);
    out << "\",\"halted\":" << (snapshot.halted ? "true" : "false") << ",\"pc\":\""
        << hexValue(snapshot.pc, snapshot.kind == CoreKind::cortex_a ? 16U : 8U) << "\",\"registers\":{";
    bool first = true;
    for (const auto& reg : snapshot.registers) {
        if (!first) out << ',';
        first = false;
        out << '"';
        writeJsonEscaped(out, reg.name);
        out << "\":\"";
        writeJsonEscaped(out, formatRegisterValue(reg));
        out << '"';
    }
    out << "}}";
    return out.str();
}
} // namespace fil::cpu
