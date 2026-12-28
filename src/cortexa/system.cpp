#include "fil/cortexa/system.hpp"

namespace fil::cortexa {
bool System::reg(Registers& r, uint32_t insn) {
    if ((insn & 0xfffff0df) == 0xd50340df) { // DAIFSet / DAIFClr
        const auto mask = (insn >> 2) & 0x3c0;
        if (insn & 32) {
            r.pstate &= ~mask;
        } else {
            r.pstate |= mask;
        }
        return true;
    }
    if ((insn & 0xfffffeff) == 0xd50040bf) { // SPSel
        ((r.pstate & 1) ? sp1 : sp0) = r.sp;
        r.pstate = (r.pstate & ~1U) | ((insn >> 8) & 1);
        r.sp = (r.pstate & 1) ? sp1 : sp0;
        return true;
    }
    if ((insn & 0xffd00000) != 0xd5100000) { return false; }
    const auto key = (insn >> 5) & 0xffff;
    const auto rt = insn & 31;
    const bool read = insn & (1U << 21);
    const auto constant = [&](uint64_t value) {
        if (read) { r.set(rt, value); }
        return read;
    };
    const auto field = [&](uint64_t& value, uint64_t mask = ~uint64_t{0}) {
        if (read) {
            r.set(rt, value);
        } else {
            value = r.get(rt) & mask;
        }
        return true;
    };
    // Keys are the architectural op0:op1:CRn:CRm:op2 fields in bits 20:5.
    switch (key) {
    case 0xc000: return constant(cpu::aProfile(profile).midr);
    case 0xc005: return constant(0x80000000U | affinity);
    case 0xc020: return constant(0x11); // AArch64 EL0 and EL1
    case 0xc028: return constant(6); // Debug architecture v8
    case 0xc038: return constant(0x0ff00002); // 40-bit PA, 4 KiB granule
    case 0xd801: return constant(0x8444c004);
    case 0xd807: return constant(4); // DC ZVA: 64 bytes
    case 0xc801: return constant(0x02000023);
    case 0xc800: {
        const auto& info = cpu::aProfile(profile);
        const unsigned level = csselr >> 1;
        if (level > 1) { return constant(0); }
        const bool icache = csselr & 1;
        const unsigned ways = level ? info.l2_ways : icache ? info.l1_icache_ways : info.l1_dcache_ways;
        const unsigned sets = level ? info.l2_sets : icache ? info.l1_icache_sets : info.l1_dcache_sets;
        return constant(((ways - 1U) << 3U) | ((sets - 1U) << 13U) | 2U);
    }
    case 0xd000:
        if (!read) {
            csselr = static_cast<unsigned>(r.get(rt) & 15);
            return true;
        }
        return constant(csselr);
    case 0xc080: return field(mmu.sctlr);
    case 0xc082: return field(cpacr);
    case 0xc100: return field(mmu.ttbr0);
    case 0xc101: return field(mmu.ttbr1);
    case 0xc102: return field(mmu.tcr);
    case 0xc200: return field(spsr);
    case 0xc201: return field(elr);
    case 0xc208: return field(sp0);
    case 0xc210: return constant(r.pstate & 1);
    case 0xc212: return constant(r.pstate & 12);
    case 0xc290: return field(esr);
    case 0xc300: return field(far);
    case 0xc3a0: return field(par);
    case 0xc510: return field(mmu.mair);
    case 0xc518: return field(amair);
    case 0xc600: return field(vbar, ~uint64_t{0x7ff});
    case 0xc681: return field(context);
    case 0xc684: return field(tpidr1);
    case 0xc708: return field(cntkctl);
    case 0xde82: return field(tpidr);
    case 0xde83: return field(tpidrro);
    case 0x8012: return field(mdscr);
    case 0x809c: return read ? constant(0) : true; // OSDLR_EL1
    case 0x8004:
    case 0x8005:
    case 0x8006:
    case 0x8007: return field(debug[key - 0x8004]);
    case 0x8084: return !read; // OSLAR_EL1: no external debugger
    case 0x808c: return constant(0);
    case 0xdcf0: return read ? constant(0) : true; // no PMU
    case 0xda10:
    case 0xda11: {
        const unsigned mask = key == 0xda10 ? 0xf0000000 : 0x3c0;
        if (read) { return constant(r.pstate & mask); }
        r.pstate = (r.pstate & ~mask) | (static_cast<unsigned>(r.get(rt)) & mask);
        return true;
    }
    default:
        if (key < 0xc040 && key >= 0xc000) { return constant(0); } // optional ID fields
        return false;
    }
}

void System::exception(Registers& r, uint64_t syndrome, uint64_t address, bool irq) {
    elr = r.pc;
    spsr = r.pstate;
    if (!irq) {
        esr = syndrome;
        far = address;
    }
    const auto mode = r.pstate & 15;
    ((mode & 1) ? sp1 : sp0) = r.sp;
    r.pstate = (r.pstate & 0xf0000000) | 0x3c5;
    r.sp = sp1;
    r.pc = vbar + (mode == 0 ? 0x400U : mode == 5 ? 0x200U : 0U) + (irq ? 0x80U : 0U);
}

bool System::eret(Registers& r) {
    const auto mode = spsr & 15;
    if (mode != 4 && mode != 5 && mode != 0) { return false; }
    ((r.pstate & 1) ? sp1 : sp0) = r.sp;
    r.pc = elr;
    r.pstate = static_cast<uint32_t>(spsr);
    r.sp = (mode & 1) ? sp1 : sp0;
    return true;
}
} // namespace fil::cortexa
