#include "fil/arm/machine.hpp"
#include "fil/arm/image.hpp"
#include "fil/common/little_endian.hpp"

#include <algorithm>

namespace fil::arm {
namespace {
std::uint64_t relative(std::uint32_t word, unsigned width) {
    const auto sign = 1U << (width - 1);
    return (std::uint64_t{(word & (2 * sign - 1)) ^ sign} - sign) * 4;
}

bool branch(Registers& r, std::uint32_t op) {
    bool taken{};
    unsigned width = 19;
    if ((op & 0x7c000000) == 0x14000000) {
        if (op >> 31) { r.x[30] = r.pc + 4; }
        r.pc += relative(op, 26);
        return true;
    }
    const auto indirect = op & 0xfffffc1f;
    if (indirect == 0xd61f0000 || indirect == 0xd63f0000 || indirect == 0xd65f0000) {
        const auto dest = r.get((op >> 5) & 31);
        if (indirect == 0xd63f0000) { r.x[30] = r.pc + 4; }
        r.pc = dest;
        return true;
    }
    if ((op & 0xff000010) == 0x54000000) {
        taken = r.condition(op & 15);
    } else if ((op & 0x7e000000) == 0x34000000) {
        auto value = r.get(op & 31);
        if (!(op >> 31)) { value &= 0xffffffff; }
        taken = (value != 0) == ((op & 0x1000000) != 0);
    } else if ((op & 0x7e000000) == 0x36000000) {
        width = 14;
        const unsigned bit = ((op >> 26) & 32) | ((op >> 19) & 31);
        taken = ((r.get(op & 31) >> bit) & 1) == ((op >> 24) & 1);
    } else {
        return false;
    }
    r.pc += taken ? relative(op >> 5, width) : 4;
    return true;
}
} // namespace

Translation Machine::translate(std::uint64_t va, Access kind) {
    return system.mmu.translate(va, kind, (regs.pstate & 15) == 0, [this](auto pa, std::uint64_t& value) {
        if (ram.size() < 8 || pa - ram_base > ram.size() - 8) { return false; }
        value = readLittle<std::uint64_t>(ram, pa - ram_base);
        return true;
    });
}

void Machine::abort(std::uint64_t va, Access kind, std::uint32_t fault) {
    unsigned ec = kind == Access::fetch ? 0x20 : 0x24;
    if (regs.pstate & 15) { ++ec; }
    system.exception(regs, (ec << 26) | (1U << 25) | (kind == Access::write ? 64U : 0U) | fault, va, false);
    exclusive.clear();
    aborted = true;
}

bool Machine::access(std::uint64_t va, unsigned bytes, std::uint64_t& value, bool write) {
    if (aborted) { return false; }
    const auto kind = write ? Access::write : Access::read;
    const auto [pa, fault] = translate(va, kind);
    if (fault) {
        abort(va, kind, fault);
        return false;
    }
    const auto offset = pa - ram_base;
    const unsigned first = std::min(bytes, 4096U - static_cast<unsigned>(va & 4095));
    if (ram.size() < first || offset > ram.size() - first) {
        if (devices.access(pa, bytes, value, write)) { return true; }
        abort(va, kind, 0x10);
        return false;
    }
    if (!write) { value = 0; }
    if (first < bytes) {
        auto upper = value >> (8 * first);
        if (!access(va + first, bytes - first, upper, write)) { return false; }
        if (!write) { value = upper << (8 * first); }
    }
    for (unsigned i = 0; i < first; ++i) {
        if (write) {
            ram[offset + i] = static_cast<std::uint8_t>(value >> (8 * i));
        } else {
            value |= std::uint64_t{ram[offset + i]} << (8 * i);
        }
    }
    return true;
}

Stop Machine::step(unsigned limit) {
    aborted = false;
    if (!(regs.pstate & 0x80) && devices.irq()) {
        system.exception(regs, 0, 0, true);
        exclusive.clear();
    }
    const auto [pa, fault] = translate(regs.pc, Access::fetch);
    const auto offset = pa - ram_base;
    if (fault || (pa & 3) || ram.size() < 4 || offset > ram.size() - 4) {
        abort(regs.pc, Access::fetch, fault ? fault : 0x10);
        ++instructions;
        devices.tick();
        return system.vbar ? Stop::running : Stop::unhandled_fault;
    }
    opcode = readLittle<std::uint32_t>(ram, offset);
    // Never batch across a page, a budget boundary or a possible IRQ.
    const auto group = opcode & 0x1f800000;
    if (limit > 1 && (regs.pstate & 0x80) && (group == 0x11000000 || group == 0x12800000)) {
        auto& site = sites[(regs.pc >> 2) % sites.size()];
        if (site.pc != regs.pc) { site = {regs.pc, 0}; }
        const auto bytes = std::min<std::uint64_t>({ram.size() - offset, 4096 - (pa & 4095), std::uint64_t{limit} * 4});
        const auto count = ++site.visits >= 8 ? jit.run(regs, ram.subspan(offset, bytes)) : 0;
        if (count) {
            regs.pc += 4U * count;
            instructions += count;
            compiled += count;
            for (unsigned i = 0; i < count; ++i) { devices.tick(); }
            return Stop::running;
        }
    }
    ++instructions;
    devices.tick();
    const auto status = execute();
    if (aborted) { return system.vbar ? Stop::running : Stop::unhandled_fault; }
    return status;
}

Stop Machine::execute() {
    const auto op = opcode;
    const auto next = regs.pc + 4;
    if (branch(regs, op)) { return Stop::running; }
    if (!(regs.pstate & 15)) {
        // Privileged instructions at EL0 trap to the kernel with EC=Unknown.
        const bool privileged = (op & 0xffc00000) == 0xd5000000 && ((op >> 16) & 7) != 3;
        if (privileged || op == 0xd69f03e0 || op == 0xd4000002 || (op & 0xfffff0df) == 0xd50340df) {
            system.exception(regs, 1U << 25, 0, false);
            exclusive.clear();
            return Stop::running;
        }
    }
    if (op == 0xd69f03e0) {
        exclusive.clear();
        return system.eret(regs) ? Stop::running : Stop::unsupported;
    }
    if ((op & 0xffe0001f) == 0xd4000001) {
        regs.pc = next;
        system.exception(regs, 0x56000000 | ((op >> 5) & 0xffff), 0, false);
        exclusive.clear();
        return Stop::running;
    }
    const auto memory = [this](auto va, unsigned n, auto& value, bool write) { return access(va, n, value, write); };
    if (op == 0xd4000002 && (regs.pstate & 15)) {
        switch (regs.x[0]) {
        case 0x84000000: regs.x[0] = 2; break; // PSCI 0.2
        case 0x84000008:
        case 0x84000009: return Stop::poweroff;
        default: regs.x[0] = ~std::uint64_t{0}; break;
        }
    } else if ((op & 0xfffff01f) == 0xd503201f) {
        if (op == 0xd503207f) { devices.wait(); }
    } else if ((op & 0xfffff0ff) == 0xd503305f) {
        exclusive.clear();
    } else if ((op & 0xfffff09f) == 0xd503309f) {
        // Barriers: the single PE executes in order.
    } else if ((op & 0xffffffe0) == 0xd50b7420) {
        const auto base = regs.get(op & 31) & ~std::uint64_t{63};
        std::uint64_t zero{};
        for (unsigned i = 0; i < 64; i += 8) {
            if (!access(base + i, 8, zero, true)) { return Stop::running; }
        }
    } else if ((op & 0xffffffc0) == 0xd5087800) {
        const auto result = translate(regs.get(op & 31), (op & 32) ? Access::write : Access::read);
        system.par = result.fault ? (result.fault << 1) | 1 : result.pa & ~std::uint64_t{4095};
    } else if ((op & 0xfff80000) == 0xd5080000 && (((op >> 12) & 15) == 7 || ((op >> 12) & 15) == 8)) {
        // Cache and TLB maintenance: translation walks and instruction reads are coherent.
    } else if ((op & 0xffdfffc0) == 0xd51b4400) {
        auto& reg = op & 32 ? simd.fpsr : simd.fpcr;
        if (op & 0x200000) {
            regs.set(op & 31, reg);
        } else {
            reg = static_cast<std::uint32_t>(regs.get(op & 31));
        }
    } else if ((op & 0xffc00000) == 0xd5000000) {
        auto value = regs.get(op & 31);
        const bool write = !(op & 0x200000);
        if (devices.timer(op, value, write)) {
            if (!write) { regs.set(op & 31, value); }
        } else if (!system.reg(regs, op)) {
            return Stop::unsupported;
        }
    } else if (!integer(regs, op) && !transfer(regs, op, exclusive, memory) && !aborted &&
               !simd.execute(regs, op, memory)) {
        return Stop::unsupported;
    }
    if (!aborted) { regs.pc = next; }
    return Stop::running;
}
} // namespace fil::arm
