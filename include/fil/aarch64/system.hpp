#pragma once

#include <cstdint>

#include "fil/aarch64/mmu.hpp"
#include "fil/aarch64/registers.hpp"

namespace fil::aarch64 {

struct System {
    Mmu mmu;
    unsigned part{0xd03};
    unsigned csselr{};
    std::array<uint64_t, 4> debug{}; // One breakpoint and one watchpoint register pair.
    uint64_t vbar{}, elr{}, spsr{}, esr{}, far{}, sp0{}, sp1{};
    uint64_t cpacr{}, tpidr{}, tpidrro{}, tpidr1{}, context{}, cntkctl{}, par{}, mdscr{}, amair{};

    bool reg(Registers& r, uint32_t insn);
    void exception(Registers& r, uint64_t syndrome, uint64_t address, bool irq);
    bool eret(Registers& r);
};

} // namespace fil::aarch64
