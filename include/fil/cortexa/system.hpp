#pragma once

#include <cstdint>

#include "fil/cortexa/mmu.hpp"
#include "fil/cortexa/registers.hpp"
#include "fil/cpu/cpu_profiles.hpp"

namespace fil::cortexa {

struct System {
    Mmu mmu;
    cpu::AProfile profile{cpu::AProfile::a53};
    unsigned csselr{};
    std::uint8_t affinity{};
    std::array<uint64_t, 4> debug{}; // One breakpoint and one watchpoint register pair.
    uint64_t vbar{}, elr{}, spsr{}, esr{}, far{}, sp0{}, sp1{};
    uint64_t cpacr{}, tpidr{}, tpidrro{}, tpidr1{}, context{}, cntkctl{}, par{}, mdscr{}, amair{};

    bool reg(Registers& r, uint32_t insn);
    void exception(Registers& r, uint64_t syndrome, uint64_t address, bool irq);
    bool eret(Registers& r);
};

} // namespace fil::cortexa
