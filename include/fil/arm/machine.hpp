#pragma once

#include "fil/arm/devices.hpp"
#include "fil/arm/jit.hpp"
#include "fil/arm/simd.hpp"
#include "fil/arm/system.hpp"
#include "fil/arm/transfer.hpp"

#include <span>

namespace fil::arm {
enum class Stop {
    running,
    poweroff,
    unsupported,
    unhandled_fault
};

class Machine {
public:
    explicit Machine(std::span<std::uint8_t> memory)
        : ram(memory) {
        regs.pstate = 0x3c5;
    }
    Registers regs{};
    System system{};
    Devices devices{};
    Simd simd{};
    std::uint64_t instructions{}, compiled{};
    std::uint32_t opcode{};
    Stop step(unsigned limit = 1);

private:
    std::span<std::uint8_t> ram;
    Exclusive exclusive{};
    Jit jit;
    struct Site {
        std::uint64_t pc{};
        unsigned visits{};
    };
    std::array<Site, 256> sites{};
    bool aborted{};
    Translation translate(std::uint64_t va, Access kind);
    bool access(std::uint64_t va, unsigned bytes, std::uint64_t& value, bool write);
    void abort(std::uint64_t va, Access kind, std::uint32_t fault);
    Stop execute();
};
} // namespace fil::arm
