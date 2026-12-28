#pragma once

#include <array>
#include <cstdint>

namespace fil::cortexa {

struct Registers {
    std::array<std::uint64_t, 31> x{};
    std::uint64_t sp{};
    std::uint64_t pc{};
    std::uint32_t pstate{};

    [[nodiscard]] std::uint64_t get(unsigned index, bool stack = false) const {
        if (index == 31U) { return stack ? sp : 0U; }
        return index < x.size() ? x[index] : 0U;
    }

    void set(unsigned index, std::uint64_t value, bool stack = false) {
        if (index == 31U) {
            if (stack) { sp = value; }
        } else if (index < x.size()) {
            x[index] = value;
        }
    }

    [[nodiscard]] bool condition(unsigned cond) const {
        const bool n = (pstate & (1U << 31U)) != 0U;
        const bool z = (pstate & (1U << 30U)) != 0U;
        const bool c = (pstate & (1U << 29U)) != 0U;
        const bool v = (pstate & (1U << 28U)) != 0U;
        switch (cond & 15U) {
        case 0: return z;
        case 1: return !z;
        case 2: return c;
        case 3: return !c;
        case 4: return n;
        case 5: return !n;
        case 6: return v;
        case 7: return !v;
        case 8: return c && !z;
        case 9: return !c || z;
        case 10: return n == v;
        case 11: return n != v;
        case 12: return !z && n == v;
        case 13: return z || n != v;
        case 14:
        case 15: return true;
        default: return false;
        }
    }
};

[[nodiscard]] bool integer(Registers& r, std::uint32_t insn);
[[nodiscard]] std::uint64_t logicalMask(std::uint32_t insn);

} // namespace fil::cortexa
