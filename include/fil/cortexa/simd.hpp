#pragma once

#include "fil/cortexa/registers.hpp"

#include <array>
#include <cstdint>
#include <functional>

namespace fil::cortexa {

struct Simd {
    struct Vector {
        std::uint64_t lo{};
        std::uint64_t hi{};
    };

    std::array<Vector, 32> v{};
    std::uint32_t fpcr{};
    std::uint32_t fpsr{};

    bool execute(Registers& r, std::uint32_t insn,
                 const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access);
};

} // namespace fil::cortexa
