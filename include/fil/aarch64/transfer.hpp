// Copyright (c) 2026 FIL contributors.
#pragma once

#include "fil/aarch64/registers.hpp"

#include <cstdint>
#include <functional>

namespace fil::aarch64 {

struct Exclusive {
    bool valid{};
    std::uint64_t address{};
    unsigned bytes{};

    void clear() noexcept {
        valid = false;
        address = 0;
        bytes = 0;
    }
};

// Executes one A64 scalar load/store instruction. The PC is not advanced.
// The memory callback returns false on a fault; in that case no destination
// register or writeback is performed.
bool transfer(Registers& r, std::uint32_t insn, Exclusive& ex,
              const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access);

} // namespace fil::aarch64
