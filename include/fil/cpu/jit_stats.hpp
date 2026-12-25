#pragma once

#include <cstdint>

namespace fil::cpu {
/** Execution counters shared by the Thumb and A64 backends. */
struct JitStats {
    std::uint64_t native_compilations{};
    std::uint64_t native_executions{};
    std::uint64_t native_instructions{};
    std::uint64_t folded_idle_instructions{};
    std::uint64_t single_generic{};
};
} // namespace fil::cpu
