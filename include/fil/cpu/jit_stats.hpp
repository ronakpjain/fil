#pragma once

#include <cstdint>
#include <string_view>

namespace fil::cpu {
/** @brief Why one native JIT span returned control to the caller. */
enum class JitSpanReason : std::uint8_t {
    budget,
    fallback,
    uncompiled,
    invalid,
};

[[nodiscard]] inline std::string_view jitSpanReasonName(const JitSpanReason reason) noexcept {
    switch (reason) {
    case JitSpanReason::budget: return "budget";
    case JitSpanReason::fallback: return "fallback";
    case JitSpanReason::uncompiled: return "uncompiled";
    case JitSpanReason::invalid: return "invalid";
    }
    return "unknown";
}

/** @brief One observed native execution span (entry PC to next PC). */
struct JitSpan {
    std::uint64_t entry_pc{};
    std::uint64_t exit_pc{};
    std::uint64_t last_instr_pc{};
    std::uint64_t instructions{};
    std::uint64_t cycles{};
    JitSpanReason reason{JitSpanReason::budget};
    bool folded_idle{};
};
/** Execution counters shared by the Thumb and A64 backends. */
struct JitStats {
    std::uint64_t native_compilations{};
    std::uint64_t native_executions{};
    std::uint64_t native_instructions{};
    std::uint64_t folded_idle_instructions{};
    std::uint64_t single_generic{};
};
} // namespace fil::cpu
