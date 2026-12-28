#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace fil::cpu {
/** @brief Why one native JIT span returned control to the caller. */
enum class JitSpanReason : std::uint8_t {
    budget = 0U, ///< Instruction or cycle budget exhausted before the next block.
    fallback = 1U, ///< Unsupported instruction, MMIO, IT block, fault, or EXC_RETURN.
    uncompiled = 2U, ///< Branched to a valid code address not yet compiled.
    invalid = 3U, ///< Entry CPU state cannot run natively (halted, IT, pending, odd PC).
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

/** Fixed-size history; only observers allocate when requesting a snapshot. */
class JitSpanHistory {
public:
    void clear() noexcept { head_ = count_ = 0; }
    void record(JitSpan span) noexcept {
        spans_[head_] = span;
        head_ = (head_ + 1) % spans_.size();
        if (count_ < spans_.size()) ++count_;
    }
    [[nodiscard]] std::vector<JitSpan> recent() const {
        std::vector<JitSpan> result;
        result.reserve(count_);
        const auto start = head_ + spans_.size() - count_;
        for (std::size_t i = 0; i < count_; ++i) { result.push_back(spans_[(start + i) % spans_.size()]); }
        return result;
    }

private:
    std::array<JitSpan, 64> spans_{};
    std::size_t head_{}, count_{};
};

/** Execution counters shared by the Thumb and A64 backends. */
struct JitStats {
    std::uint64_t native_compilations{};
    std::uint64_t native_executions{};
    std::uint64_t native_instructions{};
    std::uint64_t folded_idle_instructions{};
    std::uint64_t single_generic{};
};

/** @brief Basic JIT diagnostic counters. */
struct NativeJitStats {
    std::uint64_t compilations{};
    std::uint64_t executions{};
    std::uint64_t instructions{};
    std::uint64_t folded_idle_instructions{};
    std::uint64_t bytes_emitted{};

    [[nodiscard]] JitStats snapshot(std::uint64_t single = 0) const noexcept {
        return {compilations, executions, instructions, folded_idle_instructions, single};
    }
};
} // namespace fil::cpu
