#pragma once

/** @file profile.hpp
 *  @brief Deterministic weighted PC profiler shared by boards and UIs.
 */

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace fil::sim {
/** @brief One PC and the number of instructions attributed to it. */
struct ProfileBucket {
    std::uint64_t pc{0};
    std::uint64_t instructions{0};
};

/** @brief Bounded summary of a profile sampler for display and JSON. */
struct ProfileSummary {
    std::uint64_t total_instructions{0};
    std::size_t unique_pcs{0};
    std::vector<ProfileBucket> top;
};

/**
 * @brief Accumulates instruction weights per PC.
 *
 * Callers record the PC at an execution boundary with the number of retired
 * instructions since the previous boundary. Results are deterministic: equal
 * weights sort by ascending PC.
 */
class ProfileSampler {
public:
    void clear() noexcept;
    void record(std::uint64_t pc, std::uint64_t instructions = 1U);
    [[nodiscard]] bool empty() const noexcept { return total_instructions_ == 0U; }
    [[nodiscard]] std::uint64_t totalInstructions() const noexcept { return total_instructions_; }
    [[nodiscard]] ProfileSummary summary(std::size_t top = 8U) const;

private:
    std::unordered_map<std::uint64_t, std::uint64_t> counts_;
    std::uint64_t total_instructions_{0};
};
} // namespace fil::sim
