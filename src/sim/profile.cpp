#include "fil/sim/profile.hpp"

#include <algorithm>

namespace fil::sim {
void ProfileSampler::clear() noexcept {
    counts_.clear();
    total_instructions_ = 0U;
}

void ProfileSampler::record(const std::uint64_t pc, const std::uint64_t instructions) {
    if (instructions == 0U) return;
    counts_[pc] += instructions;
    total_instructions_ += instructions;
}

ProfileSummary ProfileSampler::summary(const std::size_t top) const {
    ProfileSummary summary;
    summary.total_instructions = total_instructions_;
    summary.unique_pcs = counts_.size();
    std::vector<ProfileBucket> buckets;
    buckets.reserve(counts_.size());
    for (const auto& [pc, instructions] : counts_) buckets.push_back({pc, instructions});
    std::sort(buckets.begin(), buckets.end(), [](const ProfileBucket& left, const ProfileBucket& right) {
        if (left.instructions != right.instructions) return left.instructions > right.instructions;
        return left.pc < right.pc;
    });
    if (buckets.size() > top) buckets.resize(top);
    summary.top = std::move(buckets);
    return summary;
}
} // namespace fil::sim
