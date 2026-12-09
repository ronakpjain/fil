#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <thread>
#include <utility>
#include <vector>

#if defined(__APPLE__) && defined(__aarch64__)
#include <sys/sysctl.h>
#endif

namespace fil::sim::detail {

inline void laneSpinPause() noexcept {
#if defined(__i386__) || defined(__x86_64__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    __asm__ __volatile__("yield");
#else
    std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}

inline std::uint64_t laneCycleCount() noexcept {
#if defined(__aarch64__)
    std::uint64_t v;
    __asm__ __volatile__("mrs %0, cntvct_el0" : "=r"(v));
    return v;
#elif defined(__x86_64__) || defined(_M_X64)
    return static_cast<std::uint64_t>(__builtin_ia32_rdtsc());
#else
    return static_cast<std::uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
#endif
}

inline std::uint64_t laneCyclesPerMicrosecond() noexcept {
#if defined(__aarch64__)
    std::uint64_t freq = 0U;
    __asm__ __volatile__("mrs %0, cntfrq_el0" : "=r"(freq));
    if (freq >= 1000000U) return freq / 1000000U;
#endif
    static const std::uint64_t value = [] {
        const auto t0 = std::chrono::steady_clock::now();
        const auto c0 = laneCycleCount();
        while (std::chrono::steady_clock::now() - t0 < std::chrono::microseconds{200}) {}
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - t0).count();
        const auto c = laneCycleCount() - c0;
        return (ns <= 0 || c == 0U) ? std::uint64_t{1000U} : (c / static_cast<std::uint64_t>(ns)) * 1000U;
    }();
    return value;
}

inline std::size_t laneExecutionSlots() noexcept {
#if defined(__APPLE__) && defined(__aarch64__)
    unsigned cores = 0U;
    std::size_t sz = sizeof(cores);
    if (sysctlbyname("hw.perflevel0.physicalcpu", &cores, &sz, nullptr, 0U) == 0
        && sz == sizeof(cores) && cores != 0U) return cores;
#endif
    return std::max(1U, std::thread::hardware_concurrency());
}

inline std::size_t laneActiveExecutionSlots(
    const std::vector<std::uint64_t>& costs, const std::size_t max_slots) noexcept {
    if (costs.empty() || max_slots == 0U) return 0U;
    std::uint64_t total = 0U, largest = 0U;
    for (const auto cost : costs) {
        if (cost == 0U || total > UINT64_MAX - cost) return max_slots;
        total += cost;
        largest = std::max(largest, cost);
    }
    return std::min(max_slots, static_cast<std::size_t>((total + largest - 1U) / largest));
}

/** @brief Persistent worker pool that executes board lanes across rendezvous windows. */
class LaneWorkers {
public:
    LaneWorkers(std::size_t count, std::function<void(std::size_t)> work)
        : LaneWorkers(count, std::move(work), count == 0U ? 0U : count - 1U) {}

    LaneWorkers(std::size_t count, std::function<void(std::size_t)> work, std::size_t bg)
        : work_(std::move(work)), failures_(count), order_(count), costs_(count),
          count_(count), worker_count_(std::min(count, bg)) {
        for (std::size_t i = 0U; i < count_; ++i) order_[i] = i;
        threads_.reserve(worker_count_);
        try {
            for (std::size_t w = 0U; w < worker_count_; ++w) {
                threads_.emplace_back([this, w] { workerLoop(w); });
            }
        } catch (...) {
            startup_failed_.store(true, std::memory_order_relaxed);
            ready_.store(true, std::memory_order_release);
            ready_.notify_all();
            throw;
        }
        ready_.store(true, std::memory_order_release);
        ready_.notify_all();
    }

    ~LaneWorkers() {
        stopping_.store(true, std::memory_order_relaxed);
        generation_.fetch_add(1U, std::memory_order_release);
        generation_.notify_all();
        threads_.clear();
    }

    LaneWorkers(const LaneWorkers&) = delete;
    LaneWorkers& operator=(const LaneWorkers&) = delete;

    void run(std::function<void(std::size_t)> work) {
        work_ = std::move(work);
        struct Clear { std::function<void(std::size_t)>& w; ~Clear() { w = {}; } } clear{work_};
        run();
    }

    void run() {
        std::sort(order_.begin(), order_.end(), [&](auto a, auto b) {
            return costs_[a] != costs_[b] ? costs_[a] > costs_[b] : a < b;
        });
        const std::size_t avail = std::min(count_, worker_count_ + 1U);
        execution_slots_ = width_limited_ ? laneActiveExecutionSlots(costs_, avail) : avail;
        next_index_.store(0U, std::memory_order_relaxed);
        remaining_.store(worker_count_, std::memory_order_relaxed);
        const auto t0 = laneCycleCount();
        generation_.fetch_add(1U, std::memory_order_seq_cst);
        if (parked_.load(std::memory_order_seq_cst) != 0U) generation_.notify_all();
        drain();
        const auto wait_until = t0 + spin_cycles_.load(std::memory_order_relaxed);
        for (auto rem = remaining_.load(std::memory_order_acquire); rem != 0U;
             rem = remaining_.load(std::memory_order_acquire)) {
            if (laneCycleCount() < wait_until) { laneSpinPause(); continue; }
            remaining_.wait(rem, std::memory_order_seq_cst);
        }
        const auto us = laneCyclesPerMicrosecond();
        spin_cycles_.store(std::clamp((laneCycleCount() - t0) * 4U, us * 10U, us * 250U), std::memory_order_relaxed);
        std::exception_ptr first;
        for (auto& f : failures_) {
            auto ex = std::exchange(f, {});
            if (!first && ex) first = std::move(ex);
        }
        if (first) std::rethrow_exception(first);
    }

    void setWidthLimited(const bool limited) noexcept { width_limited_ = limited; }

private:
    void workerLoop(const std::size_t w) noexcept {
        ready_.wait(false, std::memory_order_acquire);
        if (startup_failed_.load(std::memory_order_relaxed)) return;
        std::uint64_t obs = 0U;
        for (;;) {
            const auto until = laneCycleCount() + spin_cycles_.load(std::memory_order_relaxed);
            while (generation_.load(std::memory_order_acquire) == obs) {
                if (laneCycleCount() < until) { laneSpinPause(); continue; }
                parked_.fetch_add(1U, std::memory_order_seq_cst);
                generation_.wait(obs, std::memory_order_seq_cst);
                parked_.fetch_sub(1U, std::memory_order_seq_cst);
            }
            obs = generation_.load(std::memory_order_acquire);
            if (stopping_.load(std::memory_order_relaxed)) return;
            if (!width_limited_ || w + 1U < execution_slots_) drain();
            if (remaining_.fetch_sub(1U, std::memory_order_acq_rel) == 1U) remaining_.notify_one();
        }
    }

    void drain() noexcept {
        for (;;) {
            const auto pos = next_index_.fetch_add(1U, std::memory_order_relaxed);
            if (pos >= count_) return;
            const auto idx = order_[pos];
            const auto start = laneCycleCount();
            try { work_(idx); } catch (...) { failures_[idx] = std::current_exception(); }
            costs_[idx] = std::max(costs_[idx] / 2U, laneCycleCount() - start);
        }
    }

    std::function<void(std::size_t)> work_;
    std::vector<std::exception_ptr> failures_;
    std::vector<std::size_t> order_;
    std::vector<std::uint64_t> costs_;
    std::size_t count_, worker_count_, execution_slots_{1U};
    std::atomic<std::uint64_t> spin_cycles_{laneCyclesPerMicrosecond() * 20U};
    bool width_limited_{false};
    alignas(64) std::atomic<std::uint64_t> generation_{0U};
    alignas(64) std::atomic<std::size_t> remaining_{0U};
    alignas(64) std::atomic<std::size_t> next_index_{0U};
    alignas(64) std::atomic<std::size_t> parked_{0U};
    std::atomic<bool> stopping_{false}, ready_{false}, startup_failed_{false};
    std::vector<std::jthread> threads_;
};

} // namespace fil::sim::detail
