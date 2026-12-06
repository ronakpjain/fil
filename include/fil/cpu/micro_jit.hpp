#pragma once

/** @file micro_jit.hpp
 *  @brief Bespoke FilIR stencil JIT: host machine code.
 *
 *  MicroJit compiles a FilIR MicroBlock (straight-line unconditional
 *  integer ops, terminal B/BL) into a single straight-line host
 *  function with one entry point and no internal branches:
 *
 *      void fn(CpuState* state);
 *
 *  Supported hosts carry a stencil emitter (AArch64, x86_64); the AArch64
 *  kernel rides the host flags between ops, while the x86_64 kernel keeps
 *  guest N/Z/C/V in a register (the flag encodings differ) with identical
 *  guest-visible semantics.
 *
 *  The caller guarantees full-block execution (max >= block size),
 *  Thumb/IT/pending/halted checks, and generation validity; the kernel
 *  touches only r0-r12, LR, xPSR NZCV, r15, and instruction_address.
 *  Guest N/Z/C/V ride the host flags between ops on AArch64; Q/GE/IT/ISR/T bits
 *  are preserved. On x86_64 the guest flags live in a register instead.
 *  Code lives in a bump-allocated RX arena for the CPU lifetime. A bounded
 *  exact-key cache indexes immutable kernels by a semantic fingerprint and
 *  verifies full block equality before reuse, so an evicted decoded block can
 *  reattach its kernel without re-emission or another RW->RX transition. LRU
 *  eviction bounds metadata; generated sections themselves remain valid for
 *  the compiler lifetime. Owned descriptors retain addresses embedded in
 *  generated code. Callers still handle executable-write invalidation.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>

namespace fil::cpu {
struct NativeRegionPlan;
class NativeProgram;

struct CpuState;
struct MicroBlock;
struct NativeBlock;
struct NativeTracePlan;
struct NativeExecutionContext;
struct NativeRegionContext;
using NativeRegionFunction = void (*)(NativeRegionContext*);

/** Block kernel with scheduler prefix limits: executes while data and
 *  the limit allow. Returns retired count in the low 32 bits and a
 *  failed-conditional-branch mask (bit i = op i was b_cond with a failed
 *  condition, charged 1 cycle rather than its base cost) in the high 32. */
using MicroFunction = std::uint64_t (*)(CpuState*, std::size_t);
/** Native reversible stencil: commits a precise prefix and publishes exit state. */
using NativeFunction = void (*)(NativeExecutionContext*);

/** Paired host timings for kernel admission. Require a 10% median saving and
 *  wins in at least four of five alternating-order samples; ties decline. */
[[nodiscard]] bool microKernelProfitable(
    std::array<std::uint64_t, 5> native_ns,
    std::array<std::uint64_t, 5> handler_ns) noexcept;

/** Kernel-cache accounting. Lookups are compile requests, so hits are reuse. */
struct MicroKernelCacheStats {
    std::uint64_t lookups{0};
    std::uint64_t hits{0};
    std::uint64_t misses{0};
    std::uint64_t insertions{0};
    std::uint64_t evictions{0};
    std::size_t entries{0};
    std::size_t capacity{0};
};

class MicroJit {
public:
    ~MicroJit();
    MicroJit(const MicroJit&) = delete;
    MicroJit& operator=(const MicroJit&) = delete;

    /** True on hosts with a stencil emitter (AArch64, x86_64); else all compiles decline. */
    [[nodiscard]] static bool hostSupported() noexcept;
    /** True when the control-flow region/program emitter is available. */
    [[nodiscard]] static bool regionHostSupported() noexcept;

    [[nodiscard]] static std::unique_ptr<MicroJit> create(std::string& error);

    /** Compiles a block; returns nullptr (with error set) on decline/failure.
     *  Identical blocks reuse the previously emitted immutable kernel. */
    [[nodiscard]] MicroFunction compile(const MicroBlock& block, std::string& error);

    /** Bounded exact-key kernel cache size (metadata entries, not arena bytes). */
    static constexpr std::size_t kernel_cache_capacity = 256U;

    /** @brief Snapshot of kernel-cache lookups/hits/evictions.
     *  Requires no concurrent compile; MicroJit calls themselves are serialized. */
    [[nodiscard]] MicroKernelCacheStats kernelCacheStats() const noexcept;

    /** Compiles straight-line integer/word-memory ops; branches decline. */
    [[nodiscard]] NativeFunction compileNative(const NativeBlock& block, std::string& error);

    /** Compile a guarded executed trace (up to NativeTracePlan::max_ops). */
    [[nodiscard]] NativeFunction compileNativeTrace(const NativeTracePlan& plan, std::string& error);

    /** Compile actual firmware control flow, including native loop backedges.
     * Unsupported operations exit before their effects. No profile or reuse
     * lookup is involved; each invocation emits a separately owned section.
     * entry_pc seeds graph formation; the function accepts any compiled PC.
     */
    [[nodiscard]] NativeRegionFunction compileRegion(std::span<const std::uint8_t> bytes,
        std::uint32_t base, std::uint32_t entry_pc, std::string& error);

    /** Compile every aligned image entry and link native windows before use.
     * The returned object's address and this compiler must remain stable and
     * alive while its entry functions execute.
     */
    [[nodiscard]] std::unique_ptr<NativeProgram> compileProgram(
        std::span<const std::uint8_t> bytes, std::uint32_t base, std::string& error);

    [[nodiscard]] std::uint64_t compilations() const noexcept { return compilations_; }
    [[nodiscard]] std::uint64_t bytesEmitted() const noexcept { return bytes_emitted_; }

private:
    MicroJit() noexcept = default;
    [[nodiscard]] NativeRegionFunction compileRegionPlan(const NativeRegionPlan&,
        const NativeProgram*, void*& resume, std::string& error);
    MicroFunction compileX86(const MicroBlock& block, std::string& error);
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::uint64_t compilations_{0};
    std::uint64_t bytes_emitted_{0};
};

} // namespace fil::cpu
