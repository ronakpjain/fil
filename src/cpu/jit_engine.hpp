#pragma once

#include "cpu/code_arena.hpp"
#include "fil/cpu/jit_stats.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

#if (defined(__aarch64__) || defined(_M_ARM64)) && (defined(__unix__) || defined(__APPLE__))
#define FIL_NATIVE_JIT_AARCH64 1
#elif (defined(__x86_64__) || defined(_M_X64)) && (defined(__unix__) || defined(__APPLE__))
#define FIL_NATIVE_JIT_X86_64 1
#endif

namespace fil::cpu {

inline constexpr std::size_t maxJitBlockOps = 64;

inline constexpr bool nativeHostSupported() noexcept {
#if defined(FIL_NATIVE_JIT_AARCH64) || defined(FIL_NATIVE_JIT_X86_64)
    return std::endian::native == std::endian::little;
#else
    return false;
#endif
}

// Guest caches decide when an image is stale. The engine owns publication,
// the native call ABI and accounting. A Thumb image appends linked regions
// behind one dispatcher; an A64 cache slot replaces its entire image.
template <class Entry> class JitEngine {
public:
    class Image {
    public:
        explicit Image(std::size_t capacity)
            : arena_(capacity) {}

        void reset() noexcept {
            entry_ = nullptr;
            arena_.reset();
        }
        [[nodiscard]] bool ready() const noexcept { return entry_ != nullptr; }

    private:
        friend class JitEngine;
        CodeArena arena_;
        Entry entry_{};
    };

    template <class Unit>
    [[nodiscard]] std::uint8_t* publish(Image& image, const std::vector<Unit>& code, std::size_t prefix = 0,
                                        std::size_t alignment = 1) noexcept {
        if (!nativeHostSupported() || code.empty()) return nullptr;
        const auto bytes = code.size() * sizeof(Unit);
        auto* installed = image.arena_.install(code.data(), bytes, prefix, alignment);
        if (!installed) return nullptr;
        if (!image.ready()) image.entry_ = std::bit_cast<Entry>(installed);
        ++stats.compilations;
        stats.bytes_emitted += bytes;
        return installed;
    }

    template <class Context> auto dispatch(const Image& image, Context& context) {
        ++stats.executions;
        return image.entry_(&context);
    }

    void retire(std::uint64_t count, bool folded_idle = false) noexcept {
        stats.instructions += count;
        if (folded_idle) stats.folded_idle_instructions += count;
    }

    NativeJitStats stats{};
};
} // namespace fil::cpu
