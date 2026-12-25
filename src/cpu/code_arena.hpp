#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/mman.h>
#endif

namespace fil::cpu {

class CodeArena {
public:
    explicit CodeArena(const std::size_t capacity) noexcept
        : capacity_(capacity) {}

    ~CodeArena() {
#if defined(__unix__) || defined(__APPLE__)
        if (data_ != nullptr) { (void)::munmap(data_, capacity_); }
#endif
    }

    CodeArena(const CodeArena&) = delete;
    CodeArena& operator=(const CodeArena&) = delete;

    void reset() noexcept { used_ = 0U; }

    [[nodiscard]] std::uint8_t* install(const void* source, const std::size_t size, const std::size_t prefix = 0U,
                                        const std::size_t alignment = 1U) noexcept {
#if defined(__unix__) || defined(__APPLE__)
        if (!alignment || prefix > capacity_ - used_) return nullptr;
        const auto available = capacity_ - used_ - prefix;
        const auto padding = (alignment - size % alignment) % alignment;
        if (size > available || padding > available - size) return nullptr;
        if (!data_) {
            void* allocation = ::mmap(nullptr, capacity_, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
            if (allocation == MAP_FAILED) return nullptr;
            data_ = static_cast<std::uint8_t*>(allocation);
        }
        if (sealed_ && ::mprotect(data_, capacity_, PROT_READ | PROT_WRITE) != 0) { return nullptr; }
        sealed_ = false;
        std::memset(data_ + used_, 0, prefix);
        auto* result = data_ + used_ + prefix;
        std::memcpy(result, source, size);
        std::memset(result + size, 0, padding);
        const auto end = result + size + padding;
#if defined(__GNUC__) || defined(__clang__)
        __builtin___clear_cache(reinterpret_cast<char*>(result), reinterpret_cast<char*>(end));
#endif
        if (::mprotect(data_, capacity_, PROT_READ | PROT_EXEC) != 0) { return nullptr; }
        sealed_ = true;
        used_ += prefix + size + padding;
        return result;
#else
        (void)source;
        (void)size;
        (void)prefix;
        (void)alignment;
        return nullptr;
#endif
    }

private:
    std::uint8_t* data_{};
    std::size_t capacity_{};
    std::size_t used_{};
    bool sealed_{};
};

} // namespace fil::cpu
