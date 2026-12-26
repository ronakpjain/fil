#pragma once

#include <cstdint>
#include <istream>
#include <span>

namespace fil::aarch64 {
inline constexpr std::uint64_t ram_base = 0x40000000;

struct BootLayout {
    std::uint64_t entry{}, initrd_start{}, initrd_end{}, dtb{};
};

// Linux arm64 boot protocol: reserve image_size (including BSS) and keep
// the device tree in a separate 2 MiB region with normal memory attributes.
bool loadImage(std::istream& kernel, std::istream* initrd, std::span<std::uint8_t> ram, BootLayout& layout);
} // namespace fil::aarch64
