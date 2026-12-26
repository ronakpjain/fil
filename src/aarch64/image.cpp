#include "fil/aarch64/image.hpp"
#include "fil/common/little_endian.hpp"

#include <algorithm>
#include <array>
#include <cstring>

namespace fil::aarch64 {
namespace {
bool load(std::istream& file, std::span<std::uint8_t> dest, std::uint64_t& size) {
    file.seekg(0, std::ios::end);
    const std::streamoff length = file.tellg();
    if (length <= 0 || static_cast<std::uint64_t>(length) > dest.size()) { return false; }
    size = static_cast<std::uint64_t>(length);
    file.seekg(0);
    return static_cast<bool>(file.read(reinterpret_cast<char*>(dest.data()), length));
}
} // namespace

bool loadImage(std::istream& kernel, std::istream* initrd, std::span<std::uint8_t> ram, BootLayout& layout) {
    constexpr std::uint64_t block = 2U << 20;
    std::array<std::uint8_t, 64> header{};
    if (!kernel.read(reinterpret_cast<char*>(header.data()), header.size()) ||
        std::memcmp(header.data() + 56, "ARM\x64", 4) != 0 || ram.size() < block) {
        return false;
    }
    const auto offset = readLittle<std::uint64_t>(header, 8);
    const auto reserved = readLittle<std::uint64_t>(header, 16);
    const auto flags = readLittle<std::uint64_t>(header, 24);
    const auto top = (ram.size() - block) & ~(block - 1);
    if ((flags & 1) || (flags & 6) > 2 || !reserved || offset >= top || reserved > top - offset) { return false; }
    std::uint64_t size{};
    if (!load(kernel, ram.subspan(offset, top - offset), size)) { return false; }
    layout = {.entry = ram_base + offset, .dtb = ram_base + top};
    if (initrd) {
        const auto start = (offset + std::max(size, reserved) + 4095) & ~std::uint64_t{4095};
        if (start >= top || !load(*initrd, ram.subspan(start, top - start), size)) { return false; }
        layout.initrd_start = ram_base + start;
        layout.initrd_end = layout.initrd_start + size;
    }
    return true;
}
} // namespace fil::aarch64
