#pragma once

#include <cstdint>
#include <span>

namespace fil::mem {
// Use backing bytes so aliased mappings and device DMA share an address space.
// The owner must unregister before destroying the validity flag.
void reserve(std::span<const std::uint8_t> bytes, bool& valid);
void unreserve(bool& valid);
void notifyWrite(std::span<const std::uint8_t> bytes) noexcept;
} // namespace fil::mem
