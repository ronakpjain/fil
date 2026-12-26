#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace fil::aarch64 {

/// @brief Builds a flattened device tree for FIL's AArch64 Linux machine.
/// @param ram_bytes RAM size beginning at physical address 0x40000000.
/// @param bootargs Linux kernel command line.
/// @param initrd_start Inclusive physical start; zero disables the initrd properties.
/// @param initrd_end Exclusive physical end; zero disables the initrd properties.
/// @return A version-17 DTB byte vector, or an empty vector for invalid input.
std::vector<std::uint8_t> deviceTree(std::uint64_t ram_bytes, std::string_view bootargs, std::uint64_t initrd_start,
                                     std::uint64_t initrd_end, std::string_view cpu = "arm,cortex-a53",
                                     bool disk = false);

} // namespace fil::aarch64
