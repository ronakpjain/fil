// Copyright (c) 2026 FIL contributors.
#include "fil/aarch64/transfer.hpp"

#include <cstdint>

namespace fil::aarch64 {
namespace {

std::int64_t signExtend(std::uint64_t value, unsigned bits) {
    const std::uint64_t mask = (std::uint64_t{1} << bits) - 1;
    value &= mask;
    const std::uint64_t sign = std::uint64_t{1} << (bits - 1);
    if ((value & sign) == 0) return static_cast<std::int64_t>(value);
    return -static_cast<std::int64_t>(((~value) & mask) + 1);
}

unsigned widthBytes(unsigned size) { return 1U << size; }

std::uint64_t addSigned(std::uint64_t base, std::int64_t offset) { return base + static_cast<std::uint64_t>(offset); }

bool memory(const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access, std::uint64_t address,
            unsigned bytes, std::uint64_t& value, bool write) {
    return access(address, bytes, value, write);
}

void writeLoad(Registers& r, unsigned rt, std::uint64_t value, unsigned bytes, bool sign, bool to64) {
    if (sign) {
        const unsigned bits = bytes * 8;
        const std::uint64_t sign = std::uint64_t{1} << (bits - 1);
        value &= (std::uint64_t{1} << bits) - 1;
        if (value & sign) value |= ~((std::uint64_t{1} << bits) - 1);
        if (!to64) value = static_cast<std::uint32_t>(value);
    } else if (!to64 && bytes < 8) {
        value &= (std::uint64_t{1} << (bytes * 8)) - 1;
    }
    r.set(rt, value);
}

bool transferOne(Registers& r, unsigned rt, std::uint64_t address, unsigned bytes, bool load, bool sign, bool to64,
                 const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access) {
    std::uint64_t value = load ? 0 : r.get(rt);
    if (!memory(access, address, bytes, value, !load)) { return false; }
    if (load) { writeLoad(r, rt, value, bytes, sign, to64); }
    return true;
}

} // namespace

bool transfer(Registers& r, std::uint32_t insn, Exclusive& ex,
              const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access) {
    const unsigned rt = insn & 31U;
    const unsigned rn = (insn >> 5) & 31U;
    const unsigned rt2 = (insn >> 10) & 31U;

    // Load/store pair, including post-index, signed-offset, and pre-index.
    if ((insn & (0x3a000000U | (1U << 26))) == 0x28000000U) {
        const unsigned opc = insn >> 30;
        if (opc == 3) return false;
        const unsigned bytes = opc == 2 ? 8 : 4;
        const bool load = (insn & (1U << 22)) != 0;
        const unsigned mode = (insn >> 23) & 3U;
        const auto offset = signExtend((insn >> 15) & 0x7fU, 7) * static_cast<std::int64_t>(bytes);
        const std::uint64_t base = r.get(rn, true);
        const std::uint64_t address = mode == 1 ? base : addSigned(base, offset);
        std::uint64_t first = load ? 0 : r.get(rt);
        std::uint64_t second = load ? 0 : r.get(rt2);
        if (!memory(access, address, bytes, first, !load) || !memory(access, address + bytes, bytes, second, !load)) {
            return false;
        }
        if (load) {
            writeLoad(r, rt, first, bytes, opc == 1, opc == 1 || bytes == 8);
            writeLoad(r, rt2, second, bytes, opc == 1, opc == 1 || bytes == 8);
        }
        if (mode == 1 || mode == 3) r.set(rn, addSigned(base, offset), true);
        if (!load) ex.clear();
        return true;
    }

    // Literal LDR W/X and LDRSW.
    if ((insn & (0x3b000000U | (1U << 26))) == 0x18000000U) {
        const unsigned opc = insn >> 30;
        if (opc == 3) return true; // PRFM has no register/memory callback effect.
        const unsigned bytes = opc == 1 ? 8 : 4;
        const auto displacement = signExtend((insn >> 5) & 0x7ffffU, 19) * 4;
        return transferOne(r, rt, addSigned(r.pc, displacement), bytes, true, opc == 2, opc != 0, access);
    }

    // Exclusive and ordered scalar accesses.
    if ((insn & (0x3f000000U | (1U << 26))) == 0x08000000U) {
        const unsigned size = insn >> 30;
        const unsigned bytes = widthBytes(size);
        const bool load = (insn & (1U << 22)) != 0;
        const bool exclusive = (insn & (1U << 23)) == 0;
        const bool pair = (insn & (1U << 21)) != 0;
        const std::uint64_t address = r.get(rn, true);
        if (pair) {
            const unsigned second_rt = (insn >> 10) & 31U;
            const std::uint64_t total_bytes = bytes * 2;
            if (exclusive && !load) {
                const unsigned status = (insn >> 16) & 31U;
                const bool success = ex.valid && ex.address == address && ex.bytes == total_bytes;
                ex.clear();
                if (success) {
                    std::uint64_t first = r.get(rt);
                    std::uint64_t second = r.get(second_rt);
                    if (!memory(access, address, bytes, first, true) ||
                        !memory(access, address + bytes, bytes, second, true))
                        return false;
                }
                r.set(status, success ? 0 : 1);
                return true;
            }
            std::uint64_t first = load ? 0 : r.get(rt);
            std::uint64_t second = load ? 0 : r.get(second_rt);
            if (!memory(access, address, bytes, first, !load) || !memory(access, address + bytes, bytes, second, !load))
                return false;
            if (load) {
                writeLoad(r, rt, first, bytes, false, bytes == 8);
                writeLoad(r, second_rt, second, bytes, false, bytes == 8);
                if (exclusive) {
                    ex.valid = true;
                    ex.address = address;
                    ex.bytes = static_cast<unsigned>(total_bytes);
                }
            }
            return true;
        }
        if (exclusive && !load) {
            const unsigned status = (insn >> 16) & 31U;
            const bool success = ex.valid && ex.address == address && ex.bytes == bytes;
            ex.clear();
            if (success) {
                std::uint64_t value = r.get(rt);
                if (!memory(access, address, bytes, value, true)) return false;
            }
            r.set(status, success ? 0 : 1);
            return true;
        }
        std::uint64_t value = load ? 0 : r.get(rt);
        if (!memory(access, address, bytes, value, !load)) return false;
        if (load) {
            writeLoad(r, rt, value, bytes, false, bytes == 8);
            if (exclusive) {
                ex.valid = true;
                ex.address = address;
                ex.bytes = bytes;
            }
        } else {
            ex.clear();
        }
        return true;
    }

    // RCpc load-acquire forms (LDAPRB/H/R).
    if ((insn & (0x3ffffc00U | (1U << 26))) == 0x38bfc000U) {
        const unsigned bytes = widthBytes(insn >> 30);
        std::uint64_t value = 0;
        if (!memory(access, r.get(rn, true), bytes, value, false)) return false;
        writeLoad(r, rt, value, bytes, false, bytes == 8);
        return true;
    }

    // Unsigned immediate addressing.
    if ((insn & (0x3b000000U | (1U << 26))) == 0x39000000U) {
        const unsigned size = insn >> 30;
        const unsigned bytes = widthBytes(size);
        const unsigned opc = (insn >> 22) & 3U;
        const bool load = opc != 0;
        const bool sign = opc >= 2;
        const bool to64 = opc == 2;
        if (size == 3 && opc == 2) return true; // PRFM.
        if (sign && bytes == 8) return false;
        const std::uint64_t address = r.get(rn, true) + (((insn >> 10) & 0xfffU) * bytes);
        const bool ok = transferOne(r, rt, address, bytes, load, sign, to64, access);
        if (ok && !load) ex.clear();
        return ok;
    }

    // Unscaled, pre-index, and post-index immediate addressing.
    if ((insn & (0x3b200000U | (1U << 26))) == 0x38000000U) {
        const unsigned size = insn >> 30;
        const unsigned bytes = widthBytes(size);
        const unsigned opc = (insn >> 22) & 3U;
        const unsigned mode = (insn >> 10) & 3U;
        if (size == 3 && opc == 2) return true; // PRFUM.
        if (opc >= 2 && bytes == 8) return false;
        const auto offset = signExtend((insn >> 12) & 0x1ffU, 9);
        const std::uint64_t base = r.get(rn, true);
        const std::uint64_t address = mode == 1 ? base : addSigned(base, offset);
        const bool load = opc != 0;
        const bool ok = transferOne(r, rt, address, bytes, load, opc >= 2, opc == 2, access);
        if (!ok) return false;
        if (mode == 1 || mode == 3) r.set(rn, addSigned(base, offset), true);
        if (!load) ex.clear();
        return true;
    }

    // Register-offset addressing.
    if ((insn & (0x3b200c00U | (1U << 26))) == 0x38200800U) {
        const unsigned size = insn >> 30;
        const unsigned bytes = widthBytes(size);
        const unsigned opc = (insn >> 22) & 3U;
        if (size == 3 && opc == 2) return true; // PRFM register offset.
        if (opc >= 2 && bytes == 8) return false;
        const unsigned rm = (insn >> 16) & 31U;
        const unsigned option = (insn >> 13) & 7U;
        if (option != 2 && option != 3 && option != 6 && option != 7) return false;
        std::uint64_t index = r.get(rm);
        if (option == 2) index = static_cast<std::uint32_t>(index);
        if (option == 6) index = static_cast<std::uint64_t>(signExtend(index, 32));
        if (insn & (1U << 12)) index <<= size;
        const std::uint64_t address = r.get(rn, true) + index;
        const bool ok = transferOne(r, rt, address, bytes, opc != 0, opc >= 2, opc == 2, access);
        if (ok && opc == 0) ex.clear();
        return ok;
    }
    return false;
}

} // namespace fil::aarch64
