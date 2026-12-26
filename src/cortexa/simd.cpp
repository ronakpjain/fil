#include "fil/cortexa/simd.hpp"

#include <bit>
#include <cmath>
#include <cstring>
#include <limits>

namespace fil::cortexa {
namespace {

std::uint64_t maskFor(unsigned bits) { return bits == 64 ? ~std::uint64_t{} : (std::uint64_t{1} << bits) - 1; }

std::uint64_t readLane(const Simd::Vector& value, unsigned lane, unsigned bits) {
    const unsigned offset = lane * bits;
    const std::uint64_t word = offset < 64 ? value.lo : value.hi;
    return (word >> (offset % 64)) & maskFor(bits);
}

void writeLane(Simd::Vector& value, unsigned lane, unsigned bits, std::uint64_t data) {
    const unsigned offset = lane * bits;
    std::uint64_t& word = offset < 64 ? value.lo : value.hi;
    const unsigned shift = offset % 64;
    const auto mask = maskFor(bits) << shift;
    word = (word & ~mask) | ((data << shift) & mask);
}

bool memory(Registers& r, std::uint64_t address, Simd::Vector& value, unsigned bytes, bool load,
            const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access) {
    for (unsigned offset = 0; offset < bytes; offset += 8) {
        const unsigned count = bytes - offset < 8 ? bytes - offset : 8;
        std::uint64_t data = 0;
        if (load) {
            if (!access(address + offset, count, data, false)) return false;
            if (offset == 0)
                value.lo = data;
            else
                value.hi = data;
        } else {
            data = offset == 0 ? value.lo : value.hi;
            if (!access(address + offset, count, data, true)) return false;
        }
    }
    (void)r;
    return true;
}

} // namespace

bool Simd::execute(Registers& r, std::uint32_t insn,
                   const std::function<bool(std::uint64_t, unsigned, std::uint64_t&, bool)>& access) {
    const unsigned rd = insn & 31U;
    const unsigned rn = (insn >> 5U) & 31U;
    const unsigned rm = (insn >> 16U) & 31U;

    // Advanced SIMD load/store (unsigned immediate), including scalar B/H/S/D
    // and full D/Q vector transfers.
    if ((insn & 0x3f000000U) == 0x3d000000U) {
        const unsigned opc = (insn >> 22U) & 3U;
        const unsigned size = (insn >> 30U) & 3U;
        const unsigned count = opc >= 2U ? 16U : 1U << size;
        const std::uint64_t address = r.get(rn, true) + (((insn >> 10U) & 0xfffU) * count);
        Vector data = v[rd];
        const bool load = (opc & 1U) != 0;
        if (!memory(r, address, data, count, load, access)) return false;
        if (load) {
            v[rd] = data;
            if (count < 16) {
                v[rd].hi = 0;
                if (count < 8) v[rd].lo &= maskFor(count * 8);
            }
        }
        return true;
    }

    // SIMD pair load/store, scaled signed imm7.
    if ((insn & 0x3e000000U) == 0x2c000000U && (insn & (1U << 26U)) != 0) {
        const bool load = (insn & (1U << 22U)) != 0;
        const unsigned size = (insn >> 30U) & 3U;
        const unsigned bytes = size == 0 ? 4U : size == 1 ? 8U : 16U;
        const int imm = static_cast<int>((insn >> 15U) & 0x7fU);
        const int signed_imm = (imm & 0x40) ? imm - 0x80 : imm;
        const std::uint64_t base = r.get(rn, true);
        if (size == 3) return false;
        const auto offset = static_cast<std::uint64_t>(signed_imm) * bytes;
        const unsigned mode = (insn >> 23U) & 3U;
        const std::uint64_t address = mode == 1U ? base : base + offset;
        const unsigned rt2 = (insn >> 10U) & 31U;
        Vector first = load ? Vector{} : v[rd];
        Vector second = load ? Vector{} : v[rt2];
        if (!memory(r, address, first, bytes, load, access) || !memory(r, address + bytes, second, bytes, load, access))
            return false;
        if (load) {
            v[rd] = first;
            v[rt2] = second;
        }
        if (mode == 1U || mode == 3U) r.set(rn, base + offset, true);
        return true;
    }

    // MOVI (byte mask / replicated immediate), the common zero-fill pattern.
    if ((insn & 0x9ff80c00U) == 0x0f000400U) {
        const unsigned imm8 = (((insn >> 16U) & 7U) << 5U) | ((insn >> 5U) & 31U);
        const unsigned cmode = (insn >> 12U) & 15U;
        const bool q = (insn >> 30U) & 1U;
        std::uint64_t pattern = imm8;
        unsigned element_bits = 8;
        const bool invert = insn & (1U << 29);
        if (cmode == 14U && invert) {
            element_bits = 64;
            pattern = 0;
            for (unsigned i = 0; i < 8; ++i) {
                if (imm8 & (1U << i)) pattern |= 0xffULL << (8 * i);
            }
        } else if (cmode < 12 && !(cmode & 1)) {
            element_bits = cmode < 8 ? 32 : 16;
            pattern <<= (cmode & 6) * 4;
            if (invert) pattern = ~pattern;
        } else if (cmode == 12 || cmode == 13) {
            element_bits = 32;
            const unsigned shift = cmode == 12 ? 8 : 16;
            pattern = (pattern << shift) | maskFor(shift);
            if (invert) pattern = ~pattern;
        } else if (cmode != 14) {
            return false;
        }
        const std::uint64_t lane = pattern & maskFor(element_bits);
        const unsigned lanes = (q ? 128U : 64U) / element_bits;
        Vector result{};
        for (unsigned i = 0; i < lanes; ++i) writeLane(result, i, element_bits, lane);
        v[rd] = result;
        return true;
    }

    // ORR/AND/EOR/BIC vector register forms.
    if ((insn & 0x9f201c00U) == 0x0e201c00U) {
        const unsigned kind = ((insn >> 27) & 4) | ((insn >> 22) & 3);
        const bool q = (insn >> 30U) & 1U;
        Vector result{};
        const unsigned words = q ? 2U : 1U;
        for (unsigned i = 0; i < words; ++i) {
            const std::uint64_t a = i ? v[rn].hi : v[rn].lo;
            const std::uint64_t b = i ? v[rm].hi : v[rm].lo;
            const auto d = i ? v[rd].hi : v[rd].lo;
            std::uint64_t value{};
            switch (kind) {
            case 0: value = a & b; break;
            case 1: value = a & ~b; break;
            case 2: value = a | b; break;
            case 3: value = a | ~b; break;
            case 4: value = a ^ b; break;
            case 5: value = (a & d) | (b & ~d); break;
            case 6: value = (a & b) | (d & ~b); break;
            default: value = (a & ~b) | (d & b); break;
            }
            if (i)
                result.hi = value;
            else
                result.lo = value;
        }
        v[rd] = result;
        return true;
    }

    // FMOV between a GPR and the low scalar lane.
    if ((insn & 0xfffefc00U) == 0x1e260000U || (insn & 0xfffefc00U) == 0x9e660000U) {
        const auto mask = maskFor((insn >> 31) ? 64 : 32);
        const bool from_gpr = (insn & (1U << 16U)) != 0;
        if (from_gpr)
            v[rd] = {r.get(rn) & mask, 0};
        else
            r.set(rd, v[rn].lo & mask);
        return true;
    }

    // Scalar FMOV immediate.
    if ((insn & 0x5f201c00U) == 0x1e201000U) {
        const unsigned type = (insn >> 22U) & 3U;
        const bool is_double = type == 1U;
        if (!is_double && type != 0U) return false;
        const unsigned imm8 = (insn >> 13U) & 0xffU;
        const unsigned sign = imm8 >> 7U;
        const unsigned b = (imm8 >> 6U) & 1U;
        v[rd].hi = 0;
        if (is_double) {
            const std::uint64_t exp = (static_cast<std::uint64_t>(!b) << 10U) |
                                      (static_cast<std::uint64_t>(b) * 0x3fcU) | ((imm8 >> 4U) & 3U);
            v[rd].lo = (static_cast<std::uint64_t>(sign) << 63U) | (exp << 52U) |
                       (static_cast<std::uint64_t>(imm8 & 15U) << 48U);
        } else {
            const std::uint32_t exp = (static_cast<std::uint32_t>(!b) << 7U) | (static_cast<std::uint32_t>(b) * 0x7cU) |
                                      ((imm8 >> 4U) & 3U);
            v[rd].lo = (static_cast<std::uint32_t>(sign) << 31U) | (exp << 23U) | ((imm8 & 15U) << 19U);
        }
        return true;
    }

    // Scalar FP add/sub/mul/div.
    if ((insn & 0x5f200c00U) == 0x1e200800U) {
        const unsigned type = (insn >> 22U) & 3U;
        const bool is_double = type == 1U;
        if (!is_double && type != 0U) return false;
        const unsigned bits = is_double ? 64U : 32U;
        const unsigned opcode = (insn >> 12U) & 15U;
        const std::uint64_t mask = maskFor(bits);
        const auto a_bits = readLane(v[rn], 0, bits);
        const auto b_bits = readLane(v[rm], 0, bits);
        double a = is_double ? std::bit_cast<double>(a_bits) : std::bit_cast<float>(static_cast<std::uint32_t>(a_bits));
        double b = is_double ? std::bit_cast<double>(b_bits) : std::bit_cast<float>(static_cast<std::uint32_t>(b_bits));
        double out{};
        switch (opcode) {
        case 0: out = a * b; break;
        case 1: out = a / b; break;
        case 2: out = a + b; break;
        case 3: out = a - b; break;
        default: return false;
        }
        v[rd].hi = 0;
        if (is_double)
            v[rd].lo = std::bit_cast<std::uint64_t>(out) & mask;
        else
            v[rd].lo = std::bit_cast<std::uint32_t>(static_cast<float>(out));
        return true;
    }

    return false;
}

} // namespace fil::cortexa
