#include "fil/cortexa/registers.hpp"

#include <bit>
#include <cstdint>
#include <limits>

namespace fil::cortexa {
namespace {
constexpr std::uint64_t mask(unsigned width) { return width == 64U ? ~0ULL : ((1ULL << width) - 1ULL); }
constexpr std::uint64_t signBit(unsigned width) { return 1ULL << (width - 1U); }
constexpr std::uint64_t signExtend(std::uint64_t value, unsigned bits) {
    const auto m = mask(bits);
    value &= m;
    return (value ^ signBit(bits)) - signBit(bits);
}
constexpr std::uint64_t rotateRight(std::uint64_t value, unsigned amount, unsigned width) {
    const auto m = mask(width);
    amount %= width;
    value &= m;
    return amount == 0U ? value : ((value >> amount) | (value << (width - amount))) & m;
}
void nzcv(Registers& r, std::uint64_t result, unsigned width, bool carry, bool overflow) {
    const auto sign = signBit(width);
    r.pstate = (r.pstate & 0x0fffffffU) | ((result & sign) != 0U ? 1U << 31U : 0U) |
               ((result & mask(width)) == 0U ? 1U << 30U : 0U) | (carry ? 1U << 29U : 0U) | (overflow ? 1U << 28U : 0U);
}
std::uint64_t add(std::uint64_t a, std::uint64_t b, bool carry, unsigned width, Registers& r, bool flags) {
    const auto m = mask(width);
    a &= m;
    b &= m;
    const auto first = a + b;
    const auto second = first + (carry ? 1U : 0U);
    const auto out = second & m;
    if (flags) {
        const bool c = width == 64U ? (first < a || (carry && second == 0U)) : (first > m || second > m);
        const auto lowMask = signBit(width) - 1U;
        const auto lowSum = (a & lowMask) + (b & lowMask) + (carry ? 1U : 0U);
        const bool carryIntoSign = (lowSum & signBit(width)) != 0U;
        const bool v = carryIntoSign != c;
        nzcv(r, out, width, c, v);
    }
    return out;
}
std::uint64_t sub(std::uint64_t a, std::uint64_t b, bool borrow, unsigned width, Registers& r, bool flags) {
    const auto m = mask(width);
    a &= m;
    b &= m;
    const auto subtrahend = b + (borrow ? 1U : 0U);
    const auto out = (a - subtrahend) & m;
    if (flags) {
        const bool c = borrow ? a > b : a >= b;
        const auto lowMask = signBit(width) - 1U;
        const auto lowA = a & lowMask;
        const auto lowB = (~b) & lowMask;
        const auto lowSum = lowA + lowB + (borrow ? 0U : 1U);
        const bool carryIntoSign = (lowSum & signBit(width)) != 0U;
        const bool v = carryIntoSign != c;
        nzcv(r, out, width, c, v);
    }
    return out;
}
std::uint64_t shifted(std::uint64_t value, unsigned type, unsigned amount, unsigned width) {
    const auto m = mask(width);
    value &= m;
    amount %= width;
    switch (type) {
    case 0: return (value << amount) & m;
    case 1: return value >> amount;
    case 2:
        if (amount == 0U) { return value; }
        return (value >> amount) | ((value & signBit(width)) != 0U ? (m << (width - amount)) : 0U);
    default: return rotateRight(value, amount, width);
    }
}
std::uint64_t multiplyHigh(std::uint64_t x, std::uint64_t y) {
    const auto x0 = static_cast<std::uint64_t>(static_cast<std::uint32_t>(x));
    const auto x1 = x >> 32U;
    const auto y0 = static_cast<std::uint64_t>(static_cast<std::uint32_t>(y));
    const auto y1 = y >> 32U;
    const auto w0 = x0 * y0;
    const auto t = x1 * y0 + (w0 >> 32U);
    const auto w1 = t & 0xffffffffULL;
    const auto w2 = t >> 32U;
    const auto u = x0 * y1 + w1;
    return x1 * y1 + w2 + (u >> 32U);
}
std::uint64_t bitmask(unsigned width, unsigned n, unsigned immr, unsigned imms) {
    const unsigned levels = (n << 6U) | ((~imms) & 63U);
    if (levels == 0U) { return 0U; }
    const unsigned len = 31U - static_cast<unsigned>(std::countl_zero(levels));
    if (len < 1U) { return 0U; }
    const unsigned size = 1U << len;
    const unsigned s = imms & (size - 1U);
    const unsigned r = immr & (size - 1U);
    const auto element = rotateRight(mask(s + 1U), r, size);
    std::uint64_t result = 0U;
    for (unsigned i = 0; i < width; i += size) { result |= element << i; }
    return result & mask(width);
}
} // namespace

std::uint64_t logicalMask(std::uint32_t insn) {
    return bitmask(insn >> 31 ? 64U : 32U, (insn >> 22) & 1U, (insn >> 16) & 63U, (insn >> 10) & 63U);
}

bool integer(Registers& r, std::uint32_t insn) {
    const unsigned sf = insn >> 31U;
    const unsigned width = sf != 0U ? 64U : 32U;
    const auto wm = mask(width);
    const unsigned rd = insn & 31U;
    const unsigned rn = (insn >> 5U) & 31U;
    const unsigned rm = (insn >> 16U) & 31U;
    const auto x = r.get(rn);
    const auto y = r.get(rm);

    // PC-relative address generation.
    if ((insn & 0x1f000000U) == 0x10000000U) {
        std::int64_t imm = static_cast<std::int64_t>(((insn >> 5U) & 0x7ffffU) << 2U | ((insn >> 29U) & 3U));
        imm = static_cast<std::int64_t>(signExtend(static_cast<std::uint64_t>(imm), 21U));
        const auto base = (insn & (1U << 31U)) != 0U ? (r.pc & ~0xfffULL) : r.pc;
        const unsigned shift = (insn & (1U << 31U)) != 0U ? 12U : 0U;
        r.set(rd, base + (static_cast<std::uint64_t>(imm) << shift));
        return true;
    }

    // Add/subtract immediate (including CMP/CMN aliases).
    if ((insn & 0x1f000000U) == 0x11000000U) {
        const bool subop = (insn & (1U << 30U)) != 0U;
        const bool flags = (insn & (1U << 29U)) != 0U;
        const auto lhs = r.get(rn, true);
        const auto imm = static_cast<std::uint64_t>((insn >> 10U) & 0xfffU) << (((insn >> 22U) & 1U) != 0U ? 12U : 0U);
        const auto out = subop ? sub(lhs, imm, false, width, r, flags) : add(lhs, imm, false, width, r, flags);
        r.set(rd, out, !flags);
        return true;
    }

    // Logical immediate.
    if ((insn & 0x1f800000U) == 0x12000000U) {
        const unsigned n = (insn >> 22U) & 1U;
        const unsigned imms = (insn >> 10U) & 63U;
        const unsigned levels = (n << 6U) | ((~imms) & 63U);
        const unsigned len = 31U - static_cast<unsigned>(std::countl_zero(levels));
        if (levels == 0U || len < 1U || (1U << len) > width) { return false; }
        const auto bits = logicalMask(insn);
        const auto a = r.get(rn) & wm;
        std::uint64_t out{};
        switch ((insn >> 29U) & 3U) {
        case 0: out = a & bits; break;
        case 1: out = a | bits; break;
        case 2: out = a ^ bits; break;
        default: out = a & bits; break;
        }
        r.set(rd, out & wm, ((insn >> 29U) & 3U) != 3U);
        if (((insn >> 29U) & 3U) == 3U) { nzcv(r, out, width, false, false); }
        return true;
    }

    // Move wide immediate.
    if ((insn & 0x1f800000U) == 0x12800000U) {
        const unsigned opc = (insn >> 29U) & 3U;
        const unsigned shift = ((insn >> 21U) & 3U) * 16U;
        if (shift >= width || opc == 1U) { return false; }
        const auto imm = static_cast<std::uint64_t>((insn >> 5U) & 0xffffU) << shift;
        const auto old = r.get(rd) & wm;
        const auto out = opc == 0U ? (~imm & wm) : (opc == 2U ? imm : ((old & ~(0xffffULL << shift)) | imm));
        r.set(rd, out & wm);
        return true;
    }

    // Logical shifted register.
    if ((insn & 0x1f000000U) == 0x0a000000U) {
        const unsigned type = (insn >> 22U) & 3U;
        const unsigned amount = (insn >> 10U) & 63U;
        if (amount >= width) { return false; }
        const auto a = r.get(rn) & wm;
        const auto b = shifted(y, type, amount, width);
        const unsigned opc = (insn >> 29U) & 3U;
        const bool invert = (insn & (1U << 21U)) != 0U;
        const auto operand = invert ? ~b : b;
        std::uint64_t out{};
        if (opc == 0U) {
            out = a & operand;
        } else if (opc == 1U) {
            out = a | operand;
        } else if (opc == 2U) {
            out = a ^ operand;
        } else {
            out = a & operand;
        }
        r.set(rd, out & wm);
        if (opc == 3U) { nzcv(r, out, width, false, false); }
        return true;
    }

    // Add/subtract extended register.
    if ((insn & 0x1f200000U) == 0x0b200000U) {
        const unsigned option = (insn >> 13U) & 7U;
        const unsigned amount = (insn >> 10U) & 7U;
        if (amount > 4U) { return false; }
        unsigned source_width = 64U;
        const bool signed_source = option >= 4U;
        switch (option & 3U) {
        case 0: source_width = 8U; break;
        case 1: source_width = 16U; break;
        case 2: source_width = 32U; break;
        default: source_width = 64U; break;
        }
        auto operand = y & mask(source_width);
        if (signed_source) { operand = signExtend(operand, source_width); }
        operand <<= amount;
        const bool subop = (insn & (1U << 30U)) != 0U;
        const bool flags = (insn & (1U << 29U)) != 0U;
        const bool use_sp = !flags;
        const auto lhs = r.get(rn, true);
        const auto out = subop ? sub(lhs, operand, false, width, r, flags) : add(lhs, operand, false, width, r, flags);
        r.set(rd, out, use_sp);
        return true;
    }

    // Add/subtract shifted register.
    if ((insn & 0x1f200000U) == 0x0b000000U) {
        const unsigned type = (insn >> 22U) & 3U;
        const unsigned amount = (insn >> 10U) & 63U;
        if (type == 3U || amount >= width) { return false; }
        const auto operand = shifted(y, type, amount, width);
        const bool subop = (insn & (1U << 30U)) != 0U;
        const bool flags = (insn & (1U << 29U)) != 0U;
        const auto out = subop ? sub(x, operand, false, width, r, flags) : add(x, operand, false, width, r, flags);
        r.set(rd, out);
        return true;
    }

    // Add/subtract with carry.
    if ((insn & 0x1fe0fc00U) == 0x1a000000U) {
        const bool subop = (insn & (1U << 30U)) != 0U;
        const bool flags = (insn & (1U << 29U)) != 0U;
        const bool carry = (r.pstate & (1U << 29U)) != 0U;
        const auto out = subop ? sub(x, y, !carry, width, r, flags) : add(x, y, carry, width, r, flags);
        r.set(rd, out);
        return true;
    }

    // Conditional select family.
    if ((insn & 0x3fe00800U) == 0x1a800000U) {
        const auto c = r.condition((insn >> 12U) & 15U);
        const unsigned op = ((insn >> 29U) & 2U) | ((insn >> 10U) & 1U);
        const auto alt = op == 0U ? y : (op == 1U ? y + 1U : (op == 2U ? ~y : -y));
        r.set(rd, (c ? x : alt) & wm);
        return true;
    }

    // Conditional compare register/immediate.
    if ((insn & 0x1fe00000U) == 0x1a400000U) {
        if (r.condition((insn >> 12U) & 15U)) {
            const auto operand = (insn & (1U << 11U)) != 0U ? static_cast<std::uint64_t>((insn >> 16U) & 31U) : y;
            const auto op = (insn & (1U << 30U)) != 0U ? sub(x, operand, false, width, r, true)
                                                       : add(x, operand, false, width, r, true);
            (void)op;
        } else {
            r.pstate = (r.pstate & 0x0fffffffU) | ((insn & 15U) << 28U);
        }
        return true;
    }

    // One-source data processing: RBIT, REV, REV16, REV32, CLZ, CLS.
    if ((insn & 0x5fe00000U) == 0x5ac00000U) {
        const unsigned opcode = (insn >> 10U) & 63U;
        const auto a = r.get(rn) & wm;
        std::uint64_t out{};
        if (opcode == 0U) {
            for (unsigned i = 0; i < width; ++i) { out |= ((a >> i) & 1U) << (width - 1U - i); }
        } else if (opcode == 1U) {
            for (unsigned i = 0; i < width; i += 16U) {
                out |= ((a >> i) & 0xffU) << (i + 8U);
                out |= ((a >> (i + 8U)) & 0xffU) << i;
            }
        } else if (opcode == 2U) {
            for (unsigned i = 0; i < width; i += 32U) {
                for (unsigned byte = 0; byte < 4U; ++byte) {
                    out |= ((a >> (i + byte * 8U)) & 0xffU) << (i + (3U - byte) * 8U);
                }
            }
        } else if (opcode == 3U) {
            for (unsigned i = 0; i < width; i += 8U) { out |= ((a >> i) & 0xffU) << (width - 8U - i); }
        } else if (opcode == 4U) {
            out = a == 0U ? width : static_cast<unsigned>(std::countl_zero(a)) - (64U - width);
        } else if (opcode == 5U) {
            const bool neg = (a & signBit(width)) != 0U;
            unsigned count = 0U;
            for (int bit = static_cast<int>(width) - 2; bit >= 0 && (((a >> static_cast<unsigned>(bit)) & 1U) == neg);
                 --bit) {
                ++count;
            }
            out = count;
        } else {
            return false;
        }
        r.set(rd, out & wm);
        return true;
    }

    // Two-source variable shifts and integer division.
    if ((insn & 0x5fe00000U) == 0x1ac00000U) {
        const unsigned opcode = (insn >> 10U) & 63U;
        const unsigned amount = static_cast<unsigned>(y & (width - 1U));
        std::uint64_t out{};
        if (opcode == 2U) {
            out = (y & wm) == 0U ? 0 : (x & wm) / (y & wm);
        } else if (opcode == 3U) {
            const auto sx = static_cast<std::int64_t>(signExtend(x, width));
            const auto sy = static_cast<std::int64_t>(signExtend(y, width));
            out = sy == 0 ? 0
                          : (sx == std::numeric_limits<std::int64_t>::min() && sy == -1
                                 ? static_cast<std::uint64_t>(sx)
                                 : static_cast<std::uint64_t>(sx / sy));
        } else if (opcode == 8U) {
            out = x << amount;
        } else if (opcode == 9U) {
            out = (x & wm) >> amount;
        } else if (opcode == 10U) {
            out = shifted(x, 2U, amount, width);
        } else if (opcode == 11U) {
            out = rotateRight(x, amount, width);
        } else {
            return false;
        }
        r.set(rd, out & wm);
        return true;
    }

    // Three-source multiply-add/subtract and long multiply.
    if ((insn & 0x1f000000U) == 0x1b000000U) {
        const unsigned ra = (insn >> 10U) & 31U;
        const bool subop = (insn & (1U << 15U)) != 0U;
        const unsigned opcode = (insn >> 10U) & 63U;
        if (sf != 0U && opcode == 31U && ((insn >> 21U) & 3U) == 2U) {
            auto high = multiplyHigh(x, y);
            if ((insn & (1U << 23U)) == 0U) {
                if ((x >> 63U) != 0U) { high -= y; }
                if ((y >> 63U) != 0U) { high -= x; }
            }
            r.set(rd, high);
            return true;
        }
        if ((insn & (1U << 21U)) == 0U) {
            const auto acc = r.get(ra) & wm;
            const auto product = (x & wm) * (y & wm);
            r.set(rd, (subop ? acc - product : acc + product) & wm);
            return true;
        }
        if (width == 64U) {
            const bool signed_product = (insn & (1U << 23U)) == 0U;
            auto lhs = x & 0xffffffffU;
            auto rhs = y & 0xffffffffU;
            if (signed_product) {
                lhs = signExtend(lhs, 32U);
                rhs = signExtend(rhs, 32U);
            }
            const auto product = lhs * rhs;
            const auto acc = r.get(ra);
            r.set(rd, subop ? acc - product : acc + product);
            return true;
        }
        return false;
    }

    // Bitfield insert/clear/extract, including signed/unsigned aliases.
    if ((insn & 0x1f800000U) == 0x13000000U) {
        const unsigned n = (insn >> 22U) & 1U;
        const unsigned immr = (insn >> 16U) & 63U;
        const unsigned imms = (insn >> 10U) & 63U;
        if (n != sf || (width == 32U && ((immr | imms) & 32U) != 0U)) { return false; }
        const unsigned levels = (n << 6U) | ((~imms) & 63U);
        const unsigned len = 31U - static_cast<unsigned>(std::countl_zero(levels));
        if (levels == 0U || len < 1U || (1U << len) > width) { return false; }
        const auto wmask = bitmask(width, n, immr, imms);
        const unsigned diff = (imms - immr) & (width - 1U);
        const auto tmask = mask(diff + 1U);
        const auto src = r.get(rn) & wm;
        const unsigned opc = (insn >> 29U) & 3U;
        if (opc == 3U) { return false; }
        const auto rotated = rotateRight(src, immr, width);
        const auto bottom = rotated & wmask & tmask;
        std::uint64_t out{};
        if (opc == 0U) {
            const bool sign = (bottom & signBit(diff + 1U)) != 0U;
            out = bottom | (sign ? (wm & ~tmask) : 0U);
        } else if (opc == 1U) {
            out = (r.get(rd) & ~(wmask & tmask)) | bottom;
        } else {
            out = bottom;
        }
        r.set(rd, out & wm);
        return true;
    }

    // Extract register.
    if ((insn & 0x1f800000U) == 0x13800000U) {
        const unsigned lsb = (insn >> 10U) & 63U;
        if ((width == 32U && lsb >= 32U) || ((insn >> 22U) & 1U) != sf) { return false; }
        r.set(rd, lsb == 0U ? y & wm : (((y & wm) >> lsb) | (x << (width - lsb))) & wm);
        return true;
    }

    return false;
}
} // namespace fil::cortexa
