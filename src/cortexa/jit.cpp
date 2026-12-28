#include "fil/cortexa/jit.hpp"

#include "fil/cortexa/registers.hpp"
#include "cpu/code_arena.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

namespace fil::cortexa {
namespace {

constexpr std::size_t kCacheEntries = 1024U;
constexpr std::size_t kMaxInstructions = 64U;
constexpr std::size_t kMaxSourceBytes = kMaxInstructions * 4U;
constexpr std::size_t kCodeSlotBytes = 16U * 1024U;

using NativeBlock = unsigned (*)(Registers*);

// Branches only select between two local return paths. Guest addresses never
// become host jump targets. Bit 8 of the return value denotes a taken branch.
constexpr unsigned taken = 1U << 8;
static_assert(kMaxInstructions < taken);

unsigned branchWidth(std::uint32_t word) {
    if ((word & 0xff000010U) == 0x54000000U || (word & 0x7e000000U) == 0x34000000U) return 19;
    if ((word & 0x7e000000U) == 0x36000000U) return 14;
    return 0;
}

enum class Kind : std::uint8_t {
    logical_imm,
    bitfield,
    address,
    shifted,
    add_sub_imm,
    move_wide
};

struct Decoded {
    Kind kind{};
    std::uint32_t word{};
    unsigned width{};
    unsigned rd{};
    unsigned rn{};
    unsigned shift{};
    unsigned op{};
    std::uint32_t immediate{};
    std::uint64_t address{};

    bool setsFlags() const {
        if (kind == Kind::move_wide || kind == Kind::bitfield || kind == Kind::address) return false;
        return (word & (1U << 24)) ? (word & (1U << 29)) != 0 : op == 3U;
    }
};

bool decode(const std::uint32_t word, Decoded& out) noexcept {
    const auto group = word & 0x1f800000U;
    const auto width = word >> 31 ? 64U : 32U;
    const auto opc = (word >> 29) & 3U;
    if ((word & 0x1f000000U) == 0x10000000U) {
        out = {Kind::address, word, 64U, word & 31U};
        return true;
    }
    if (group == 0x12000000U || group == 0x13000000U) {
        const auto n = (word >> 22) & 1U;
        const auto r = (word >> 16) & 63U;
        const auto s = (word >> 10) & 63U;
        if (group == 0x12000000U) {
            // Reject reserved all-ones elements before emitting a host instruction.
            const auto levels = (n << 6) | (63U - s);
            if ((width == 32 && n) || !levels || std::has_single_bit(levels)) return false;
            out = {Kind::logical_imm, word, width, word & 31U, (word >> 5) & 31U, 0, opc};
        } else {
            if (opc == 1 || opc == 3 || n != word >> 31 || r >= width || s >= width) return false;
            out = {Kind::bitfield, word, width, word & 31U, (word >> 5) & 31U, r, opc, s};
        }
        return true;
    }
    const bool logical = (word & 0x1f000000U) == 0x0a000000U;
    if (logical || (word & 0x1f200000U) == 0x0b000000U) {
        const auto amount = (word >> 10) & 63U;
        const auto type = (word >> 22) & 3U;
        if (amount >= width || (!logical && type == 3U)) return false;
        out = {Kind::shifted, word, width, word & 31U, (word >> 5) & 31U, amount, opc, (word >> 16) & 31U};
        return true;
    }
    if ((word & 0x1F800000U) == 0x11000000U) {
        out = {
            Kind::add_sub_imm,
            word,
            (word >> 31U) != 0U ? 64U : 32U,
            word & 31U,
            (word >> 5U) & 31U,
            ((word >> 22U) & 1U) * 12U,
            (word >> 30U) & 1U,
            (word >> 10U) & 0xFFFU,
        };
        return true;
    }
    if ((word & 0x1F800000U) == 0x12800000U) {
        const auto op = (word >> 29U) & 3U;
        const auto shift = ((word >> 21U) & 3U) * 16U;
        if (op == 1U || shift >= width) { return false; }
        out = {
            Kind::move_wide, word, width, word & 31U, 0U, shift, op, (word >> 5U) & 0xFFFFU,
        };
        return true;
    }
    return false;
}

std::uint32_t readWord(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint32_t>(bytes[0]) | (static_cast<std::uint32_t>(bytes[1]) << 8U) |
           (static_cast<std::uint32_t>(bytes[2]) << 16U) | (static_cast<std::uint32_t>(bytes[3]) << 24U);
}

void append32(std::vector<std::uint8_t>& bytes, const std::uint32_t word) {
    bytes.push_back(static_cast<std::uint8_t>(word));
    bytes.push_back(static_cast<std::uint8_t>(word >> 8U));
    bytes.push_back(static_cast<std::uint8_t>(word >> 16U));
    bytes.push_back(static_cast<std::uint8_t>(word >> 24U));
}

#if defined(__x86_64__) || defined(_M_X64)

std::uint32_t fieldOffset(const unsigned reg, const bool sp) noexcept {
    if (reg == 31U) { return sp ? static_cast<std::uint32_t>(offsetof(Registers, sp)) : 0U; }
    return static_cast<std::uint32_t>(offsetof(Registers, x) + reg * sizeof(std::uint64_t));
}

void emitLoad(std::vector<std::uint8_t>& out, const std::uint32_t offset, const unsigned width) {
    if (width == 64U) {
        out.insert(out.end(), {0x48U, 0x8BU, 0x87U}); // mov rax, [rdi + disp32]
    } else {
        out.insert(out.end(), {0x8BU, 0x87U}); // mov eax, [rdi + disp32]
    }
    append32(out, offset);
}

void emitStore(std::vector<std::uint8_t>& out, const std::uint32_t offset, const unsigned width) {
    (void)width;
    out.insert(out.end(), {0x48U, 0x89U, 0x87U}); // store zero-extended result as uint64_t
    append32(out, offset);
}

void emitMovImm(std::vector<std::uint8_t>& out, const std::uint64_t value, const unsigned width) {
    if (width == 64U) {
        out.insert(out.end(), {0x48U, 0xB8U}); // movabs rax, imm64
        for (unsigned byte = 0U; byte < 8U; ++byte) { out.push_back(static_cast<std::uint8_t>(value >> (byte * 8U))); }
    } else {
        out.push_back(0xB8U); // mov eax, imm32 (zero-extends)
        append32(out, static_cast<std::uint32_t>(value));
    }
}

void emitFlags(std::vector<std::uint8_t>& out, const Decoded& op) {
    // MOV stores preserve flags. SUB reports borrow on x86 and no-borrow on ARM.
    const bool subtract = (op.word & 0x41000000U) == 0x41000000U;
    out.insert(out.end(), {0x0f, 0x98, 0xc0, // sets al
                           0x0f, 0x94, 0xc1, // setz cl
                           0x0f, static_cast<std::uint8_t>(subtract ? 0x93 : 0x92), 0xc2, // setnc/setc dl
                           0x40, 0x0f, 0x90, 0xc6}); // seto sil
    // Accumulate NZCV in the low nibble. The final shift discards all higher bits.
    out.insert(out.end(), {0x8d, 0x04, 0x41, // lea eax,[rcx+rax*2]
                           0x8d, 0x04, 0x42, // lea eax,[rdx+rax*2]
                           0x8d, 0x04, 0x46, // lea eax,[rsi+rax*2]
                           0xc1, 0xe0, 28});
    out.insert(out.end(), {0x81, 0xa7}); // and dword [rdi+pstate],0x0fffffff
    append32(out, offsetof(Registers, pstate));
    append32(out, 0x0fffffffU);
    out.insert(out.end(), {0x09, 0x87}); // or [rdi+pstate],eax
    append32(out, offsetof(Registers, pstate));
}

bool emitInstruction(std::vector<std::uint8_t>& out, const Decoded& op) {
    if (op.kind == Kind::add_sub_imm) {
        const auto src = fieldOffset(op.rn, true);
        const auto dst = fieldOffset(op.rd, true);
        emitLoad(out, src, op.width);
        const auto immediate = op.immediate << op.shift;
        if (op.width == 64U) {
            out.insert(out.end(), {0x48U, static_cast<std::uint8_t>(op.op == 0U ? 0x05U : 0x2DU)});
        } else {
            out.push_back(static_cast<std::uint8_t>(op.op == 0U ? 0x05U : 0x2DU));
        }
        append32(out, immediate);
        if (!op.setsFlags() || op.rd != 31U) emitStore(out, dst, op.width);
        if (op.setsFlags()) emitFlags(out, op);
        return true;
    }

    const bool stack = op.kind == Kind::logical_imm && !op.setsFlags();
    if (op.rd == 31U && !op.setsFlags() && !stack) return true;
    const auto dst = fieldOffset(op.rd, stack);
    if (op.kind == Kind::address) {
        emitMovImm(out, op.address, 64);
        emitStore(out, dst, 64);
        return true;
    }
    if (op.kind == Kind::shifted || op.kind == Kind::logical_imm || op.kind == Kind::bitfield) {
        // Shift Rm in RAX, then combine with Rn in RAX and the shifted operand in RCX.
        const auto load = [&](unsigned reg) {
            if (reg == 31U)
                out.insert(out.end(), {0x31, 0xc0});
            else
                emitLoad(out, fieldOffset(reg, false), op.width);
        };
        const auto wide = [&] {
            if (op.width == 64U) out.push_back(0x48);
        };
        const auto shift = [&](std::uint8_t opcode, unsigned count) {
            if (!count) return;
            wide();
            out.insert(out.end(), {0xc1, opcode, static_cast<std::uint8_t>(count)});
        };
        if (op.kind == Kind::bitfield) {
            // Align the field's top bit to the sign bit, then shift to its destination.
            load(op.rn);
            shift(0xe0, op.width - 1 - op.immediate);
            shift(op.op == 0 ? 0xf8 : 0xe8, op.width - 1 - ((op.immediate - op.shift) & (op.width - 1)));
            emitStore(out, dst, op.width);
            return true;
        }
        if (op.kind == Kind::logical_imm) {
            emitMovImm(out, logicalMask(op.word), op.width);
        } else {
            load(op.immediate);
            constexpr std::uint8_t shifts[]{0xe0, 0xe8, 0xf8, 0xc8}; // SHL, SHR, SAR, ROR
            shift(shifts[(op.word >> 22) & 3], op.shift);
            if (op.word & (1U << 21)) {
                wide();
                out.insert(out.end(), {0xf7, 0xd0}); // NOT
            }
        }
        out.insert(out.end(), {0x48, 0x89, 0xc1});
        load(op.rn);
        constexpr std::uint8_t logical[]{0x21, 0x09, 0x31, 0x21}; // AND, OR, XOR, ANDS
        wide();
        out.push_back((op.word & (1U << 24)) ? (op.op & 2U ? 0x29 : 0x01) : logical[op.op]);
        out.push_back(0xc8);
        if (op.rd != 31U || stack) emitStore(out, dst, op.width);
        if (op.setsFlags()) emitFlags(out, op);
        return true;
    }
    const auto immediate = static_cast<std::uint64_t>(op.immediate) << op.shift;
    const auto mask = op.width == 64U ? ~0ULL : 0xFFFFFFFFULL;
    if (op.op == 0U) { // MOVN
        emitMovImm(out, (~immediate) & mask, op.width);
    } else if (op.op == 2U) { // MOVZ
        emitMovImm(out, immediate, op.width);
    } else { // MOVK
        emitLoad(out, dst, op.width);
        const auto keep = (~(0xFFFFULL << op.shift)) & mask;
        if (op.width == 64U) {
            out.insert(out.end(), {0x48U, 0xB9U}); // movabs rcx, keep
            for (unsigned byte = 0U; byte < 8U; ++byte) {
                out.push_back(static_cast<std::uint8_t>(keep >> (byte * 8U)));
            }
            out.insert(out.end(), {0x48U, 0x21U, 0xC8U}); // and rax, rcx
            out.insert(out.end(), {0x48U, 0xB9U}); // movabs rcx, immediate
            for (unsigned byte = 0U; byte < 8U; ++byte) {
                out.push_back(static_cast<std::uint8_t>(immediate >> (byte * 8U)));
            }
            out.insert(out.end(), {0x48U, 0x09U, 0xC8U}); // or rax, rcx
        } else {
            out.push_back(0x25U); // and eax, imm32
            append32(out, static_cast<std::uint32_t>(keep));
            out.push_back(0x0DU); // or eax, imm32
            append32(out, static_cast<std::uint32_t>(immediate));
        }
    }
    emitStore(out, dst, op.width);
    return true;
}

bool emitReturn(std::vector<std::uint8_t>& out, const unsigned count) {
    out.push_back(0xB8U); // mov eax, count
    append32(out, count);
    out.push_back(0xC3U); // ret
    return true;
}

void emitBranch(std::vector<std::uint8_t>& out, std::uint32_t word, unsigned count) {
    std::uint8_t jump{};
    if ((word >> 24) == 0x54) {
        // Index the condition's truth table with the guest NZCV nibble.
        unsigned table = 0;
        Registers r{};
        for (unsigned i = 0; i < 16; ++i) {
            r.pstate = i << 28;
            if (r.condition(word & 15)) table |= 1U << i;
        }
        emitLoad(out, offsetof(Registers, pstate), 32);
        out.insert(out.end(), {0xc1, 0xe8, 28, 0xb9}); // shr eax,28; mov ecx,table
        append32(out, table);
        out.insert(out.end(), {0x0f, 0xa3, 0xc1}); // bt ecx,eax
        jump = 0x72; // jc
    } else {
        const auto rt = word & 31;
        const bool nonzero = word & (1U << 24);
        if (rt == 31) {
            out.insert(out.end(), {0x31, 0xc0});
        } else {
            emitLoad(out, fieldOffset(rt, false), word >> 31 ? 64 : 32);
        }
        if (word & (1U << 25)) {
            const auto bit = ((word >> 26) & 32) | ((word >> 19) & 31);
            out.insert(out.end(), {0x48, 0x0f, 0xba, 0xe0, static_cast<std::uint8_t>(bit)}); // bt rax,bit
            jump = nonzero ? 0x72 : 0x73;
        } else {
            out.insert(out.end(), {0x48, 0x85, 0xc0}); // test rax,rax
            jump = nonzero ? 0x75 : 0x74;
        }
    }
    out.insert(out.end(), {jump, 6}); // skip mov eax,count; ret
    emitReturn(out, count);
    emitReturn(out, count | taken);
}

#elif defined(__aarch64__) || defined(_M_ARM64)

void emitLdr(std::vector<std::uint8_t>& out, const unsigned reg, const unsigned field, const unsigned width) {
    const auto offset = field == 31U ? static_cast<unsigned>(offsetof(Registers, sp))
                                     : static_cast<unsigned>(offsetof(Registers, x) + field * sizeof(std::uint64_t));
    const auto base = width == 64U ? 0xF9400000U : 0xB9400000U;
    append32(out, base | ((offset / (width / 8U)) << 10U) | reg);
}

void emitStr(std::vector<std::uint8_t>& out, const unsigned reg, const unsigned field, const unsigned width) {
    const auto offset = field == 31U ? static_cast<unsigned>(offsetof(Registers, sp))
                                     : static_cast<unsigned>(offsetof(Registers, x) + field * sizeof(std::uint64_t));
    (void)width;
    const auto base = 0xF9000000U; // Registers stores every xN and sp as uint64_t.
    append32(out, base | (static_cast<unsigned>(offset / sizeof(std::uint64_t)) << 10U) | reg);
}

void emitFlags(std::vector<std::uint8_t>& out) {
    constexpr auto offset = (offsetof(Registers, pstate) / 4U) << 10U;
    append32(out, 0xd53b420aU); // mrs x10,nzcv
    append32(out, 0xb940000bU | offset); // ldr w11,[x0,#pstate]
    append32(out, 0x33006d6aU); // bfxil w10,w11,#0,#28
    append32(out, 0xb900000aU | offset); // str w10,[x0,#pstate]
}

bool emitInstruction(std::vector<std::uint8_t>& out, const Decoded& op) {
    if (op.kind == Kind::add_sub_imm || op.kind == Kind::logical_imm || op.kind == Kind::bitfield) {
        const bool zero = op.rn == 31U && op.kind != Kind::add_sub_imm;
        if (!zero) emitLdr(out, 9U, op.rn, op.width);
        append32(out, (op.word & ~0x3ffU) | ((zero ? 31U : 9U) << 5U) | 9U);
        if (op.rd != 31U || (!op.setsFlags() && op.kind != Kind::bitfield)) emitStr(out, 9U, op.rd, op.width);
        if (op.setsFlags()) emitFlags(out);
        return true;
    }

    if (op.rd == 31U && !op.setsFlags()) return true;
    if (op.kind == Kind::address) {
        for (unsigned i = 0; i < 4; ++i) {
            const auto part = static_cast<unsigned>((op.address >> (i * 16)) & 0xffff);
            if (i && !part) continue;
            append32(out, (i ? 0xf2800000U : 0xd2800000U) | (i << 21) | (part << 5) | 9U);
        }
        emitStr(out, 9U, op.rd, 64);
        return true;
    }
    if (op.kind == Kind::shifted) {
        const auto source = [&](unsigned field, unsigned scratch) {
            if (field == 31U) return 31U;
            emitLdr(out, scratch, field, op.width);
            return scratch;
        };
        const auto rn = source(op.rn, 9U);
        const auto rm = source(op.immediate, 10U);
        append32(out, (op.word & ~0x001f03ffU) | (rm << 16) | (rn << 5) | 9U);
        if (op.rd != 31U) emitStr(out, 9U, op.rd, op.width);
        if (op.setsFlags()) emitFlags(out);
        return true;
    }
    const auto hw = op.shift / 16U;
    const auto immediate = op.immediate << 5U;
    if (op.op == 3U) {
        emitLdr(out, 9U, op.rd, op.width);
        const auto base = op.width == 64U ? 0xF2800000U : 0x72800000U;
        append32(out, base | (hw << 21U) | immediate | 9U); // movk w/x9
    } else {
        const std::uint32_t base = op.width == 64U ? (op.op == 0U ? 0x92800000U : 0xD2800000U)
                                                   : (op.op == 0U ? 0x12800000U : 0x52800000U);
        append32(out, base | (hw << 21U) | immediate | 9U); // movn/movz w/x9
    }
    emitStr(out, 9U, op.rd, op.width);
    return true;
}

bool emitReturn(std::vector<std::uint8_t>& out, const unsigned count) {
    append32(out, 0x52800000U | ((count & 0xFFFFU) << 5U)); // mov w0, count
    append32(out, 0xD65F03C0U); // ret
    return true;
}

void emitBranch(std::vector<std::uint8_t>& out, std::uint32_t word, unsigned count) {
    if ((word >> 24) == 0x54) {
        append32(out, 0xb9400009U | ((offsetof(Registers, pstate) / 4U) << 10U));
        append32(out, 0xd51b4209U); // msr nzcv,x9
        append32(out, 0x54000000U | (3U << 5) | (word & 15));
    } else {
        const auto rt = word & 31;
        if (rt != 31) emitLdr(out, 9, rt, word >> 31 ? 64 : 32);
        const auto mask = (word & (1U << 25)) ? 0xfff80000U : 0xff000000U;
        append32(out, (word & mask) | (3U << 5) | (rt == 31 ? 31U : 9U));
    }
    emitReturn(out, count);
    emitReturn(out, count | taken);
}

#else
void emitBranch(std::vector<std::uint8_t>&, std::uint32_t, unsigned) {}
bool emitInstruction(std::vector<std::uint8_t>&, const Decoded&) { return false; }
bool emitReturn(std::vector<std::uint8_t>&, unsigned) { return false; }
#endif

struct CacheEntry {
    std::uint64_t pc{};
    std::uint64_t target{};
    bool branches{};
    std::uint64_t candidate{};
    unsigned visits{};
    std::size_t source_size{};
    bool valid{};
    std::array<std::uint8_t, kMaxSourceBytes> source{};
    cpu::CodeArena executable{kCodeSlotBytes};
    void* entrypoint{};
};

} // namespace

struct Jit::Impl {
    cpu::JitStats stats{};
    std::array<CacheEntry, kCacheEntries> entries{};

    CacheEntry* lookup(const std::uint64_t pc, const std::span<const std::uint8_t> code, unsigned threshold,
                       bool branches) {
#if !defined(__unix__) && !defined(__APPLE__)
        (void)pc;
        (void)code;
        (void)threshold;
        (void)branches;
        return nullptr;
#else
        if (std::endian::native != std::endian::little || code.size() < 4U) { return nullptr; }
        const auto slot = static_cast<std::size_t>((pc >> 2U) % kCacheEntries);
        auto& entry = entries[slot];
        if (entry.valid && entry.pc == pc && entry.branches == branches) {
            if (entry.source_size > code.size()) { return nullptr; }
            if (std::memcmp(entry.source.data(), code.data(), entry.source_size) == 0) { return &entry; }
            entry.valid = false;
        }
        // Count misses per native slot. Two sites competing for a slot must
        // warm up again before either can evict the other's executable code.
        if (entry.candidate != pc) {
            entry.candidate = pc;
            entry.visits = 0;
        }
        if (++entry.visits < threshold) { return nullptr; }
        entry.visits = 0;
        std::vector<std::uint8_t> machine;
        unsigned count = 0U;
        std::uint64_t target{};
        bool terminated = false;
        const auto available = std::min(code.size() / 4U, kMaxInstructions);
        for (std::size_t i = 0U; i < available; ++i) {
            Decoded decoded{};
            const auto word = readWord(code.data() + i * 4U);
            if (!decode(word, decoded)) {
                const auto width = branches ? branchWidth(word) : 0U;
                if (width) {
                    const auto sign = 1U << (width - 1);
                    const auto offset = std::uint64_t{((word >> 5) & (2 * sign - 1)) ^ sign} - sign;
                    target = pc + i * 4U + offset * 4U;
                    emitBranch(machine, word, ++count);
                    terminated = true;
                }
                break;
            }
            if (decoded.kind == Kind::address) {
                // ADR and ADRP depend only on the instruction's virtual PC, part of the cache key.
                Registers constant{};
                constant.pc = pc + i * 4U;
                if (!integer(constant, decoded.word)) break;
                decoded.address = constant.get(decoded.rd);
            }
            if (!emitInstruction(machine, decoded) || machine.size() + 16U > kCodeSlotBytes) { return nullptr; }
            ++count;
        }
        if (!count || (!terminated && !emitReturn(machine, count)) || machine.size() > kCodeSlotBytes) return nullptr;

        entry.executable.reset();
        entry.entrypoint = entry.executable.install(machine.data(), machine.size());
        if (entry.entrypoint == nullptr) {
            entry.valid = false;
            return nullptr;
        }
        entry.pc = pc;
        entry.branches = branches;
        entry.target = target;
        entry.source_size = static_cast<std::size_t>(count) * 4U;
        std::copy_n(code.begin(), entry.source_size, entry.source.begin());
        entry.valid = true;
        ++stats.native_compilations;
        return &entry;
#endif
    }
};

bool Jit::supports(std::uint32_t word) noexcept {
    Decoded decoded{};
    return decode(word, decoded);
}

Jit::Jit()
    : impl_(new Impl) {}
Jit::~Jit() { delete impl_; }
Jit::Jit(Jit&& other) noexcept
    : impl_(std::exchange(other.impl_, nullptr)) {}
Jit& Jit::operator=(Jit&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = std::exchange(other.impl_, nullptr);
    }
    return *this;
}

unsigned Jit::run(Registers& registers, const std::span<const std::uint8_t> code, unsigned threshold,
                  std::uint64_t* next_pc) {
    if (impl_ == nullptr) { return 0U; }
    auto* entry = impl_->lookup(registers.pc, code, threshold, next_pc != nullptr);
    if (entry == nullptr || !entry->entrypoint) { return 0U; }
    const auto result = reinterpret_cast<NativeBlock>(entry->entrypoint)(&registers);
    const auto count = result & (taken - 1U);
    if (next_pc) *next_pc = result & taken ? entry->target : registers.pc + 4U * count;
    ++impl_->stats.native_executions;
    impl_->stats.native_instructions += count;
    return count;
}

cpu::JitStats Jit::stats() const noexcept { return impl_ ? impl_->stats : cpu::JitStats{}; }
} // namespace fil::cortexa
