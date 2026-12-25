#include "fil/arm/jit.hpp"

#include "fil/arm/registers.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/mman.h>
#include <unistd.h>
#endif

namespace fil::arm {
namespace {

constexpr std::size_t kCacheEntries = 16U;
constexpr std::size_t kMaxInstructions = 256U;
constexpr std::size_t kMaxSourceBytes = kMaxInstructions * 4U;
constexpr std::size_t kCodeSlotBytes = 16U * 1024U;

using NativeBlock = unsigned (*)(Registers*);

enum class Kind : std::uint8_t {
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
};

bool decode(const std::uint32_t word, Decoded& out) noexcept {
    if ((word & 0x1F800000U) == 0x11000000U) {
        const bool flags = (word & (1U << 29U)) != 0U;
        if (flags) { return false; }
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
        const auto width = (word >> 31U) != 0U ? 64U : 32U;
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
        emitStore(out, dst, op.width);
        return true;
    }

    if (op.rd == 31U) {
        return true; // MOV-wide to XZR is architecturally discarded.
    }
    const auto dst = fieldOffset(op.rd, false);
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

bool emitInstruction(std::vector<std::uint8_t>& out, const Decoded& op) {
    if (op.kind == Kind::add_sub_imm) {
        emitLdr(out, 9U, op.rn, op.width);
        const auto base = op.width == 64U ? (op.op == 0U ? 0x91000000U : 0xD1000000U)
                                          : (op.op == 0U ? 0x11000000U : 0x51000000U);
        append32(out, base | ((op.shift == 12U ? 1U : 0U) << 22U) | (op.immediate << 10U) | (9U << 5U) | 9U);
        emitStr(out, 9U, op.rd, op.width);
        return true;
    }

    if (op.rd == 31U) {
        return true; // MOV-wide to XZR is architecturally discarded.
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

#else
bool emitInstruction(std::vector<std::uint8_t>&, const Decoded&) { return false; }
bool emitReturn(std::vector<std::uint8_t>&, unsigned) { return false; }
#endif

struct CacheEntry {
    std::uint64_t pc{};
    std::size_t source_size{};
    unsigned instruction_count{};
    bool valid{};
    std::array<std::uint8_t, kMaxSourceBytes> source{};
    void* executable{};
};

} // namespace

struct Jit::Impl {
    std::array<CacheEntry, kCacheEntries> entries{};

    ~Impl() {
#if defined(__unix__) || defined(__APPLE__)
        for (auto& entry : entries) {
            if (entry.executable != nullptr) { (void)::munmap(entry.executable, kCodeSlotBytes); }
        }
#endif
    }

    CacheEntry* find(const std::uint64_t pc, const std::span<const std::uint8_t> code) noexcept {
        auto& entry = entries[(pc >> 2U) % kCacheEntries];
        if (!entry.valid || entry.pc != pc || entry.source_size > code.size()) { return nullptr; }
        if (!std::equal(entry.source.begin(), entry.source.begin() + static_cast<std::ptrdiff_t>(entry.source_size),
                        code.begin())) {
            return nullptr;
        }
        return &entry;
    }

    CacheEntry* compile(const std::uint64_t pc, const std::span<const std::uint8_t> code) {
#if !defined(__unix__) && !defined(__APPLE__)
        (void)pc;
        (void)code;
        return nullptr;
#else
        if (std::endian::native != std::endian::little || code.size() < 4U) { return nullptr; }
        const auto slot = static_cast<std::size_t>((pc >> 2U) % kCacheEntries);
        auto& entry = entries[slot];
        std::vector<std::uint8_t> machine;
        unsigned count = 0U;
        const auto available = std::min(code.size() / 4U, kMaxInstructions);
        for (std::size_t i = 0U; i < available; ++i) {
            Decoded decoded{};
            if (!decode(readWord(code.data() + i * 4U), decoded)) { break; }
            if (!emitInstruction(machine, decoded) || machine.size() + 16U > kCodeSlotBytes) { return nullptr; }
            ++count;
        }
        if (count == 0U || !emitReturn(machine, count) || machine.size() > kCodeSlotBytes) { return nullptr; }

        if (entry.executable == nullptr) {
            void* allocation =
                ::mmap(nullptr, kCodeSlotBytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
            if (allocation == MAP_FAILED) { return nullptr; }
            entry.executable = allocation;
        } else if (::mprotect(entry.executable, kCodeSlotBytes, PROT_READ | PROT_WRITE) != 0) {
            entry.valid = false;
            return nullptr;
        }

        std::memcpy(entry.executable, machine.data(), machine.size());
        if (::mprotect(entry.executable, kCodeSlotBytes, PROT_READ | PROT_EXEC) != 0) {
            entry.valid = false;
            return nullptr;
        }
#if defined(__GNUC__) || defined(__clang__)
        __builtin___clear_cache(static_cast<char*>(entry.executable),
                                static_cast<char*>(entry.executable) + machine.size());
#endif
        entry.pc = pc;
        entry.source_size = static_cast<std::size_t>(count) * 4U;
        entry.instruction_count = count;
        std::copy_n(code.begin(), entry.source_size, entry.source.begin());
        entry.valid = true;
        return &entry;
#endif
    }
};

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

unsigned Jit::run(Registers& registers, const std::span<const std::uint8_t> code) {
    if (impl_ == nullptr) { return 0U; }
    auto* entry = impl_->find(registers.pc, code);
    if (entry == nullptr) { entry = impl_->compile(registers.pc, code); }
    if (entry == nullptr || entry->executable == nullptr) { return 0U; }
    return reinterpret_cast<NativeBlock>(entry->executable)(&registers);
}
} // namespace fil::arm
