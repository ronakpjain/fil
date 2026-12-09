#include "fil/cpu/native_jit.hpp"

#include "emit_aarch64.hpp"
#include "emit_x86_64.hpp"
#include "fil/cpu/cortex_m4.hpp"
#include "fil/cpu/decoder.hpp"
#include "fil/mem/memory_bus.hpp"

#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstring>
#include <deque>
#include <unordered_map>
#include <unordered_set>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/mman.h>
#endif

namespace fil::cpu {
namespace {

#if (defined(__aarch64__) || defined(_M_ARM64)) && (defined(__unix__) || defined(__APPLE__))
#define FIL_NATIVE_JIT_AARCH64 1
#elif (defined(__x86_64__) || defined(_M_X64)) && (defined(__unix__) || defined(__APPLE__))
#define FIL_NATIVE_JIT_X86_64 1
#endif

constexpr std::size_t kMaxBlocksPerRegion = 1024U;
constexpr std::size_t kMaxOpsPerBlock = 64U;
constexpr std::size_t kArenaBytes = 2U * 1024U * 1024U;
constexpr std::uint32_t kMaxDispatchCodeSize = 1024U * 1024U; // 1 MB max Flash dispatch table

[[nodiscard]] bool isPureNoopKind(const InstrKind kind) noexcept {
    return kind == InstrKind::nop || kind == InstrKind::wfi
        || kind == InstrKind::dmb || kind == InstrKind::dsb || kind == InstrKind::isb;
}

[[nodiscard]] bool isTerminator(const DecodedInstruction& d) noexcept {
    return d.kind == InstrKind::b || d.kind == InstrKind::bl
        || d.kind == InstrKind::cbz || d.kind == InstrKind::cbnz
        || d.kind == InstrKind::bx || d.kind == InstrKind::blx
        || (d.kind == InstrKind::pop && (d.register_list & (1U << 15U)) != 0U);
}

[[nodiscard]] std::uint16_t readHalfword(const std::span<const std::uint8_t> bytes,
                                         const std::uint32_t offset) noexcept {
    return static_cast<std::uint16_t>(
        bytes[offset] | (static_cast<std::uint16_t>(bytes[offset + 1U]) << 8U));
}

[[nodiscard]] std::uint32_t readWord(const std::span<const std::uint8_t> bytes,
                                     const std::uint32_t offset) noexcept {
    return static_cast<std::uint32_t>(bytes[offset])
        | (static_cast<std::uint32_t>(bytes[offset + 1U]) << 8U)
        | (static_cast<std::uint32_t>(bytes[offset + 2U]) << 16U)
        | (static_cast<std::uint32_t>(bytes[offset + 3U]) << 24U);
}

[[nodiscard]] std::uint32_t computeBranchTarget(const DecodedInstruction& d,
                                                const std::uint32_t pc) noexcept {
    const std::int64_t off = (d.kind == InstrKind::cbz || d.kind == InstrKind::cbnz)
        ? static_cast<std::int64_t>(d.imm) : d.branch_offset;
    return static_cast<std::uint32_t>(static_cast<std::int64_t>(pc) + 4 + off) & ~1U;
}

// Discover reachable basic blocks via BFS from entry_pc and split at interior branch targets.
std::vector<JitBasicBlock> buildBlocks(
    const std::span<const std::uint8_t> code,
    const std::uint32_t code_base,
    const std::uint32_t entry_pc,
    const std::uint32_t seq_stall,
    const bool allow_literal_folding
) {
    const auto inCode = [&](const std::uint32_t pc, const std::uint32_t width) noexcept {
        return pc >= code_base
            && static_cast<std::uint64_t>(pc - code_base) + width <= code.size();
    };
    const auto decodeAt = [&](const std::uint32_t pc, JitBlockOp& out) -> bool {
        if ((pc & 1U) != 0U || !inCode(pc, 2U)) return false;
        const auto off = pc - code_base;
        const auto first = readHalfword(code, off);
        const bool wide = is32BitThumbPrefix(first);
        const std::uint8_t size = wide ? 4U : 2U;
        if (!inCode(pc, size)) return false;
        const auto decoded = wide ? decode32(first, readHalfword(code, off + 2U)) : decode16(first);
        if (!decoded || !NativeJit::supportsInstruction(*decoded)) return false;
        out = {};
        out.decoded = *decoded;
        out.pc = pc;
        out.size = size;
        out.base_cycles = basePipelineCycles(*decoded);
        out.taken_penalty = takenBranchPenalty(decoded->kind);
        if (decoded->kind == InstrKind::ldr && decoded->rn == 15U) {
            if (!allow_literal_folding) return false;
            const std::uint32_t base_pc = (pc + 4U) & ~3U;
            const std::uint32_t addr = decoded->add ? base_pc + decoded->imm : base_pc - decoded->imm;
            if (!inCode(addr, 4U)) return false;
            out.is_literal_load = true;
            out.literal_value = readWord(code, addr - code_base);
        }
        return true;
    };

    // Pass 1: discover all leader PCs (branch targets, fallthroughs after branches, entry_pc).
    std::unordered_set<std::uint32_t> leaders;
    std::deque<std::uint32_t> worklist;
    const auto enqueue = [&](const std::uint32_t pc) {
        if ((pc & 1U) != 0U || !inCode(pc, 2U) || leaders.size() >= kMaxBlocksPerRegion) return;
        if (leaders.insert(pc).second) worklist.push_back(pc);
    };
    enqueue(entry_pc);

    std::unordered_set<std::uint32_t> visited;
    while (!worklist.empty()) {
        std::uint32_t pc = worklist.front();
        worklist.pop_front();
        for (std::size_t step = 0U; step < kMaxOpsPerBlock; ++step) {
            if (!visited.insert(pc).second) break;
            JitBlockOp op;
            if (!decodeAt(pc, op)) {
                if ((pc & 1U) == 0U && inCode(pc, 2U)) {
                    const auto first = readHalfword(code, pc - code_base);
                    const bool wide = is32BitThumbPrefix(first);
                    const std::uint8_t size = wide ? 4U : 2U;
                    if (inCode(pc, size)) {
                        const auto raw_dec = wide
                            ? decode32(first, readHalfword(code, pc - code_base + 2U))
                            : decode16(first);
                        if (raw_dec && !isTerminator(*raw_dec)
                            && raw_dec->kind != InstrKind::tbb && raw_dec->kind != InstrKind::tbh
                            && raw_dec->kind != InstrKind::bkpt
                            && raw_dec->kind != InstrKind::svc) {
                            enqueue(pc + size);
                        }
                    }
                }
                break;
            }
            const std::uint32_t next = pc + op.size;
            const auto& d = op.decoded;
            if (isTerminator(d)) {
                if (d.kind == InstrKind::b || d.kind == InstrKind::bl
                    || d.kind == InstrKind::cbz || d.kind == InstrKind::cbnz) {
                    const std::uint32_t target = computeBranchTarget(d, pc);
                    enqueue(target);
                    if (d.kind != InstrKind::b || d.condition != Condition::al) enqueue(next);
                } else if (d.kind == InstrKind::blx) {
                    enqueue(next);
                }
                break;
            }
            pc = next;
            if (step + 1U == kMaxOpsPerBlock) enqueue(pc);
        }
    }

    // Pass 2: build clean non-overlapping basic blocks starting at each leader PC.
    std::vector<std::uint32_t> sorted_leaders(leaders.begin(), leaders.end());
    std::sort(sorted_leaders.begin(), sorted_leaders.end());
    std::unordered_map<std::uint32_t, std::int32_t> pc_to_block;
    pc_to_block.reserve(sorted_leaders.size());
    for (std::size_t i = 0U; i < sorted_leaders.size(); ++i) {
        pc_to_block[sorted_leaders[i]] = static_cast<std::int32_t>(i);
    }

    std::vector<JitBasicBlock> blocks(sorted_leaders.size());
    for (std::size_t i = 0U; i < sorted_leaders.size(); ++i) {
        auto& blk = blocks[i];
        blk.start_pc = sorted_leaders[i];
        std::uint32_t pc = blk.start_pc;
        blk.end = JitBlockEnd::fallthrough;
        while (blk.ops.size() < kMaxOpsPerBlock) {
            if (!blk.ops.empty() && pc_to_block.contains(pc)) {
                blk.end = JitBlockEnd::fallthrough;
                break;
            }
            JitBlockOp op;
            if (!decodeAt(pc, op)) {
                blk.end = JitBlockEnd::fallback;
                break;
            }
            blk.ops.push_back(op);
            pc += op.size;
            const auto& d = op.decoded;
            if (isTerminator(d)) {
                if (d.kind == InstrKind::b) {
                    blk.target_pc = computeBranchTarget(d, op.pc);
                    blk.end = d.condition == Condition::al ? JitBlockEnd::jump : JitBlockEnd::conditional;
                } else if (d.kind == InstrKind::bl) {
                    blk.target_pc = computeBranchTarget(d, op.pc);
                    blk.end = JitBlockEnd::call;
                } else if (d.kind == InstrKind::cbz || d.kind == InstrKind::cbnz) {
                    blk.target_pc = computeBranchTarget(d, op.pc);
                    blk.end = JitBlockEnd::conditional;
                } else {
                    blk.end = JitBlockEnd::indirect;
                }
                break;
            }
        }
        blk.end_pc = pc;

        // Compute exact sequential and taken block cycle totals.
        std::uint32_t total_seq = 0U;
        for (std::size_t k = 0U; k < blk.ops.size(); ++k) {
            const auto& op = blk.ops[k];
            const bool is_cond_branch = (k + 1U == blk.ops.size() && blk.end == JitBlockEnd::conditional);
            total_seq += (is_cond_branch ? 1U : op.base_cycles) + seq_stall;
        }
        blk.seq_cycles = total_seq;
        blk.taken_cycles = total_seq;
        if (!blk.ops.empty()) {
            const auto& last = blk.ops.back();
            if (blk.end == JitBlockEnd::jump || blk.end == JitBlockEnd::call) {
                if (blk.target_pc != blk.end_pc) blk.taken_cycles += last.taken_penalty;
            } else if (blk.end == JitBlockEnd::conditional) {
                // Not-taken conditional branch costs 1 cycle; taken costs base_cycles + taken_penalty.
                blk.taken_cycles = total_seq - 1U + last.base_cycles
                    + (blk.target_pc != blk.end_pc ? last.taken_penalty : 0U);
            } else if (blk.end == JitBlockEnd::indirect) {
                blk.taken_cycles = total_seq + last.taken_penalty;
            }
        }

        // Link internal edges.
        if (blk.end == JitBlockEnd::jump || blk.end == JitBlockEnd::call
            || blk.end == JitBlockEnd::conditional) {
            if (const auto it = pc_to_block.find(blk.target_pc); it != pc_to_block.end()) {
                blk.target_block = it->second;
            }
        }
        if (blk.end == JitBlockEnd::fallthrough || blk.end == JitBlockEnd::conditional) {
            if (const auto it = pc_to_block.find(blk.end_pc); it != pc_to_block.end()) {
                blk.fall_block = it->second;
            }
        }

        // Detect effect-free self-loop (e.g. nop* + b, wfi + b, barrier* + b).
        if (blk.end == JitBlockEnd::jump && blk.target_pc == blk.start_pc && !blk.ops.empty()) {
            bool all_noop = true;
            for (std::size_t k = 0U; k + 1U < blk.ops.size(); ++k) {
                if (!isPureNoopKind(blk.ops[k].decoded.kind)) { all_noop = false; break; }
            }
            blk.pure_idle_loop = all_noop;
        }
    }
    return blocks;
}

} // namespace

struct NativeJit::Impl {
    using EntryFn = void (*)(NativeRunContext*);

    std::uint8_t* arena{nullptr};
    std::size_t capacity{0U};
    std::size_t used{0U};
    bool sealed{false};

    // Active cache state (invalidated when code/flash generation or stall config changes).
    std::uint64_t exec_gen{0U};
    std::uint64_t flash_gen{0U};
    std::uint32_t seq_stall{0U};
    std::uint32_t nonseq_stall{0U};
    std::uint32_t code_base{0U};
    std::uint32_t code_size{0U};
    bool valid{false};

    EntryFn entry_fn{nullptr};
    std::vector<void*> dispatch_table;
    std::unordered_set<std::uint32_t> pure_idle_pcs;
    std::unordered_set<std::uint32_t> compiled_pcs;

    ~Impl() {
#if defined(FIL_NATIVE_JIT_AARCH64) || defined(FIL_NATIVE_JIT_X86_64)
        if (arena != nullptr) ::munmap(arena, capacity);
#endif
    }

    bool ensureArena() noexcept {
#if defined(FIL_NATIVE_JIT_AARCH64) || defined(FIL_NATIVE_JIT_X86_64)
        if (arena != nullptr) return true;
        void* p = ::mmap(nullptr, kArenaBytes, PROT_READ | PROT_WRITE,
                         MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (p == MAP_FAILED) return false;
        arena = static_cast<std::uint8_t*>(p);
        capacity = kArenaBytes;
        used = 0U;
        sealed = false;
        return true;
#else
        return false;
#endif
    }

    void resetCache() noexcept {
        valid = false;
        entry_fn = nullptr;
        dispatch_table.clear();
        pure_idle_pcs.clear();
        compiled_pcs.clear();
        used = 0U;
    }

    std::uint8_t* installCode(const void* data, const std::size_t byte_count) noexcept {
#if defined(FIL_NATIVE_JIT_AARCH64) || defined(FIL_NATIVE_JIT_X86_64)
        if (!ensureArena()) return nullptr;
        if (sealed) {
            if (::mprotect(arena, capacity, PROT_READ | PROT_WRITE) != 0) return nullptr;
            sealed = false;
        }
        constexpr std::size_t kProbePrefix = 16U;
        const std::size_t aligned = (byte_count + 15U) & ~std::size_t{15U};
        if (used + kProbePrefix + aligned > capacity) {
            // Re-seal existing code before returning failure.
            if (::mprotect(arena, capacity, PROT_READ | PROT_EXEC) == 0) sealed = true;
            return nullptr;
        }
        std::memset(arena + used, 0, kProbePrefix);
        std::uint8_t* slot = arena + used + kProbePrefix;
        std::memcpy(slot, data, byte_count);
        if (aligned > byte_count) std::memset(slot + byte_count, 0, aligned - byte_count);
        used += kProbePrefix + aligned;
        __builtin___clear_cache(reinterpret_cast<char*>(slot), reinterpret_cast<char*>(slot + aligned));
        if (::mprotect(arena, capacity, PROT_READ | PROT_EXEC) != 0) return nullptr;
        sealed = true;
        return slot;
#else
        (void)data;
        (void)byte_count;
        return nullptr;
#endif
    }

    bool compileFor(
        const std::span<const std::uint8_t> code,
        const std::uint32_t base,
        const std::uint32_t entry_pc,
        const std::uint64_t cur_exec_gen,
        const std::uint64_t cur_flash_gen,
        const std::uint32_t cur_seq_stall,
        const std::uint32_t cur_nonseq_stall,
        const bool allow_literal_folding,
        NativeJitStats& stats
    ) {
        const std::uint32_t cur_code_size = static_cast<std::uint32_t>(
            std::min<std::size_t>(code.size(), kMaxDispatchCodeSize));
        if (entry_pc < base || entry_pc - base >= cur_code_size || (entry_pc & 1U) != 0U) {
            return false;
        }
        if (!valid || exec_gen != cur_exec_gen || flash_gen != cur_flash_gen
            || seq_stall != cur_seq_stall || nonseq_stall != cur_nonseq_stall
            || code_base != base || code_size != cur_code_size) {
            resetCache();
            exec_gen = cur_exec_gen;
            flash_gen = cur_flash_gen;
            seq_stall = cur_seq_stall;
            nonseq_stall = cur_nonseq_stall;
            code_base = base;
            code_size = cur_code_size;
            dispatch_table.assign(cur_code_size / 2U, nullptr);
            valid = true;
        }

        const std::uint32_t delta = cur_nonseq_stall >= cur_seq_stall
            ? cur_nonseq_stall - cur_seq_stall : 0U;
        auto blocks = buildBlocks(code.first(cur_code_size), base, entry_pc,
                                  cur_seq_stall, allow_literal_folding);
        if (blocks.empty()) return false;

        std::uint8_t* installed = nullptr;
        std::vector<std::size_t> block_byte_offsets;
#if defined(FIL_NATIVE_JIT_AARCH64)
        std::vector<std::uint32_t> words;
        std::vector<std::size_t> word_offsets;
        if (!aarch64::emitRegion(blocks, base, cur_code_size, delta, words, word_offsets)) {
            return false;
        }
        installed = installCode(words.data(), words.size() * sizeof(std::uint32_t));
        if (installed == nullptr) return false;
        block_byte_offsets.resize(word_offsets.size());
        for (std::size_t i = 0U; i < word_offsets.size(); ++i) {
            block_byte_offsets[i] = word_offsets[i] * sizeof(std::uint32_t);
        }
        stats.bytes_emitted += words.size() * sizeof(std::uint32_t);
#elif defined(FIL_NATIVE_JIT_X86_64)
        std::vector<std::uint8_t> code_bytes;
        if (!x86_64::emitRegion(blocks, base, cur_code_size, delta, code_bytes, block_byte_offsets)) {
            return false;
        }
        installed = installCode(code_bytes.data(), code_bytes.size());
        if (installed == nullptr) return false;
        stats.bytes_emitted += code_bytes.size();
#else
        return false;
#endif
        if (entry_fn == nullptr) {
            entry_fn = std::bit_cast<EntryFn>(installed);
        }
        for (std::size_t i = 0U; i < blocks.size(); ++i) {
            const std::uint32_t pc = blocks[i].start_pc;
            const std::size_t idx = static_cast<std::size_t>((pc - base) >> 1U);
            if (idx < dispatch_table.size() && dispatch_table[idx] == nullptr) {
                dispatch_table[idx] = installed + block_byte_offsets[i];
                compiled_pcs.insert(pc);
                if (blocks[i].pure_idle_loop) pure_idle_pcs.insert(pc);
            }
        }
        ++stats.compilations;
        return dispatch_table[(entry_pc - base) >> 1U] != nullptr;
    }
};

NativeJit::NativeJit() : impl_(std::make_unique<Impl>()) {}
NativeJit::~NativeJit() = default;

bool NativeJit::hostSupported() noexcept {
#if defined(FIL_NATIVE_JIT_AARCH64) || defined(FIL_NATIVE_JIT_X86_64)
    return std::endian::native == std::endian::little;
#else
    return false;
#endif
}

void NativeJit::invalidate() noexcept {
    if (impl_) impl_->resetCache();
}

bool NativeJit::supportsInstruction(const DecodedInstruction& d) noexcept {
    if (d.condition != Condition::al && d.kind != InstrKind::b) return false;
    switch (d.kind) {
    case InstrKind::nop:
    case InstrKind::wfi:
    case InstrKind::dmb:
    case InstrKind::dsb:
    case InstrKind::isb:
        return true;

    case InstrKind::b:
    case InstrKind::bl:
        return true;

    case InstrKind::cbz:
    case InstrKind::cbnz:
        return d.rn < 8U;

    case InstrKind::bx:
    case InstrKind::blx:
        return d.form == OperandForm::register_value && d.rm < 15U && d.rm != 13U;

    case InstrKind::mov:
    case InstrKind::mvn:
        if (d.rd >= 15U) return false;
        if (d.form == OperandForm::immediate) return true;
        return d.form == OperandForm::register_value && d.rm < 15U;

    case InstrKind::movw:
    case InstrKind::movt:
        return d.rd < 15U && d.rd != 13U && !d.set_flags;

    case InstrKind::add:
    case InstrKind::sub:
    case InstrKind::rsb:
    case InstrKind::adc:
    case InstrKind::sbc:
        if (d.rd >= 15U || d.rn >= 15U) return false;
        if (d.form == OperandForm::immediate) return true;
        return d.form == OperandForm::register_value && d.rm < 15U;

    case InstrKind::cmp:
    case InstrKind::cmn:
        if (d.rn >= 15U) return false;
        if (d.form == OperandForm::immediate) return true;
        return d.form == OperandForm::register_value && d.rm < 15U;

    case InstrKind::and_:
    case InstrKind::orr:
    case InstrKind::eor:
    case InstrKind::bic:
    case InstrKind::orn:
        if (d.rd >= 15U || d.rn >= 15U) return false;
        if (d.form == OperandForm::immediate) return true;
        return d.form == OperandForm::register_value && d.rm < 15U;

    case InstrKind::tst:
    case InstrKind::teq:
        if (d.rn >= 15U) return false;
        if (d.form == OperandForm::immediate) return true;
        return d.form == OperandForm::register_value && d.rm < 15U;

    case InstrKind::lsl:
    case InstrKind::lsr:
    case InstrKind::asr:
    case InstrKind::ror:
    case InstrKind::rrx:
        if (d.rd >= 15U || d.rd == 13U) return false;
        if (d.form == OperandForm::immediate || d.kind == InstrKind::rrx) {
            return d.rm < 15U && d.rm != 13U;
        }
        return d.form == OperandForm::register_value && d.rn < 15U && d.rn != 13U
            && d.rm < 15U && d.rm != 13U;

    case InstrKind::mul:
        return d.rd < 15U && d.rd != 13U && d.rn < 15U && d.rn != 13U && d.rm < 15U && d.rm != 13U;

    case InstrKind::mla:
    case InstrKind::mls:
        return !d.set_flags && d.rd < 15U && d.rd != 13U && d.rn < 15U && d.rn != 13U
            && d.rm < 15U && d.rm != 13U && d.ra < 15U && d.ra != 13U;

    case InstrKind::umull:
    case InstrKind::smull:
        return !d.set_flags && d.rd < 13U && d.ra < 13U && d.rd != d.ra
            && d.rn < 15U && d.rn != 13U && d.rm < 15U && d.rm != 13U;

    case InstrKind::sxtb:
    case InstrKind::sxth:
    case InstrKind::uxtb:
    case InstrKind::uxth:
        return !d.set_flags && d.rd < 13U && d.rm < 13U
            && (d.shift_amount == 0U || d.shift_amount == 8U || d.shift_amount == 16U || d.shift_amount == 24U);

    case InstrKind::ubfx:
    case InstrKind::sbfx:
    case InstrKind::bfi:
        return !d.set_flags && d.rd < 13U && d.rn < 13U && d.imm > 0U && d.shift_amount + d.imm <= 32U;

    case InstrKind::bfc:
        return !d.set_flags && d.rd < 13U && d.imm > 0U && d.shift_amount + d.imm <= 32U;

    case InstrKind::rev:
    case InstrKind::rev16:
    case InstrKind::revsh:
    case InstrKind::rbit:
    case InstrKind::clz:
        return !d.set_flags && d.rd < 13U && d.rm < 13U;

    case InstrKind::ldr:
    case InstrKind::str:
    case InstrKind::ldrb:
    case InstrKind::strb:
    case InstrKind::ldrh:
    case InstrKind::strh:
    case InstrKind::ldrsb:
    case InstrKind::ldrsh: {
        if (d.set_flags || d.fp_double || d.rd >= 15U) return false;
        if (!d.index && !d.writeback) return false;
        if (d.writeback && d.rd == d.rn) return false;
        if (d.rn == 15U) {
            return d.kind == InstrKind::ldr && d.form == OperandForm::literal
                && d.index && !d.writeback;
        }
        if (d.rn > 15U) return false;
        if (d.form == OperandForm::immediate) return true;
        return d.form == OperandForm::register_value && d.rm < 15U && d.rm != 13U
            && d.shift_type == ShiftType::lsl && d.shift_amount <= 3U;
    }

    case InstrKind::push:
        return d.register_list != 0U && (d.register_list & ((1U << 13U) | (1U << 15U))) == 0U;

    case InstrKind::pop:
        return d.register_list != 0U && (d.register_list & (1U << 13U)) == 0U;

    case InstrKind::ldm:
    case InstrKind::stm:
        return d.register_list != 0U && d.rn < 15U
            && (d.register_list & (1U << 15U)) == 0U
            && !(d.kind == InstrKind::ldm && d.writeback && (d.register_list & (1U << d.rn)) != 0U)
            && !(d.kind == InstrKind::stm && d.writeback && (d.register_list & (1U << d.rn)) != 0U);

    default:
        return false;
    }
}

bool NativeJit::isPureIdleLoop(
    const std::uint32_t pc,
    const mem::MemoryBus& memory,
    const std::uint64_t flash_generation,
    const std::uint32_t seq_stall,
    const std::uint32_t nonseq_stall
) const noexcept {
    if (impl_ && impl_->valid
        && impl_->exec_gen == memory.executionGeneration()
        && impl_->flash_gen == flash_generation
        && impl_->seq_stall == seq_stall
        && impl_->nonseq_stall == nonseq_stall) {
        if (impl_->pure_idle_pcs.contains(pc)) return true;
        if (impl_->compiled_pcs.contains(pc)) return false;
    }
    if ((pc & 1U) != 0U) return false;
    mem::MemoryBus::DirectReadWindow win;
    if (!memory.directReadWindow(pc, win) || win.bytes == nullptr) return false;
    const std::span<const std::uint8_t> code(win.bytes, win.size);
    std::uint32_t cur = pc;
    for (std::size_t step = 0U; step < 16U; ++step) {
        if (cur < win.begin || static_cast<std::uint64_t>(cur - win.begin) + 2U > win.size) return false;
        const std::uint32_t off = cur - win.begin;
        const std::uint16_t first = readHalfword(code, off);
        const bool wide = is32BitThumbPrefix(first);
        const std::uint8_t sz = wide ? 4U : 2U;
        if (static_cast<std::uint64_t>(off) + sz > win.size) return false;
        const auto d = wide ? decode32(first, readHalfword(code, off + 2U)) : decode16(first);
        if (!d) return false;
        if (d->kind == InstrKind::b && d->condition == Condition::al) {
            return computeBranchTarget(*d, cur) == pc;
        }
        if (!isPureNoopKind(d->kind)) return false;
        cur += sz;
    }
    return false;
}

NativeRunResult NativeJit::execute(
    CpuState& cpu,
    mem::MemoryBus& memory,
    const std::uint64_t instruction_budget,
    const std::uint64_t cycle_budget,
    const std::uint64_t flash_generation,
    const std::uint32_t seq_stall,
    const std::uint32_t nonseq_stall,
    const bool have_last_fetch,
    const std::uint32_t last_fetch_end
) {
    NativeRunResult result;
    if (!hostSupported() || instruction_budget == 0U || cycle_budget == 0U
        || cpu.halted || !cpu.thumb || (cpu.xpsr & xpsr_t) == 0U
        || cpu.it_state != 0U || cpu.pending_exception || cpu.pending_exc_return
        || cpu.exclusive_valid || (cpu.r[15] & 1U) != 0U) {
        result.reason = NativeExitReason::invalid;
        return result;
    }

    const std::uint32_t entry_pc = cpu.r[15];
    mem::MemoryBus::DirectReadWindow code_window;
    if (!memory.directReadWindow(entry_pc, code_window) || code_window.bytes == nullptr
        || code_window.size < 2U) {
        result.reason = NativeExitReason::fallback;
        return result;
    }

    // Only allow literal constant folding when code_window is non-writable (Flash/ROM).
    mem::MemoryBus::DirectWriteWindow code_write_probe;
    const bool code_writable = memory.directWriteWindow(entry_pc, code_write_probe);
    const bool allow_literal_folding = !code_writable;

    // Look up or lazily compile entry_pc.
    const std::uint64_t cur_exec_gen = memory.executionGeneration();
    const bool cache_match = impl_->valid
        && impl_->exec_gen == cur_exec_gen
        && impl_->flash_gen == flash_generation
        && impl_->seq_stall == seq_stall
        && impl_->nonseq_stall == nonseq_stall
        && impl_->code_base == code_window.begin
        && entry_pc >= impl_->code_base
        && (entry_pc - impl_->code_base) < impl_->code_size;
    if (!cache_match || impl_->dispatch_table[(entry_pc - impl_->code_base) >> 1U] == nullptr) {
        if (!impl_->compileFor(
                std::span<const std::uint8_t>(code_window.bytes, code_window.size),
                code_window.begin, entry_pc, cur_exec_gen, flash_generation,
                seq_stall, nonseq_stall, allow_literal_folding, stats_)) {
            result.reason = NativeExitReason::fallback;
            return result;
        }
    }

    // Resolve direct SRAM & CCM backing windows (using typical STM32G474 addresses + SP probe).
    mem::MemoryBus::DirectWriteWindow sram_win{};
    if (!memory.directWriteWindow(0x20000000U, sram_win)) {
        const std::uint32_t sp = cpu.activeSp();
        if (sp >= 4U) static_cast<void>(memory.directWriteWindow(sp - 4U, sram_win));
    }
    mem::MemoryBus::DirectWriteWindow ccm_win{};
    if (memory.directWriteWindow(0x10000000U, ccm_win) && ccm_win.begin == sram_win.begin) {
        ccm_win = {};
    }

    NativeRunContext ctx{};
    ctx.cpu = &cpu;
    ctx.flash_bytes = code_window.bytes;
    ctx.flash_base = code_window.begin;
    ctx.flash_size = code_window.size;
    ctx.sram_bytes = sram_win.bytes;
    ctx.sram_base = sram_win.begin;
    ctx.sram_size = sram_win.size;
    ctx.ccm_bytes = ccm_win.bytes;
    ctx.ccm_base = ccm_win.begin;
    ctx.ccm_size = ccm_win.size;
    ctx.dispatch_table = impl_->dispatch_table.data();
    ctx.code_base = impl_->code_base;
    ctx.code_size = impl_->code_size;
    ctx.instruction_budget = instruction_budget;
    ctx.cycle_budget = cycle_budget;
    ctx.next_pc = entry_pc;
    ctx.entry_sequential = (have_last_fetch && last_fetch_end == entry_pc) ? 1U : 0U;

    const bool entered_idle = impl_->pure_idle_pcs.contains(entry_pc);
    impl_->entry_fn(&ctx);

    ++stats_.executions;
    stats_.instructions += ctx.retired_instructions;
    if (entered_idle && ctx.retired_instructions > 0U && ctx.next_pc == entry_pc) {
        stats_.folded_idle_instructions += ctx.retired_instructions;
    }

    result.reason = static_cast<NativeExitReason>(ctx.exit_reason);
    result.instructions = ctx.retired_instructions;
    result.cycles = ctx.retired_cycles;
    result.last_instr_addr = ctx.last_instr_addr;
    result.last_fetch_end = ctx.last_fetch_end;
    result.retired_any = ctx.retired_instructions > 0U;
    return result;
}

} // namespace fil::cpu
