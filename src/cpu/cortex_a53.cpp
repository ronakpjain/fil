#include "fil/cpu/cortex_a53.hpp"
#include "fil/cortexa/image.hpp"
#include "fil/common/little_endian.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <limits>
#include <mutex>
#include <stdexcept>

namespace fil::cpu {
namespace a64 = cortexa;
namespace {
using a64::Access;
using a64::Devices;
using a64::ram_base;
using a64::Translation;

// Cores sharing a RAM backing execute serially. Protect registration across
// independent simulations; stores take no lock when no reservation is active.
struct Reservation {
    std::uintptr_t begin, end;
    a64::Exclusive* monitor;
};
std::mutex reservation_mutex;
std::vector<Reservation> reservations;
std::atomic_size_t reservation_count{};

mem::AccessSize accessSize(const unsigned bytes) {
    switch (bytes) {
    case 1: return mem::AccessSize::byte;
    case 2: return mem::AccessSize::halfword;
    case 4: return mem::AccessSize::word;
    default: return mem::AccessSize::doubleword;
    }
}

mem::MemoryResult<std::uint64_t> deviceFailure(const std::uint32_t offset, const mem::AccessSize size,
                                               const mem::AccessContext& context) {
    return mem::BusFault{mem::BusFaultReason::device_error,   offset, size, context, "a64-devices",
                         "AArch64 device rejected the access"};
}

std::uint64_t relative(std::uint32_t word, unsigned width) {
    const auto sign = 1U << (width - 1);
    return (std::uint64_t{(word & (2 * sign - 1)) ^ sign} - sign) * 4;
}

bool trapsAtEl0(const cortexa::System& system, std::uint32_t op) {
    const auto key = (op >> 5) & 0xffff;
    const bool read = op & (1U << 21);
    const auto control = system.cntkctl;
    if ((op & 0xfffff0df) == 0xd50340df || key == 0xda11) return !(system.mmu.sctlr & (1U << 9)); // UMA
    switch (key) {
    case 0xdf00: return read && !(control & 3U); // CNTFRQ
    case 0xdf01: return read && !(control & 1U);
    case 0xdf02: return read && !(control & 2U);
    case 0xdf10:
    case 0xdf11:
    case 0xdf12: return !(control & (1U << 9)); // EL0PTEN
    case 0xdf18:
    case 0xdf19:
    case 0xdf1a: return !(control & (1U << 8)); // EL0VTEN
    default: return false;
    }
}

std::uint32_t systemTrap(std::uint32_t op) {
    // ESR_EL1.EC=0x18, IL=1; ISS fields are ordered differently from the instruction.
    return 0x62000000U | (((op >> 19) & 3) << 20) | (((op >> 5) & 7) << 17) | (((op >> 16) & 7) << 14) |
           (((op >> 12) & 15) << 10) | ((op & 31) << 5) | (((op >> 8) & 15) << 1) | ((op >> 21) & 1);
}

bool branch(cortexa::Registers& r, std::uint32_t op) {
    bool taken{};
    unsigned width = 19;
    if ((op & 0x7c000000) == 0x14000000) {
        if (op >> 31) { r.x[30] = r.pc + 4; }
        r.pc += relative(op, 26);
        return true;
    }
    const auto indirect = op & 0xfffffc1f;
    if (indirect == 0xd61f0000 || indirect == 0xd63f0000 || indirect == 0xd65f0000) {
        const auto dest = r.get((op >> 5) & 31);
        if (indirect == 0xd63f0000) { r.x[30] = r.pc + 4; }
        r.pc = dest;
        return true;
    }
    if ((op & 0xff000010) == 0x54000000) {
        taken = r.condition(op & 15);
    } else if ((op & 0x7e000000) == 0x34000000) {
        auto value = r.get(op & 31);
        if (!(op >> 31)) { value &= 0xffffffff; }
        taken = (value != 0) == ((op & 0x1000000) != 0);
    } else if ((op & 0x7e000000) == 0x36000000) {
        width = 14;
        const unsigned bit = ((op >> 26) & 32) | ((op >> 19) & 31);
        taken = ((r.get(op & 31) >> bit) & 1) == ((op >> 24) & 1);
    } else {
        return false;
    }
    r.pc += taken ? relative(op >> 5, width) : 4;
    return true;
}
} // namespace

CortexA53::CortexA53(const std::span<std::uint8_t> memory)
    : gic_dist_bus(devices, Devices::gic_dist_base),
      gic_cpu_bus(devices, Devices::gic_cpu_base),
      uart_bus(devices, Devices::uart_base) {
    regs.pstate = 0x3c5;
    if (!bus.mapRam(ram_base, memory, "ram", true) ||
        !bus.mapMmio(Devices::gic_dist_base, 0x1000U, gic_dist_bus, "gic-dist") ||
        !bus.mapMmio(Devices::gic_cpu_base, 0x1000U, gic_cpu_bus, "gic-cpu") ||
        !bus.mapMmio(Devices::uart_base, 0x1000U, uart_bus, "pl011") || !bus.directFetchWindow(ram_base, window)) {
        throw std::invalid_argument("invalid AArch64 memory map");
    }
}

CortexA53::~CortexA53() { updateReservation(false); }

void CortexA53::updateReservation(bool load) {
    if (!load && !reserved_ram) return;
    const std::lock_guard lock(reservation_mutex);
    if (reserved_ram) {
        std::erase_if(reservations, [this](const Reservation& r) { return r.monitor == &exclusive; });
        reserved_ram = nullptr;
    }
    if (load && exclusive.valid) {
        const auto [pa, fault] = translate(exclusive.address, Access::read);
        const auto offset = pa - window.begin;
        if (!fault && offset < window.size && exclusive.bytes <= window.size - offset) {
            reserved_ram = window.bytes + offset;
            std::copy_n(reserved_ram, exclusive.bytes, reserved_value.begin());
            const auto start = reinterpret_cast<std::uintptr_t>(reserved_ram);
            reservations.push_back({start, start + exclusive.bytes, &exclusive});
        } else {
            exclusive.clear();
        }
    }
    reservation_count = reservations.size();
}

void CortexA53::invalidateReservations(std::uint64_t pa, unsigned bytes) {
    if (!reservation_count || pa - window.begin >= window.size) return;
    const auto start = reinterpret_cast<std::uintptr_t>(window.bytes + (pa - window.begin));
    const std::lock_guard lock(reservation_mutex);
    for (const auto& r : reservations) {
        if (r.begin < start + bytes && start < r.end) r.monitor->clear();
    }
}

mem::MemoryResult<std::uint64_t> CortexA53::DeviceBus::read(const std::uint32_t offset, const mem::AccessSize size,
                                                            const mem::AccessContext& context) {
    std::uint64_t value = 0;
    if (devices_.access(base_ + offset, mem::byteCount(size), value, false)) return value;
    return deviceFailure(offset, size, context);
}

mem::MemoryResult<std::uint64_t> CortexA53::DeviceBus::write(const std::uint32_t offset, const mem::AccessSize size,
                                                             const std::uint64_t value,
                                                             const mem::AccessContext& context) {
    std::uint64_t written = value;
    if (devices_.access(base_ + offset, mem::byteCount(size), written, true)) return std::uint64_t{0};
    return deviceFailure(offset, size, context);
}

Translation CortexA53::translate(std::uint64_t va, Access kind) {
    return system.mmu.translate(va, kind, (regs.pstate & 15) == 0, [this](auto pa, std::uint64_t& value) {
        if (window.size < 8 || pa - window.begin > window.size - 8) return false;
        value = readLittle<std::uint64_t>({window.bytes, window.size}, pa - window.begin);
        return true;
    });
}

void CortexA53::abort(std::uint64_t va, Access kind, std::uint32_t fault) {
    unsigned ec = kind == Access::fetch ? 0x20 : 0x24;
    if (regs.pstate & 15) { ++ec; }
    system.exception(regs, (ec << 26) | (1U << 25) | (kind == Access::write ? 64U : 0U) | fault, va, false);
    exclusive.clear();
    aborted = true;
}

bool CortexA53::access(std::uint64_t va, unsigned bytes, std::uint64_t& value, bool write) {
    if (aborted) { return false; }
    const auto kind = write ? Access::write : Access::read;
    const auto [pa, fault] = translate(va, kind);
    if (fault) {
        abort(va, kind, fault);
        return false;
    }
    if (pa > std::numeric_limits<std::uint32_t>::max()) {
        abort(va, kind, 0x10);
        return false;
    }
    const unsigned first = std::min(bytes, 4096U - static_cast<unsigned>(va & 4095));
    if (!write) { value = 0; }
    if (first < bytes) {
        auto upper = value >> (8 * first);
        if (!access(va + first, bytes - first, upper, write)) { return false; }
        if (!write) { value = upper << (8 * first); }
    }
    const auto context = mem::AccessContext{write ? mem::AccessType::data_write : mem::AccessType::data_read,
                                            static_cast<std::uint32_t>(regs.pc), true};
    const auto address = static_cast<std::uint32_t>(pa);
    // A page split can leave a non-power-of-two fragment.
    for (unsigned i = 0; i < first;) {
        const auto width = std::bit_floor(first - i);
        const auto result = bus.transfer(address + i, accessSize(width), value >> (8 * i), context);
        if (!result) {
            abort(va + i, kind, 0x10);
            return false;
        }
        if (write) {
            invalidateReservations(pa + i, width);
        } else {
            value |= result.value() << (8 * i);
        }
        i += width;
    }
    return true;
}

std::vector<JitSpan> CortexA53::recentJitSpans() const {
    std::vector<JitSpan> spans;
    spans.reserve(jit_span_count_);
    const auto start = (jit_span_head_ + jit_spans_.size() - jit_span_count_) % jit_spans_.size();
    for (std::size_t i = 0; i < jit_span_count_; ++i) { spans.push_back(jit_spans_[(start + i) % jit_spans_.size()]); }
    return spans;
}

A64Stop CortexA53::step(unsigned limit) {
    aborted = false;
    if (!(regs.pstate & 0x80) && devices.irq()) {
        system.exception(regs, 0, 0, true);
        exclusive.clear();
    }
    if (reserved_ram && !exclusive.valid) updateReservation(false);
    const auto [pa, fault] = translate(regs.pc, Access::fetch);
    if (fault || (pa & 3) || window.size < 4 || pa - window.begin > window.size - 4) {
        abort(regs.pc, Access::fetch, fault ? fault : 0x10);
        updateReservation(false);
        ++instructions;
        devices.tick();
        return system.vbar ? A64Stop::running : A64Stop::unhandled_fault;
    }
    const auto offset = static_cast<std::size_t>(pa - window.begin);
    opcode = readLittle<std::uint32_t>(std::span<const std::uint8_t>{window.bytes, window.size}, offset);
    // Never batch across a page, a budget boundary or a possible IRQ.
    const auto group = opcode & 0x1f800000;
    if (limit > 1 && (regs.pstate & 0x80) && (group == 0x11000000 || group == 0x12800000)) {
        const auto bytes =
            std::min<std::uint64_t>({window.size - (pa - window.begin), 4096 - (pa & 4095), std::uint64_t{limit} * 4});
        const auto executable = std::span<const std::uint8_t>{window.bytes, window.size}.subspan(offset, bytes);
        const auto entry_pc = regs.pc;
        const auto count = jit.run(regs, executable, 8);
        if (count) {
            regs.pc += 4U * count;
            instructions += count;
            jit_spans_[jit_span_head_] = JitSpan{entry_pc, regs.pc, regs.pc - 4U, count, count,
                                                 cpu::JitSpanReason::fallback, false};
            jit_span_head_ = (jit_span_head_ + 1U) % jit_spans_.size();
            jit_span_count_ = std::min(jit_span_count_ + 1U, jit_spans_.size());
            for (unsigned i = 0; i < count; ++i) { devices.tick(); }
            return A64Stop::running;
        }
    }
    ++instructions;
    devices.tick();
    const bool exclusive_op = (opcode & 0x3f800000U) == 0x08000000U;
    const bool load = opcode & (1U << 22);
    if (exclusive_op && !load && exclusive.valid && reserved_ram) {
        // Also catch changes from memory writers outside the A-core bus.
        const auto [target, error] = translate(exclusive.address, Access::write);
        if ((!error && target - window.begin != static_cast<std::uint64_t>(reserved_ram - window.bytes)) ||
            !std::equal(reserved_ram, reserved_ram + exclusive.bytes, reserved_value.begin())) {
            exclusive.clear();
        }
    }
    const auto status = execute();
    if (exclusive_op || (reserved_ram && !exclusive.valid)) updateReservation(exclusive_op && load);
    if (aborted) { return system.vbar ? A64Stop::running : A64Stop::unhandled_fault; }
    return status;
}

A64Stop CortexA53::execute() {
    const auto op = opcode;
    const auto next = regs.pc + 4;
    if (branch(regs, op)) { return A64Stop::running; }
    if (!(regs.pstate & 15)) {
        // Privileged instructions at EL0 trap to the kernel with EC=Unknown.
        const bool sys = (op & 0xffc00000) == 0xd5000000;
        const bool privileged = sys && (((op >> 16) & 7) != 3 || (op & 0xffffffe0) == 0xd51bd060);
        const bool trap = sys && trapsAtEl0(system, op);
        if (privileged || op == 0xd69f03e0 || op == 0xd4000002 || trap) {
            system.exception(regs, trap ? systemTrap(op) : 1U << 25, 0, false);
            exclusive.clear();
            return A64Stop::running;
        }
    }
    if (op == 0xd69f03e0) {
        exclusive.clear();
        return system.eret(regs) ? A64Stop::running : A64Stop::unsupported;
    }
    if ((op & 0xffe0001f) == 0xd4000001) {
        regs.pc = next;
        system.exception(regs, 0x56000000 | ((op >> 5) & 0xffff), 0, false);
        exclusive.clear();
        return A64Stop::running;
    }
    const auto memory = [this](auto va, unsigned n, auto& value, bool write) { return access(va, n, value, write); };
    if (op == 0xd4000002 && (regs.pstate & 15)) {
        switch (regs.x[0]) {
        case 0x84000000: regs.x[0] = 2; break; // PSCI 0.2
        case 0x84000008:
        case 0x84000009: return A64Stop::poweroff;
        default: regs.x[0] = ~std::uint64_t{0}; break;
        }
    } else if ((op & 0xfffff01f) == 0xd503201f) {
        if (op == 0xd503207f) { devices.wait(); }
    } else if ((op & 0xfffff0ff) == 0xd503305f) {
        exclusive.clear();
    } else if ((op & 0xfffff09f) == 0xd503309f) {
        // Barriers: the single PE executes in order.
    } else if ((op & 0xffffffe0) == 0xd50b7420) {
        const auto base = regs.get(op & 31) & ~std::uint64_t{63};
        std::uint64_t zero{};
        for (unsigned i = 0; i < 64; i += 8) {
            if (!access(base + i, 8, zero, true)) { return A64Stop::running; }
        }
    } else if ((op & 0xffffffc0) == 0xd5087800) {
        const auto result = translate(regs.get(op & 31), (op & 32) ? Access::write : Access::read);
        system.par = result.fault ? (result.fault << 1) | 1 : result.pa & ~std::uint64_t{4095};
    } else if ((op & 0xfff80000) == 0xd5080000 && (((op >> 12) & 15) == 7 || ((op >> 12) & 15) == 8)) {
        // Cache and TLB maintenance: translation walks and instruction reads are coherent.
    } else if ((op & 0xffdfffc0) == 0xd51b4400) {
        auto& reg = op & 32 ? simd.fpsr : simd.fpcr;
        if (op & 0x200000) {
            regs.set(op & 31, reg);
        } else {
            reg = static_cast<std::uint32_t>(regs.get(op & 31));
        }
    } else if ((op & 0xffc00000) == 0xd5000000) {
        auto value = regs.get(op & 31);
        const bool write = !(op & 0x200000);
        if (devices.timer(op, value, write)) {
            if (!write) { regs.set(op & 31, value); }
        } else if (!system.reg(regs, op)) {
            return A64Stop::unsupported;
        }
    } else if (!integer(regs, op) && !transfer(regs, op, exclusive, memory) && !aborted &&
               !simd.execute(regs, op, memory)) {
        return A64Stop::unsupported;
    }
    if (!aborted) { regs.pc = next; }
    return A64Stop::running;
}
} // namespace fil::cpu
