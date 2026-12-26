#pragma once

#include "fil/aarch64/devices.hpp"
#include "fil/aarch64/jit.hpp"
#include "fil/aarch64/simd.hpp"
#include "fil/aarch64/system.hpp"
#include "fil/aarch64/transfer.hpp"
#include "fil/mem/memory_bus.hpp"

#include <span>

namespace fil::aarch64 {
enum class Stop {
    running,
    poweroff,
    unsupported,
    unhandled_fault
};

class Machine {
public:
    explicit Machine(std::span<std::uint8_t> memory);
    [[nodiscard]] Result<void> mapPeripheral(std::uint32_t base, mem::MmioDevice& device) {
        return bus.mapMmio(base, 4096, device, std::string(device.name()));
    }
    Registers regs{};
    System system{};
    Devices devices{};
    Simd simd{};
    std::uint64_t instructions{};
    std::uint32_t opcode{};
    Stop step(unsigned limit = 1);
    cpu::JitStats jitStats() const noexcept {
        auto stats = jit.stats();
        stats.single_generic = instructions - stats.native_instructions;
        return stats;
    }

private:
    class DeviceBus final : public mem::MmioDevice {
    public:
        DeviceBus(Devices& devices, std::uint64_t base)
            : devices_(devices),
              base_(base) {}
        [[nodiscard]] mem::MemoryResult<std::uint64_t> read(std::uint32_t offset, mem::AccessSize size,
                                                            const mem::AccessContext& context) override;
        [[nodiscard]] mem::MemoryResult<std::uint64_t> write(std::uint32_t offset, mem::AccessSize size,
                                                             std::uint64_t value,
                                                             const mem::AccessContext& context) override;
        [[nodiscard]] std::string_view name() const noexcept override { return "a64-devices"; }

    private:
        Devices& devices_;
        std::uint64_t base_;
    };

    DeviceBus gic_dist_bus;
    DeviceBus gic_cpu_bus;
    DeviceBus uart_bus;
    mem::MemoryBus bus;
    mem::MemoryBus::DirectReadWindow window{};
    Exclusive exclusive{};
    Jit jit;
    bool aborted{};
    Translation translate(std::uint64_t va, Access kind);
    bool access(std::uint64_t va, unsigned bytes, std::uint64_t& value, bool write);
    void abort(std::uint64_t va, Access kind, std::uint32_t fault);
    Stop execute();
};
} // namespace fil::aarch64
