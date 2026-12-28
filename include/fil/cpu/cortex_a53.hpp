#pragma once

/** @file cortex_a53.hpp
 *  @brief Cortex-A53/A57/A72 architectural state and A64 execution API.
 */

#include "fil/cortexa/devices.hpp"
#include "fil/cortexa/jit.hpp"
#include "fil/cortexa/simd.hpp"
#include "fil/cortexa/system.hpp"
#include "fil/cortexa/transfer.hpp"
#include "fil/cpu/jit_stats.hpp"
#include "fil/mem/memory_bus.hpp"

#include <array>
#include <span>
#include <vector>

namespace fil::cpu {
enum class A64Stop {
    running,
    poweroff,
    unsupported,
    unhandled_fault
};

class CortexA53 {
public:
    explicit CortexA53(std::span<std::uint8_t> memory);
    ~CortexA53();
    [[nodiscard]] Result<void> mapPeripheral(std::uint32_t base, mem::MmioDevice& device) {
        return bus.mapMmio(base, 4096, device, std::string(device.name()));
    }
    cortexa::Registers regs{};
    cortexa::System system{};
    cortexa::Devices devices{};
    cortexa::Simd simd{};
    std::uint64_t instructions{};
    std::uint32_t opcode{};
    A64Stop step(unsigned limit = 1);
    [[nodiscard]] JitStats jitStats() const noexcept {
        auto stats = jit.stats();
        stats.single_generic = instructions - stats.native_instructions;
        return stats;
    }
    [[nodiscard]] std::vector<JitSpan> recentJitSpans() const;

private:
    class DeviceBus final : public mem::MmioDevice {
    public:
        DeviceBus(cortexa::Devices& devices, std::uint64_t base)
            : devices_(devices),
              base_(base) {}
        [[nodiscard]] mem::MemoryResult<std::uint64_t> read(std::uint32_t offset, mem::AccessSize size,
                                                            const mem::AccessContext& context) override;
        [[nodiscard]] mem::MemoryResult<std::uint64_t> write(std::uint32_t offset, mem::AccessSize size,
                                                             std::uint64_t value,
                                                             const mem::AccessContext& context) override;
        [[nodiscard]] std::string_view name() const noexcept override { return "a64-devices"; }

    private:
        cortexa::Devices& devices_;
        std::uint64_t base_;
    };

    DeviceBus gic_dist_bus;
    DeviceBus gic_cpu_bus;
    DeviceBus uart_bus;
    mem::MemoryBus bus;
    mem::MemoryBus::DirectReadWindow window{};
    cortexa::Exclusive exclusive{};
    const std::uint8_t* reserved_ram{};
    std::array<std::uint8_t, 16> reserved_value{};
    void updateReservation(bool load);
    void invalidateReservations(std::uint64_t pa, unsigned bytes);
    cortexa::Jit jit;
    std::array<JitSpan, 64> jit_spans_{};
    std::size_t jit_span_head_{0};
    std::size_t jit_span_count_{0};
    bool aborted{};
    cortexa::Translation translate(std::uint64_t va, cortexa::Access kind);
    bool access(std::uint64_t va, unsigned bytes, std::uint64_t& value, bool write);
    void abort(std::uint64_t va, cortexa::Access kind, std::uint32_t fault);
    A64Stop execute();
};
} // namespace fil::cpu
