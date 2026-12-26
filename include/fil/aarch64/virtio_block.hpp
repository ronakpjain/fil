#pragma once

#include "fil/mem/memory_bus.hpp"

#include <cstdint>
#include <functional>
#include <istream>
#include <span>

namespace fil::aarch64 {

class VirtioBlock final : public mem::MmioDevice {
public:
    static constexpr std::uint32_t base = 0x0a000000;
    static constexpr unsigned spi = 16;
    VirtioBlock(std::span<std::uint8_t> ram, std::istream& disk, std::uint64_t disk_bytes,
                std::function<void(bool)> irq);

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(std::uint32_t offset, mem::AccessSize size,
                                                        const mem::AccessContext& context) override;
    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(std::uint32_t offset, mem::AccessSize size,
                                                         std::uint64_t value,
                                                         const mem::AccessContext& context) override;
    [[nodiscard]] std::string_view name() const noexcept override { return "virtio-block"; }

private:
    std::span<std::uint8_t> dma(std::uint64_t address, std::size_t bytes) const;
    void notify();
    std::uint32_t request(std::span<const std::uint8_t> table, std::uint16_t head);

    std::span<std::uint8_t> ram_;
    std::istream& disk_;
    std::uint64_t disk_bytes_;
    std::function<void(bool)> irq_;
    std::uint32_t device_features_sel_{};
    std::uint32_t driver_features_sel_{};
    std::uint64_t driver_features_{};
    std::uint32_t queue_sel_{};
    std::uint32_t queue_num_{};
    std::uint32_t queue_ready_{};
    std::uint32_t interrupt_status_{};
    std::uint32_t status_{};
    std::uint64_t desc_{};
    std::uint64_t avail_{};
    std::uint64_t used_{};
    std::uint16_t last_avail_{};
};

} // namespace fil::aarch64
