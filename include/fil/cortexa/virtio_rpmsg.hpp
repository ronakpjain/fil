#pragma once

/** @file virtio_rpmsg.hpp
 *  @brief Virtio-mmio RPMsg transport device (virtio device id 7).
 */

#include "fil/mem/memory_bus.hpp"

#include <cstdint>
#include <functional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace fil::cortexa {
/**
 * @brief Virtio-mmio RPMsg device with RX and TX virtqueues.
 *
 * Queue 0 receives host-to-guest RPMsg buffers posted by the driver; queue 1
 * carries guest-to-host buffers. Descriptors and rings live in the supplied
 * shared RAM span at physical addresses starting at fil::cortexa::ram_base.
 * The device exchanges raw RPMsg packet bytes (standard 16-byte header plus
 * payload); endpoint and name-service policy belongs to a backend or RpmsgBus.
 */
class VirtioRpmsg final : public mem::MmioDevice {
public:
    static constexpr std::uint32_t rx_queue = 0U;
    static constexpr std::uint32_t tx_queue = 1U;
    static constexpr unsigned queue_count = 2U;
    static constexpr std::uint32_t queue_max = 256U;

    using TransmitCallback = std::function<void(std::span<const std::uint8_t>)>;

    explicit VirtioRpmsg(std::span<std::uint8_t> ram);

    void setTransmitCallback(TransmitCallback callback) { transmit_ = std::move(callback); }
    void setIrqCallback(std::function<void(bool)> callback) { irq_ = std::move(callback); }

    /** @brief Copies one packet into the next posted RX buffer and raises the used interrupt. */
    [[nodiscard]] bool receive(std::span<const std::uint8_t> packet);

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(std::uint32_t offset, mem::AccessSize size,
                                                        const mem::AccessContext& context) override;
    [[nodiscard]] mem::MemoryResult<std::uint64_t> write(std::uint32_t offset, mem::AccessSize size,
                                                         std::uint64_t value,
                                                         const mem::AccessContext& context) override;
    [[nodiscard]] std::string_view name() const noexcept override { return "virtio-rpmsg"; }

private:
    struct Queue {
        std::uint32_t num{0};
        std::uint32_t ready{0};
        std::uint32_t last_avail{0};
        std::uint64_t desc{0};
        std::uint64_t avail{0};
        std::uint64_t used{0};
    };

    static constexpr std::uint32_t status_acknowledge = 1U;
    static constexpr std::uint32_t status_driver = 2U;
    static constexpr std::uint32_t status_driver_ok = 4U;
    static constexpr std::uint32_t status_features_ok = 8U;
    static constexpr std::uint32_t interrupt_used_buffer = 1U;

    [[nodiscard]] std::span<std::uint8_t> dma(std::uint64_t address, std::size_t bytes) const;
    [[nodiscard]] std::span<std::uint8_t> descriptor(std::size_t queue_index, std::uint16_t head) const;
    [[nodiscard]] bool queueReady(std::size_t index) const;
    [[nodiscard]] std::uint16_t descriptorFlags(std::span<const std::uint8_t> descriptor) const;
    [[nodiscard]] std::uint64_t descriptorAddress(std::span<const std::uint8_t> descriptor) const;
    [[nodiscard]] std::uint32_t descriptorLength(std::span<const std::uint8_t> descriptor) const;
    [[nodiscard]] std::uint16_t descriptorNext(std::span<const std::uint8_t> descriptor) const;
    [[nodiscard]] bool gatherBytes(std::size_t queue_index, std::uint16_t head, std::vector<std::uint8_t>& out) const;
    void completeUsed(Queue& queue, std::uint16_t head, std::uint32_t length);
    bool processTransmit();
    bool receiveInto(Queue& queue, std::span<const std::uint8_t> packet);
    void raiseInterrupt(bool asserted);

    std::span<std::uint8_t> ram_;
    Queue queues_[queue_count]{};
    std::uint32_t device_features_sel_{0};
    std::uint32_t driver_features_sel_{0};
    std::uint64_t driver_features_{0};
    std::uint32_t queue_sel_{0};
    std::uint32_t interrupt_status_{0};
    std::uint32_t status_{0};
    TransmitCallback transmit_;
    std::function<void(bool)> irq_;
};
} // namespace fil::cortexa
