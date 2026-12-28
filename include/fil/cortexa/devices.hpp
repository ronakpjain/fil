#pragma once

#include <cstdint>
#include <functional>

namespace fil::cortexa {

struct Devices {
    static constexpr std::uint64_t gic_dist_base = 0x08000000;
    static constexpr std::uint64_t gic_cpu_base = 0x08010000;
    static constexpr std::uint64_t uart_base = 0x09000000;
    static constexpr std::uint32_t timer_frequency = 24'000'000;

    Devices();
    std::function<void(char)> output;

    bool access(std::uint64_t pa, unsigned bytes, std::uint64_t& value, bool write);
    bool timer(std::uint32_t insn, std::uint64_t& value, bool write);
    bool irq() const;
    void tick(unsigned count = 1) { counter_ += count; }
    // After checking pending IRQs, bound a block that cannot change device state.
    unsigned interruptWindow(unsigned limit) const;
    void wait();
    bool receive(std::uint8_t byte);
    bool canReceive() const;
    bool listening() const;
    void setSpi(unsigned spi, bool asserted);
    std::uint64_t ticks() const { return counter_; }
    std::uint64_t wait_limit{~std::uint64_t{0}};

private:
    bool uart_irq() const;
    bool level_irq(unsigned id) const;
    unsigned highest_pending() const;
    std::uint32_t uart_raw_interrupts() const;

    std::uint64_t counter_{};
    std::uint64_t physical_compare_{};
    std::uint64_t virtual_compare_{};
    std::uint32_t physical_control_{};
    std::uint32_t virtual_control_{};
    std::uint32_t dist_control_{};
    std::uint32_t cpu_control_{};
    std::uint32_t priority_mask_{0xff};
    std::uint32_t binary_point_{};
    std::uint32_t running_priority_{0xff};
    std::uint32_t pending_[2]{};
    std::uint32_t enabled_[2]{};
    std::uint32_t active_[2]{};
    std::uint8_t priorities_[64]{};
    std::uint8_t targets_[64]{};
    std::uint32_t configurations_[16]{};
    std::uint32_t uart_control_{};
    std::uint32_t uart_line_control_{};
    std::uint32_t uart_interrupt_mask_{};
    std::uint32_t uart_fifo_level_{};
    std::uint32_t uart_integer_baud_{};
    std::uint32_t uart_fractional_baud_{};
    std::uint8_t uart_rx_fifo_[16]{};
    unsigned uart_rx_head_{};
    unsigned uart_rx_size_{};
    std::uint64_t uart_timeout_{};
    std::uint32_t spi_levels_{};
};

} // namespace fil::cortexa
