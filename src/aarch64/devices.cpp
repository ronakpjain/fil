#include "fil/aarch64/devices.hpp"

#include <algorithm>
#include <limits>

namespace fil::aarch64 {
namespace {
constexpr unsigned physical_timer_irq = 30;
constexpr unsigned virtual_timer_irq = 27;
constexpr unsigned uart_irq_id = 33;
constexpr std::uint32_t uart_rx_empty = 1U << 4U;
constexpr std::uint32_t uart_tx_empty = 1U << 7U;
constexpr std::uint32_t uart_tx_interrupt = 1U << 5U;
constexpr std::uint32_t uart_rx_interrupt = 1U << 4U;
constexpr std::uint32_t uart_timeout_interrupt = 1U << 6U;
constexpr unsigned uart_timeout_ticks = 32;

constexpr std::uint32_t interrupt_bit(const unsigned id) { return 1U << (id & 31U); }

} // namespace

Devices::Devices() { std::fill_n(targets_, 64, std::uint8_t{1}); }

bool Devices::canReceive() const { return uart_rx_size_ < 16; }

bool Devices::listening() const {
    return (uart_control_ & 0x201U) == 0x201U &&
           (uart_interrupt_mask_ & (uart_rx_interrupt | uart_timeout_interrupt));
}

bool Devices::receive(const std::uint8_t byte) {
    if (!canReceive()) return false;
    uart_rx_fifo_[(uart_rx_head_ + uart_rx_size_) % 16] = byte;
    ++uart_rx_size_;
    uart_timeout_ = counter_ + uart_timeout_ticks;
    return true;
}

void Devices::setSpi(const unsigned spi, const bool asserted) {
    if (spi >= 32) return;
    const auto bit = interrupt_bit(spi);
    if (asserted)
        spi_levels_ |= bit;
    else
        spi_levels_ &= ~bit;
}

std::uint32_t Devices::uart_raw_interrupts() const {
    std::uint32_t raw = uart_tx_interrupt;
    const unsigned thresholds[]{2, 4, 8, 12, 14, 14, 14, 14};
    const auto level = (uart_fifo_level_ >> 3U) & 7U;
    if (uart_rx_size_ >= thresholds[level]) raw |= uart_rx_interrupt;
    if (uart_timeout_ && counter_ >= uart_timeout_) raw |= uart_timeout_interrupt;
    return raw;
}

bool Devices::uart_irq() const { return (uart_raw_interrupts() & uart_interrupt_mask_) != 0; }

bool Devices::level_irq(const unsigned id) const {
    if (id == physical_timer_irq)
        return (physical_control_ & 1U) && !(physical_control_ & 2U) && counter_ >= physical_compare_;
    if (id == virtual_timer_irq) {
        const auto virtual_counter = static_cast<std::uint64_t>(static_cast<std::int64_t>(counter_) + virtual_offset_);
        return (virtual_control_ & 1U) && !(virtual_control_ & 2U) && virtual_counter >= virtual_compare_;
    }
    if (id == uart_irq_id) return uart_irq();
    if (id >= 32 && id < 64) return (spi_levels_ & interrupt_bit(id - 32)) != 0;
    return false;
}

unsigned Devices::highest_pending() const {
    if (!(dist_control_ & 1U) || !(cpu_control_ & 1U)) return 1023;
    if (!(pending_[0] & enabled_[0]) && !((pending_[1] | spi_levels_) & enabled_[1]) &&
        !level_irq(physical_timer_irq) && !level_irq(virtual_timer_irq) && !uart_irq())
        return 1023;
    unsigned chosen = 1023;
    auto best = std::min(priority_mask_, running_priority_);
    for (unsigned id = 0; id < 64; ++id) {
        const unsigned bank = id / 32;
        const bool pending = (pending_[bank] & interrupt_bit(id)) || level_irq(id);
        if (pending && (enabled_[bank] & interrupt_bit(id)) && priorities_[id] < priority_mask_ &&
            (targets_[id] & 1U) && priorities_[id] < best) {
            chosen = id;
            best = priorities_[id];
        }
    }
    return chosen;
}

bool Devices::irq() const { return highest_pending() != 1023; }

void Devices::tick() { ++counter_; }

void Devices::wait() {
    if (irq()) return;
    auto next = std::numeric_limits<std::uint64_t>::max();
    if ((uart_interrupt_mask_ & uart_timeout_interrupt) && uart_timeout_ > counter_) next = uart_timeout_;
    if ((physical_control_ & 1U) && !(physical_control_ & 2U)) next = std::min(next, physical_compare_);
    if ((virtual_control_ & 1U) && !(virtual_control_ & 2U)) {
        const auto compare = static_cast<std::int64_t>(virtual_compare_) - virtual_offset_;
        if (compare >= 0) next = std::min(next, static_cast<std::uint64_t>(compare));
    }
    if (next != std::numeric_limits<std::uint64_t>::max() && next > counter_) counter_ = std::min(next, wait_limit);
}

bool Devices::timer(const std::uint32_t insn, std::uint64_t& value, const bool write) {
    if ((insn & 0xff000000U) != 0xd5000000U) return false;
    const auto reg = (insn >> 5U) & 0xffffU;
    const bool is_write = (insn & (1U << 21U)) == 0U;
    if (is_write != write) return false;
    auto read32 = [&](const std::uint32_t v) {
        value = v;
        return true;
    };
    auto write_control = [&](std::uint32_t& control) {
        control = static_cast<std::uint32_t>(value) & 3U;
        return true;
    };
    switch (reg) {
    case 0xdf00: return write ? false : read32(timer_frequency);
    case 0xdf01: return write ? false : (value = counter_, true);
    case 0xdf02:
        return write
                   ? false
                   : (value = static_cast<std::uint64_t>(static_cast<std::int64_t>(counter_) + virtual_offset_), true);
    case 0xdf10:
        if (write) {
            physical_compare_ = counter_ + static_cast<std::uint64_t>(static_cast<std::int32_t>(value));
            return true;
        }
        value = static_cast<std::uint32_t>(physical_compare_ - counter_);
        return true;
    case 0xdf11:
        return write ? write_control(physical_control_)
                     : read32(physical_control_ | (counter_ >= physical_compare_ ? 4U : 0U));
    case 0xdf12:
        if (write) {
            physical_compare_ = value;
            return true;
        }
        value = physical_compare_;
        return true;
    case 0xdf18: {
        const auto virtual_counter = static_cast<std::uint64_t>(static_cast<std::int64_t>(counter_) + virtual_offset_);
        if (write) {
            virtual_compare_ = virtual_counter + static_cast<std::uint64_t>(static_cast<std::int32_t>(value));
            return true;
        }
        value = static_cast<std::uint32_t>(virtual_compare_ - virtual_counter);
        return true;
    }
    case 0xdf19: {
        const auto virtual_counter = static_cast<std::uint64_t>(static_cast<std::int64_t>(counter_) + virtual_offset_);
        return write ? write_control(virtual_control_)
                     : read32(virtual_control_ | (virtual_counter >= virtual_compare_ ? 4U : 0U));
    }
    case 0xdf1a:
        if (write) {
            virtual_compare_ = value;
            return true;
        }
        value = virtual_compare_;
        return true;
    case 0xdf20:
        if (write) {
            virtual_offset_ = static_cast<std::int64_t>(value);
            return true;
        }
        value = static_cast<std::uint64_t>(virtual_offset_);
        return true;
    default: return false;
    }
}

bool Devices::access(const std::uint64_t pa, const unsigned bytes, std::uint64_t& value, const bool write) {
    if (bytes != 1 && bytes != 2 && bytes != 4) return false;
    auto read = [&](const std::uint32_t v) {
        value = v;
        return true;
    };
    auto regwrite = [&](std::uint32_t& v) {
        v = static_cast<std::uint32_t>(value);
        return true;
    };
    if (pa >= gic_dist_base && pa < gic_dist_base + 0x1000) {
        const auto offset = static_cast<unsigned>(pa - gic_dist_base);
        if (offset == 0x000) return write ? regwrite(dist_control_) : read(dist_control_);
        if (offset == 0x004) return write ? false : read(1U); // 64 interrupt IDs.
        if (offset == 0x008) return write ? false : read(0x0202043bU);
        if (offset >= 0x080 && offset < 0x100) return true; // group and private interrupt config: RAZ/WI
        auto bank_access = [&](const unsigned base, std::uint32_t* banks, const bool clear) {
            const unsigned bank = (offset - base) / 4;
            if (bank >= 2) return true;
            if (write) {
                if (clear)
                    banks[bank] &= ~static_cast<std::uint32_t>(value);
                else
                    banks[bank] |= static_cast<std::uint32_t>(value);
                return true;
            }
            return read(banks[bank]);
        };
        if (offset >= 0x100 && offset < 0x108) return bank_access(0x100, enabled_, false);
        if (offset >= 0x180 && offset < 0x188) return bank_access(0x180, enabled_, true);
        if (offset >= 0x200 && offset < 0x208) {
            const unsigned bank = (offset - 0x200) / 4;
            if (write)
                pending_[bank] |= static_cast<std::uint32_t>(value);
            else {
                auto bits = pending_[bank];
                for (unsigned bit = 0; bit < 32; ++bit)
                    if (level_irq(bank * 32 + bit)) bits |= interrupt_bit(bank * 32 + bit);
                return read(bits);
            }
            return true;
        }
        if (offset >= 0x280 && offset < 0x288) return bank_access(0x280, pending_, true);
        if (offset >= 0x300 && offset < 0x308) return bank_access(0x300, active_, false);
        if (offset >= 0x380 && offset < 0x388) return bank_access(0x380, active_, true);
        if (offset >= 0x400 && offset < 0x500) {
            std::uint32_t result = 0;
            for (unsigned lane = 0; lane < bytes; ++lane) {
                const unsigned id = offset - 0x400 + lane;
                if (id < 64) {
                    if (write)
                        priorities_[id] = static_cast<std::uint8_t>(value >> (lane * 8U));
                    else
                        result |= static_cast<std::uint32_t>(priorities_[id]) << (lane * 8U);
                }
            }
            return write ? true : read(result);
        }
        if (offset >= 0x800 && offset < 0x900) {
            std::uint32_t result = 0;
            for (unsigned lane = 0; lane < bytes; ++lane) {
                const unsigned id = offset - 0x800 + lane;
                if (id < 64) {
                    // Private targets are read-only. Linux uses these lanes to
                    // discover the CPU mask before routing shared interrupts.
                    if (write && id >= 32)
                        targets_[id] = static_cast<std::uint8_t>(value >> (lane * 8U));
                    else
                        result |= static_cast<std::uint32_t>(targets_[id]) << (lane * 8U);
                }
            }
            return write ? true : read(result);
        }
        if (offset >= 0xc00 && offset < 0xd00) {
            const unsigned word = (offset - 0xc00) / 4;
            if (word < 16) {
                if (write)
                    configurations_[word] = static_cast<std::uint32_t>(value);
                else
                    return read(configurations_[word]);
            }
            return true;
        }
        return write ? true : read(0); // mapped reserved registers are RAZ/WI
    }
    if (pa >= gic_cpu_base && pa < gic_cpu_base + 0x1000) {
        const auto offset = static_cast<unsigned>(pa - gic_cpu_base);
        switch (offset) {
        case 0x000: return write ? regwrite(cpu_control_) : read(cpu_control_);
        case 0x004: return write ? regwrite(priority_mask_) : read(priority_mask_);
        case 0x008: return write ? regwrite(binary_point_) : read(binary_point_);
        case 0x014: return write ? false : read(running_priority_);
        case 0x018: // HPPIR observes the same interrupt without acknowledging it.
        case 0x00c: {
            if (write) return false;
            if (!(dist_control_ & 1U) || !(cpu_control_ & 1U)) return read(1023U);
            const auto chosen = highest_pending();
            if (offset == 0x00c && chosen < 64) {
                const auto bank = chosen / 32;
                pending_[bank] &= ~interrupt_bit(chosen);
                active_[bank] |= interrupt_bit(chosen);
                running_priority_ = priorities_[chosen];
            }
            return read(chosen);
        }
        case 0x0fc: return write ? false : read(0x0202143bU);
        case 0x010:
            if (write) {
                const auto id = static_cast<unsigned>(value & 0x3ffU);
                if (id < 64) { active_[id / 32] &= ~interrupt_bit(id); }
                running_priority_ = 0xff;
                for (unsigned active_id = 0; active_id < 64; ++active_id)
                    if (active_[active_id / 32] & interrupt_bit(active_id))
                        running_priority_ =
                            std::min(running_priority_, static_cast<std::uint32_t>(priorities_[active_id]));
                return true;
            }
            return read(0);
        default: return write ? true : read(0);
        }
    }
    if (pa < uart_base || pa >= uart_base + 0x1000) return false;
    const auto offset = static_cast<unsigned>(pa - uart_base);
    if (offset >= 0xfe0 && !write) {
        constexpr std::uint8_t id[]{0x11, 0x10, 0x14, 0x00, 0x0d, 0xf0, 0x05, 0xb1};
        return read(id[(offset - 0xfe0) / 4]);
    }
    switch (offset) {
    case 0x000:
        if (write) {
            if (output) output(static_cast<char>(value));
            return true;
        }
        if (uart_rx_size_ == 0) return read(0);
        value = uart_rx_fifo_[uart_rx_head_];
        uart_rx_head_ = (uart_rx_head_ + 1) % 16;
        --uart_rx_size_;
        uart_timeout_ = uart_rx_size_ == 0 ? 0 : counter_ + uart_timeout_ticks;
        return true;
    case 0x018:
        return !write && read((uart_rx_size_ == 0 ? uart_rx_empty : 0U) | uart_tx_empty | (canReceive() ? 0U : 0x40U));
    case 0x024: return write ? regwrite(uart_integer_baud_) : read(uart_integer_baud_);
    case 0x028: return write ? regwrite(uart_fractional_baud_) : read(uart_fractional_baud_);
    case 0x02c: return write ? regwrite(uart_line_control_) : read(uart_line_control_);
    case 0x030: return write ? regwrite(uart_control_) : read(uart_control_);
    case 0x034: return write ? regwrite(uart_fifo_level_) : read(uart_fifo_level_);
    case 0x038: return write ? regwrite(uart_interrupt_mask_) : read(uart_interrupt_mask_);
    case 0x03c: return write ? false : read(uart_raw_interrupts());
    case 0x040: return write ? false : read(uart_raw_interrupts() & uart_interrupt_mask_);
    case 0x044:
        if (write) {
            if (value & uart_timeout_interrupt) uart_timeout_ = 0;
            return true;
        }
        return read(0);
    default: return write ? true : read(0);
    }
}

} // namespace fil::aarch64
