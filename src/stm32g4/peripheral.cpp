#include "fil/stm32g4/peripheral.hpp"

#include "fil/common/format.hpp"
#include "fil/common/numeric.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace fil::stm32g4 {
namespace {
std::string qualifiedTraceSource(const std::string_view prefix, const std::string_view device_name) {
    return prefix.empty() ? std::string(device_name) : std::string(prefix) + '.' + std::string(device_name);
}

// Walks contiguous 32-bit word slices in architectural order so read-to-clear
// registers are touched at most once per access.
template <typename Fn>
void forEachWordSlice(const std::uint32_t offset, const std::uint32_t width, Fn&& fn) {
    for (std::uint32_t consumed = 0U; consumed < width;) {
        const std::uint32_t addr = offset + consumed;
        const std::uint32_t count = std::min(width - consumed, 4U - (addr & 3U));
        fn(addr & ~std::uint32_t{3U}, (addr & 3U) * 8U, consumed, (std::uint64_t{1U} << (count * 8U)) - 1U);
        consumed += count;
    }
}

template <typename Map, typename Hook>
void installHook(Map& hooks, const bool valid, const std::uint32_t word_offset, Hook hook) {
    if (!valid) return;
    if (hook) hooks[word_offset] = std::make_shared<const Hook>(std::move(hook));
    else hooks.erase(word_offset);
}

const char* unknownAccessError(const std::uint32_t offset, const mem::AccessSize size, const bool is_write) noexcept {
    if (!mem::validAccessSize(size)) {
        return is_write ? "unknown MMIO write has an invalid width" : "unknown MMIO read has an invalid width";
    }
    if (offset > std::numeric_limits<std::uint32_t>::max() - (mem::byteCount(size) - 1U)) {
        return is_write ? "unknown MMIO write wraps the address space" : "unknown MMIO read wraps the address space";
    }
    return nullptr;
}
} // namespace

RegisterPeripheral::RegisterPeripheral(std::string name, const std::uint32_t register_block_size,
                                       sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : name_(std::move(name)), trace_source_(name_), block_size_(register_block_size),
      registers_((static_cast<std::size_t>(register_block_size) + 3U) / 4U),
      reset_values_(registers_.size()), register_access_(registers_.size()),
      event_loop_(event_loop), trace_(trace) {
    if (block_size_ == 0U) throw std::invalid_argument("peripheral register block must not be empty");
}

RegisterPeripheral::~RegisterPeripheral() = default;

void RegisterPeripheral::setTraceSourcePrefix(const std::string_view prefix) { trace_source_ = qualifiedTraceSource(prefix, name_); }

void RegisterPeripheral::setInterruptLevelCallback(InterruptLevelCallback callback) {
    interrupt_level_callback_device_local_ = false;
    interrupt_level_callback_ = std::move(callback);
    ++interrupt_level_callback_generation_;
    if (!interrupt_level_callback_) return;
    for (std::uint32_t line = 0U; line < interrupt_levels_.size(); ++line) { interrupt_level_callback_(line, interrupt_levels_[line]); }
}

void RegisterPeripheral::setDeviceLocalInterruptLevelCallback(InterruptLevelCallback callback) {
    const auto generation = interrupt_level_callback_generation_ + 1U;
    setInterruptLevelCallback(std::move(callback));
    // Initial level publication may reenter and replace the callback.
    if (interrupt_level_callback_generation_ == generation) interrupt_level_callback_device_local_ = true;
}

mem::BusFault RegisterPeripheral::accessFault(const std::uint32_t offset, const mem::AccessSize size,
                                              const mem::AccessContext& context, std::string message) const {
    return {mem::BusFaultReason::device_error, offset, size, context, name_, std::move(message)};
}

mem::MemoryResult<std::uint64_t> RegisterPeripheral::read(const std::uint32_t offset, const mem::AccessSize size,
                                                          const mem::AccessContext& context) {
    const std::uint32_t width = mem::byteCount(size);
    if (!mem::validAccessSize(size) || !rangeFits(offset, width, block_size_)) {
        return accessFault(offset, size, context, "peripheral register read is outside the register block");
    }
    if (width == 4U && (offset & 3U) == 0U) return applyReadPolicy(offset, loadRegister(offset, context), context);
    std::uint64_t value = 0U;
    forEachWordSlice(offset, width, [&](const std::uint32_t word_off, const std::uint32_t shift,
                                        const std::uint32_t consumed, const std::uint64_t mask) {
        const auto word = applyReadPolicy(word_off, loadRegister(word_off, context), context);
        value |= ((static_cast<std::uint64_t>(word) >> shift) & mask) << (consumed * 8U);
    });
    return value;
}

mem::MemoryResult<std::uint64_t> RegisterPeripheral::write(const std::uint32_t offset, const mem::AccessSize size,
                                                           const std::uint64_t value, const mem::AccessContext& context) {
    const std::uint32_t width = mem::byteCount(size);
    if (!mem::validAccessSize(size) || !rangeFits(offset, width, block_size_)) {
        return accessFault(offset, size, context, "peripheral register write is outside the register block");
    }

    const auto store = [&](const std::uint32_t word_off, const std::uint32_t bits, const std::uint32_t mask) {
        const std::uint32_t index = word_off / 4U;
        const std::uint32_t previous = registers_[index];
        const RegisterAccess access = register_access_[index];
        const std::uint32_t written = bits & mask;
        if ((written & access.reserved) != 0U) { diagnoseReservedWrite(word_off, previous, written, mask, access.reserved, context); }
        // Read-as-zero and read-only bits block writes and win over W1C/W1S.
        const std::uint32_t blocked = access.read_only | access.read_as_zero;
        const std::uint32_t w1c = access.write_one_to_clear & ~blocked;
        const std::uint32_t w1s = access.write_one_to_set & ~blocked;
        const std::uint32_t ordinary = access.writable & ~(blocked | w1c | w1s);
        const std::uint32_t merged =
            (((previous & ~(ordinary & mask)) | (written & ordinary)) & ~(written & w1c)) | (written & w1s);

        registers_[index] = merged;
        storeRegister(word_off, previous, merged, mask, context);
        if (!write_hooks_.empty()) {
            if (const auto it = write_hooks_.find(word_off); it != write_hooks_.end()) {
                const auto callback = it->second;
                (*callback)(word_off, previous, registers_[index], mask, context);
            }
        }
    };

    if (width == 4U && (offset & 3U) == 0U) { store(offset, static_cast<std::uint32_t>(value), UINT32_MAX); return std::uint64_t{0U}; }
    forEachWordSlice(offset, width, [&](const std::uint32_t word_off, const std::uint32_t shift,
                                        const std::uint32_t consumed, const std::uint64_t mask) {
        store(word_off, static_cast<std::uint32_t>((value >> (consumed * 8U)) & mask) << shift, static_cast<std::uint32_t>(mask) << shift);
    });
    return std::uint64_t{0U};
}

void RegisterPeripheral::reset() {
    std::copy(reset_values_.begin(), reset_values_.end(), registers_.begin());
    for (std::uint32_t line = 0U; line < interrupt_levels_.size(); ++line) setInterruptLevel(line, false);
    onReset();
}

std::uint32_t RegisterPeripheral::peekRegister(const std::uint32_t word_offset) const noexcept { return registerValue(word_offset); }
bool RegisterPeripheral::validRegisterOffset(const std::uint32_t word_offset) const noexcept { return (word_offset & 3U) == 0U && word_offset < block_size_; }
void RegisterPeripheral::configureRegister(const std::uint32_t word_offset, const RegisterAccess access) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U] = access; }
RegisterAccess RegisterPeripheral::registerAccess(const std::uint32_t word_offset) const noexcept { return validRegisterOffset(word_offset) ? register_access_[word_offset / 4U] : RegisterAccess{}; }
void RegisterPeripheral::setWritableMask(const std::uint32_t word_offset, const std::uint32_t mask) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U].writable = mask; }
void RegisterPeripheral::setWriteOneToClearMask(const std::uint32_t word_offset, const std::uint32_t mask) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U].write_one_to_clear = mask; }
void RegisterPeripheral::setWriteOneToSetMask(const std::uint32_t word_offset, const std::uint32_t mask) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U].write_one_to_set = mask; }
void RegisterPeripheral::setReadOnlyMask(const std::uint32_t word_offset, const std::uint32_t mask) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U].read_only = mask; }
void RegisterPeripheral::setReadAsZeroMask(const std::uint32_t word_offset, const std::uint32_t mask) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U].read_as_zero = mask; }
void RegisterPeripheral::setReservedMask(const std::uint32_t word_offset, const std::uint32_t mask) noexcept { if (validRegisterOffset(word_offset)) register_access_[word_offset / 4U].reserved = mask; }
void RegisterPeripheral::setRegisterWriteHook(const std::uint32_t word_offset, RegisterWriteHook hook) { installHook(write_hooks_, validRegisterOffset(word_offset), word_offset, std::move(hook)); }
void RegisterPeripheral::setRegisterReadHook(const std::uint32_t word_offset, RegisterReadHook hook) { installHook(read_hooks_, validRegisterOffset(word_offset), word_offset, std::move(hook)); }
void RegisterPeripheral::clearRegisterWriteHook(const std::uint32_t word_offset) noexcept { write_hooks_.erase(word_offset); }
void RegisterPeripheral::clearRegisterReadHook(const std::uint32_t word_offset) noexcept { read_hooks_.erase(word_offset); }

std::uint32_t RegisterPeripheral::applyReadPolicy(const std::uint32_t word_offset, std::uint32_t value,
                                                  const mem::AccessContext& context) {
    if (!read_hooks_.empty()) {
        if (const auto it = read_hooks_.find(word_offset); it != read_hooks_.end()) {
            const auto callback = it->second;
            value = (*callback)(word_offset, value, context);
        }
    }
    if (validRegisterOffset(word_offset)) value &= ~register_access_[word_offset / 4U].read_as_zero;
    return value;
}

void RegisterPeripheral::diagnoseReservedWrite(const std::uint32_t word_offset, const std::uint32_t previous,
                                               const std::uint32_t written, const std::uint32_t write_mask,
                                               const std::uint32_t reserved_mask, const mem::AccessContext& context) {
    ++reserved_write_count_;
    last_reserved_write_ = ReservedRegisterWrite{
        currentTime(), word_offset, previous, written, write_mask, reserved_mask, context.pc,
    };
    if (!tracePasses("register_reserved_write")) return;
    traceEvent("register_reserved_write", {
        {"offset", hexValue(word_offset)}, {"previous", hexValue(previous)}, {"value", hexValue(written)}, {"write_mask", hexValue(write_mask)},
        {"reserved", hexValue(written & reserved_mask)}, {"pc", hexValue(context.pc)},
    });
}

const std::uint32_t* RegisterPeripheral::registerStorage(const std::uint32_t word_offset) const noexcept { return validRegisterOffset(word_offset) ? registers_.data() + word_offset / 4U : nullptr; }
std::uint32_t RegisterPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) { return registerValue(word_offset); }
void RegisterPeripheral::storeRegister(std::uint32_t, std::uint32_t, std::uint32_t, std::uint32_t, const mem::AccessContext&) {}
void RegisterPeripheral::onReset() {}
void RegisterPeripheral::setResetValue(const std::uint32_t word_offset, const std::uint32_t value) noexcept { if (validRegisterOffset(word_offset)) reset_values_[word_offset / 4U] = value; }
void RegisterPeripheral::setRegister(const std::uint32_t word_offset, const std::uint32_t value) noexcept { if (validRegisterOffset(word_offset)) registers_[word_offset / 4U] = value; }
std::uint32_t RegisterPeripheral::registerValue(const std::uint32_t word_offset) const noexcept { return validRegisterOffset(word_offset) ? registers_[word_offset / 4U] : 0U; }
sim::SimTimeNs RegisterPeripheral::currentTime() const noexcept { return event_loop_ == nullptr ? 0U : event_loop_->now(); }

void RegisterPeripheral::GatedEvent::arm(sim::SimTimeNs at, sim::EventCallback callback) {
    deadline_ = at;
    static_cast<void>(event_.scheduleAt(at, std::move(callback)));
}

void RegisterPeripheral::scheduleGated(GatedEvent& event, sim::SimTimeNs at, bool enabled,
                                       sim::EventCallback callback) {
    if (enabled && eventLoop()) event.arm(at, std::move(callback));
    else event.defer(at, currentTime());
}

void RegisterPeripheral::GatedEvent::defer(sim::SimTimeNs at, sim::SimTimeNs now) noexcept {
    remaining_ = at > now ? at - now : 0U;
    event_.cancel();
}

bool RegisterPeripheral::GatedEvent::pause(sim::SimTimeNs now) noexcept {
    if (!event_.pending()) return false;
    defer(deadline_, now);
    return true;
}

std::optional<sim::SimTimeNs> RegisterPeripheral::GatedEvent::resumeDeadline(sim::SimTimeNs now) noexcept {
    if (!remaining_) return std::nullopt;
    const auto at = now + *remaining_;
    remaining_.reset();
    return at;
}

void RegisterPeripheral::setInterruptLevel(const std::uint32_t line, const bool asserted) {
    if (line >= interrupt_levels_.size() || interrupt_levels_[line] == asserted) return;
    interrupt_levels_[line] = asserted;
    if (interrupt_level_callback_) interrupt_level_callback_(line, asserted);
}

void RegisterPeripheral::traceEvent(std::string type, std::vector<sim::TraceField> fields) {
    if (trace_ != nullptr) { static_cast<void>(trace_->record(currentTime(), trace_source_, std::move(type), std::move(fields))); }
}

UnknownMmioDevice::UnknownMmioDevice(std::string name, const std::uint32_t absolute_base, const bool strict,
                                     const std::uint64_t default_read_value, sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : name_(std::move(name)), trace_source_(name_), absolute_base_(absolute_base), strict_(strict),
      default_read_value_(default_read_value), event_loop_(event_loop), trace_(trace) {}

void UnknownMmioDevice::setTraceSourcePrefix(const std::string_view prefix) { trace_source_ = qualifiedTraceSource(prefix, name_); }
sim::SimTimeNs UnknownMmioDevice::currentTime() const noexcept { return event_loop_ == nullptr ? 0U : event_loop_->now(); }
void UnknownMmioDevice::clear() { bytes_.clear(); accesses_.clear(); }

mem::BusFault UnknownMmioDevice::fault(const std::uint32_t offset, const mem::AccessSize size,
                                       const mem::AccessContext& context, std::string message) const {
    return {mem::BusFaultReason::device_error, absolute_base_ + offset, size, context, name_, std::move(message)};
}

void UnknownMmioDevice::traceAccess(const PeripheralAccess& access) {
    if (trace_ == nullptr) return;
    static_cast<void>(trace_->record(
        access.time_ns, trace_source_, access.write ? "unknown_mmio_write" : "unknown_mmio_read",
        {{"offset", hexValue(access.offset)}, {"size", std::to_string(mem::byteCount(access.size))},
         {"value", hexValue(access.value)}, {"pc", hexValue(access.pc)}}
    ));
}

mem::MemoryResult<std::uint64_t> UnknownMmioDevice::read(const std::uint32_t offset, const mem::AccessSize size,
                                                         const mem::AccessContext& context) {
    if (const char* err = unknownAccessError(offset, size, false)) return fault(offset, size, context, err);
    const std::uint32_t width = mem::byteCount(size);
    std::uint64_t value = 0U;
    for (std::uint32_t i = 0U; i < width; ++i) {
        const auto it = bytes_.find(offset + i);
        const std::uint8_t byte = it == bytes_.end() ? static_cast<std::uint8_t>((default_read_value_ >> (i * 8U)) & 0xffU) : it->second;
        value |= static_cast<std::uint64_t>(byte) << (i * 8U);
    }
    const PeripheralAccess access{currentTime(), false, offset, size, value, context.pc};
    accesses_.push_back(access);
    traceAccess(access);
    return strict_ ? mem::MemoryResult<std::uint64_t>{fault(offset, size, context, "read from unknown MMIO register")}
                   : mem::MemoryResult<std::uint64_t>{value};
}

mem::MemoryResult<std::uint64_t> UnknownMmioDevice::write(const std::uint32_t offset, const mem::AccessSize size,
                                                          const std::uint64_t value, const mem::AccessContext& context) {
    if (const char* err = unknownAccessError(offset, size, true)) return fault(offset, size, context, err);
    const PeripheralAccess access{currentTime(), true, offset, size, value & mem::accessWidthMask(size), context.pc};
    accesses_.push_back(access);
    traceAccess(access);
    if (strict_) return fault(offset, size, context, "write to unknown MMIO register");
    for (std::uint32_t i = 0U, width = mem::byteCount(size); i < width; ++i) {
        bytes_[offset + i] = static_cast<std::uint8_t>((value >> (i * 8U)) & 0xffU);
    }
    return std::uint64_t{0U};
}
} // namespace fil::stm32g4
