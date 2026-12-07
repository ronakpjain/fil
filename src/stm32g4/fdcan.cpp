#include "fil/stm32g4/fdcan.hpp"

#include "fil/common/numeric.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t crel = 0x000U;
constexpr std::uint32_t endn = 0x004U;
constexpr std::uint32_t dbtp = 0x00cU;
constexpr std::uint32_t cccr = FdcanPeripheral::cccrOffset;
constexpr std::uint32_t nbtp = 0x01cU;
constexpr std::uint32_t tocc = 0x028U;
constexpr std::uint32_t tocv = 0x02cU;
constexpr std::uint32_t ecr = FdcanPeripheral::ecrOffset;
constexpr std::uint32_t psr = FdcanPeripheral::psrOffset;
constexpr std::uint32_t tdcr = FdcanPeripheral::tdcrOffset;
constexpr std::uint32_t ir = FdcanPeripheral::irOffset;
constexpr std::uint32_t ie = FdcanPeripheral::ieOffset;
constexpr std::uint32_t ils = FdcanPeripheral::ilsOffset;
constexpr std::uint32_t ile = FdcanPeripheral::ileOffset;
constexpr std::uint32_t rxgfc = FdcanPeripheral::rxgfcOffset;
constexpr std::uint32_t xidam = FdcanPeripheral::xidamOffset;
constexpr std::uint32_t hpms = FdcanPeripheral::hpmsOffset;
constexpr std::uint32_t rxf0s = FdcanPeripheral::rxf0sOffset;
constexpr std::uint32_t rxf0a = FdcanPeripheral::rxf0aOffset;
constexpr std::uint32_t rxf1s = FdcanPeripheral::rxf1sOffset;
constexpr std::uint32_t rxf1a = FdcanPeripheral::rxf1aOffset;
constexpr std::uint32_t txbc = FdcanPeripheral::txbcOffset;
constexpr std::uint32_t txfqs = FdcanPeripheral::txfqsOffset;
constexpr std::uint32_t txbrp = FdcanPeripheral::txbrpOffset;
constexpr std::uint32_t txbar = FdcanPeripheral::txbarOffset;
constexpr std::uint32_t txbcr = FdcanPeripheral::txbcrOffset;
constexpr std::uint32_t txbto = FdcanPeripheral::txbtoOffset;
constexpr std::uint32_t txbcf = FdcanPeripheral::txbcfOffset;
constexpr std::uint32_t txbtie = FdcanPeripheral::txbtieOffset;
constexpr std::uint32_t txbcie = FdcanPeripheral::txbcieOffset;
constexpr std::uint32_t txefs = FdcanPeripheral::txefsOffset;
constexpr std::uint32_t txefa = FdcanPeripheral::txefaOffset;

constexpr std::uint32_t cccr_writable_mask = 0x0000f3f7U;
constexpr std::uint32_t interrupt_mask = 0x03ffffffU;
constexpr std::uint32_t tx_buffer_mask = 0x7U;
constexpr std::uint32_t rx_fifo0_overwrite = 1U << 9U;
constexpr std::uint32_t rx_fifo1_overwrite = 1U << 8U;
constexpr std::uint32_t rx_fifo_full = 1U << 24U;
constexpr std::uint32_t rx_fifo_lost = 1U << 25U;
constexpr std::uint32_t tx_event_full = 1U << 24U;
constexpr std::uint32_t tx_event_lost_flag = 1U << 25U;
constexpr std::uint32_t tx_fifo_full = 1U << 21U;

constexpr std::uint32_t psr_lec_mask = 0x7U;
constexpr std::uint32_t psr_activity_mask = 0x3U << 3U;
constexpr std::uint32_t psr_activity_idle = 1U << 3U;
constexpr std::uint32_t psr_activity_transmitter = 3U << 3U;
constexpr std::uint32_t psr_resi = 1U << 11U;
constexpr std::uint32_t psr_rbrs = 1U << 12U;
constexpr std::uint32_t psr_rfdf = 1U << 13U;
constexpr std::uint32_t psr_pxe = 1U << 14U;

constexpr std::uint32_t last_error_none = 0U;
constexpr std::uint32_t last_error_form = 2U;
constexpr std::uint32_t last_error_ack = 3U;
constexpr std::uint32_t last_error_no_change = 7U;
constexpr std::uint32_t error_warning_threshold = 96U;
constexpr std::uint32_t error_passive_threshold = 128U;
constexpr std::uint32_t bus_off_threshold = 256U;
constexpr std::uint32_t bus_off_recovery_bus_idle_count = 129U;

constexpr std::array<std::uint32_t, 7> interrupt_groups{
    0x000007U, // RX FIFO 0
    0x000038U, // RX FIFO 1
    0x0001c0U, // high-priority message and TX status
    0x001e00U, // TX FIFO/event FIFO
    0x00e000U, // timestamp, message RAM, timeout
    0x030000U, // error logging and passive state
    0x00fc0000U, // protocol/access errors, warning, bus-off
};

std::uint32_t checkedControllerIndex(const std::uint32_t instance_number) {
    if (instance_number == 0U || instance_number > FdcanMessageRam::controllerCount) {
        throw std::invalid_argument("FDCAN instance number must be in the range 1..3");
    }
    return instance_number - 1U;
}

std::string defaultControllerName(const std::uint32_t instance_number) {
    return "FDCAN" + std::to_string(instance_number);
}

bool standardFilterMatches(const std::uint32_t filter_type, const std::uint32_t identifier,
                           const std::uint32_t identifier1,
                           const std::uint32_t identifier2) noexcept {
    switch (filter_type) {
    case 0U:
        return identifier >= identifier1 && identifier <= identifier2;
    case 1U:
        return identifier == identifier1 || identifier == identifier2;
    case 2U:
        return (identifier & identifier2) == (identifier1 & identifier2);
    default:
        return false;
    }
}

bool extendedFilterMatches(const std::uint32_t filter_type, const std::uint32_t identifier,
                           const std::uint32_t identifier1,
                           const std::uint32_t identifier2) noexcept {
    switch (filter_type) {
    case 0U:
    case 3U:
        return identifier >= identifier1 && identifier <= identifier2;
    case 1U:
        return identifier == identifier1 || identifier == identifier2;
    case 2U:
        return (identifier & identifier2) == (identifier1 & identifier2);
    default:
        return false;
    }
}

bool actionStoresInFifo0(const std::uint32_t action) noexcept {
    // SFEC/EFEC 001 and 101 (RM0440 Table 418/420).
    return action == 1U || action == 5U;
}

bool actionStoresInFifo1(const std::uint32_t action) noexcept {
    return action == 2U || action == 6U;
}

bool actionSetsHighPriority(const std::uint32_t action) noexcept {
    // 100 sets priority without storing; 101/110 set priority and store.
    return action >= 4U && action <= 6U;
}

bool actionIsPriorityOnly(const std::uint32_t action) noexcept {
    return action == 4U;
}

std::optional<FdcanPeripheral::BitTiming> decodeTiming(const std::uint32_t value,
                                                       const std::uint64_t clock_hz,
                                                       const bool data_phase) noexcept {
    FdcanPeripheral::BitTiming timing;
    if (!data_phase) {
        timing.sjw = ((value >> 25U) & 0x7fU) + 1U;
        timing.prescaler = ((value >> 16U) & 0x1ffU) + 1U;
        timing.tseg1 = ((value >> 8U) & 0xffU) + 1U;
        timing.tseg2 = (value & 0x7fU) + 1U;
    } else {
        // RM0440 §44.4.3: DSJW[3:0], DTSEG2[3:0], DTSEG1[4:0], DBRP[4:0].
        timing.sjw = (value & 0x0fU) + 1U;
        timing.tseg2 = ((value >> 4U) & 0x0fU) + 1U;
        timing.tseg1 = ((value >> 8U) & 0x1fU) + 1U;
        timing.prescaler = ((value >> 16U) & 0x1fU) + 1U;
    }
    const std::uint64_t total = 1U + timing.tseg1 + timing.tseg2;
    if (clock_hz == 0U || total == 0U || timing.prescaler == 0U) return std::nullopt;
    const std::uint64_t rate = clock_hz / (static_cast<std::uint64_t>(timing.prescaler) * total);
    if (rate == 0U || rate > 0xffffffffULL) return std::nullopt;
    timing.bitrate_hz = static_cast<std::uint32_t>(rate);
    timing.sample_point_permille = static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(1U + timing.tseg1) * 1000U) / total);
    return timing;
}

} // namespace

FdcanMessageRam::FdcanMessageRam(std::string name) : name_(std::move(name)) {}

mem::BusFault FdcanMessageRam::fault(const std::uint32_t offset, const mem::AccessSize size,
                                     const mem::AccessContext& context, std::string message) const {
    return mem::BusFault{
        mem::BusFaultReason::device_error,
        baseAddress + offset,
        size,
        context,
        name_,
        std::move(message),
    };
}

mem::MemoryResult<std::uint64_t> FdcanMessageRam::read(const std::uint32_t offset,
                                                       const mem::AccessSize size,
                                                       const mem::AccessContext& context) {
    const std::uint32_t width = mem::byteCount(size);
    if (!mem::validAccessSize(size) || !rangeFits(offset, width, sizeBytes)) {
        return fault(offset, size, context, "FDCAN message RAM read is outside the shared RAM");
    }

    std::uint64_t value = 0;
    for (std::uint32_t index = 0; index < width; ++index) {
        value |= static_cast<std::uint64_t>(bytes_[offset + index]) << (index * 8U);
    }
    return value & mem::accessWidthMask(size);
}

mem::MemoryResult<std::uint64_t> FdcanMessageRam::write(const std::uint32_t offset,
                                                        const mem::AccessSize size,
                                                        const std::uint64_t value,
                                                        const mem::AccessContext& context) {
    const std::uint32_t width = mem::byteCount(size);
    if (!mem::validAccessSize(size) || !rangeFits(offset, width, sizeBytes)) {
        return fault(offset, size, context, "FDCAN message RAM write is outside the shared RAM");
    }

    for (std::uint32_t index = 0; index < width; ++index) {
        bytes_[offset + index] = static_cast<std::uint8_t>((value >> (index * 8U)) & 0xffU);
    }
    return std::uint64_t{0};
}

void FdcanMessageRam::reset() noexcept { bytes_.fill(0); }

std::optional<std::uint32_t> FdcanMessageRam::absoluteOffset(const std::uint32_t controller_index,
                                                             const std::uint32_t controller_offset,
                                                             const std::uint32_t width) noexcept {
    if (controller_index >= controllerCount || width == 0U ||
        controller_offset > controllerStride || width > controllerStride - controller_offset) {
        return std::nullopt;
    }
    return static_cast<std::uint32_t>(controller_index) * controllerStride + controller_offset;
}

std::uint32_t FdcanMessageRam::loadWord(const std::uint32_t controller_index,
                                        const std::uint32_t controller_offset) const noexcept {
    const auto absolute = absoluteOffset(controller_index, controller_offset, 4U);
    if (!absolute.has_value()) {
        return 0;
    }
    const std::uint32_t offset = *absolute;
    return static_cast<std::uint32_t>(bytes_[offset]) |
           (static_cast<std::uint32_t>(bytes_[offset + 1U]) << 8U) |
           (static_cast<std::uint32_t>(bytes_[offset + 2U]) << 16U) |
           (static_cast<std::uint32_t>(bytes_[offset + 3U]) << 24U);
}

void FdcanMessageRam::storeWord(const std::uint32_t controller_index,
                                const std::uint32_t controller_offset,
                                const std::uint32_t value) noexcept {
    const auto absolute = absoluteOffset(controller_index, controller_offset, 4U);
    if (!absolute.has_value()) {
        return;
    }
    const std::uint32_t offset = *absolute;
    bytes_[offset] = static_cast<std::uint8_t>(value & 0xffU);
    bytes_[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xffU);
    bytes_[offset + 2U] = static_cast<std::uint8_t>((value >> 16U) & 0xffU);
    bytes_[offset + 3U] = static_cast<std::uint8_t>((value >> 24U) & 0xffU);
}

void FdcanMessageRam::clearRange(const std::uint32_t controller_index, const std::uint32_t offset,
                                 const std::uint32_t size) noexcept {
    const auto absolute = absoluteOffset(controller_index, offset, size);
    if (!absolute.has_value()) {
        return;
    }
    const auto begin = bytes_.begin() + static_cast<std::ptrdiff_t>(*absolute);
    std::fill(begin, begin + static_cast<std::ptrdiff_t>(size), std::uint8_t{0});
}

FdcanPeripheral::FdcanPeripheral(const Instance instance, FdcanMessageRam& message_ram,
                                 sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : FdcanPeripheral(static_cast<std::uint32_t>(instance), message_ram, event_loop, trace) {}

FdcanPeripheral::FdcanPeripheral(const std::uint32_t instance_number, FdcanMessageRam& message_ram,
                                 sim::EventLoop* const event_loop, sim::TraceRecorder* const trace)
    : FdcanPeripheral(defaultControllerName(instance_number), instance_number, message_ram,
                      event_loop, trace) {}

FdcanPeripheral::FdcanPeripheral(std::string name, const std::uint32_t instance_number,
                                 FdcanMessageRam& message_ram, sim::EventLoop* const event_loop,
                                 sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), registerBlockSize, event_loop, trace),
      message_ram_(message_ram), instance_index_(checkedControllerIndex(instance_number)) {
    setResetValue(crel, 0x32141218U);
    setResetValue(endn, 0x87654321U);
    setResetValue(dbtp, 0x00000a33U);
    setResetValue(cccr, cccrInit);
    setResetValue(nbtp, 0x06000a03U);
    setResetValue(tocc, 0xffff0000U);
    setResetValue(tocv, 0x0000ffffU);
    setResetValue(psr, 0x00000707U);
    setResetValue(xidam, 0x1fffffffU);
    reset();
}

FdcanPeripheral::~FdcanPeripheral() {
    ++recovery_generation_;
    if (sim::EventLoop* const loop = eventLoop(); loop != nullptr && recovery_event_ != 0U) {
        static_cast<void>(loop->cancel(recovery_event_));
        recovery_event_ = 0;
    }
    detachBus();
}

Result<void> FdcanPeripheral::attachBus(devices::VirtualCanBus& bus, std::string node_name,
                                        const bool loopback) {
    detachBus();
    auto attached = bus.attach(std::move(node_name), loopback,
                               [this](const devices::CanFrame& frame, const std::uint64_t time_ns) {
                                   static_cast<void>(receiveFrame(frame, time_ns));
                               });
    if (!attached) {
        return attached.error();
    }
    bus_ = &bus;
    bus_node_id_ = attached.value();
    bus.setNodeStateProvider(
        bus_node_id_,
        [this]() -> devices::VirtualCanBus::NodeState {
            if (bus_off_) return devices::VirtualCanBus::NodeState::bus_off;
            if (controller_mode_ != ControllerMode::normal) {
                // Initialization/sleep/clock-stop keeps the controller off the
                // bus entirely: it neither receives nor acknowledges.
                return devices::VirtualCanBus::NodeState::bus_off;
            }
            if (error_passive_) return devices::VirtualCanBus::NodeState::error_passive;
            return devices::VirtualCanBus::NodeState::active;
        }
    );
    bus.setNodeErrorCallback(bus_node_id_, [this](const devices::VirtualCanBus::BusError error) {
        return handleBusError(error);
    });
    return {};
}

void FdcanPeripheral::detachBus() noexcept {
    if (bus_ != nullptr && bus_node_id_ != 0U) {
        bus_->cancelSender(bus_node_id_);
        bus_->detach(bus_node_id_);
        setRegister(txbrp, 0U);
        for (auto& state : tx_buffer_state_) {
            if (state == TxBufferState::pending) state = TxBufferState::idle;
        }
        updateTxFifoStatus();
    }
    bus_ = nullptr;
    bus_node_id_ = 0;
}

void FdcanPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
    interrupt_line_asserted_.reset();
    updateInterruptLines();
}

void FdcanPeripheral::setInterruptLineCallback(const std::uint32_t line,
                                               LineInterruptCallback callback) {
    if (line >= line_interrupt_callbacks_.size()) {
        return;
    }
    line_interrupt_callbacks_[line] = std::move(callback);
    interrupt_line_asserted_[line] = false;
    updateInterruptLines();
}

bool FdcanPeripheral::operational() const noexcept {
    switch (controller_mode_) {
    case ControllerMode::normal:
        return !bus_off_;
    case ControllerMode::initialization:
    case ControllerMode::sleep:
    case ControllerMode::bus_off:
        return false;
    }
    return false;
}

void FdcanPeripheral::applyControllerControl(const std::uint32_t previous,
                                             const std::uint32_t value) {
    // RM0440 §44.4.6: ASM/MON/DAR/TEST/FDOE/BRSE/PXHD/EFBI/TXP/NISO are
    // write-protected unless INIT and CCE are both set.
    constexpr std::uint32_t protected_control =
        (1U << 2U) | (1U << 5U) | (1U << 6U) | (1U << 7U) | (1U << 8U) |
        (1U << 9U) | (1U << 12U) | (1U << 13U) | (1U << 14U) | (1U << 15U);
    std::uint32_t control = value & cccr_writable_mask;
    const bool configuration_enabled =
        (((previous & cccrInit) != 0U && (previous & cccrCce) != 0U)
         || ((control & cccrInit) != 0U && (control & cccrCce) != 0U));
    if (!configuration_enabled) {
        control = (control & ~protected_control) | (previous & protected_control);
    }
    if ((control & cccrCsr) != 0U) {
        control |= cccrInit | cccrCsa;
    } else {
        control &= ~cccrCsa;
    }
    if ((control & cccrInit) == 0U) {
        control &= ~cccrCce;
    }
    if (bus_off_) {
        // Bus-off has already forced INIT. Firmware now clears INIT to start
        // the 129 x 11 recessive-bit recovery sequence. Re-asserting INIT
        // pauses the sequence, and clearing it again restarts the full wait.
        setRegister(cccr, control);
        controller_mode_ = ControllerMode::bus_off;
        if ((control & cccrInit) != 0U) {
            cancelBusOffRecovery();
        } else if (recovery_event_ == 0U) {
            scheduleBusOffRecovery(currentTime());
        }
        updateErrorStatus();
        return;
    }
    setRegister(cccr, control);
    const bool initialization = (control & cccrInit) != 0U;
    const bool sleep = (control & cccrCsr) != 0U;
    switch (controller_mode_) {
    case ControllerMode::normal:
        if (sleep) controller_mode_ = ControllerMode::sleep;
        else if (initialization) controller_mode_ = ControllerMode::initialization;
        break;
    case ControllerMode::initialization:
        if (sleep) controller_mode_ = ControllerMode::sleep;
        else if (!initialization) controller_mode_ = ControllerMode::normal;
        break;
    case ControllerMode::sleep:
        if (!sleep) {
            controller_mode_ = initialization
                ? ControllerMode::initialization
                : ControllerMode::normal;
        }
        break;
    case ControllerMode::bus_off:
        break;
    }
    updateErrorStatus();
}

void FdcanPeripheral::setTxBufferState(
    const std::uint32_t buffer_index, const TxBufferState state
) noexcept {
    if (buffer_index < tx_buffer_state_.size()) tx_buffer_state_[buffer_index] = state;
}

FdcanPeripheral::FilterDecision
FdcanPeripheral::filter(const devices::CanFrame& frame) const noexcept {
    const std::uint32_t global_filter = registerValue(rxgfc);

    // RRFE/RRFS: reject extended/standard remote request frames before matching.
    if (frame.remote && (global_filter & (frame.extended ? 1U : 2U)) != 0U) {
        return FilterDecision{false, false, false, 0x7fU, RxDestination::reject, false};
    }

    const auto decision_for = [](const std::uint32_t action, const std::uint8_t index,
                                 const bool non_matching) {
        FilterDecision decision;
        decision.non_matching = non_matching;
        decision.index = index;
        decision.high_priority = actionSetsHighPriority(action);
        decision.priority_only = actionIsPriorityOnly(action);
        if (actionStoresInFifo1(action)) {
            decision.destination = RxDestination::fifo1;
        } else if (actionStoresInFifo0(action)) {
            decision.destination = RxDestination::fifo0;
        } else {
            decision.destination = RxDestination::reject;
        }
        decision.accepted = decision.destination != RxDestination::reject;
        return decision;
    };
    // RXGFC non-matching policy (RM0440 §44.4.19): 00=FIFO0, 01=FIFO1,
    // 10=reject, 11=reject.
    const auto nonmatch_for = [](const std::uint32_t action) {
        FilterDecision decision;
        decision.non_matching = true;
        decision.index = 0x7fU;
        decision.high_priority = false;
        decision.destination = action == 0U ? RxDestination::fifo0
            : action == 1U ? RxDestination::fifo1
            : RxDestination::reject;
        decision.accepted = decision.destination != RxDestination::reject;
        return decision;
    };

    if (!frame.extended) {
        const std::uint32_t count =
            std::min((global_filter >> 16U) & 0x1fU, FdcanMessageRam::standardFilterCount);
        for (std::uint32_t index = 0; index < count; ++index) {
            const std::uint32_t element = message_ram_.loadWord(
                instance_index_, FdcanMessageRam::standardFilterOffset +
                                     index * FdcanMessageRam::standardFilterElementSize);
            const std::uint32_t action = (element >> 27U) & 0x7U;
            const std::uint32_t filter_type = element >> 30U;
            if (action == 0U || action == 7U || filter_type == 3U) {
                continue;
            }
            const std::uint32_t identifier1 = (element >> 16U) & 0x7ffU;
            const std::uint32_t identifier2 = element & 0x7ffU;
            if (standardFilterMatches(filter_type, frame.id, identifier1, identifier2)) {
                return decision_for(action, static_cast<std::uint8_t>(index), false);
            }
        }
        return nonmatch_for((global_filter >> 4U) & 0x3U);
    }

    const std::uint32_t count =
        std::min((global_filter >> 24U) & 0xfU, FdcanMessageRam::extendedFilterCount);
    // RM0440 §44.3.6 / Bosch M_CAN §3.4.1.5: XIDAM is ANDed with the
    // received identifier before the filter list is executed. EFT=11 range
    // filtering is the documented exception.
    const std::uint32_t xidam_mask = registerValue(xidam) & 0x1fffffffU;
    for (std::uint32_t index = 0; index < count; ++index) {
        const std::uint32_t offset = FdcanMessageRam::extendedFilterOffset +
                                     index * FdcanMessageRam::extendedFilterElementSize;
        const std::uint32_t word0 = message_ram_.loadWord(instance_index_, offset);
        const std::uint32_t word1 = message_ram_.loadWord(instance_index_, offset + 4U);
        const std::uint32_t action = word0 >> 29U;
        if (action == 0U || action == 7U) {
            continue;
        }
        const std::uint32_t filter_type = word1 >> 30U;
        const std::uint32_t identifier1 = word0 & 0x1fffffffU;
        const std::uint32_t identifier2 = word1 & 0x1fffffffU;
        const std::uint32_t filtered_id =
            filter_type == 3U ? frame.id : (frame.id & xidam_mask);
        if (extendedFilterMatches(filter_type, filtered_id, identifier1, identifier2)) {
            return decision_for(action, static_cast<std::uint8_t>(index), false);
        }
    }
    return nonmatch_for((global_filter >> 2U) & 0x3U);
}

bool FdcanPeripheral::receiveInto(RxFifoState& fifo, const std::uint32_t element_offset,
                                  const devices::CanFrame& frame, const std::uint64_t time_ns,
                                  const FilterDecision& decision) {
    bool overwritten = false;
    if (fifo.fill >= FdcanMessageRam::rxFifoElementCount) {
        fifo.lost = true;
        const bool overwrite = decision.destination == RxDestination::fifo1
            ? (registerValue(rxgfc) & rx_fifo1_overwrite) != 0U
            : (registerValue(rxgfc) & rx_fifo0_overwrite) != 0U;
        if (!overwrite) {
            return false;
        }
        fifo.get = static_cast<std::uint8_t>(
            (static_cast<std::uint32_t>(fifo.get) + 1U) % FdcanMessageRam::rxFifoElementCount);
        --fifo.fill;
        overwritten = true;
    }

    const std::uint32_t offset =
        element_offset + static_cast<std::uint32_t>(fifo.put) * FdcanMessageRam::rxFifoElementSize;
    message_ram_.clearRange(instance_index_, offset, FdcanMessageRam::rxFifoElementSize);

    std::uint32_t word0 =
        frame.extended ? ((frame.id & 0x1fffffffU) | (1U << 30U)) : ((frame.id & 0x7ffU) << 18U);
    if (frame.remote) word0 |= 1U << 29U;
    if (frame.fd && frame.esi) word0 |= 1U << 31U;
    std::uint32_t word1 = static_cast<std::uint32_t>(time_ns & 0xffffU) |
                          (static_cast<std::uint32_t>(frame.dlc & 0x0fU) << 16U) |
                          (frame.brs ? (1U << 20U) : 0U) | (frame.fd ? (1U << 21U) : 0U) |
                          (static_cast<std::uint32_t>(decision.index & 0x7fU) << 24U);
    if (decision.non_matching) {
        word1 |= 1U << 31U;
    }
    message_ram_.storeWord(instance_index_, offset, word0);
    message_ram_.storeWord(instance_index_, offset + 4U, word1);

    if (!frame.remote) {
        const std::uint32_t payload_length = devices::payloadLength(frame);
        for (std::uint32_t byte_offset = 0; byte_offset < payload_length; byte_offset += 4U) {
            std::uint32_t data_word = 0;
            for (std::uint32_t byte = 0; byte < 4U && byte_offset + byte < payload_length; ++byte) {
                data_word |= static_cast<std::uint32_t>(frame.data[byte_offset + byte]) << (byte * 8U);
            }
            message_ram_.storeWord(instance_index_, offset + 8U + byte_offset, data_word);
        }
    }

    const std::uint8_t stored_index = fifo.put;
    fifo.put = static_cast<std::uint8_t>(
        (static_cast<std::uint32_t>(fifo.put) + 1U) % FdcanMessageRam::rxFifoElementCount);
    ++fifo.fill;

    if (decision.high_priority) {
        // RM0440 §44.4.21: BIDX[2:0], MSI[1:0] (10 = FIFO0, 11 = FIFO1),
        // FIDX[4:0], FLST (0 = standard list, 1 = extended list).
        const std::uint32_t message_storage =
            decision.destination == RxDestination::fifo1 ? 3U : 2U;
        const std::uint32_t filter_list = frame.extended ? 1U : 0U;
        hpms_ = static_cast<std::uint32_t>(stored_index) |
                (message_storage << 6U) |
                ((static_cast<std::uint32_t>(decision.index) & 0x1fU) << 8U) |
                (filter_list << 15U);
        setInterruptFlags(interruptHighPriority);
    }

    if (overwritten) {
        fifo.lost = true;
        if (tracePasses("can_rx_drop")) traceEvent("can_rx_drop", {
            {"id", std::to_string(frame.id)}, {"reason", "fifo_overwrite"},
        });
    }
    return true;
}

bool FdcanPeripheral::receiveFrame(const devices::CanFrame& frame, const std::uint64_t time_ns) {
    if (!operational()) {
        return false;
    }
    if (!devices::validate(frame)) {
        // A malformed incoming frame is a receive form error: REC + 1.
        last_error_code_ = last_error_form;
        addReceiveError(1U);
        updateErrorStatus();
        return false;
    }
    // PSR.RFDF/RBRS/RESI capture the last received CAN-FD frame independently
    // of acceptance filtering (RM0440 §44.4.13).
    if (frame.fd) {
        psr_rfdf_ = true;
        psr_rbrs_ = frame.brs;
        psr_resi_ = frame.esi;
        if (frame.brs) psr_dlec_ = 0U; // Successful FD+BRS data phase.
    }
    // A successful frame transfer clears LEC to "no error".
    last_error_code_ = last_error_none;
    // A valid frame is processed by the protocol engine even if a filter rejects
    // it, so successful-reception accounting happens before filtering.
    addReceiveError(0U);
    updateErrorStatus();

    const FilterDecision decision = filter(frame);
    if (!decision.accepted) {
        if (decision.priority_only) {
            // SFEC/EFEC 100: set priority without storing (RM0440 Table 418).
            // HPMS.MSI=00 (no FIFO), BIDX unused.
            hpms_ = ((static_cast<std::uint32_t>(decision.index) & 0x1fU) << 8U) |
                    ((frame.extended ? 1U : 0U) << 15U);
            setInterruptFlags(interruptHighPriority);
        }
        return false;
    }

    RxFifoState& fifo =
        decision.destination == RxDestination::fifo1 ? rx_fifo1_ : rx_fifo0_;
    const std::uint32_t element_offset = decision.destination == RxDestination::fifo1
        ? FdcanMessageRam::rxFifo1Offset
        : FdcanMessageRam::rxFifo0Offset;
    const bool stored = receiveInto(fifo, element_offset, frame, time_ns, decision);
    if (decision.destination == RxDestination::fifo1) {
        updateRxFifoStatus(rx_fifo1_, rxf1s);
    } else {
        updateRxFifoStatus(rx_fifo0_, rxf0s);
    }
    if (!stored) {
        setInterruptFlags(decision.destination == RxDestination::fifo1
                              ? interruptRxFifo1Full | interruptRxFifo1Lost
                              : interruptRxFifo0Full | interruptRxFifo0Lost);
        if (tracePasses("can_rx_drop")) traceEvent("can_rx_drop", {
            {"id", std::to_string(frame.id)}, {"reason", "fifo_full"},
        });
        return false;
    }

    std::uint32_t flags = decision.destination == RxDestination::fifo1
        ? interruptRxFifo1New
        : interruptRxFifo0New;
    if (fifo.fill == FdcanMessageRam::rxFifoElementCount) {
        flags |= decision.destination == RxDestination::fifo1
            ? interruptRxFifo1Full
            : interruptRxFifo0Full;
    }
    if (fifo.lost) {
        flags |= decision.destination == RxDestination::fifo1
            ? interruptRxFifo1Lost
            : interruptRxFifo0Lost;
    }
    setInterruptFlags(flags);
    if (tracePasses("can_rx")) traceEvent("can_rx", {
                             {"id", std::to_string(frame.id)},
                             {"dlc", std::to_string(frame.dlc)},
                             {"length", std::to_string(devices::payloadLength(frame))},
                         });

    if (frame.remote && remote_response_) {
        if (const auto response = remote_response_(frame); response.has_value()) {
            static_cast<void>(queueTransmission(*response));
        }
    }
    return true;
}

bool FdcanPeripheral::transmitBuffer(const std::uint32_t buffer_index) {
    if (buffer_index >= FdcanMessageRam::txFifoElementCount) {
        return false;
    }
    const std::uint32_t element_offset =
        FdcanMessageRam::txFifoOffset +
        static_cast<std::uint32_t>(buffer_index) * FdcanMessageRam::txFifoElementSize;
    const std::uint32_t word0 = message_ram_.loadWord(instance_index_, element_offset);
    const std::uint32_t word1 = message_ram_.loadWord(instance_index_, element_offset + 4U);

    devices::CanFrame frame;
    frame.extended = (word0 & (1U << 30U)) != 0U;
    frame.id = frame.extended ? (word0 & 0x1fffffffU) : ((word0 >> 18U) & 0x7ffU);
    frame.remote = (word0 & (1U << 29U)) != 0U;
    frame.dlc = static_cast<std::uint8_t>((word1 >> 16U) & 0x0fU);
    const std::uint32_t control = registerValue(cccr);
    // CCCR.FDOE/BRSE gate the transmitted frame format (RM0440 §44.4.6).
    // FDF is ignored for remote frames (RM0440 Table 414 note 2).
    frame.fd = !frame.remote && (word1 & (1U << 21U)) != 0U
        && (control & FdcanPeripheral::cccrFdoe) != 0U;
    frame.brs = frame.fd && (word1 & (1U << 20U)) != 0U
        && (control & FdcanPeripheral::cccrBrse) != 0U;
    frame.esi = frame.fd
        && ((word0 & (1U << 31U)) != 0U || error_passive_);
    tx_message_marker_[buffer_index] = static_cast<std::uint8_t>(word1 >> 24U);
    tx_event_enabled_[buffer_index] = (word1 & (1U << 23U)) != 0U;
    tx_esi_[buffer_index] = (word0 & (1U << 31U)) != 0U;
    const std::uint32_t payload_length =
        frame.remote ? 0U : devices::payloadLength(frame);
    for (std::uint32_t byte_offset = 0; byte_offset < payload_length; byte_offset += 4U) {
        const std::uint32_t data_word =
            message_ram_.loadWord(instance_index_, element_offset + 8U + byte_offset);
        for (std::uint32_t byte = 0; byte < 4U && byte_offset + byte < payload_length; ++byte) {
            frame.data[byte_offset + byte] =
                static_cast<std::uint8_t>((data_word >> (byte * 8U)) & 0xffU);
        }
    }

    if (!devices::validate(frame)) {
        static_cast<void>(failTransmission(buffer_index, tx_generation_[buffer_index]));
        setInterruptFlags(interruptProtocolArbitrationError);
        return false;
    }
    const bool dar_mode = (control & FdcanPeripheral::cccrDar) != 0U;
    if (bus_ != nullptr) {
        Result<void> sent;
        const std::uint64_t generation = ++tx_generation_[buffer_index];
        tx_start_time_[buffer_index] = currentTime();
        const auto completion = [this, buffer_index, generation, frame, dar_mode](
                                    const std::uint64_t time_ns, const bool success) {
            if (tx_generation_[buffer_index] != generation) return;
            if (success) {
                completeTransmission(buffer_index, generation, frame, time_ns);
            } else if (failTransmission(buffer_index, generation, dar_mode)) {
                // In DAR mode an unsuccessful transmission is reported as
                // cancelled (TXBCF/IR.TCF), not as a protocol arbitration error.
                if (!dar_mode) setInterruptFlags(interruptProtocolArbitrationError);
            }
        };
        const auto start = [this, buffer_index, generation](const std::uint64_t time_ns) {
            if (tx_generation_[buffer_index] != generation) return;
            tx_start_time_[buffer_index] = time_ns;
        };
        // Capture the submitting board's logical timestamp before entering the
        // shared domain; loop->now() in shared scope is a different clock.
        const sim::SimTimeNs request_time = currentTime();
        if (sim::EventLoop* const loop = eventLoop()) {
            auto shared_scope = loop->useOwner(sim::shared_event_owner);
            sent = bus_->send(bus_node_id_, frame, request_time, completion, start);
        } else {
            sent = bus_->send(bus_node_id_, frame, request_time, completion, start);
        }
        if (!sent) {
            if (failTransmission(buffer_index, generation)) {
                setInterruptFlags(interruptProtocolArbitrationError);
            }
            return false;
        }
    }

    if (bus_ == nullptr) {
        const std::uint64_t generation = ++tx_generation_[buffer_index];
        tx_start_time_[buffer_index] = currentTime();
        completeTransmission(buffer_index, generation, frame, currentTime());
    }
    return true;
}

void FdcanPeripheral::completeTransmission(const std::uint32_t buffer_index,
                                            const std::uint64_t generation,
                                            const devices::CanFrame& frame,
                                            const sim::SimTimeNs time_ns) {
    static_cast<void>(time_ns);
    if (tx_generation_[buffer_index] != generation) return;
    // Canceled or reset ownership leaves the buffer out of the pending state.
    if (tx_buffer_state_[buffer_index] != TxBufferState::pending) return;
    const std::uint32_t buffer_bit = 1U << buffer_index;
    setRegister(txbrp, registerValue(txbrp) & ~buffer_bit);
    setRegister(txbto, registerValue(txbto) | buffer_bit);
    setTxBufferState(buffer_index, TxBufferState::complete);
    if (tx_event_enabled_[buffer_index]) {
        pushTxEvent(buffer_index, frame, tx_start_time_[buffer_index]);
    }
    if (frame.fd && frame.brs) psr_dlec_ = 0U;
    last_error_code_ = last_error_none;
    if (tec_ > 0U) --tec_;
    updateErrorStatus();
    updateTxFifoStatus();
    if ((registerValue(txbtie) & buffer_bit) != 0U) setInterruptFlags(interruptTransmissionComplete);
    const std::string_view tx_trace_type = bus_ != nullptr
        && bus_->deliveryMode() == devices::VirtualCanBus::DeliveryMode::timed
        ? "can_tx_complete" : "can_tx";
    if (tracePasses(tx_trace_type)) traceEvent(std::string(tx_trace_type), {
        {"id", std::to_string(frame.id)},
        {"dlc", std::to_string(frame.dlc)},
        {"length", std::to_string(devices::payloadLength(frame))},
    });
}

bool FdcanPeripheral::failTransmission(const std::uint32_t buffer_index,
                                       const std::uint64_t generation,
                                       const bool cancellation) {
    if (buffer_index >= tx_buffer_state_.size()) return false;
    if (tx_generation_[buffer_index] != generation) return false;
    if (tx_buffer_state_[buffer_index] != TxBufferState::pending) return false;
    const std::uint32_t buffer_bit = 1U << buffer_index;
    setRegister(txbrp, registerValue(txbrp) & ~buffer_bit);
    setTxBufferState(buffer_index, TxBufferState::idle);
    if (cancellation) {
        setRegister(txbcf, registerValue(txbcf) | buffer_bit);
        if ((registerValue(txbcie) & buffer_bit) != 0U) {
            setInterruptFlags(interruptTransmissionCancellationFinished);
        }
    }
    updateTxFifoStatus();
    return true;
}

bool FdcanPeripheral::queueTransmission(const devices::CanFrame& frame) {
    if (!operational() || !devices::validate(frame)) return false;
    std::optional<std::uint32_t> buffer;
    for (std::uint32_t index = 0; index < FdcanMessageRam::txFifoElementCount; ++index) {
        if (tx_buffer_state_[index] == TxBufferState::idle) {
            buffer = index;
            break;
        }
    }
    if (!buffer) {
        for (std::uint32_t index = 0; index < FdcanMessageRam::txFifoElementCount; ++index) {
            if (tx_buffer_state_[index] != TxBufferState::pending) {
                buffer = index;
                break;
            }
        }
    }
    if (!buffer) return false;

    const std::uint32_t index = *buffer;
    const std::uint32_t element_offset = FdcanMessageRam::txFifoOffset +
        index * FdcanMessageRam::txFifoElementSize;
    message_ram_.clearRange(instance_index_, element_offset, FdcanMessageRam::txFifoElementSize);
    std::uint32_t word0 =
        frame.extended ? ((frame.id & 0x1fffffffU) | (1U << 30U)) : ((frame.id & 0x7ffU) << 18U);
    if (frame.remote) word0 |= 1U << 29U;
    if (frame.esi) word0 |= 1U << 31U;
    const std::uint32_t word1 = static_cast<std::uint32_t>(frame.dlc & 0x0fU) << 16U |
                                (frame.brs ? (1U << 20U) : 0U) |
                                (frame.fd ? (1U << 21U) : 0U);
    message_ram_.storeWord(instance_index_, element_offset, word0);
    message_ram_.storeWord(instance_index_, element_offset + 4U, word1);
    if (!frame.remote) {
        const std::uint32_t payload_length = devices::payloadLength(frame);
        for (std::uint32_t byte_offset = 0; byte_offset < payload_length; byte_offset += 4U) {
            std::uint32_t data_word = 0;
            for (std::uint32_t byte = 0; byte < 4U && byte_offset + byte < payload_length; ++byte) {
                data_word |= static_cast<std::uint32_t>(frame.data[byte_offset + byte]) << (byte * 8U);
            }
            message_ram_.storeWord(instance_index_, element_offset + 8U + byte_offset, data_word);
        }
    }

    const std::uint32_t buffer_bit = 1U << index;
    if (registerValue(txbrp) == 0U) tx_get_index_ = static_cast<std::uint8_t>(index);
    setRegister(txbrp, registerValue(txbrp) | buffer_bit);
    setTxBufferState(index, TxBufferState::pending);
    tx_put_index_ = static_cast<std::uint8_t>(
        (index + 1U) % FdcanMessageRam::txFifoElementCount);
    setRegister(txbto, registerValue(txbto) & ~buffer_bit);
    setRegister(txbcf, registerValue(txbcf) & ~buffer_bit);
    updateTxFifoStatus();
    return transmitBuffer(index);
}

void FdcanPeripheral::acknowledgeRxFifo(RxFifoState& fifo,
                                        const std::uint32_t acknowledged_index) {
    if (fifo.fill == 0U || acknowledged_index >= FdcanMessageRam::rxFifoElementCount) {
        return;
    }
    const std::uint32_t distance =
        (acknowledged_index + FdcanMessageRam::rxFifoElementCount -
         static_cast<std::uint32_t>(fifo.get)) % FdcanMessageRam::rxFifoElementCount + 1U;
    if (distance > fifo.fill) {
        return;
    }
    fifo.fill = static_cast<std::uint8_t>(fifo.fill - distance);
    fifo.get = static_cast<std::uint8_t>(
        (acknowledged_index + 1U) % FdcanMessageRam::rxFifoElementCount);
}

void FdcanPeripheral::updateRxFifoStatus(RxFifoState& fifo,
                                         const std::uint32_t status_offset) noexcept {
    std::uint32_t status = fifo.fill | (static_cast<std::uint32_t>(fifo.get) << 8U) |
                           (static_cast<std::uint32_t>(fifo.put) << 16U);
    if (fifo.fill == FdcanMessageRam::rxFifoElementCount) status |= rx_fifo_full;
    if (fifo.lost) status |= rx_fifo_lost;
    setRegister(status_offset, status);
}

void FdcanPeripheral::pushTxEvent(const std::uint32_t buffer_index,
                                  const devices::CanFrame& frame,
                                  const sim::SimTimeNs time_ns) {
    if (tx_event_fill_ >= FdcanMessageRam::txEventElementCount) {
        tx_event_lost_ = true;
        setInterruptFlags(interruptTxEventFifoLost);
        updateTxEventStatus();
        return;
    }
    const std::uint32_t offset = FdcanMessageRam::txEventFifoOffset +
        static_cast<std::uint32_t>(tx_event_put_index_) *
            FdcanMessageRam::txEventElementSize;
    std::uint32_t word0 =
        frame.extended ? ((frame.id & 0x1fffffffU) | (1U << 30U)) : ((frame.id & 0x7ffU) << 18U);
    if (frame.remote) word0 |= 1U << 29U;
    // RM0440 §44.3.9 Table 415: E0.ESI carries the transmitting node's error
    // state, ORed with the Tx element ESI bit.
    if (frame.fd && (tx_esi_[buffer_index] || error_passive_)) word0 |= 1U << 31U;
    // RM0440 §44.3.10 Table 416: E1 = MM[31:24], ET[23:22], EDL[21],
    // BRS[20], DLC[19:16], TXTS[15:0]. ET=01 for a Tx event; M_CAN sets
    // ET=10 for transmissions performed in DAR mode. TXTS is captured on
    // start of frame transmission.
    const std::uint32_t event_type =
        (registerValue(cccr) & FdcanPeripheral::cccrDar) != 0U ? 2U : 1U;
    const std::uint32_t word1 =
        (static_cast<std::uint32_t>(tx_message_marker_[buffer_index]) << 24U) |
        (event_type << 22U) |
        (frame.fd ? (1U << 21U) : 0U) |
        (frame.brs ? (1U << 20U) : 0U) |
        (static_cast<std::uint32_t>(frame.dlc & 0x0fU) << 16U) |
        static_cast<std::uint32_t>(time_ns & 0xffffU);
    message_ram_.storeWord(instance_index_, offset, word0);
    message_ram_.storeWord(instance_index_, offset + 4U, word1);
    tx_event_put_index_ = static_cast<std::uint8_t>(
        (tx_event_put_index_ + 1U) % FdcanMessageRam::txEventElementCount);
    ++tx_event_fill_;
    std::uint32_t flags = interruptTxEventFifoNew;
    if (tx_event_fill_ == FdcanMessageRam::txEventElementCount) {
        flags |= interruptTxEventFifoFull;
    }
    setInterruptFlags(flags);
    updateTxEventStatus();
}

void FdcanPeripheral::updateTxEventStatus() noexcept {
    std::uint32_t status = tx_event_fill_ |
                           (static_cast<std::uint32_t>(tx_event_get_index_) << 8U) |
                           (static_cast<std::uint32_t>(tx_event_put_index_) << 16U);
    if (tx_event_fill_ == FdcanMessageRam::txEventElementCount) status |= tx_event_full;
    if (tx_event_lost_) status |= tx_event_lost_flag;
    setRegister(txefs, status);
}

void FdcanPeripheral::acknowledgeTxEvent(const std::uint32_t acknowledged_index) {
    if (tx_event_fill_ == 0U || acknowledged_index >= FdcanMessageRam::txEventElementCount) return;
    const std::uint32_t distance =
        (acknowledged_index + FdcanMessageRam::txEventElementCount -
         static_cast<std::uint32_t>(tx_event_get_index_)) %
            FdcanMessageRam::txEventElementCount + 1U;
    if (distance > tx_event_fill_) return;
    tx_event_fill_ = static_cast<std::uint8_t>(tx_event_fill_ - distance);
    tx_event_get_index_ = static_cast<std::uint8_t>(
        (acknowledged_index + 1U) % FdcanMessageRam::txEventElementCount);
    updateTxEventStatus();
}

void FdcanPeripheral::updateTxFifoStatus() noexcept {
    const std::uint32_t pending = registerValue(txbrp) & tx_buffer_mask;
    const std::uint32_t free = FdcanMessageRam::txFifoElementCount
        - static_cast<std::uint32_t>(std::popcount(pending));
    if (free != 0U) {
        while ((pending & (1U << tx_put_index_)) != 0U) {
            tx_put_index_ = static_cast<std::uint8_t>(
                (tx_put_index_ + 1U) % FdcanMessageRam::txFifoElementCount);
        }
    }
    if (pending == 0U) {
        tx_get_index_ = tx_put_index_;
    } else {
        while ((pending & (1U << tx_get_index_)) == 0U) {
            tx_get_index_ = static_cast<std::uint8_t>(
                (tx_get_index_ + 1U) % FdcanMessageRam::txFifoElementCount);
        }
    }
    const bool queue_mode = (registerValue(txbc) & (1U << 24U)) != 0U;
    std::uint32_t status = static_cast<std::uint32_t>(tx_put_index_) << 16U;
    if (!queue_mode) {
        status |= free | (static_cast<std::uint32_t>(tx_get_index_) << 8U);
    }
    if (free == 0U) status |= tx_fifo_full;
    setRegister(txfqs, status);
}

void FdcanPeripheral::setClockHz(const std::uint64_t hz) noexcept { clock_hz_ = hz; }

std::optional<FdcanPeripheral::BitTiming> FdcanPeripheral::nominalBitTiming() const noexcept {
    const auto timing = decodeTiming(registerValue(nbtp), clock_hz_, false);
    if (!timing) return std::nullopt;
    if (!validBitTiming(*timing)) return std::nullopt;
    return timing;
}

std::optional<FdcanPeripheral::BitTiming> FdcanPeripheral::dataBitTiming() const noexcept {
    const auto timing = decodeTiming(registerValue(dbtp), clock_hz_, true);
    if (!timing) return std::nullopt;
    if (!validBitTiming(*timing)) return std::nullopt;
    return timing;
}

std::uint64_t FdcanPeripheral::nominalBitTimeNs() const noexcept {
    const auto timing = nominalBitTiming();
    if (!timing || timing->bitrate_hz == 0U) return 0U;
    return (1'000'000'000ULL + timing->bitrate_hz - 1U) / timing->bitrate_hz;
}

bool FdcanPeripheral::validBitTiming(const BitTiming& timing) noexcept {
    if (timing.prescaler == 0U || timing.tseg1 < 2U || timing.tseg2 < 2U) return false;
    if (timing.sjw == 0U || timing.sjw > std::min(timing.tseg1, timing.tseg2)) return false;
    return timing.sample_point_permille >= 500U && timing.sample_point_permille <= 900U;
}

std::optional<sim::SimTimeNs> FdcanPeripheral::busOffRecoveryDeadline() const noexcept {
    return recovery_event_ == 0U ? std::nullopt : recovery_deadline_;
}

void FdcanPeripheral::addTransmitError(const std::uint32_t amount) {
    tec_ = std::min<std::uint32_t>(tec_ + amount, bus_off_threshold);
}

void FdcanPeripheral::addReceiveError(const std::uint32_t amount) {
    if (amount == 0U) {
        // Successful reception decrements the receive error counter toward zero.
        if (rec_ > 0U) --rec_;
    } else {
        rec_ = std::min<std::uint32_t>(rec_ + amount, bus_off_threshold);
    }
}

std::uint32_t FdcanPeripheral::psrValue() const noexcept {
    std::uint32_t activity = psr_activity_idle;
    if (controller_mode_ == ControllerMode::initialization
        || controller_mode_ == ControllerMode::sleep
        || bus_off_) {
        // Initialization/sleep and the bus-off recovery sequence keep the CAN
        // state machine out of Idle/Receiver/Transmitter.
        activity = 0U;
    } else if ((registerValue(txbrp) & tx_buffer_mask) != 0U) {
        activity = psr_activity_transmitter;
    }
    std::uint32_t status = (last_error_code_ & psr_lec_mask) |
                           (activity & psr_activity_mask) |
                           ((psr_dlec_ & 0x7U) << 8U);
    // PSR.TDCV reports the secondary sample point position (measured delay +
    // TDCR.TDCO). The deterministic model has no measured transceiver delay.
    if ((registerValue(dbtp) & (1U << 23U)) != 0U) {
        status |= (registerValue(tdcr) & 0x7fU) << 16U;
    }
    if (error_passive_) status |= 1U << 5U;
    if (error_warning_) status |= 1U << 6U;
    if (bus_off_) status |= 1U << 7U;
    if (psr_resi_) status |= psr_resi;
    if (psr_rbrs_) status |= psr_rbrs;
    if (psr_rfdf_) status |= psr_rfdf;
    if (psr_pxe_) status |= psr_pxe;
    return status;
}

void FdcanPeripheral::updateErrorStatus() {
    const bool new_warning =
        tec_ >= error_warning_threshold || rec_ >= error_warning_threshold;
    const bool new_passive =
        tec_ >= error_passive_threshold || rec_ >= error_passive_threshold
        || bus_off_;
    const bool old_warning = error_warning_;
    const bool old_passive = error_passive_;
    std::uint32_t flags = 0U;
    // IR.EW/EP are status-change flags: they are raised when the condition
    // is entered and when it is left (RM0440 §44.4.15). IR.BO edges are
    // reported explicitly by enterBusOff()/finishBusOffRecovery().
    if (new_warning != old_warning) flags |= interruptErrorWarning;
    if (new_passive != old_passive) flags |= interruptErrorPassive;
    error_warning_ = new_warning;
    error_passive_ = new_passive;

    setRegister(psr, psrValue());
    setRegister(ecr, (std::min<std::uint32_t>(tec_, 0xffU)) |
                         (std::min<std::uint32_t>(rec_, 0xffU) << 8U));
    if (flags != 0U) setInterruptFlags(flags);
}

bool FdcanPeripheral::handleBusError(const devices::VirtualCanBus::BusError error) {
    if (error != devices::VirtualCanBus::BusError::no_acknowledgement) return false;
    if (bus_off_) return false;
    last_error_code_ = last_error_ack;
    addTransmitError(8U);
    updateErrorStatus();
    setInterruptFlags(interruptProtocolArbitrationError);
    if (tec_ >= bus_off_threshold) {
        enterBusOff(currentTime());
        return false;
    }
    // CCCR.DAR disables automatic retransmission (ISO 11898-1 time-triggered
    // operation): the current request is cancelled after this failed attempt.
    return (registerValue(cccr) & FdcanPeripheral::cccrDar) == 0U;
}

void FdcanPeripheral::enterBusOff(const sim::SimTimeNs now) {
    static_cast<void>(now);
    bus_off_ = true;
    tec_ = std::max<std::uint32_t>(tec_, bus_off_threshold);
    last_error_code_ = last_error_ack;
    controller_mode_ = ControllerMode::bus_off;
    setRegister(cccr, registerValue(cccr) | cccrInit);
    setRegister(txbrp, 0U);
    for (TxBufferState& state : tx_buffer_state_) {
        if (state == TxBufferState::pending) state = TxBufferState::idle;
    }
    updateTxFifoStatus();
    // IR.BO is a status-change flag: entering bus-off always reports it.
    setInterruptFlags(interruptBusOff);
    updateErrorStatus();
    // The recovery sequence only starts once firmware clears CCCR.INIT.
    cancelBusOffRecovery();
}

void FdcanPeripheral::scheduleBusOffRecovery(const sim::SimTimeNs now) {
    sim::EventLoop* const loop = eventLoop();
    if (loop == nullptr) return;
    if (recovery_event_ != 0U) static_cast<void>(loop->cancel(recovery_event_));
    ++recovery_generation_;
    const std::uint64_t bit_time = nominalBitTimeNs();
    // ISO 11898-1 / M_CAN: 129 Bus Idle occurrences (129 * 11 recessive bits)
    // after CCCR.INIT has been cleared.
    const std::uint64_t delay = std::max<std::uint64_t>(
        bit_time * 11U * bus_off_recovery_bus_idle_count, 1U);
    recovery_deadline_ = now + delay;
    const std::uint64_t generation = recovery_generation_;
    recovery_event_ = loop->scheduleAt(recovery_deadline_.value(), [this, generation]() {
        finishBusOffRecovery(generation);
    });
}

void FdcanPeripheral::cancelBusOffRecovery() noexcept {
    ++recovery_generation_;
    if (sim::EventLoop* const loop = eventLoop(); loop != nullptr && recovery_event_ != 0U) {
        static_cast<void>(loop->cancel(recovery_event_));
    }
    recovery_event_ = 0U;
    recovery_deadline_.reset();
}

void FdcanPeripheral::finishBusOffRecovery(const std::uint64_t generation) {
    if (generation != recovery_generation_) return;
    recovery_event_ = 0U;
    recovery_deadline_.reset();
    bus_off_ = false;
    tec_ = 0U;
    rec_ = 0U;
    last_error_code_ = last_error_none;
    // The recovery sequence runs with INIT cleared; resume operation when it
    // completes unless firmware re-entered initialization in the meantime.
    controller_mode_ = ((registerValue(cccr) & cccrInit) != 0U)
        ? ControllerMode::initialization
        : ControllerMode::normal;
    // Leaving bus-off is also a status change (IR.BO edge).
    setInterruptFlags(interruptBusOff);
    updateErrorStatus();
}

void FdcanPeripheral::setRemoteResponseCallback(RemoteResponseCallback callback) {
    remote_response_ = std::move(callback);
}

void FdcanPeripheral::setInterruptFlags(const std::uint32_t flags) {
    const std::uint32_t raised = flags & interrupt_mask;
    setRegister(ir, registerValue(ir) | raised);
    const std::uint32_t enabled = raised & registerValue(ie);
    const std::uint32_t selections = registerValue(ils);
    for (std::size_t group = 0; group < interrupt_groups.size(); ++group) {
        if ((enabled & interrupt_groups[group]) == 0U) {
            continue;
        }
        const std::uint32_t line = (selections & (1U << group)) == 0U ? 0U : 1U;
        interrupt_line_asserted_[line] = false;
    }
    updateInterruptLines();
}

bool FdcanPeripheral::interruptLinePending(const std::uint32_t line) const noexcept {
    if (line > 1U || (registerValue(ile) & (1U << line)) == 0U) {
        return false;
    }
    const std::uint32_t pending = registerValue(ir) & registerValue(ie) & interrupt_mask;
    const std::uint32_t selections = registerValue(ils);
    for (std::size_t group = 0; group < interrupt_groups.size(); ++group) {
        const std::uint32_t selected_line = (selections & (1U << group)) == 0U ? 0U : 1U;
        if (selected_line == line && (pending & interrupt_groups[group]) != 0U) {
            return true;
        }
    }
    return false;
}

void FdcanPeripheral::updateInterruptLines() {
    for (std::uint32_t line = 0; line < interrupt_line_asserted_.size(); ++line) {
        const bool pending = interruptLinePending(line);
        setInterruptLevel(line, pending);
        if (!pending) {
            interrupt_line_asserted_[line] = false;
            continue;
        }
        if (interrupt_line_asserted_[line]) {
            continue;
        }
        interrupt_line_asserted_[line] = true;
        if (interrupt_callback_) {
            interrupt_callback_(line);
        }
        if (line_interrupt_callbacks_[line]) {
            line_interrupt_callbacks_[line]();
        }
    }
}

std::uint32_t FdcanPeripheral::loadRegister(const std::uint32_t word_offset,
                                            const mem::AccessContext& context) {
    static_cast<void>(context);
    if (word_offset == rxf0s) {
        updateRxFifoStatus(rx_fifo0_, rxf0s);
    } else if (word_offset == rxf1s) {
        updateRxFifoStatus(rx_fifo1_, rxf1s);
    } else if (word_offset == txfqs) {
        updateTxFifoStatus();
    } else if (word_offset == txefs) {
        updateTxEventStatus();
    } else if (word_offset == hpms) {
        return hpms_;
    } else if (word_offset == psr) {
        const std::uint32_t value = psrValue();
        // Any PSR read resets LEC to 7 and clears the FD receive-status group
        // (RM0440 §44.4.13 / Bosch M_CAN PSR byte-0 read semantics).
        last_error_code_ = last_error_no_change;
        psr_dlec_ = 7U;
        psr_rfdf_ = false;
        psr_rbrs_ = false;
        psr_resi_ = false;
        psr_pxe_ = false;
        setRegister(psr, psrValue());
        return value;
    } else if (word_offset == txbar || word_offset == rxf0a || word_offset == rxf1a ||
               word_offset == txbcr || word_offset == txefa) {
        return 0;
    } else if (word_offset == ecr) {
        return registerValue(ecr);
    }
    return registerValue(word_offset);
}

void FdcanPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                    const std::uint32_t value, const std::uint32_t write_mask,
                                    const mem::AccessContext& context) {
    static_cast<void>(context);
    if (word_offset == cccr) {
        applyControllerControl(previous, value);
    } else if (word_offset == ir) {
        const std::uint32_t cleared = value & write_mask & interrupt_mask;
        setRegister(ir, previous & ~cleared);
        if ((cleared & interruptRxFifo0Lost) != 0U) {
            rx_fifo0_.lost = false;
            updateRxFifoStatus(rx_fifo0_, rxf0s);
        }
        if ((cleared & interruptRxFifo1Lost) != 0U) {
            rx_fifo1_.lost = false;
            updateRxFifoStatus(rx_fifo1_, rxf1s);
        }
        if ((cleared & interruptTxEventFifoLost) != 0U) {
            tx_event_lost_ = false;
            updateTxEventStatus();
        }
        updateInterruptLines();
    } else if (word_offset == ie) {
        setRegister(ie, value & interrupt_mask);
        updateInterruptLines();
    } else if (word_offset == ils) {
        setRegister(ils, value & 0x7fU);
        updateInterruptLines();
    } else if (word_offset == ile) {
        setRegister(ile, value & 0x3U);
        updateInterruptLines();
    } else if (word_offset == nbtp || word_offset == dbtp) {
        if ((registerValue(cccr) & cccrInit) == 0U
            || (registerValue(cccr) & cccrCce) == 0U) {
            setRegister(word_offset, previous);
            return;
        }
        const auto timing = decodeTiming(value, clock_hz_, word_offset == dbtp);
        if (!timing || !validBitTiming(*timing)) {
            setRegister(word_offset, previous);
            setInterruptFlags(interruptProtocolArbitrationError);
            return;
        }
        setRegister(word_offset, value);
    } else if (word_offset == xidam) {
        // RM0440 §44.4.20: XIDAM is write-protected by INIT+CCE.
        if ((registerValue(cccr) & cccrInit) == 0U
            || (registerValue(cccr) & cccrCce) == 0U) {
            setRegister(word_offset, previous);
            return;
        }
        setRegister(word_offset, value & 0x1fffffffU);
    } else if (word_offset == rxf0a) {
        acknowledgeRxFifo(rx_fifo0_, value & 0x7U);
        updateRxFifoStatus(rx_fifo0_, rxf0s);
        setRegister(rxf0a, 0);
    } else if (word_offset == rxf1a) {
        acknowledgeRxFifo(rx_fifo1_, value & 0x7U);
        updateRxFifoStatus(rx_fifo1_, rxf1s);
        setRegister(rxf1a, 0);
    } else if (word_offset == txefa) {
        acknowledgeTxEvent(value & 0x7U);
        setRegister(txefa, 0);
    } else if (word_offset == txbar) {
        const std::uint32_t requests = value & write_mask & tx_buffer_mask;
        setRegister(txbar, 0);
        if (!operational()) {
            return;
        }
        std::array<std::uint32_t, FdcanMessageRam::txFifoElementCount> order{};
        std::size_t count = 0;
        for (std::uint32_t buffer = 0; buffer < FdcanMessageRam::txFifoElementCount; ++buffer) {
            const std::uint32_t buffer_bit = 1U << buffer;
            if ((requests & buffer_bit) == 0U
                || tx_buffer_state_[buffer] == TxBufferState::pending) {
                continue;
            }
            order[count++] = buffer;
        }
        std::stable_sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(count),
                         [this](const std::uint32_t lhs, const std::uint32_t rhs) {
            const auto key = [this](const std::uint32_t index) {
                const std::uint32_t offset = FdcanMessageRam::txFifoOffset +
                    index * FdcanMessageRam::txFifoElementSize;
                const std::uint32_t word0 = message_ram_.loadWord(instance_index_, offset);
                const std::uint32_t word1 = message_ram_.loadWord(instance_index_, offset + 4U);
                const bool extended = (word0 & (1U << 30U)) != 0U;
                return std::tuple{
                    extended ? (word0 & 0x1fffffffU) : ((word0 >> 18U) & 0x7ffU),
                    extended,
                    (word0 & (1U << 29U)) != 0U,
                    (word1 & (1U << 21U)) != 0U,
                };
            };
            return key(lhs) < key(rhs);
        });
        for (std::size_t index = 0; index < count; ++index) {
            const std::uint32_t buffer = order[index];
            const std::uint32_t buffer_bit = 1U << buffer;
            const std::uint32_t pending = registerValue(txbrp);
            if (pending == 0U) tx_get_index_ = static_cast<std::uint8_t>(buffer);
            setRegister(txbrp, pending | buffer_bit);
            setTxBufferState(buffer, TxBufferState::pending);
            tx_put_index_ = static_cast<std::uint8_t>(
                (buffer + 1U) % FdcanMessageRam::txFifoElementCount);
            updateTxFifoStatus();
            setRegister(txbto, registerValue(txbto) & ~buffer_bit);
            setRegister(txbcf, registerValue(txbcf) & ~buffer_bit);
            static_cast<void>(transmitBuffer(buffer));
        }
    } else if (word_offset == txbtie) {
        setRegister(txbtie, value & tx_buffer_mask);
    } else if (word_offset == txbcie) {
        setRegister(txbcie, value & tx_buffer_mask);
    } else if (word_offset == crel || word_offset == endn || word_offset == ecr ||
               word_offset == psr || word_offset == hpms || word_offset == rxf0s ||
               word_offset == rxf1s || word_offset == txfqs || word_offset == txbrp ||
               word_offset == txbto || word_offset == txbcf || word_offset == txefs) {
        setRegister(word_offset, previous);
    }
}

void FdcanPeripheral::onReset() {
    for (auto& generation : tx_generation_) ++generation;
    if (bus_ != nullptr && bus_node_id_ != 0U) bus_->cancelSender(bus_node_id_);
    ++recovery_generation_;
    if (sim::EventLoop* const loop = eventLoop(); loop != nullptr && recovery_event_ != 0U) {
        static_cast<void>(loop->cancel(recovery_event_));
    }
    recovery_event_ = 0U;
    recovery_deadline_.reset();
    rx_fifo0_ = {};
    rx_fifo1_ = {};
    tx_get_index_ = 0;
    tx_put_index_ = 0;
    tx_event_get_index_ = 0;
    tx_event_put_index_ = 0;
    tx_event_fill_ = 0;
    tx_event_lost_ = false;
    hpms_ = 0;
    tec_ = 0;
    rec_ = 0;
    last_error_code_ = last_error_no_change;
    error_warning_ = false;
    error_passive_ = false;
    bus_off_ = false;
    psr_rfdf_ = false;
    psr_rbrs_ = false;
    psr_resi_ = false;
    psr_pxe_ = false;
    psr_dlec_ = 7U;
    controller_mode_ = ControllerMode::initialization;
    tx_buffer_state_.fill(TxBufferState::idle);
    tx_message_marker_.fill(0);
    tx_event_enabled_.fill(false);
    tx_esi_.fill(false);
    tx_start_time_.fill(0);
    interrupt_line_asserted_.reset();
    setRegister(cccr, cccrInit);
    setRegister(ir, 0);
    setRegister(rxf0a, 0);
    setRegister(rxf1a, 0);
    setRegister(txbrp, 0);
    setRegister(txbar, 0);
    setRegister(txbto, 0);
    setRegister(txbcr, 0);
    setRegister(txbcf, 0);
    setRegister(txbcie, 0);
    setRegister(txefa, 0);
    setRegister(hpms, 0);
    updateRxFifoStatus(rx_fifo0_, rxf0s);
    updateRxFifoStatus(rx_fifo1_, rxf1s);
    updateTxFifoStatus();
    updateTxEventStatus();
    updateErrorStatus();
}

} // namespace fil::stm32g4
