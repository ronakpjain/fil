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

enum : std::uint32_t {
    crel = 0x000U, endn = 0x004U, dbtp = 0x00cU, cccr = FdcanPeripheral::cccrOffset,
    nbtp = 0x01cU, tocc = 0x028U, tocv = 0x02cU, ecr = FdcanPeripheral::ecrOffset,
    psr = FdcanPeripheral::psrOffset, tdcr = FdcanPeripheral::tdcrOffset,
    ir = FdcanPeripheral::irOffset, ie = FdcanPeripheral::ieOffset,
    ils = FdcanPeripheral::ilsOffset, ile = FdcanPeripheral::ileOffset,
    rxgfc = FdcanPeripheral::rxgfcOffset, xidam = FdcanPeripheral::xidamOffset,
    hpms = FdcanPeripheral::hpmsOffset, rxf0s = FdcanPeripheral::rxf0sOffset,
    rxf0a = FdcanPeripheral::rxf0aOffset, rxf1s = FdcanPeripheral::rxf1sOffset,
    rxf1a = FdcanPeripheral::rxf1aOffset, txbc = FdcanPeripheral::txbcOffset,
    txfqs = FdcanPeripheral::txfqsOffset, txbrp = FdcanPeripheral::txbrpOffset,
    txbar = FdcanPeripheral::txbarOffset, txbcr = FdcanPeripheral::txbcrOffset,
    txbto = FdcanPeripheral::txbtoOffset, txbcf = FdcanPeripheral::txbcfOffset,
    txbtie = FdcanPeripheral::txbtieOffset, txbcie = FdcanPeripheral::txbcieOffset,
    txefs = FdcanPeripheral::txefsOffset, txefa = FdcanPeripheral::txefaOffset,

    cccr_writable_mask = 0x0000f3f7U, cccr_protected_mask = 0x0000f3e4U,
    interrupt_mask = 0x03ffffffU, tx_buffer_mask = 0x7U,
    rx_fifo0_overwrite = 1U << 9U, rx_fifo1_overwrite = 1U << 8U,
    fifo_full_flag = 1U << 24U, fifo_lost_flag = 1U << 25U, tx_fifo_full = 1U << 21U,

    psr_lec_mask = 0x7U, psr_activity_mask = 0x3U << 3U,
    psr_activity_idle = 1U << 3U, psr_activity_tx = 3U << 3U,
    psr_resi = 1U << 11U, psr_rbrs = 1U << 12U, psr_rfdf = 1U << 13U, psr_pxe = 1U << 14U,

    last_error_none = 0U, last_error_form = 2U, last_error_ack = 3U, last_error_no_change = 7U,
    error_warning_threshold = 96U, error_passive_threshold = 128U, bus_off_threshold = 256U,
    bus_off_recovery_bus_idle_count = 129U,
};

constexpr std::array<std::uint32_t, 7> interrupt_groups{
    0x000007U, 0x000038U, 0x0001c0U, 0x001e00U, 0x00e000U, 0x030000U, 0x00fc0000U,
};

std::uint32_t checkedControllerIndex(const std::uint32_t n) {
    if (n == 0U || n > FdcanMessageRam::controllerCount) {
        throw std::invalid_argument("FDCAN instance number must be in the range 1..3");
    }
    return n - 1U;
}

bool filterMatches(const std::uint32_t type, const std::uint32_t id,
                   const std::uint32_t id1, const std::uint32_t id2, const bool ext) noexcept {
    if (type == 0U || (ext && type == 3U)) return id >= id1 && id <= id2;
    if (type == 1U) return id == id1 || id == id2;
    return type == 2U && (id & id2) == (id1 & id2);
}

std::uint32_t encodeHeaderWord0(const devices::CanFrame& f, const bool esi) noexcept {
    return (f.extended ? ((f.id & 0x1fffffffU) | (1U << 30U)) : ((f.id & 0x7ffU) << 18U))
        | (f.remote ? (1U << 29U) : 0U) | (esi ? (1U << 31U) : 0U);
}

std::uint32_t encodeFrameFlagsWord1(const devices::CanFrame& f) noexcept {
    return (static_cast<std::uint32_t>(f.dlc & 0x0fU) << 16U)
        | (f.brs ? (1U << 20U) : 0U) | (f.fd ? (1U << 21U) : 0U);
}

std::uint32_t encodeHpms(const std::uint32_t bidx, const std::uint32_t msi,
                         const std::uint8_t fidx, const bool ext) noexcept {
    return bidx | (msi << 6U) | ((static_cast<std::uint32_t>(fidx) & 0x1fU) << 8U) | (ext ? (1U << 15U) : 0U);
}

void storePayload(FdcanMessageRam& ram, const std::uint32_t inst,
                  const std::uint32_t offset, const devices::CanFrame& f) noexcept {
    if (f.remote) return;
    const std::uint32_t len = devices::payloadLength(f);
    for (std::uint32_t pos = 0U; pos < len; pos += 4U) {
        std::uint32_t word = 0U;
        for (std::uint32_t b = 0U; b < 4U && pos + b < len; ++b) {
            word |= static_cast<std::uint32_t>(f.data[pos + b]) << (b * 8U);
        }
        ram.storeWord(inst, offset + pos, word);
    }
}

void acknowledgeRing(std::uint8_t& fill, std::uint8_t& get,
                     const std::uint32_t cap, const std::uint32_t ack_idx) noexcept {
    if (fill == 0U || ack_idx >= cap) return;
    const std::uint32_t dist = (ack_idx + cap - get) % cap + 1U;
    if (dist > fill) return;
    fill = static_cast<std::uint8_t>(fill - dist);
    get = static_cast<std::uint8_t>((ack_idx + 1U) % cap);
}

std::uint32_t encodeFifoStatus(const std::uint8_t fill, const std::uint8_t get,
                               const std::uint8_t put, const bool lost, const std::uint32_t cap) noexcept {
    return fill | (static_cast<std::uint32_t>(get) << 8U) | (static_cast<std::uint32_t>(put) << 16U)
        | (fill == cap ? fifo_full_flag : 0U) | (lost ? fifo_lost_flag : 0U);
}

std::vector<sim::TraceField> frameTraceFields(const devices::CanFrame& f) {
    return {{"id", std::to_string(f.id)}, {"dlc", std::to_string(f.dlc)},
            {"length", std::to_string(devices::payloadLength(f))}};
}

bool isValidTiming(const FdcanPeripheral::BitTiming& t) noexcept {
    return t.prescaler != 0U && t.tseg1 >= 2U && t.tseg2 >= 2U
        && t.sjw != 0U && t.sjw <= std::min(t.tseg1, t.tseg2)
        && t.sample_point_permille >= 500U && t.sample_point_permille <= 900U;
}

std::optional<FdcanPeripheral::BitTiming> decodeTiming(const std::uint32_t v, const std::uint64_t clock_hz,
                                                       const bool data_phase) noexcept {
    FdcanPeripheral::BitTiming t;
    if (!data_phase) {
        t.sjw = ((v >> 25U) & 0x7fU) + 1U; t.prescaler = ((v >> 16U) & 0x1ffU) + 1U;
        t.tseg1 = ((v >> 8U) & 0xffU) + 1U; t.tseg2 = (v & 0x7fU) + 1U;
    } else {
        t.sjw = (v & 0x0fU) + 1U; t.tseg2 = ((v >> 4U) & 0x0fU) + 1U;
        t.tseg1 = ((v >> 8U) & 0x1fU) + 1U; t.prescaler = ((v >> 16U) & 0x1fU) + 1U;
    }
    const std::uint64_t total = 1U + t.tseg1 + t.tseg2;
    if (clock_hz == 0U || total == 0U || t.prescaler == 0U) return std::nullopt;
    const std::uint64_t rate = clock_hz / (static_cast<std::uint64_t>(t.prescaler) * total);
    if (rate == 0U || rate > 0xffffffffULL) return std::nullopt;
    t.bitrate_hz = static_cast<std::uint32_t>(rate);
    t.sample_point_permille = static_cast<std::uint32_t>((static_cast<std::uint64_t>(1U + t.tseg1) * 1000U) / total);
    return isValidTiming(t) ? std::optional{t} : std::nullopt;
}

} // namespace

FdcanMessageRam::FdcanMessageRam(std::string name) : name_(std::move(name)) {}
void FdcanMessageRam::reset() noexcept { bytes_.fill(0U); }

mem::BusFault FdcanMessageRam::fault(const std::uint32_t offset, const mem::AccessSize size,
                                     const mem::AccessContext& context, std::string message) const {
    return {mem::BusFaultReason::device_error, baseAddress + offset, size, context, name_, std::move(message)};
}

mem::MemoryResult<std::uint64_t> FdcanMessageRam::read(const std::uint32_t offset, const mem::AccessSize size,
                                                       const mem::AccessContext& context) {
    const std::uint32_t w = mem::byteCount(size);
    if (!mem::validAccessSize(size) || !rangeFits(offset, w, sizeBytes)) {
        return fault(offset, size, context, "FDCAN message RAM read is outside the shared RAM");
    }
    std::uint64_t val = 0U;
    for (std::uint32_t i = 0U; i < w; ++i) val |= static_cast<std::uint64_t>(bytes_[offset + i]) << (i * 8U);
    return val & mem::accessWidthMask(size);
}

mem::MemoryResult<std::uint64_t> FdcanMessageRam::write(const std::uint32_t offset, const mem::AccessSize size,
                                                        const std::uint64_t value,
                                                        const mem::AccessContext& context) {
    const std::uint32_t w = mem::byteCount(size);
    if (!mem::validAccessSize(size) || !rangeFits(offset, w, sizeBytes)) {
        return fault(offset, size, context, "FDCAN message RAM write is outside the shared RAM");
    }
    for (std::uint32_t i = 0U; i < w; ++i) bytes_[offset + i] = static_cast<std::uint8_t>((value >> (i * 8U)) & 0xffU);
    return std::uint64_t{0};
}

std::optional<std::uint32_t> FdcanMessageRam::absoluteOffset(const std::uint32_t idx, const std::uint32_t off,
                                                             const std::uint32_t w) noexcept {
    if (idx >= controllerCount || w == 0U || off > controllerStride || w > controllerStride - off) return std::nullopt;
    return idx * controllerStride + off;
}

std::uint32_t FdcanMessageRam::loadWord(const std::uint32_t idx, const std::uint32_t off) const noexcept {
    const auto abs = absoluteOffset(idx, off, 4U);
    if (!abs) return 0U;
    const std::uint32_t o = *abs;
    return static_cast<std::uint32_t>(bytes_[o]) | (static_cast<std::uint32_t>(bytes_[o + 1U]) << 8U)
        | (static_cast<std::uint32_t>(bytes_[o + 2U]) << 16U) | (static_cast<std::uint32_t>(bytes_[o + 3U]) << 24U);
}

void FdcanMessageRam::storeWord(const std::uint32_t idx, const std::uint32_t off, const std::uint32_t val) noexcept {
    const auto abs = absoluteOffset(idx, off, 4U);
    if (!abs) return;
    for (std::uint32_t b = 0U; b < 4U; ++b) bytes_[*abs + b] = static_cast<std::uint8_t>((val >> (b * 8U)) & 0xffU);
}

void FdcanMessageRam::clearRange(const std::uint32_t idx, const std::uint32_t off, const std::uint32_t sz) noexcept {
    if (const auto abs = absoluteOffset(idx, off, sz)) {
        const auto begin = bytes_.begin() + static_cast<std::ptrdiff_t>(*abs);
        std::fill(begin, begin + static_cast<std::ptrdiff_t>(sz), std::uint8_t{0});
    }
}

FdcanPeripheral::FdcanPeripheral(const Instance instance, FdcanMessageRam& ram,
                                 sim::EventLoop* const loop, sim::TraceRecorder* const trace)
    : FdcanPeripheral(static_cast<std::uint32_t>(instance), ram, loop, trace) {}

FdcanPeripheral::FdcanPeripheral(const std::uint32_t n, FdcanMessageRam& ram,
                                 sim::EventLoop* const loop, sim::TraceRecorder* const trace)
    : FdcanPeripheral("FDCAN" + std::to_string(n), n, ram, loop, trace) {}

FdcanPeripheral::FdcanPeripheral(std::string name, const std::uint32_t n, FdcanMessageRam& ram,
                                 sim::EventLoop* const loop, sim::TraceRecorder* const trace)
    : RegisterPeripheral(std::move(name), registerBlockSize, loop, trace),
      message_ram_(ram), instance_index_(checkedControllerIndex(n)) {
    static constexpr std::pair<std::uint32_t, std::uint32_t> resets[] = {
        {crel, 0x32141218U}, {endn, 0x87654321U}, {dbtp, 0x00000a33U}, {cccr, cccrInit},
        {nbtp, 0x06000a03U}, {tocc, 0xffff0000U}, {tocv, 0x0000ffffU}, {psr, 0x00000707U}, {xidam, 0x1fffffffU},
    };
    for (const auto [reg, val] : resets) setResetValue(reg, val);
    reset();
}

FdcanPeripheral::~FdcanPeripheral() { cancelBusOffRecovery(); detachBus(); }

Result<void> FdcanPeripheral::attachBus(devices::VirtualCanBus& bus, std::string node_name, const bool loopback) {
    detachBus();
    auto attached = bus.attach(std::move(node_name), loopback,
                               [this](const devices::CanFrame& f, const std::uint64_t t) {
                                   static_cast<void>(receiveFrame(f, t));
                               });
    if (!attached) return attached.error();
    bus_ = &bus;
    bus_node_id_ = attached.value();
    bus.setNodeStateProvider(bus_node_id_, [this]() {
        if (bus_off_ || controller_mode_ != ControllerMode::normal) return devices::VirtualCanBus::NodeState::bus_off;
        return error_passive_ ? devices::VirtualCanBus::NodeState::error_passive
                              : devices::VirtualCanBus::NodeState::active;
    });
    bus.setNodeErrorCallback(bus_node_id_, [this](const devices::VirtualCanBus::BusError e) {
        return handleBusError(e);
    });
    return {};
}

void FdcanPeripheral::detachBus() noexcept {
    if (bus_ != nullptr && bus_node_id_ != 0U) {
        bus_->cancelSender(bus_node_id_);
        bus_->detach(bus_node_id_);
        setRegister(txbrp, 0U);
        for (auto& s : tx_buffer_state_) if (s == TxBufferState::pending) s = TxBufferState::idle;
        updateTxFifoStatus();
    }
    bus_ = nullptr;
    bus_node_id_ = 0U;
}

void FdcanPeripheral::setInterruptCallback(InterruptCallback callback) {
    interrupt_callback_ = std::move(callback);
    interrupt_line_asserted_.reset();
    updateInterruptLines();
}

void FdcanPeripheral::setInterruptLineCallback(const std::uint32_t line, LineInterruptCallback callback) {
    if (line >= line_interrupt_callbacks_.size()) return;
    line_interrupt_callbacks_[line] = std::move(callback);
    interrupt_line_asserted_[line] = false;
    updateInterruptLines();
}

bool FdcanPeripheral::operational() const noexcept { return controller_mode_ == ControllerMode::normal && !bus_off_; }
void FdcanPeripheral::setTxBufferState(const std::uint32_t idx, const TxBufferState s) noexcept {
    if (idx < tx_buffer_state_.size()) tx_buffer_state_[idx] = s;
}
void FdcanPeripheral::setClockHz(const std::uint64_t hz) noexcept { clock_hz_ = hz; }
void FdcanPeripheral::setRemoteResponseCallback(RemoteResponseCallback cb) { remote_response_ = std::move(cb); }
bool FdcanPeripheral::validBitTiming(const BitTiming& t) noexcept { return isValidTiming(t); }
std::optional<FdcanPeripheral::BitTiming> FdcanPeripheral::nominalBitTiming() const noexcept {
    return decodeTiming(registerValue(nbtp), clock_hz_, false);
}
std::optional<FdcanPeripheral::BitTiming> FdcanPeripheral::dataBitTiming() const noexcept {
    return decodeTiming(registerValue(dbtp), clock_hz_, true);
}
std::uint64_t FdcanPeripheral::nominalBitTimeNs() const noexcept {
    const auto t = nominalBitTiming();
    return (!t || t->bitrate_hz == 0U) ? 0U : (1'000'000'000ULL + t->bitrate_hz - 1U) / t->bitrate_hz;
}
std::optional<sim::SimTimeNs> FdcanPeripheral::busOffRecoveryDeadline() const noexcept {
    return recovery_event_ == 0U ? std::nullopt : recovery_deadline_;
}
void FdcanPeripheral::addTransmitError(const std::uint32_t n) {
    tec_ = std::min<std::uint32_t>(tec_ + n, bus_off_threshold);
}
void FdcanPeripheral::addReceiveError(const std::uint32_t n) {
    if (n == 0U) { if (rec_ > 0U) --rec_; } else rec_ = std::min<std::uint32_t>(rec_ + n, bus_off_threshold);
}

void FdcanPeripheral::applyControllerControl(const std::uint32_t previous, const std::uint32_t value) {
    std::uint32_t ctrl = value & cccr_writable_mask;
    const bool cfg_en = (previous & (cccrInit | cccrCce)) == (cccrInit | cccrCce)
        || (ctrl & (cccrInit | cccrCce)) == (cccrInit | cccrCce);
    if (!cfg_en) ctrl = (ctrl & ~cccr_protected_mask) | (previous & cccr_protected_mask);
    if ((ctrl & cccrCsr) != 0U) ctrl |= cccrInit | cccrCsa; else ctrl &= ~cccrCsa;
    if ((ctrl & cccrInit) == 0U) ctrl &= ~cccrCce;
    setRegister(cccr, ctrl);

    if (bus_off_) {
        controller_mode_ = ControllerMode::bus_off;
        if ((ctrl & cccrInit) != 0U) cancelBusOffRecovery();
        else if (recovery_event_ == 0U) scheduleBusOffRecovery(currentTime());
    } else if (controller_mode_ != ControllerMode::bus_off) {
        controller_mode_ = (ctrl & cccrCsr) != 0U ? ControllerMode::sleep
            : (ctrl & cccrInit) != 0U ? ControllerMode::initialization : ControllerMode::normal;
    }
    updateErrorStatus();
}

FdcanPeripheral::FilterDecision FdcanPeripheral::filter(const devices::CanFrame& frame) const noexcept {
    const std::uint32_t gfc = registerValue(rxgfc);
    if (frame.remote && (gfc & (frame.extended ? 1U : 2U)) != 0U) {
        return {false, false, false, 0x7fU, RxDestination::reject, false};
    }
    const auto decisionFor = [](const std::uint32_t act, const std::uint8_t idx) -> FilterDecision {
        const auto dst = (act == 2U || act == 6U) ? RxDestination::fifo1
                       : (act == 1U || act == 5U) ? RxDestination::fifo0 : RxDestination::reject;
        return {dst != RxDestination::reject, false, act == 4U, idx, dst, act >= 4U && act <= 6U};
    };
    const auto nonmatchFor = [](const std::uint32_t act) -> FilterDecision {
        const auto dst = act == 0U ? RxDestination::fifo0 : act == 1U ? RxDestination::fifo1 : RxDestination::reject;
        return {dst != RxDestination::reject, true, false, 0x7fU, dst, false};
    };

    if (!frame.extended) {
        const std::uint32_t count = std::min((gfc >> 16U) & 0x1fU, FdcanMessageRam::standardFilterCount);
        for (std::uint32_t i = 0U; i < count; ++i) {
            const std::uint32_t el = message_ram_.loadWord(
                instance_index_, FdcanMessageRam::standardFilterOffset + i * FdcanMessageRam::standardFilterElementSize);
            const std::uint32_t act = (el >> 27U) & 0x7U, type = el >> 30U;
            if (act == 0U || act == 7U || type == 3U) continue;
            if (filterMatches(type, frame.id, (el >> 16U) & 0x7ffU, el & 0x7ffU, false)) {
                return decisionFor(act, static_cast<std::uint8_t>(i));
            }
        }
        return nonmatchFor((gfc >> 4U) & 0x3U);
    }

    const std::uint32_t count = std::min((gfc >> 24U) & 0xfU, FdcanMessageRam::extendedFilterCount);
    const std::uint32_t mask = registerValue(xidam) & 0x1fffffffU;
    for (std::uint32_t i = 0U; i < count; ++i) {
        const std::uint32_t off = FdcanMessageRam::extendedFilterOffset + i * FdcanMessageRam::extendedFilterElementSize;
        const std::uint32_t w0 = message_ram_.loadWord(instance_index_, off);
        const std::uint32_t w1 = message_ram_.loadWord(instance_index_, off + 4U);
        const std::uint32_t act = w0 >> 29U;
        if (act == 0U || act == 7U) continue;
        const std::uint32_t type = w1 >> 30U;
        const std::uint32_t fid = type == 3U ? frame.id : (frame.id & mask);
        if (filterMatches(type, fid, w0 & 0x1fffffffU, w1 & 0x1fffffffU, true)) {
            return decisionFor(act, static_cast<std::uint8_t>(i));
        }
    }
    return nonmatchFor((gfc >> 2U) & 0x3U);
}

bool FdcanPeripheral::receiveInto(RxFifoState& fifo, const std::uint32_t element_offset,
                                  const devices::CanFrame& frame, const std::uint64_t time_ns,
                                  const FilterDecision& decision) {
    bool overwritten = false;
    if (fifo.fill >= FdcanMessageRam::rxFifoElementCount) {
        fifo.lost = true;
        const std::uint32_t ow = decision.destination == RxDestination::fifo1 ? rx_fifo1_overwrite : rx_fifo0_overwrite;
        if ((registerValue(rxgfc) & ow) == 0U) return false;
        fifo.get = static_cast<std::uint8_t>((fifo.get + 1U) % FdcanMessageRam::rxFifoElementCount);
        --fifo.fill;
        overwritten = true;
    }

    const std::uint32_t off = element_offset + static_cast<std::uint32_t>(fifo.put) * FdcanMessageRam::rxFifoElementSize;
    message_ram_.clearRange(instance_index_, off, FdcanMessageRam::rxFifoElementSize);
    const std::uint32_t w1 = static_cast<std::uint32_t>(time_ns & 0xffffU) | encodeFrameFlagsWord1(frame)
        | (static_cast<std::uint32_t>(decision.index & 0x7fU) << 24U) | (decision.non_matching ? (1U << 31U) : 0U);
    message_ram_.storeWord(instance_index_, off, encodeHeaderWord0(frame, frame.fd && frame.esi));
    message_ram_.storeWord(instance_index_, off + 4U, w1);
    storePayload(message_ram_, instance_index_, off + 8U, frame);

    const std::uint8_t stored_idx = fifo.put;
    fifo.put = static_cast<std::uint8_t>((fifo.put + 1U) % FdcanMessageRam::rxFifoElementCount);
    ++fifo.fill;

    if (decision.high_priority) {
        hpms_ = encodeHpms(stored_idx, decision.destination == RxDestination::fifo1 ? 3U : 2U,
                           decision.index, frame.extended);
        setInterruptFlags(interruptHighPriority);
    }
    if (overwritten) {
        fifo.lost = true;
        if (tracePasses("can_rx_drop")) {
            traceEvent("can_rx_drop", {{"id", std::to_string(frame.id)}, {"reason", "fifo_overwrite"}});
        }
    }
    return true;
}

bool FdcanPeripheral::receiveFrame(const devices::CanFrame& frame, const std::uint64_t time_ns) {
    if (!operational()) return false;
    if (!devices::validate(frame)) {
        last_error_code_ = last_error_form;
        addReceiveError(1U);
        updateErrorStatus();
        return false;
    }
    if (frame.fd) {
        psr_rfdf_ = true;
        psr_rbrs_ = frame.brs;
        psr_resi_ = frame.esi;
        if (frame.brs) psr_dlec_ = 0U;
    }
    last_error_code_ = last_error_none;
    addReceiveError(0U);
    updateErrorStatus();

    const FilterDecision dec = filter(frame);
    if (!dec.accepted) {
        if (dec.priority_only) {
            hpms_ = encodeHpms(0U, 0U, dec.index, frame.extended);
            setInterruptFlags(interruptHighPriority);
        }
        return false;
    }

    const bool f1 = dec.destination == RxDestination::fifo1;
    RxFifoState& fifo = f1 ? rx_fifo1_ : rx_fifo0_;
    const std::uint32_t shift = f1 ? 3U : 0U;
    const bool stored = receiveInto(
        fifo, f1 ? FdcanMessageRam::rxFifo1Offset : FdcanMessageRam::rxFifo0Offset, frame, time_ns, dec);
    updateRxFifoStatus(fifo, f1 ? rxf1s : rxf0s);
    if (!stored) {
        setInterruptFlags((interruptRxFifo0Full | interruptRxFifo0Lost) << shift);
        if (tracePasses("can_rx_drop")) {
            traceEvent("can_rx_drop", {{"id", std::to_string(frame.id)}, {"reason", "fifo_full"}});
        }
        return false;
    }

    std::uint32_t flags = interruptRxFifo0New << shift;
    if (fifo.fill == FdcanMessageRam::rxFifoElementCount) flags |= interruptRxFifo0Full << shift;
    if (fifo.lost) flags |= interruptRxFifo0Lost << shift;
    setInterruptFlags(flags);
    if (tracePasses("can_rx")) traceEvent("can_rx", frameTraceFields(frame));
    if (frame.remote && remote_response_) {
        if (const auto response = remote_response_(frame)) static_cast<void>(queueTransmission(*response));
    }
    return true;
}

bool FdcanPeripheral::transmitBuffer(const std::uint32_t idx) {
    if (idx >= FdcanMessageRam::txFifoElementCount) return false;
    const std::uint32_t off = FdcanMessageRam::txFifoOffset + idx * FdcanMessageRam::txFifoElementSize;
    const std::uint32_t w0 = message_ram_.loadWord(instance_index_, off);
    const std::uint32_t w1 = message_ram_.loadWord(instance_index_, off + 4U);
    const std::uint32_t ctrl = registerValue(cccr);

    devices::CanFrame frame;
    frame.extended = (w0 & (1U << 30U)) != 0U;
    frame.id = frame.extended ? (w0 & 0x1fffffffU) : ((w0 >> 18U) & 0x7ffU);
    frame.remote = (w0 & (1U << 29U)) != 0U;
    frame.dlc = static_cast<std::uint8_t>((w1 >> 16U) & 0x0fU);
    frame.fd = !frame.remote && (w1 & (1U << 21U)) != 0U && (ctrl & cccrFdoe) != 0U;
    frame.brs = frame.fd && (w1 & (1U << 20U)) != 0U && (ctrl & cccrBrse) != 0U;
    frame.esi = frame.fd && ((w0 & (1U << 31U)) != 0U || error_passive_);
    tx_message_marker_[idx] = static_cast<std::uint8_t>(w1 >> 24U);
    tx_event_enabled_[idx] = (w1 & (1U << 23U)) != 0U;
    tx_esi_[idx] = (w0 & (1U << 31U)) != 0U;

    const std::uint32_t len = frame.remote ? 0U : devices::payloadLength(frame);
    for (std::uint32_t pos = 0U; pos < len; pos += 4U) {
        const std::uint32_t word = message_ram_.loadWord(instance_index_, off + 8U + pos);
        for (std::uint32_t b = 0U; b < 4U && pos + b < len; ++b) {
            frame.data[pos + b] = static_cast<std::uint8_t>((word >> (b * 8U)) & 0xffU);
        }
    }

    if (!devices::validate(frame)) {
        static_cast<void>(failTransmission(idx, tx_generation_[idx]));
        setInterruptFlags(interruptProtocolArbitrationError);
        return false;
    }

    const std::uint64_t gen = ++tx_generation_[idx];
    const sim::SimTimeNs request_time = currentTime();
    tx_start_time_[idx] = request_time;
    if (bus_ == nullptr) { completeTransmission(idx, gen, frame, request_time); return true; }

    const bool dar = (ctrl & cccrDar) != 0U;
    const auto completion = [this, idx, gen, frame, dar](const std::uint64_t t, const bool ok) {
        if (tx_generation_[idx] != gen) return;
        if (ok) completeTransmission(idx, gen, frame, t);
        else if (failTransmission(idx, gen, dar) && !dar) setInterruptFlags(interruptProtocolArbitrationError);
    };
    const auto start = [this, idx, gen](const std::uint64_t t) {
        if (tx_generation_[idx] == gen) tx_start_time_[idx] = t;
    };
    Result<void> sent;
    if (sim::EventLoop* const loop = eventLoop()) {
        auto shared_scope = loop->useOwner(sim::shared_event_owner);
        sent = bus_->send(bus_node_id_, frame, request_time, completion, start);
    } else {
        sent = bus_->send(bus_node_id_, frame, request_time, completion, start);
    }
    if (!sent) {
        if (failTransmission(idx, gen)) setInterruptFlags(interruptProtocolArbitrationError);
        return false;
    }
    return true;
}

void FdcanPeripheral::completeTransmission(const std::uint32_t idx, const std::uint64_t gen,
                                           const devices::CanFrame& frame, const sim::SimTimeNs) {
    if (tx_generation_[idx] != gen || tx_buffer_state_[idx] != TxBufferState::pending) return;
    const std::uint32_t bit = 1U << idx;
    setRegister(txbrp, registerValue(txbrp) & ~bit);
    setRegister(txbto, registerValue(txbto) | bit);
    setTxBufferState(idx, TxBufferState::complete);
    if (tx_event_enabled_[idx]) pushTxEvent(idx, frame, tx_start_time_[idx]);
    if (frame.fd && frame.brs) psr_dlec_ = 0U;
    last_error_code_ = last_error_none;
    if (tec_ > 0U) --tec_;
    updateErrorStatus();
    updateTxFifoStatus();
    if ((registerValue(txbtie) & bit) != 0U) setInterruptFlags(interruptTransmissionComplete);
    const std::string_view type = bus_ != nullptr && bus_->deliveryMode() == devices::VirtualCanBus::DeliveryMode::timed
        ? "can_tx_complete" : "can_tx";
    if (tracePasses(type)) traceEvent(std::string(type), frameTraceFields(frame));
}

bool FdcanPeripheral::failTransmission(const std::uint32_t idx, const std::uint64_t gen, const bool cancellation) {
    if (idx >= tx_buffer_state_.size() || tx_generation_[idx] != gen
        || tx_buffer_state_[idx] != TxBufferState::pending) return false;
    const std::uint32_t bit = 1U << idx;
    setRegister(txbrp, registerValue(txbrp) & ~bit);
    setTxBufferState(idx, TxBufferState::idle);
    if (cancellation) {
        setRegister(txbcf, registerValue(txbcf) | bit);
        if ((registerValue(txbcie) & bit) != 0U) setInterruptFlags(interruptTransmissionCancellationFinished);
    }
    updateTxFifoStatus();
    return true;
}

bool FdcanPeripheral::queueTransmission(const devices::CanFrame& frame) {
    if (!operational() || !devices::validate(frame)) return false;
    std::optional<std::uint32_t> buffer;
    for (std::uint32_t i = 0U; i < FdcanMessageRam::txFifoElementCount; ++i) {
        if (tx_buffer_state_[i] == TxBufferState::idle) { buffer = i; break; }
        if (!buffer && tx_buffer_state_[i] != TxBufferState::pending) buffer = i;
    }
    if (!buffer) return false;

    const std::uint32_t idx = *buffer;
    const std::uint32_t off = FdcanMessageRam::txFifoOffset + idx * FdcanMessageRam::txFifoElementSize;
    message_ram_.clearRange(instance_index_, off, FdcanMessageRam::txFifoElementSize);
    message_ram_.storeWord(instance_index_, off, encodeHeaderWord0(frame, frame.esi));
    message_ram_.storeWord(instance_index_, off + 4U, encodeFrameFlagsWord1(frame));
    storePayload(message_ram_, instance_index_, off + 8U, frame);

    const std::uint32_t bit = 1U << idx;
    if (registerValue(txbrp) == 0U) tx_get_index_ = static_cast<std::uint8_t>(idx);
    setRegister(txbrp, registerValue(txbrp) | bit);
    setTxBufferState(idx, TxBufferState::pending);
    tx_put_index_ = static_cast<std::uint8_t>((idx + 1U) % FdcanMessageRam::txFifoElementCount);
    setRegister(txbto, registerValue(txbto) & ~bit);
    setRegister(txbcf, registerValue(txbcf) & ~bit);
    updateTxFifoStatus();
    return transmitBuffer(idx);
}

void FdcanPeripheral::acknowledgeRxFifo(RxFifoState& fifo, const std::uint32_t idx) {
    acknowledgeRing(fifo.fill, fifo.get, FdcanMessageRam::rxFifoElementCount, idx);
}
void FdcanPeripheral::updateRxFifoStatus(RxFifoState& fifo, const std::uint32_t status_offset) noexcept {
    setRegister(status_offset, encodeFifoStatus(fifo.fill, fifo.get, fifo.put, fifo.lost,
                                                FdcanMessageRam::rxFifoElementCount));
}
void FdcanPeripheral::updateTxEventStatus() noexcept {
    setRegister(txefs, encodeFifoStatus(tx_event_fill_, tx_event_get_index_, tx_event_put_index_,
                                        tx_event_lost_, FdcanMessageRam::txEventElementCount));
}
void FdcanPeripheral::acknowledgeTxEvent(const std::uint32_t idx) {
    acknowledgeRing(tx_event_fill_, tx_event_get_index_, FdcanMessageRam::txEventElementCount, idx);
    updateTxEventStatus();
}

void FdcanPeripheral::pushTxEvent(const std::uint32_t idx, const devices::CanFrame& frame,
                                  const sim::SimTimeNs time_ns) {
    if (tx_event_fill_ >= FdcanMessageRam::txEventElementCount) {
        tx_event_lost_ = true;
        setInterruptFlags(interruptTxEventFifoLost);
        updateTxEventStatus();
        return;
    }
    const std::uint32_t off = FdcanMessageRam::txEventFifoOffset
        + static_cast<std::uint32_t>(tx_event_put_index_) * FdcanMessageRam::txEventElementSize;
    const std::uint32_t et = (registerValue(cccr) & cccrDar) != 0U ? 2U : 1U;
    const std::uint32_t w1 = (static_cast<std::uint32_t>(tx_message_marker_[idx]) << 24U) | (et << 22U)
        | encodeFrameFlagsWord1(frame) | static_cast<std::uint32_t>(time_ns & 0xffffU);
    message_ram_.storeWord(instance_index_, off,
                           encodeHeaderWord0(frame, frame.fd && (tx_esi_[idx] || error_passive_)));
    message_ram_.storeWord(instance_index_, off + 4U, w1);
    tx_event_put_index_ = static_cast<std::uint8_t>((tx_event_put_index_ + 1U) % FdcanMessageRam::txEventElementCount);
    ++tx_event_fill_;
    setInterruptFlags(interruptTxEventFifoNew
                      | (tx_event_fill_ == FdcanMessageRam::txEventElementCount ? interruptTxEventFifoFull : 0U));
    updateTxEventStatus();
}

void FdcanPeripheral::updateTxFifoStatus() noexcept {
    const std::uint32_t pending = registerValue(txbrp) & tx_buffer_mask;
    const std::uint32_t free = FdcanMessageRam::txFifoElementCount - static_cast<std::uint32_t>(std::popcount(pending));
    if (free != 0U) {
        while ((pending & (1U << tx_put_index_)) != 0U) {
            tx_put_index_ = static_cast<std::uint8_t>((tx_put_index_ + 1U) % FdcanMessageRam::txFifoElementCount);
        }
    }
    if (pending == 0U) tx_get_index_ = tx_put_index_;
    else while ((pending & (1U << tx_get_index_)) == 0U) {
        tx_get_index_ = static_cast<std::uint8_t>((tx_get_index_ + 1U) % FdcanMessageRam::txFifoElementCount);
    }
    std::uint32_t status = static_cast<std::uint32_t>(tx_put_index_) << 16U;
    if ((registerValue(txbc) & (1U << 24U)) == 0U) status |= free | (static_cast<std::uint32_t>(tx_get_index_) << 8U);
    if (free == 0U) status |= tx_fifo_full;
    setRegister(txfqs, status);
}

std::uint32_t FdcanPeripheral::psrValue() const noexcept {
    std::uint32_t activity = psr_activity_idle;
    if (controller_mode_ == ControllerMode::initialization
        || controller_mode_ == ControllerMode::sleep || bus_off_) activity = 0U;
    else if ((registerValue(txbrp) & tx_buffer_mask) != 0U) activity = psr_activity_tx;

    std::uint32_t s = (last_error_code_ & psr_lec_mask) | (activity & psr_activity_mask)
        | ((psr_dlec_ & 0x7U) << 8U)
        | (error_passive_ ? (1U << 5U) : 0U) | (error_warning_ ? (1U << 6U) : 0U) | (bus_off_ ? (1U << 7U) : 0U)
        | (psr_resi_ ? psr_resi : 0U) | (psr_rbrs_ ? psr_rbrs : 0U)
        | (psr_rfdf_ ? psr_rfdf : 0U) | (psr_pxe_ ? psr_pxe : 0U);
    if ((registerValue(dbtp) & (1U << 23U)) != 0U) s |= (registerValue(tdcr) & 0x7fU) << 16U;
    return s;
}

void FdcanPeripheral::updateErrorStatus() {
    const bool nw = tec_ >= error_warning_threshold || rec_ >= error_warning_threshold;
    const bool np = tec_ >= error_passive_threshold || rec_ >= error_passive_threshold || bus_off_;
    const std::uint32_t flags = (nw != error_warning_ ? interruptErrorWarning : 0U)
        | (np != error_passive_ ? interruptErrorPassive : 0U);
    error_warning_ = nw;
    error_passive_ = np;
    setRegister(psr, psrValue());
    setRegister(ecr, std::min<std::uint32_t>(tec_, 0xffU) | (std::min<std::uint32_t>(rec_, 0xffU) << 8U));
    if (flags != 0U) setInterruptFlags(flags);
}

bool FdcanPeripheral::handleBusError(const devices::VirtualCanBus::BusError error) {
    if (error != devices::VirtualCanBus::BusError::no_acknowledgement || bus_off_) return false;
    last_error_code_ = last_error_ack;
    addTransmitError(8U);
    updateErrorStatus();
    setInterruptFlags(interruptProtocolArbitrationError);
    if (tec_ >= bus_off_threshold) { enterBusOff(currentTime()); return false; }
    return (registerValue(cccr) & cccrDar) == 0U;
}

void FdcanPeripheral::enterBusOff(const sim::SimTimeNs) {
    bus_off_ = true;
    tec_ = std::max<std::uint32_t>(tec_, bus_off_threshold);
    last_error_code_ = last_error_ack;
    controller_mode_ = ControllerMode::bus_off;
    setRegister(cccr, registerValue(cccr) | cccrInit);
    setRegister(txbrp, 0U);
    for (auto& s : tx_buffer_state_) if (s == TxBufferState::pending) s = TxBufferState::idle;
    updateTxFifoStatus();
    setInterruptFlags(interruptBusOff);
    updateErrorStatus();
    cancelBusOffRecovery();
}

void FdcanPeripheral::scheduleBusOffRecovery(const sim::SimTimeNs now) {
    sim::EventLoop* const loop = eventLoop();
    if (loop == nullptr) return;
    if (recovery_event_ != 0U) static_cast<void>(loop->cancel(recovery_event_));
    const std::uint64_t gen = ++recovery_generation_;
    recovery_deadline_ = now + std::max<std::uint64_t>(nominalBitTimeNs() * 11U * bus_off_recovery_bus_idle_count, 1U);
    recovery_event_ = loop->scheduleAt(*recovery_deadline_, [this, gen]() { finishBusOffRecovery(gen); });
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
    tec_ = rec_ = 0U;
    last_error_code_ = last_error_none;
    controller_mode_ = (registerValue(cccr) & cccrInit) != 0U
        ? ControllerMode::initialization : ControllerMode::normal;
    setInterruptFlags(interruptBusOff);
    updateErrorStatus();
}

void FdcanPeripheral::setInterruptFlags(const std::uint32_t flags) {
    const std::uint32_t raised = flags & interrupt_mask;
    setRegister(ir, registerValue(ir) | raised);
    const std::uint32_t enabled = raised & registerValue(ie);
    const std::uint32_t sels = registerValue(ils);
    for (std::uint32_t g = 0U; g < interrupt_groups.size(); ++g) {
        if ((enabled & interrupt_groups[g]) != 0U) interrupt_line_asserted_[(sels & (1U << g)) == 0U ? 0U : 1U] = false;
    }
    updateInterruptLines();
}

bool FdcanPeripheral::interruptLinePending(const std::uint32_t line) const noexcept {
    if (line > 1U || (registerValue(ile) & (1U << line)) == 0U) return false;
    const std::uint32_t pending = registerValue(ir) & registerValue(ie) & interrupt_mask;
    const std::uint32_t sels = registerValue(ils);
    for (std::uint32_t g = 0U; g < interrupt_groups.size(); ++g) {
        if ((((sels & (1U << g)) == 0U) ? 0U : 1U) == line && (pending & interrupt_groups[g]) != 0U) return true;
    }
    return false;
}

void FdcanPeripheral::updateInterruptLines() {
    for (std::uint32_t line = 0U; line < interrupt_line_asserted_.size(); ++line) {
        const bool pending = interruptLinePending(line);
        setInterruptLevel(line, pending);
        if (!pending) { interrupt_line_asserted_[line] = false; continue; }
        if (interrupt_line_asserted_[line]) continue;
        interrupt_line_asserted_[line] = true;
        if (interrupt_callback_) interrupt_callback_(line);
        if (line_interrupt_callbacks_[line]) line_interrupt_callbacks_[line]();
    }
}

std::uint32_t FdcanPeripheral::loadRegister(const std::uint32_t word_offset, const mem::AccessContext&) {
    switch (word_offset) {
    case rxf0s: updateRxFifoStatus(rx_fifo0_, rxf0s); break;
    case rxf1s: updateRxFifoStatus(rx_fifo1_, rxf1s); break;
    case txfqs: updateTxFifoStatus(); break;
    case txefs: updateTxEventStatus(); break;
    case hpms: return hpms_;
    case psr: {
        const std::uint32_t val = psrValue();
        last_error_code_ = last_error_no_change;
        psr_dlec_ = 7U;
        psr_rfdf_ = psr_rbrs_ = psr_resi_ = psr_pxe_ = false;
        setRegister(psr, psrValue());
        return val;
    }
    case txbar: case rxf0a: case rxf1a: case txbcr: case txefa: return 0U;
    default: break;
    }
    return registerValue(word_offset);
}

void FdcanPeripheral::storeRegister(const std::uint32_t word_offset, const std::uint32_t previous,
                                    const std::uint32_t value, const std::uint32_t write_mask,
                                    const mem::AccessContext&) {
    const bool cce_open = (registerValue(cccr) & (cccrInit | cccrCce)) == (cccrInit | cccrCce);
    switch (word_offset) {
    case cccr: applyControllerControl(previous, value); break;
    case ir: {
        const std::uint32_t cleared = value & write_mask & interrupt_mask;
        setRegister(ir, previous & ~cleared);
        if ((cleared & interruptRxFifo0Lost) != 0U) { rx_fifo0_.lost = false; updateRxFifoStatus(rx_fifo0_, rxf0s); }
        if ((cleared & interruptRxFifo1Lost) != 0U) { rx_fifo1_.lost = false; updateRxFifoStatus(rx_fifo1_, rxf1s); }
        if ((cleared & interruptTxEventFifoLost) != 0U) { tx_event_lost_ = false; updateTxEventStatus(); }
        updateInterruptLines();
        break;
    }
    case ie: setRegister(ie, value & interrupt_mask); updateInterruptLines(); break;
    case ils: setRegister(ils, value & 0x7fU); updateInterruptLines(); break;
    case ile: setRegister(ile, value & 0x3U); updateInterruptLines(); break;
    case nbtp: case dbtp:
        if (!cce_open) { setRegister(word_offset, previous); return; }
        if (!decodeTiming(value, clock_hz_, word_offset == dbtp)) {
            setRegister(word_offset, previous);
            setInterruptFlags(interruptProtocolArbitrationError);
            return;
        }
        setRegister(word_offset, value);
        break;
    case xidam: setRegister(word_offset, cce_open ? (value & 0x1fffffffU) : previous); break;
    case rxf0a: case rxf1a: {
        RxFifoState& fifo = word_offset == rxf1a ? rx_fifo1_ : rx_fifo0_;
        acknowledgeRxFifo(fifo, value & 0x7U);
        updateRxFifoStatus(fifo, word_offset == rxf1a ? rxf1s : rxf0s);
        setRegister(word_offset, 0U);
        break;
    }
    case txefa: acknowledgeTxEvent(value & 0x7U); setRegister(txefa, 0U); break;
    case txbar: {
        const std::uint32_t requests = value & write_mask & tx_buffer_mask;
        setRegister(txbar, 0U);
        if (!operational()) return;
        std::array<std::uint32_t, FdcanMessageRam::txFifoElementCount> order{};
        std::size_t count = 0U;
        for (std::uint32_t buf = 0U; buf < FdcanMessageRam::txFifoElementCount; ++buf) {
            if ((requests & (1U << buf)) != 0U && tx_buffer_state_[buf] != TxBufferState::pending) order[count++] = buf;
        }
        const auto key = [this](const std::uint32_t idx) {
            const std::uint32_t off = FdcanMessageRam::txFifoOffset + idx * FdcanMessageRam::txFifoElementSize;
            const std::uint32_t w0 = message_ram_.loadWord(instance_index_, off);
            const std::uint32_t w1 = message_ram_.loadWord(instance_index_, off + 4U);
            const bool ext = (w0 & (1U << 30U)) != 0U;
            return std::tuple{ext ? (w0 & 0x1fffffffU) : ((w0 >> 18U) & 0x7ffU),
                              ext, (w0 & (1U << 29U)) != 0U, (w1 & (1U << 21U)) != 0U};
        };
        std::stable_sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(count),
                         [&](const std::uint32_t a, const std::uint32_t b) { return key(a) < key(b); });
        for (std::size_t i = 0U; i < count; ++i) {
            const std::uint32_t buf = order[i], bit = 1U << buf, pending = registerValue(txbrp);
            if (pending == 0U) tx_get_index_ = static_cast<std::uint8_t>(buf);
            setRegister(txbrp, pending | bit);
            setTxBufferState(buf, TxBufferState::pending);
            tx_put_index_ = static_cast<std::uint8_t>((buf + 1U) % FdcanMessageRam::txFifoElementCount);
            updateTxFifoStatus();
            setRegister(txbto, registerValue(txbto) & ~bit);
            setRegister(txbcf, registerValue(txbcf) & ~bit);
            static_cast<void>(transmitBuffer(buf));
        }
        break;
    }
    case txbtie: case txbcie: setRegister(word_offset, value & tx_buffer_mask); break;
    case crel: case endn: case ecr: case psr: case hpms:
    case rxf0s: case rxf1s: case txfqs: case txbrp: case txbto: case txbcf: case txefs:
        setRegister(word_offset, previous);
        break;
    default: break;
    }
}

void FdcanPeripheral::onReset() {
    for (auto& g : tx_generation_) ++g;
    if (bus_ != nullptr && bus_node_id_ != 0U) bus_->cancelSender(bus_node_id_);
    cancelBusOffRecovery();
    rx_fifo0_ = {}; rx_fifo1_ = {};
    tx_get_index_ = tx_put_index_ = tx_event_get_index_ = tx_event_put_index_ = tx_event_fill_ = 0U;
    tx_event_lost_ = false;
    hpms_ = tec_ = rec_ = 0U;
    last_error_code_ = last_error_no_change;
    error_warning_ = error_passive_ = bus_off_ = false;
    psr_rfdf_ = psr_rbrs_ = psr_resi_ = psr_pxe_ = false;
    psr_dlec_ = 7U;
    controller_mode_ = ControllerMode::initialization;
    tx_buffer_state_.fill(TxBufferState::idle);
    tx_message_marker_.fill(0U);
    tx_event_enabled_.fill(false);
    tx_esi_.fill(false);
    tx_start_time_.fill(0U);
    interrupt_line_asserted_.reset();
    setRegister(cccr, cccrInit);
    for (const std::uint32_t reg : {ir, rxf0a, rxf1a, txbrp, txbar, txbto, txbcr, txbcf, txbcie, txefa, hpms}) {
        setRegister(reg, 0U);
    }
    updateRxFifoStatus(rx_fifo0_, rxf0s);
    updateRxFifoStatus(rx_fifo1_, rxf1s);
    updateTxFifoStatus();
    updateTxEventStatus();
    updateErrorStatus();
}

} // namespace fil::stm32g4
