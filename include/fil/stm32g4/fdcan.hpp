#pragma once

/** @file fdcan.hpp
 *  @brief STM32G4 FDCAN controller and shared message-RAM models.
 */

#include "fil/devices/can_bus.hpp"
#include "fil/stm32g4/peripheral.hpp"

#include <array>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

namespace fil::stm32g4 {

class FdcanPeripheral;

/**
 * @brief CPU-visible message RAM shared by all three STM32G4 FDCAN cores.
 *
 * STM32G4 hardware assigns one fixed 0x350-byte slice per core. Unlike the
 * configurable message-RAM layout used by some other M_CAN integrations, the
 * G4 register block exposes no SIDFC, XIDFC, RXF0C, RXESC, or TXESC registers;
 * its official HAL uses these same fixed offsets, counts, and 64-byte element
 * sizes. RXGFC still selects how many of the reserved standard and extended
 * filter slots are active. Element sizes include their two header words.
 */
class FdcanMessageRam final : public mem::MmioDevice {
public:
    static constexpr std::uint32_t baseAddress = 0x4000a400U;
    static constexpr std::uint32_t controllerCount = 3U;
    static constexpr std::uint32_t controllerStride = 0x350U;
    static constexpr std::uint32_t sizeBytes = controllerCount * controllerStride;

    static constexpr std::uint32_t standardFilterOffset = 0x000U;
    static constexpr std::uint32_t standardFilterCount = 28U;
    static constexpr std::uint32_t standardFilterElementSize = 4U;
    static constexpr std::uint32_t extendedFilterOffset = 0x070U;
    static constexpr std::uint32_t extendedFilterCount = 8U;
    static constexpr std::uint32_t extendedFilterElementSize = 8U;
    static constexpr std::uint32_t rxFifo0Offset = 0x0b0U;
    static constexpr std::uint32_t rxFifoElementCount = 3U;
    static constexpr std::uint32_t rxFifoElementSize = 72U;
    static constexpr std::uint32_t rxFifo1Offset = 0x188U;
    static constexpr std::uint32_t txEventFifoOffset = 0x260U;
    static constexpr std::uint32_t txEventElementCount = 3U;
    static constexpr std::uint32_t txEventElementSize = 8U;
    static constexpr std::uint32_t txFifoOffset = 0x278U;
    static constexpr std::uint32_t txFifoElementCount = 3U;
    static constexpr std::uint32_t txFifoElementSize = 72U;

    explicit FdcanMessageRam(std::string name = "FDCAN message RAM");

    [[nodiscard]] mem::MemoryResult<std::uint64_t> read(std::uint32_t offset, mem::AccessSize size,
                                                        const mem::AccessContext& context) override;

    [[nodiscard]] mem::MemoryResult<std::uint64_t>
    write(std::uint32_t offset, mem::AccessSize size, std::uint64_t value,
          const mem::AccessContext& context) override;

    [[nodiscard]] std::string_view name() const noexcept override { return name_; }

    /** @brief Clears all three controller slices. */
    void reset() noexcept;

    /** @brief Reads one little-endian word from a zero-based controller slice. */
    [[nodiscard]] std::uint32_t loadWord(std::uint32_t controller_index,
                                         std::uint32_t controller_offset) const noexcept;

    /** @brief Writes one little-endian word in a zero-based controller slice. */
    void storeWord(std::uint32_t controller_index, std::uint32_t controller_offset,
                   std::uint32_t value) noexcept;

private:
    friend class FdcanPeripheral;

    [[nodiscard]] mem::BusFault fault(std::uint32_t offset, mem::AccessSize size,
                                      const mem::AccessContext& context, std::string message) const;
    [[nodiscard]] static std::optional<std::uint32_t>
    absoluteOffset(std::uint32_t controller_index, std::uint32_t controller_offset,
                   std::uint32_t width) noexcept;
    void clearRange(std::uint32_t controller_index, std::uint32_t offset,
                    std::uint32_t size) noexcept;

    std::string name_;
    std::array<std::uint8_t, sizeBytes> bytes_{};
};

static_assert(FdcanMessageRam::standardFilterOffset
                  + FdcanMessageRam::standardFilterCount
                        * FdcanMessageRam::standardFilterElementSize
              == FdcanMessageRam::extendedFilterOffset);
static_assert(FdcanMessageRam::extendedFilterOffset
                  + FdcanMessageRam::extendedFilterCount
                        * FdcanMessageRam::extendedFilterElementSize
              == FdcanMessageRam::rxFifo0Offset);
static_assert(FdcanMessageRam::rxFifo0Offset
                  + FdcanMessageRam::rxFifoElementCount
                        * FdcanMessageRam::rxFifoElementSize
              == FdcanMessageRam::rxFifo1Offset);
static_assert(FdcanMessageRam::rxFifo1Offset
                  + FdcanMessageRam::rxFifoElementCount
                        * FdcanMessageRam::rxFifoElementSize
              == FdcanMessageRam::txEventFifoOffset);
static_assert(FdcanMessageRam::txEventFifoOffset
                  + FdcanMessageRam::txEventElementCount
                        * FdcanMessageRam::txEventElementSize
              == FdcanMessageRam::txFifoOffset);
static_assert(FdcanMessageRam::txFifoOffset
                  + FdcanMessageRam::txFifoElementCount
                        * FdcanMessageRam::txFifoElementSize
              == FdcanMessageRam::controllerStride);

/** @brief Register-level model of one of the three STM32G4 FDCAN cores. */
class FdcanPeripheral final : public RegisterPeripheral {
public:
    [[nodiscard]] mem::MmioDomain domain(
        std::uint32_t offset, mem::AccessSize size
    ) const noexcept override {
        static_cast<void>(offset);
        static_cast<void>(size);
        return mem::MmioDomain::shared;
    }

    enum class Instance : std::uint32_t {
        fdcan1 = 1U,
        fdcan2 = 2U,
        fdcan3 = 3U,
    };

    using InterruptCallback = std::function<void(std::uint32_t line)>;
    using LineInterruptCallback = std::function<void()>;

    static constexpr std::uint32_t registerBlockSize = 0x100U;
    static constexpr std::array<std::uint32_t, 3> baseAddresses{
        0x40006400U,
        0x40006800U,
        0x40006c00U,
    };

    static constexpr std::uint32_t cccrOffset = 0x018U;
    static constexpr std::uint32_t nbtpOffset = 0x01cU;
    static constexpr std::uint32_t dbtpOffset = 0x00cU;
    static constexpr std::uint32_t ecrOffset = 0x040U;
    static constexpr std::uint32_t psrOffset = 0x044U;
    static constexpr std::uint32_t tdcrOffset = 0x048U;
    static constexpr std::uint32_t irOffset = 0x050U;
    static constexpr std::uint32_t ieOffset = 0x054U;
    static constexpr std::uint32_t ilsOffset = 0x058U;
    static constexpr std::uint32_t ileOffset = 0x05cU;
    static constexpr std::uint32_t rxgfcOffset = 0x080U;
    static constexpr std::uint32_t xidamOffset = 0x084U;
    static constexpr std::uint32_t hpmsOffset = 0x088U;
    static constexpr std::uint32_t rxf0sOffset = 0x090U;
    static constexpr std::uint32_t rxf0aOffset = 0x094U;
    static constexpr std::uint32_t rxf1sOffset = 0x098U;
    static constexpr std::uint32_t rxf1aOffset = 0x09cU;
    static constexpr std::uint32_t txbcOffset = 0x0c0U;
    static constexpr std::uint32_t txfqsOffset = 0x0c4U;
    static constexpr std::uint32_t txbrpOffset = 0x0c8U;
    static constexpr std::uint32_t txbarOffset = 0x0ccU;
    static constexpr std::uint32_t txbcrOffset = 0x0d0U;
    static constexpr std::uint32_t txbtoOffset = 0x0d4U;
    static constexpr std::uint32_t txbcfOffset = 0x0d8U;
    static constexpr std::uint32_t txbtieOffset = 0x0dcU;
    static constexpr std::uint32_t txbcieOffset = 0x0e0U;
    static constexpr std::uint32_t txefsOffset = 0x0e4U;
    static constexpr std::uint32_t txefaOffset = 0x0e8U;

    static constexpr std::uint32_t cccrInit = 1U << 0U;
    static constexpr std::uint32_t cccrCce = 1U << 1U;
    static constexpr std::uint32_t cccrCsa = 1U << 3U;
    static constexpr std::uint32_t cccrCsr = 1U << 4U;
    static constexpr std::uint32_t cccrDar = 1U << 6U;
    static constexpr std::uint32_t cccrFdoe = 1U << 8U;
    static constexpr std::uint32_t cccrBrse = 1U << 9U;
    static constexpr std::uint32_t interruptRxFifo0New = 1U << 0U;
    static constexpr std::uint32_t interruptRxFifo0Full = 1U << 1U;
    static constexpr std::uint32_t interruptRxFifo0Lost = 1U << 2U;
    static constexpr std::uint32_t interruptRxFifo1New = 1U << 3U;
    static constexpr std::uint32_t interruptRxFifo1Full = 1U << 4U;
    static constexpr std::uint32_t interruptRxFifo1Lost = 1U << 5U;
    static constexpr std::uint32_t interruptHighPriority = 1U << 6U;
    static constexpr std::uint32_t interruptTransmissionComplete = 1U << 7U;
    static constexpr std::uint32_t interruptTransmissionCancellationFinished = 1U << 8U;
    static constexpr std::uint32_t interruptTxEventFifoNew = 1U << 10U;
    static constexpr std::uint32_t interruptTxEventFifoFull = 1U << 11U;
    static constexpr std::uint32_t interruptTxEventFifoLost = 1U << 12U;
    static constexpr std::uint32_t interruptBusOff = 1U << 19U;
    static constexpr std::uint32_t interruptErrorWarning = 1U << 18U;
    static constexpr std::uint32_t interruptErrorPassive = 1U << 17U;
    static constexpr std::uint32_t interruptProtocolArbitrationError = 1U << 21U;
    static constexpr std::uint32_t interruptProtocolDataError = 1U << 22U;

    explicit FdcanPeripheral(Instance instance, FdcanMessageRam& message_ram,
                             sim::EventLoop* event_loop = nullptr,
                             sim::TraceRecorder* trace = nullptr);

    explicit FdcanPeripheral(std::uint32_t instance_number, FdcanMessageRam& message_ram,
                             sim::EventLoop* event_loop = nullptr,
                             sim::TraceRecorder* trace = nullptr);

    FdcanPeripheral(std::string name, std::uint32_t instance_number, FdcanMessageRam& message_ram,
                    sim::EventLoop* event_loop = nullptr, sim::TraceRecorder* trace = nullptr);

    ~FdcanPeripheral() override;

    /** @brief Attaches this core to a deterministic virtual CAN bus. */
    [[nodiscard]] Result<void> attachBus(devices::VirtualCanBus& bus, std::string node_name,
                                         bool loopback = false);

    /** @brief Detaches this core from its current virtual CAN bus. */
    void detachBus() noexcept;

    [[nodiscard]] bool busAttached() const noexcept { return bus_ != nullptr; }
    [[nodiscard]] std::uint32_t instanceNumber() const noexcept { return instance_index_ + 1U; }
    [[nodiscard]] std::uint32_t controllerIndex() const noexcept { return instance_index_; }

    /** @brief Decoded M_CAN nominal/data phase timing. */
    struct BitTiming {
        std::uint32_t prescaler{1};
        std::uint32_t tseg1{1};
        std::uint32_t tseg2{1};
        std::uint32_t sjw{1};
        std::uint32_t bitrate_hz{0};
        std::uint32_t sample_point_permille{0};
    };

    /** @brief Associates the FDCAN kernel clock used to decode bit timing. */
    void setClockHz(std::uint64_t hz) noexcept;
    [[nodiscard]] std::uint64_t clockHz() const noexcept { return clock_hz_; }
    /** @brief Decodes NBTP; returns nullopt when the programmed timing is invalid. */
    [[nodiscard]] std::optional<BitTiming> nominalBitTiming() const noexcept;
    /** @brief Decodes DBTP; returns nullopt when the programmed timing is invalid. */
    [[nodiscard]] std::optional<BitTiming> dataBitTiming() const noexcept;
    /** @brief Nominal bit time in nanoseconds derived from NBTP. */
    [[nodiscard]] std::uint64_t nominalBitTimeNs() const noexcept;

    [[nodiscard]] std::uint32_t transmitErrorCounter() const noexcept { return tec_; }
    [[nodiscard]] std::uint32_t receiveErrorCounter() const noexcept { return rec_; }
    [[nodiscard]] bool errorWarning() const noexcept { return error_warning_; }
    [[nodiscard]] bool errorPassive() const noexcept { return error_passive_; }
    [[nodiscard]] bool busOff() const noexcept { return bus_off_; }
    /** @brief Deadline at which bus-off recovery completes, if scheduled. */
    [[nodiscard]] std::optional<sim::SimTimeNs> busOffRecoveryDeadline() const noexcept;

    /**
     * @brief Optional automatic answer to a received remote request.
     *
     * The callback returns a data frame to transmit, or nullopt to leave the
     * request for firmware. The answer is queued through a free TX buffer so it
     * participates in normal arbitration and TX-event accounting.
     */
    using RemoteResponseCallback =
        std::function<std::optional<devices::CanFrame>(const devices::CanFrame&)>;
    void setRemoteResponseCallback(RemoteResponseCallback callback);

    /** @brief Installs one callback carrying the asserted FDCAN interrupt line (0
     * or 1). */
    void setInterruptCallback(InterruptCallback callback);

    /** @brief Installs a callback for one individual FDCAN interrupt line. */
    void setInterruptLineCallback(std::uint32_t line, LineInterruptCallback callback);

    /** @brief Injects a bus frame through this core's filters and RX FIFO 0. */
    [[nodiscard]] bool receiveFrame(const devices::CanFrame& frame, std::uint64_t time_ns);

    /** @brief Reports whether INIT and clock-stop mode are both inactive. */
    [[nodiscard]] bool operational() const noexcept;

protected:
    [[nodiscard]] std::uint32_t loadRegister(std::uint32_t word_offset,
                                             const mem::AccessContext& context) override;

    void storeRegister(std::uint32_t word_offset, std::uint32_t previous, std::uint32_t value,
                       std::uint32_t write_mask, const mem::AccessContext& context) override;

    void onReset() override;

private:
    enum class RxDestination : std::uint8_t { reject, fifo0, fifo1 };

    struct FilterDecision {
        bool accepted{false};
        bool non_matching{true};
        bool priority_only{false};
        std::uint8_t index{0x7fU};
        RxDestination destination{RxDestination::fifo0};
        bool high_priority{false};
    };

    /** @brief Independent RX FIFO put/get/fill/lost bookkeeping. */
    struct RxFifoState {
        std::uint8_t fill{0};
        std::uint8_t get{0};
        std::uint8_t put{0};
        bool lost{false};
    };

    /** @brief Explicit M_CAN controller mode driven by CCCR.INIT/CSR. */
    enum class ControllerMode : std::uint8_t {
        initialization, ///< INIT set and clock-stop not requested.
        normal,         ///< INIT and CSR clear; frames may be received and transmitted.
        sleep,          ///< Clock-stop requested (CSR, with INIT and CSA set).
        bus_off,        ///< Transmitter is off the bus until recovery completes.
    };
    /** @brief Explicit per-TX-buffer lifecycle. */
    enum class TxBufferState : std::uint8_t {
        idle,     ///< Free or canceled; absent from TXBRP and TXBTO.
        pending,  ///< Requested and awaiting bus completion; TXBRP set.
        complete, ///< Transmitted successfully; TXBTO set.
    };

    [[nodiscard]] FilterDecision filter(const devices::CanFrame& frame) const noexcept;
    /** @brief Applies a CCCR write and its INIT/CSR/CCE side effects. */
    void applyControllerControl(std::uint32_t previous, std::uint32_t value);
    /** @brief Updates one TX buffer's explicit lifecycle state. */
    void setTxBufferState(std::uint32_t buffer_index, TxBufferState state) noexcept;
    [[nodiscard]] bool transmitBuffer(std::uint32_t buffer_index);
    void completeTransmission(std::uint32_t buffer_index, std::uint64_t generation,
                              const devices::CanFrame& frame, sim::SimTimeNs time_ns);
    bool failTransmission(std::uint32_t buffer_index, std::uint64_t generation,
                          bool cancellation = false);
    bool queueTransmission(const devices::CanFrame& frame);
    void acknowledgeRxFifo(RxFifoState& fifo, std::uint32_t acknowledged_index);
    bool receiveInto(RxFifoState& fifo, std::uint32_t element_offset,
                     const devices::CanFrame& frame, std::uint64_t time_ns,
                     const FilterDecision& decision);
    void updateRxFifoStatus(RxFifoState& fifo, std::uint32_t status_offset) noexcept;
    void pushTxEvent(std::uint32_t buffer_index, const devices::CanFrame& frame,
                     sim::SimTimeNs time_ns);
    void updateTxEventStatus() noexcept;
    void acknowledgeTxEvent(std::uint32_t acknowledged_index);
    void updateTxFifoStatus() noexcept;
    /** @brief Updates ECR/PSR and raises warning/passive/bus-off interrupts. */
    void updateErrorStatus();
    [[nodiscard]] std::uint32_t psrValue() const noexcept;
    void addTransmitError(std::uint32_t amount);
    void addReceiveError(std::uint32_t amount);
    /** @brief Bus wire-error hook; returns true when the frame should be retried. */
    bool handleBusError(devices::VirtualCanBus::BusError error);
    void enterBusOff(sim::SimTimeNs now);
    void scheduleBusOffRecovery(sim::SimTimeNs now);
    void cancelBusOffRecovery() noexcept;
    void finishBusOffRecovery(std::uint64_t generation);
    [[nodiscard]] static bool validBitTiming(const BitTiming& timing) noexcept;
    void setInterruptFlags(std::uint32_t flags);
    void updateInterruptLines();
    [[nodiscard]] bool interruptLinePending(std::uint32_t line) const noexcept;

    FdcanMessageRam& message_ram_;
    std::uint32_t instance_index_{0};
    devices::VirtualCanBus* bus_{nullptr};
    devices::VirtualCanBus::NodeId bus_node_id_{0};
    ControllerMode controller_mode_{ControllerMode::initialization};
    RxFifoState rx_fifo0_;
    RxFifoState rx_fifo1_;
    std::uint8_t tx_get_index_{0};
    std::uint8_t tx_put_index_{0};
    std::uint8_t tx_event_get_index_{0};
    std::uint8_t tx_event_put_index_{0};
    std::uint8_t tx_event_fill_{0};
    bool tx_event_lost_{false};
    std::uint32_t hpms_{0};
    std::array<TxBufferState, FdcanMessageRam::txFifoElementCount> tx_buffer_state_{};
    std::array<std::uint64_t, FdcanMessageRam::txFifoElementCount> tx_generation_{};
    std::array<std::uint8_t, FdcanMessageRam::txFifoElementCount> tx_message_marker_{};
    std::array<bool, FdcanMessageRam::txFifoElementCount> tx_event_enabled_{};
    std::array<bool, FdcanMessageRam::txFifoElementCount> tx_esi_{};
    std::array<sim::SimTimeNs, FdcanMessageRam::txFifoElementCount> tx_start_time_{};
    std::uint64_t clock_hz_{170'000'000U};
    std::uint32_t tec_{0};
    std::uint32_t rec_{0};
    std::uint32_t last_error_code_{0};
    bool error_warning_{false};
    bool error_passive_{false};
    bool bus_off_{false};
    bool psr_rfdf_{false};
    bool psr_rbrs_{false};
    bool psr_resi_{false};
    bool psr_pxe_{false};
    std::uint32_t psr_dlec_{7U};
    std::uint64_t recovery_generation_{0};
    sim::EventId recovery_event_{0};
    std::optional<sim::SimTimeNs> recovery_deadline_;
    RemoteResponseCallback remote_response_;
    InterruptCallback interrupt_callback_;
    std::array<LineInterruptCallback, 2> line_interrupt_callbacks_{};
    std::bitset<2U> interrupt_line_asserted_{};
};

using FdcanController = FdcanPeripheral;
using FdcanMessageRamDevice = FdcanMessageRam;

} // namespace fil::stm32g4
