#include "fil/stm32g4/fdcan.hpp"
#include "fil/mem/memory_bus.hpp"
#include "fil/sim/event_loop.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>
#include <algorithm>

// Spec-backed conformance rewrite for the STM32G4 FDCAN model.
//
// Sources: RM0440 Rev 9 chapter 44 (FDCAN, §44.3 message RAM and elements,
// §44.4 registers) and ISO 11898-1 as documented by the Bosch M_CAN manual.
// The G4 FDCAN uses the reduced fixed message-RAM layout: 3 controllers,
// 0x350 bytes each, with the section offsets in RM0440 §44.3.6.
// Conflicts are recorded in CONFLICTS.md.

namespace {

constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

std::uint32_t readWord(fil::mem::MmioDevice& device, const std::uint32_t offset) {
    auto result = device.read(offset, fil::mem::AccessSize::word, {});
    EXPECT_TRUE(result.hasValue()) << "reads FDCAN word";
    return result ? static_cast<std::uint32_t>(result.value()) : 0U;
}

void writeWord(fil::mem::MmioDevice& device, const std::uint32_t offset,
               const std::uint32_t value) {
    EXPECT_TRUE(device.write(offset, fil::mem::AccessSize::word, value, {}).hasValue())
        << "writes FDCAN word";
}

// Spec: RM0440 §44.4.6 CCCR: INIT bit0, CCE bit1, CSA bit3, CSR bit4.
// Reset leaves INIT=1; a clock-stop request sets INIT then CSA; CCE is only
// writable in INIT and is cleared when INIT is cleared.
TEST(FdcanTest, ModelsClockStopAndInitTransitions) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(3U, ram);

    EXPECT_TRUE(readWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset) ==
                fil::stm32g4::FdcanPeripheral::cccrInit)
        << "FDCAN resets in initialization mode";

    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    EXPECT_TRUE(controller.operational()) << "clearing INIT starts the FDCAN core";

    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset,
              fil::stm32g4::FdcanPeripheral::cccrCsr);
    const std::uint32_t stopped = readWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset);
    EXPECT_TRUE((stopped & (fil::stm32g4::FdcanPeripheral::cccrCsr |
                               fil::stm32g4::FdcanPeripheral::cccrCsa |
                               fil::stm32g4::FdcanPeripheral::cccrInit)) ==
                (fil::stm32g4::FdcanPeripheral::cccrCsr | fil::stm32g4::FdcanPeripheral::cccrCsa |
                    fil::stm32g4::FdcanPeripheral::cccrInit))
        << "clock-stop request immediately acknowledges and enters INIT";

    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset,
              stopped & ~fil::stm32g4::FdcanPeripheral::cccrCsr);
    const std::uint32_t awakened = readWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset);
    EXPECT_TRUE((awakened & fil::stm32g4::FdcanPeripheral::cccrCsa) == 0U &&
                (awakened & fil::stm32g4::FdcanPeripheral::cccrInit) != 0U)
        << "clearing CSR clears CSA but leaves the core in INIT";

    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset,
              fil::stm32g4::FdcanPeripheral::cccrInit | fil::stm32g4::FdcanPeripheral::cccrCce);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    EXPECT_TRUE((readWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset) &
                    fil::stm32g4::FdcanPeripheral::cccrCce) == 0U)
        << "leaving INIT automatically clears CCE";
}

// Spec: RM0440 §44.3.6: 0x350-byte slice per controller; fixed section
// offsets 0x0000 (std filters), 0x0070 (ext filters), 0x00B0 (RXFIFO0),
// 0x0188 (RXFIFO1), 0x0260 (TX event FIFO), 0x0278 (TX buffers).
// MODEL CONTRACT: exposing the RAM through the peripheral MMIO window.
TEST(FdcanTest, ExposesSharedMessageRamAsMmio) {
    fil::stm32g4::FdcanMessageRam ram;
    const std::uint32_t second_slice_word = fil::stm32g4::FdcanMessageRam::controllerStride +
                                            fil::stm32g4::FdcanMessageRam::txFifoOffset + 8U;
    writeWord(ram, second_slice_word, 0xa1b2c3d4U);
    EXPECT_TRUE(readWord(ram, second_slice_word) == 0xa1b2c3d4U)
        << "message RAM MMIO preserves little-endian controller-slice data";
    EXPECT_TRUE(ram.loadWord(1U, fil::stm32g4::FdcanMessageRam::txFifoOffset + 8U) == 0xa1b2c3d4U)
        << "message RAM MMIO and controller view share storage";
    EXPECT_TRUE(!ram.read(fil::stm32g4::FdcanMessageRam::sizeBytes, fil::mem::AccessSize::word, {}))
        << "message RAM faults accesses beyond all three slices";
}

// Spec: RM0440 §44.3.7-9 Tx/Rx element layout (standard ID <<18, RTR bit29,
// DLC bits 19:16, data at word 2), §44.4.15-18 IR/IE/ILS/ILE, §44.4.22-25
// RXF0S/RXF0A, §44.4.27-31 TXFQS/TXBRP/TXBTO. MODEL CONTRACT: zero-time bus.
TEST(FdcanTest, TransmitsAndReceivesThroughMessageRam) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("vehicle");
    fil::stm32g4::FdcanPeripheral sender(1U, ram);
    fil::stm32g4::FdcanPeripheral receiver(2U, ram);
    EXPECT_TRUE(sender.attachBus(bus, "sender").hasValue()) << "attaches FDCAN sender";
    EXPECT_TRUE(receiver.attachBus(bus, "receiver").hasValue()) << "attaches FDCAN receiver";

    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    writeWord(receiver, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);

    std::vector<std::uint32_t> sender_interrupts;
    std::vector<std::uint32_t> receiver_interrupts;
    sender.setInterruptCallback(
        [&](const std::uint32_t line) { sender_interrupts.push_back(line); });
    receiver.setInterruptCallback(
        [&](const std::uint32_t line) { receiver_interrupts.push_back(line); });

    writeWord(receiver, fil::stm32g4::FdcanPeripheral::ieOffset,
              fil::stm32g4::FdcanPeripheral::interruptRxFifo0New);
    writeWord(receiver, fil::stm32g4::FdcanPeripheral::ileOffset, 1U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::ieOffset,
              fil::stm32g4::FdcanPeripheral::interruptTransmissionComplete);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::ilsOffset, 1U << 2U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::ileOffset, 1U << 1U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbtieOffset, 1U);

    constexpr std::uint32_t identifier = 0x321U;
    const std::uint32_t tx_offset = fil::stm32g4::FdcanMessageRam::txFifoOffset;
    ram.storeWord(0U, tx_offset, identifier << 18U);
    ram.storeWord(0U, tx_offset + 4U, 4U << 16U);
    ram.storeWord(0U, tx_offset + 8U, 0x44332211U);

    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);

    EXPECT_TRUE(receiver_interrupts == std::vector<std::uint32_t>({0U}))
        << "RX FIFO new-message interrupt uses line 0";
    EXPECT_TRUE(sender_interrupts == std::vector<std::uint32_t>({1U}))
        << "TX-complete interrupt follows ILS to line 1";

    const std::uint32_t rx_status = readWord(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset);
    EXPECT_TRUE((rx_status & 0x0fU) == 1U && ((rx_status >> 16U) & 0x3U) == 1U)
        << "RXF0S exposes fill level and next put index";
    const std::uint32_t rx_offset = fil::stm32g4::FdcanMessageRam::rxFifo0Offset;
    EXPECT_TRUE(ram.loadWord(1U, rx_offset) == identifier << 18U)
        << "received standard identifier is encoded in message RAM";
    EXPECT_TRUE(ram.loadWord(1U, rx_offset + 8U) == 0x44332211U)
        << "received payload is copied into message RAM";

    const std::uint32_t tx_status = readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset);
    EXPECT_TRUE((tx_status & 0x7U) == 3U && ((tx_status >> 16U) & 0x3U) == 1U)
        << "completed TX leaves three slots free and advances TFQPI";
    EXPECT_TRUE((readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 1U) != 0U)
        << "TXBTO records the transmitted FIFO element";

    writeWord(receiver, fil::stm32g4::FdcanPeripheral::irOffset,
              fil::stm32g4::FdcanPeripheral::interruptRxFifo0New);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::irOffset,
              fil::stm32g4::FdcanPeripheral::interruptTransmissionComplete);
    EXPECT_TRUE((readWord(receiver, fil::stm32g4::FdcanPeripheral::irOffset) &
                    fil::stm32g4::FdcanPeripheral::interruptRxFifo0New) == 0U &&
                (readWord(sender, fil::stm32g4::FdcanPeripheral::irOffset) &
                    fil::stm32g4::FdcanPeripheral::interruptTransmissionComplete) == 0U)
        << "IR implements write-one-to-clear semantics";

    writeWord(receiver, fil::stm32g4::FdcanPeripheral::rxf0aOffset, 0U);
    EXPECT_TRUE((readWord(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0x0fU) == 0U)
        << "RXF0A releases the acknowledged FIFO element";
}

// Spec: ISO 11898-1 classic frame duration as computed by the bus model;
// M_CAN keeps TXBRP set until the frame is acknowledged (TXBTO on completion).
// MODEL CONTRACT: timed delivery and reset cancellation semantics.
TEST(FdcanTest, TimedTransmissionDefersCompletionAndResetCancels) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("timed", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 4U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    fil::stm32g4::FdcanPeripheral receiver(2U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    ASSERT_TRUE(receiver.attachBus(bus, "receiver"));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    writeWord(receiver, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset;
    ram.storeWord(0U, offset, 0x123U << 18U);
    ram.storeWord(0U, offset + 4U, 1U << 16U);
    ram.storeWord(0U, offset + 8U, 0x000000a5U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    ram.storeWord(0U, offset + 8U, 0x0000005aU); // TX owns a snapshot after submission.
    EXPECT_EQ(readWord(sender, 0x0c8U) & 1U, 1U); // TXBRP remains set
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 1U, 0U);
    EXPECT_EQ(readWord(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0xfU, 0U);
    fil::devices::CanFrame timed_frame;
    timed_frame.id = 0x123U;
    timed_frame.dlc = 1U;
    timed_frame.data[0] = 0xa5U;
    const auto duration = fil::devices::classicCanDurationNs(timed_frame, 500'000U);
    ASSERT_TRUE(duration);
    static_cast<void>(loop.runDueEvents(duration.value()));
    EXPECT_EQ(readWord(sender, 0x0c8U) & 1U, 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 1U, 1U);
    EXPECT_EQ(readWord(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0xfU, 1U);
    EXPECT_EQ(ram.loadWord(1U, fil::stm32g4::FdcanMessageRam::rxFifo0Offset + 8U) & 0xffU,
              0xa5U);

    sender.reset();
    ram.storeWord(0U, offset, 0x124U << 18U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    sender.reset();
    static_cast<void>(loop.runDueEvents(loop.now() + 1'000'000U));
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 1U, 0U);
    EXPECT_EQ(readWord(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0xfU, 1U);
}

// MODEL CONTRACT (spec-undefined): owner-local scheduling and the shared-bus
// request timestamp are simulator time-model guarantees, not CAN protocol.
TEST(FdcanTest, TimedTransmitUsesAheadOwnerClockForSharedBusRequest) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("timed", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 4U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);

    constexpr fil::sim::EventOwner board_owner = 7U;
    constexpr fil::sim::SimTimeNs board_time = 1'000'000U;
    static_cast<void>(loop.runOwnedEvents(board_owner, board_time));
    const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset;
    ram.storeWord(0U, offset, 0x123U << 18U);
    ram.storeWord(0U, offset + 4U, 1U << 16U);
    ram.storeWord(0U, offset + 8U, 0xa5U);
    {
        auto owner = loop.useOwner(board_owner);
        writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    }

    ASSERT_TRUE(loop.nextScheduledTime(fil::sim::shared_event_owner).has_value());
    EXPECT_EQ(*loop.nextScheduledTime(fil::sim::shared_event_owner), board_time);
    EXPECT_EQ(loop.now(board_owner), board_time);
    EXPECT_EQ(loop.now(), 0U);
}

// Spec: RM0440 §44.4.27 TXFQS (TFFL/TFQPI/TFQF), §44.4.28 TXBRP, §44.4.31
// TXBTO; a second TXBAR for an already-pending buffer has no effect (§44.3.7).
// MODEL CONTRACT: queue admission and duration.
TEST(FdcanTest, TimedTransmitFifoReservesSlotsAndIgnoresPendingRequests) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("timed", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 8U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    std::vector<std::uint8_t> received;
    ASSERT_TRUE(bus.attach("observer", false, [&](const auto& frame, const auto) {
        received.push_back(frame.data[0]);
    }));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);

    for (std::uint32_t buffer = 0U; buffer < 3U; ++buffer) {
        const auto status = readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset);
        ASSERT_EQ((status >> 16U) & 0x3U, buffer);
        const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset
            + buffer * fil::stm32g4::FdcanMessageRam::txFifoElementSize;
        ram.storeWord(0U, offset, 0x123U << 18U);
        ram.storeWord(0U, offset + 4U, 1U << 16U);
        ram.storeWord(0U, offset + 8U, buffer);
        writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U << buffer);
        EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U,
                  2U - buffer);
    }
    EXPECT_NE(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & (1U << 21U), 0U);
    EXPECT_EQ(readWord(sender, 0x0c8U), 0x7U);
    EXPECT_EQ(bus.queuedTransmissions(), 3U);

    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::txFifoOffset + 8U, 0xffU);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 0x7U);
    EXPECT_EQ(bus.queuedTransmissions(), 3U) << "pending requests do not resubmit buffers";

    fil::devices::CanFrame first;
    first.id = 0x123U;
    first.dlc = 1U;
    const auto duration = fil::devices::classicCanDurationNs(first, 500'000U);
    ASSERT_TRUE(duration);
    static_cast<void>(loop.runDueEvents(duration.value()));
    ASSERT_EQ(received, std::vector<std::uint8_t>({0U}));
    const auto status = readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset);
    EXPECT_EQ(status & 0x7U, 1U);
    EXPECT_EQ((status >> 8U) & 0x3U, 1U);
    EXPECT_EQ((status >> 16U) & 0x3U, 0U);
    EXPECT_EQ(status & (1U << 21U), 0U);
    EXPECT_EQ(readWord(sender, 0x0c8U), 0x6U);

    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::txFifoOffset + 8U, 3U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 0U);
    static_cast<void>(loop.runDueEvents(2'000'000U));
    EXPECT_EQ(received, std::vector<std::uint8_t>({0U, 1U, 2U, 3U}));
    EXPECT_EQ(bus.queuedTransmissions(), 0U);
    EXPECT_EQ(readWord(sender, 0x0c8U), 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 3U);
}

// Spec: RM0440 §44.4.26 TXBC.TFQM bit24 selects queue mode; §44.4.27 TXFQS
// FIFO-only fields read zero and TFQF (bit21) reflects pending requests.
TEST(FdcanTest, TimedTransmitQueueReportsOccupiedSlots) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("timed", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 8U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    writeWord(sender, 0x0c0U, 1U << 24U);
    for (std::uint32_t buffer = 0U; buffer < 3U; ++buffer) {
        const auto status = readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset);
        ASSERT_EQ((status >> 16U) & 0x3U, buffer);
        EXPECT_EQ(status & 0x3ffU, 0U) << "FIFO-only fields stay zero in queue mode";
        const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset
            + buffer * fil::stm32g4::FdcanMessageRam::txFifoElementSize;
        ram.storeWord(0U, offset, 0x123U << 18U);
        writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U << buffer);
    }
    EXPECT_NE(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & (1U << 21U), 0U);
    static_cast<void>(loop.runDueEvents(2'000'000U));
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & (1U << 21U), 0U);
    EXPECT_EQ(readWord(sender, 0x0c8U), 0U);
}

// Spec: RM0440 §44.3.9 / ISO 11898-1: classic CAN DLC 9-15 is not a valid
// payload length; an invalid Tx element must not stay pending in TXBRP.
TEST(FdcanTest, InvalidTransmitFrameReleasesOwnership) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral sender(1U, ram);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset;
    ram.storeWord(0U, offset + 4U, 15U << 16U); // Classic CAN cannot use this DLC.
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    EXPECT_EQ(readWord(sender, 0x0c8U), 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 3U);
}

// MODEL CONTRACT (spec-undefined): refusing admission on a zero-capacity
// timed bus is a simulator policy; TXBRP cleanup and IR.PEA are observable.
TEST(FdcanTest, TimedAdmissionFailureClearsTransmitOwnership) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("zero", 0U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 4U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset;
    ram.storeWord(0U, offset, 0x123U << 18U);
    ram.storeWord(0U, offset + 4U, 0U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    EXPECT_EQ(readWord(sender, 0x0c8U) & 1U, 0U);
    // A rejected admission reports IR.PEA (protocol error in arbitration).
    EXPECT_NE(readWord(sender, fil::stm32g4::FdcanPeripheral::irOffset)
              & (1U << 21U), 0U);
    EXPECT_EQ(bus.queuedTransmissions(), 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 3U);
}

// MODEL CONTRACT (spec-undefined): the timed bus' finite admission queue is
// a simulator constraint; TXBRP/TXBTO bookkeeping follows §44.4.28-31.
TEST(FdcanTest, TimedQueueSaturationReleasesOnlyRejectedSlot) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("timed", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 1U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 0x3U);
    EXPECT_EQ(bus.queuedTransmissions(), 1U);
    EXPECT_EQ(readWord(sender, 0x0c8U), 1U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 2U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & (1U << 21U), 0U);
    EXPECT_NE(readWord(sender, fil::stm32g4::FdcanPeripheral::irOffset) & (1U << 21U), 0U)
        << "IR.PEA reports the saturated admission queue";
    static_cast<void>(loop.runDueEvents(1'000'000U));
    EXPECT_EQ(readWord(sender, 0x0c8U), 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 3U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset), 1U);
}

// MODEL CONTRACT (spec-undefined): deferred commands and stale-generation
// rejection are simulator APIs; TXBTO semantics are §44.4.31.
TEST(FdcanTest, DeferredResetAndReuseRejectStaleBufferGeneration) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("deferred");
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    const auto offset = fil::stm32g4::FdcanMessageRam::txFifoOffset;
    fil::devices::DeferredCanOutbox outbox;
    {
      fil::devices::DeferredCanScope scope(outbox, 0U, loop, 0U);
      ram.storeWord(0U, offset, 0x123U << 18U);
      writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
      sender.reset();
      writeWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
      ram.storeWord(0U, offset, 0x456U << 18U);
      writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    }
    std::stable_sort(outbox.begin(), outbox.end(),
                     [](const auto &a, const auto &b) {
                       return a.lane_sequence < b.lane_sequence;
                     });
    for (auto &command : outbox)
      static_cast<void>(command.replay());
    EXPECT_EQ(readWord(sender, 0x0c8U) & 1U, 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 1U,
              1U);
}

// Spec: RM0440 §44.4.22 RXF0S.RF0L bit25 and IR.RF0L bit2 report a lost
// message when FIFO0 is full and overwrite is disabled.
// MODEL CONTRACT: the "can_rx_drop" trace record schema.
TEST(FdcanTest, TracesBoundedReceiveFifoDrops) {
  fil::sim::TraceRecorder trace;
  fil::stm32g4::FdcanMessageRam ram;
  fil::stm32g4::FdcanPeripheral controller(1U, ram, nullptr, &trace);
  writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
  fil::devices::CanFrame frame;
  frame.id = 0x123U;
  for (std::uint64_t time = 0; time < 4U; ++time) {
    static_cast<void>(controller.receiveFrame(frame, time));
  }
  const auto dropped = std::count_if(
      trace.records().begin(), trace.records().end(),
      [](const auto &record) { return record.type == "can_rx_drop"; });
  EXPECT_EQ(dropped, 1U);
}

// Spec: RM0440 §44.3.11 standard filter element (SFT 31:30, SFEC 29:27,
// SFID1 26:16, SFID2 10:0), §44.4.19 RXGFC LSS[4:0] and ANFS[1:0]
// (10 = reject non-matching standard frames).
TEST(FdcanTest, FiltersAgainstThePerMessageRamLists) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(1U, ram);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);

    constexpr std::uint32_t accepted_identifier = 0x456U;
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset,
                  (2U << 30U) | (1U << 27U) | (accepted_identifier << 16U) | 0x7ffU);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxgfcOffset,
              (1U << 16U) | (2U << 4U) | (2U << 2U));

    fil::devices::CanFrame rejected;
    rejected.id = 0x123U;
    rejected.dlc = 1U;
    EXPECT_TRUE(!controller.receiveFrame(rejected, 10U))
        << "non-matching standard identifier is rejected by RXGFC";

    fil::devices::CanFrame accepted = rejected;
    accepted.id = accepted_identifier;
    EXPECT_TRUE(controller.receiveFrame(accepted, 11U))
        << "classic-mask standard filter accepts its configured identifier";
    EXPECT_TRUE((readWord(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0x0fU) == 1U)
        << "accepted filtered frame occupies RX FIFO 0";
}

// Spec: RM0440 §44.4.15-18: IR flags are gated by IE, steered by ILS groups
// (RXFIFO0 bit0, RXFIFO1 bit1, SMSG bit2, TFERR bit3, MISC bit4, BERR bit5,
// PERR bit6), and enabled per line by ILE.EINT0/EINT1.
TEST(FdcanTest, GatesPendingEventsThroughInterruptRegisters) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(2U, ram);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);

    std::vector<std::uint32_t> interrupts;
    controller.setInterruptCallback([&](const std::uint32_t line) { interrupts.push_back(line); });

    fil::devices::CanFrame frame;
    frame.id = 0x55U;
    frame.dlc = 1U;
    frame.data[0] = 0xaaU;
    EXPECT_TRUE(controller.receiveFrame(frame, 1U))
        << "receives a frame while interrupt output is disabled";
    EXPECT_TRUE(interrupts.empty()) << "IR alone does not bypass IE and ILE";

    writeWord(controller, fil::stm32g4::FdcanPeripheral::ieOffset,
              fil::stm32g4::FdcanPeripheral::interruptRxFifo0New);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::ilsOffset, 1U);
    EXPECT_TRUE(interrupts.empty()) << "disabled line suppresses an enabled pending event";
    writeWord(controller, fil::stm32g4::FdcanPeripheral::ileOffset, 1U << 1U);
    EXPECT_TRUE(interrupts == std::vector<std::uint32_t>({1U}))
        << "enabling ILE asserts the ILS-selected line for a pending event";
}

// Spec: RM0440 §44.3.11 range filter (SFT=00), §44.4.19 RXGFC LSS/ANFS/
// F0OM bit9, §44.4.22-23 RXF0S/RXF0A (fill, get/put index, RF0L bit25).
TEST(FdcanTest, FdcanStandardRangeFifoFullAndAck) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral can(1U, ram);
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::cccrOffset, fil::mem::AccessSize::word, 0U, write_context));
    // Standard range filter (type 0/action FIFO0), identifiers [0x120, 0x12f].
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset,
                  (1U << 27U) | (0x120U << 16U) | 0x12fU);
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::rxgfcOffset, fil::mem::AccessSize::word, (1U << 16U) | (2U << 4U), write_context));
    fil::devices::CanFrame frame;
    frame.id = 0x128U; frame.fd = true; frame.dlc = 9U;
    for (std::uint32_t i = 0; i < 12U; ++i) frame.data[i] = static_cast<std::uint8_t>(i + 1U);
    ASSERT_TRUE(can.receiveFrame(frame, 1U));
    EXPECT_EQ(ram.loadWord(0U, fil::stm32g4::FdcanMessageRam::rxFifo0Offset + 8U), 0x04030201U);
    EXPECT_EQ(ram.loadWord(0U, fil::stm32g4::FdcanMessageRam::rxFifo0Offset + 12U), 0x08070605U);
    frame.id = 0x130U;
    EXPECT_FALSE(can.receiveFrame(frame, 2U)); // outside inclusive range
    frame.id = 0x128U;
    ASSERT_TRUE(can.receiveFrame(frame, 3U));
    ASSERT_TRUE(can.receiveFrame(frame, 4U));
    EXPECT_FALSE(can.receiveFrame(frame, 5U)); // full, overwrite disabled
    EXPECT_NE(can.peekRegister(fil::stm32g4::FdcanPeripheral::rxf0sOffset) & (1U << 25U), 0U);
    // Release indices 0..1 with an acknowledge; remaining slot accepts another.
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::rxf0aOffset, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_EQ(can.peekRegister(fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0xfU, 1U);
    // RXF0 overwrite mode (RXGFC.F0OM) retains the newest three messages.
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::rxgfcOffset, fil::mem::AccessSize::word,
                          (1U << 16U) | (2U << 4U) | (1U << 9U), write_context));
    ASSERT_TRUE(can.receiveFrame(frame, 6U));
    ASSERT_TRUE(can.receiveFrame(frame, 7U));
    ASSERT_EQ(can.peekRegister(fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0xfU, 3U);
    frame.data[0] = 0xeeU;
    ASSERT_TRUE(can.receiveFrame(frame, 8U));
    const std::uint32_t overwritten_element = fil::stm32g4::FdcanMessageRam::rxFifo0Offset +
        2U * fil::stm32g4::FdcanMessageRam::rxFifoElementSize;
    EXPECT_EQ(ram.loadWord(0U, overwritten_element + 8U) & 0xffU, 0xeeU);
    const std::uint32_t fifo_status = can.peekRegister(fil::stm32g4::FdcanPeripheral::rxf0sOffset);
    EXPECT_EQ(fifo_status & 0xfU, 3U);
    EXPECT_NE(fifo_status & (1U << 25U), 0U);
}

// Spec: RM0440 §44.3.12 extended filter element and §44.4.19 RXGFC LSE[3:0],
// ANFE[1:0] (10 = reject non-matching extended frames).
TEST(FdcanTest, FdcanExtendedRangeFilterAndNonmatchReject) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral can(1U, ram);
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::cccrOffset, fil::mem::AccessSize::word, 0U, write_context));
    constexpr std::uint32_t low = 0x1234000U;
    constexpr std::uint32_t high = 0x12340ffU;
    const std::uint32_t offset = fil::stm32g4::FdcanMessageRam::extendedFilterOffset;
    ram.storeWord(0U, offset, (1U << 29U) | low); // FIFO0 action + ID1
    ram.storeWord(0U, offset + 4U, high); // range filter (type 0) + ID2
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::rxgfcOffset, fil::mem::AccessSize::word,
                          (1U << 24U) | (2U << 2U), write_context)); // one XID filter, reject nonmatch
    fil::devices::CanFrame frame;
    frame.extended = true;
    frame.id = 0x1234080U;
    frame.dlc = 1U;
    EXPECT_TRUE(can.receiveFrame(frame, 1U));
    frame.id = 0x1234100U;
    EXPECT_FALSE(can.receiveFrame(frame, 2U));
}

// Spec: RM0440 §44.3.11-12 filter types: 01 dual ID, 10 classic mask.
// Non-matching frames must be rejected via ANFS=ANFE=10 (§44.4.19).
TEST(FdcanTest, DualIdAndMaskFiltersAcceptOnlyMatchingIdentifiers) {
    struct Case {
        bool extended;
        std::uint32_t type;
        std::uint32_t first;
        std::uint32_t second;
        std::uint32_t accept;
        std::uint32_t reject;
    };
    constexpr std::array cases{
        Case{false, 1U, 0x123U, 0x456U, 0x456U, 0x124U}, // standard dual ID
        Case{false, 2U, 0x520U, 0x7f0U, 0x52aU, 0x531U}, // standard classic mask
        Case{true, 1U, 0x123456U, 0x234567U, 0x234567U, 0x123457U}, // extended dual ID
        Case{true, 2U, 0x1234500U, 0x1fffff00U, 0x12345a5U, 0x12344a5U}, // extended mask
    };
    for (const Case entry : cases) {
        SCOPED_TRACE(entry.extended ? "extended" : "standard");
        SCOPED_TRACE(entry.type);
        fil::stm32g4::FdcanMessageRam ram;
        fil::stm32g4::FdcanPeripheral can(1U, ram);
        ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::cccrOffset, fil::mem::AccessSize::word, 0U, write_context));
        const std::uint32_t offset = entry.extended
            ? fil::stm32g4::FdcanMessageRam::extendedFilterOffset
            : fil::stm32g4::FdcanMessageRam::standardFilterOffset;
        if (entry.extended) {
            ram.storeWord(0U, offset, (1U << 29U) | entry.first);
            ram.storeWord(0U, offset + 4U, (entry.type << 30U) | entry.second);
        } else {
            ram.storeWord(0U, offset, (entry.type << 30U) | (1U << 27U) |
                          (entry.first << 16U) | entry.second);
        }
        const std::uint32_t filter_config = entry.extended
            ? (1U << 24U) | (2U << 2U)   // LSE=1, ANFE=10 (reject)
            : (1U << 16U) | (2U << 4U);  // LSS=1, ANFS=10 (reject)
        ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::rxgfcOffset, fil::mem::AccessSize::word,
                              filter_config, write_context));
        fil::devices::CanFrame frame;
        frame.extended = entry.extended;
        frame.id = entry.accept;
        EXPECT_TRUE(can.receiveFrame(frame, 1U)) << "filter type=" << entry.type;
        frame.id = entry.reject;
        EXPECT_FALSE(can.receiveFrame(frame, 2U)) << "filter type=" << entry.type;
    }
}

// Spec: RM0440 §44.4.28-31: TXBAR only sets implemented buffer bits (0-2),
// TXBRP clears when the frame leaves, TXBTO records completion.
TEST(FdcanTest, FdcanTransmitBuffersTrackRequestsAndIgnoreInvalidBits) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral can(1U, ram);
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::cccrOffset, fil::mem::AccessSize::word, 0U, write_context));
    EXPECT_EQ(can.peekRegister(fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 3U);
    ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::txbarOffset, fil::mem::AccessSize::word, 1U << 3U, write_context));
    EXPECT_EQ(can.peekRegister(0x0c8U), 0U);
    for (std::uint32_t buffer = 0; buffer < 3U; ++buffer) {
        const std::uint32_t element = fil::stm32g4::FdcanMessageRam::txFifoOffset +
            buffer * fil::stm32g4::FdcanMessageRam::txFifoElementSize;
        ram.storeWord(0U, element, (0x100U + buffer) << 18U);
        ram.storeWord(0U, element + 4U, 1U << 16U);
        ram.storeWord(0U, element + 8U, 0xa0U + buffer);
        ASSERT_TRUE(can.write(fil::stm32g4::FdcanPeripheral::txbarOffset, fil::mem::AccessSize::word, 1U << buffer, write_context));
        EXPECT_EQ(can.peekRegister(0x0c8U), 0U);
        EXPECT_NE(can.peekRegister(fil::stm32g4::FdcanPeripheral::txbtoOffset) & (1U << buffer), 0U);
    }
    EXPECT_EQ(can.peekRegister(fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x7U, 0x7U);
    EXPECT_EQ(can.peekRegister(fil::stm32g4::FdcanPeripheral::txfqsOffset) & 0x7U, 3U);
}

namespace {

void startController(fil::stm32g4::FdcanPeripheral& controller) {
    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
}

void storeTxElement(fil::stm32g4::FdcanMessageRam& ram, const std::uint32_t slice,
                    const std::uint32_t buffer, const std::uint32_t id, const std::uint8_t dlc,
                    const std::vector<std::uint8_t>& data = {}, const bool extended = false,
                    const bool remote = false, const bool fd = false, const bool brs = false) {
    const std::uint32_t offset = fil::stm32g4::FdcanMessageRam::txFifoOffset +
        buffer * fil::stm32g4::FdcanMessageRam::txFifoElementSize;
    std::uint32_t word0 = extended ? ((id & 0x1fffffffU) | (1U << 30U)) : ((id & 0x7ffU) << 18U);
    if (remote) word0 |= 1U << 29U;
    ram.storeWord(slice, offset, word0);
    ram.storeWord(slice, offset + 4U, (static_cast<std::uint32_t>(dlc) << 16U) |
                                          (brs ? (1U << 20U) : 0U) |
                                          (fd ? (1U << 21U) : 0U));
    for (std::size_t byte = 0; byte < data.size() && byte < 64U; ++byte) {
        const std::uint32_t word = 8U + static_cast<std::uint32_t>(byte / 4U) * 4U;
        std::uint32_t value = ram.loadWord(slice, offset + word);
        const std::uint32_t shift = static_cast<std::uint32_t>(byte % 4U) * 8U;
        value = (value & ~(0xffU << shift)) | (static_cast<std::uint32_t>(data[byte]) << shift);
        ram.storeWord(slice, offset + word, value);
    }
}

void runFor(fil::sim::EventLoop& loop, const fil::sim::SimTimeNs duration) {
    static_cast<void>(loop.runDueEvents(loop.now() + duration));
}

void expectRxFifoFill(fil::stm32g4::FdcanPeripheral& controller, const std::uint32_t offset,
                      const std::uint32_t fill) {
    EXPECT_EQ(readWord(controller, offset) & 0x0fU, fill);
}

} // namespace

// Spec: ISO 11898-1 arbitration: the lowest identifier wins; a losing node
// retries after the bus becomes idle. Per-sender ordering is FIFO.
// MODEL CONTRACT: exact timed arbitration schedule.
TEST(FdcanTest, TimedArbitrationRetriesLoserAndKeepsPerSenderOrder) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("arb", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 16U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral high(1U, ram, &loop);
    fil::stm32g4::FdcanPeripheral mid(2U, ram, &loop);
    fil::stm32g4::FdcanPeripheral low(3U, ram, &loop);
    ASSERT_TRUE(high.attachBus(bus, "high"));
    ASSERT_TRUE(mid.attachBus(bus, "mid"));
    ASSERT_TRUE(low.attachBus(bus, "low"));
    for (auto* controller : {&high, &mid, &low}) startController(*controller);

    std::vector<std::uint32_t> transmitted;
    bus.setTraceCallback([&](const fil::devices::CanTraceRecord& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
            transmitted.push_back(record.frame.id);
    });

    storeTxElement(ram, 0U, 0U, 0x300U, 1U, {0x30U});
    storeTxElement(ram, 1U, 0U, 0x200U, 1U, {0x20U});
    storeTxElement(ram, 2U, 0U, 0x200U, 1U, {0x21U});
    writeWord(high, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    writeWord(mid, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    writeWord(low, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    runFor(loop, 100'000'000U);

    ASSERT_EQ(transmitted.size(), 3U);
    EXPECT_EQ(transmitted[0], 0x200U);
    EXPECT_EQ(transmitted[1], 0x200U) << "same-ID admissions keep their arrival order";
    EXPECT_EQ(transmitted[2], 0x300U) << "loser of the first arbitration retries and wins";
    EXPECT_EQ(readWord(high, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x1U, 1U);
    EXPECT_EQ(readWord(mid, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x1U, 1U);
    EXPECT_EQ(readWord(low, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x1U, 1U);
    EXPECT_EQ(bus.queuedTransmissions(), 0U);
}

// Spec: ISO 11898-1 acknowledged frame: TEC/REC unchanged, RX FIFO receives
// one element (RM0440 §44.3.7, §44.4.12 ECR, §44.4.22 RXF0S).
TEST(FdcanTest, AcknowledgedFrameUpdatesCountersAndRxFifo) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("ack", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 8U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    fil::stm32g4::FdcanPeripheral receiver(2U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    ASSERT_TRUE(receiver.attachBus(bus, "receiver"));
    startController(sender);
    startController(receiver);

    fil::devices::CanFrame frame;
    frame.id = 0x123U;
    frame.dlc = 1U;
    frame.data[0] = 0x5aU;
    storeTxElement(ram, 0U, 0U, frame.id, frame.dlc, {0x5aU});
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    runFor(loop, 1'000'000U);

    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x1U, 1U);
    EXPECT_EQ(sender.transmitErrorCounter(), 0U);
    EXPECT_FALSE(sender.busOff());
    expectRxFifoFill(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 1U);
    EXPECT_EQ(receiver.receiveErrorCounter(), 0U);
}

// Spec: ISO 11898-1 error counting: +8 TEC per missing ACK, bus-off at
// TEC>=256, 128x11 recessive-bit recovery, error counters reset.
// RM0440 §44.4.13 PSR.BO bit7, §44.4.15 IR.BO bit19, §44.4.6 CCCR.INIT.
TEST(FdcanTest, MissingAckGrowsTecEntersBusOffAndRecovers) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("no-ack", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 8U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    fil::stm32g4::FdcanPeripheral silent(2U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    ASSERT_TRUE(silent.attachBus(bus, "silent"));
    startController(sender);
    std::vector<std::uint32_t> interrupts;
    sender.setInterruptCallback([&](const std::uint32_t line) { interrupts.push_back(line); });
    // RM0440 §44.4.16: BOE is bit 19 of FDCAN_IE (IR.BO is also bit 19).
    // Enabling bit 19 routes bus-off status changes to an interrupt line.
    writeWord(sender, fil::stm32g4::FdcanPeripheral::ieOffset, 1U << 19U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::ileOffset, 1U);
    // The second node stays in INIT, so it is not an acknowledging node.
    storeTxElement(ram, 0U, 0U, 0x123U, 0U);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    // Step in small slices so bus-off is observed before the recovery deadline.
    for (std::uint32_t slice = 0; slice < 2'000U && !sender.busOff(); ++slice) {
        runFor(loop, 10'000U);
    }

    EXPECT_TRUE(sender.busOff());
    // MODEL CONTRACT: ISO 11898-1 TEC is an 8-bit counter; the model API
    // exposes 256 to mark the bus-off threshold (the ECR field saturates).
    EXPECT_EQ(sender.transmitErrorCounter(), 256U);
    EXPECT_TRUE(std::find(interrupts.begin(), interrupts.end(), 0U) != interrupts.end())
        << "bus-off raises the enabled interrupt line";
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::psrOffset) & (1U << 7U),
              1U << 7U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::cccrOffset) &
                  fil::stm32g4::FdcanPeripheral::cccrInit,
              fil::stm32g4::FdcanPeripheral::cccrInit);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbrpOffset) & 0x7U, 0U);
    const auto deadline = sender.busOffRecoveryDeadline();
    ASSERT_TRUE(deadline.has_value());

    static_cast<void>(loop.runDueEvents(deadline.value()));
    EXPECT_FALSE(sender.busOff());
    EXPECT_EQ(sender.transmitErrorCounter(), 0U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::psrOffset) & (1U << 7U), 0U);
    EXPECT_FALSE(sender.operational()) << "INIT remains asserted after bus-off recovery";

    startController(silent);
    startController(sender);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    runFor(loop, 1'000'000U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x1U, 1U);
}

// Spec: ISO 11898-1 thresholds: error warning at REC/TEC >= 96, error
// passive at >= 128; RM0440 §44.4.13 PSR.EW bit6 / PSR.EP bit5,
// §44.4.12 ECR REC[6:0] at bits 14:8.
TEST(FdcanTest, ErrorCountersRaiseWarningAndPassiveStatus) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(1U, ram);
    startController(controller);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxgfcOffset, 1U << 9U);
    fil::devices::CanFrame frame;
    frame.id = 0x10U;
    frame.dlc = 1U;
    frame.remote = true;
    frame.fd = true; // malformed: CAN-FD forbids remote request frames
    for (std::uint32_t count = 0; count < 96U; ++count) {
        ASSERT_FALSE(controller.receiveFrame(frame, count));
    }
    EXPECT_TRUE(controller.errorWarning());
    EXPECT_FALSE(controller.errorPassive());
    EXPECT_EQ(controller.receiveErrorCounter(), 96U);
    EXPECT_NE(readWord(controller, fil::stm32g4::FdcanPeripheral::psrOffset) & (1U << 6U), 0U);
    for (std::uint32_t count = 96U; count < 128U; ++count) {
        ASSERT_FALSE(controller.receiveFrame(frame, count));
    }
    EXPECT_TRUE(controller.errorPassive());
    EXPECT_EQ(controller.receiveErrorCounter(), 128U);
    EXPECT_NE(readWord(controller, fil::stm32g4::FdcanPeripheral::psrOffset) & (1U << 5U), 0U);
    EXPECT_NE(readWord(controller, fil::stm32g4::FdcanPeripheral::ecrOffset) >> 8U, 0U);
}

// Spec: RM0440 §44.3.9 Tx element and §44.3.8 Rx element: DLC bits 19:16,
// FDF bit21, BRS bit20, payload words from byte 8; DLC 15 = 64 bytes.
// ISO 11898-1 classic DLC 8 = 8 bytes.
TEST(FdcanTest, ClassicAndFdPayloadsRoundTripThroughMessageRam) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("payloads", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 8U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    fil::stm32g4::FdcanPeripheral receiver(2U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    ASSERT_TRUE(receiver.attachBus(bus, "receiver"));
    startController(sender);
    startController(receiver);

    std::vector<std::uint8_t> classic_data{1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    storeTxElement(ram, 0U, 0U, 0x111U, 8U, classic_data);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    runFor(loop, 1'000'000U);
    expectRxFifoFill(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 1U);
    EXPECT_EQ(ram.loadWord(1U, fil::stm32g4::FdcanMessageRam::rxFifo0Offset + 8U),
              0x04030201U);

    std::vector<std::uint8_t> fd_data(64U);
    for (std::uint32_t index = 0; index < fd_data.size(); ++index) {
        fd_data[index] = static_cast<std::uint8_t>(0x80U + index);
    }
    storeTxElement(ram, 0U, 1U, 0x222U, 15U, fd_data, false, false, true, true);
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U << 1U);
    runFor(loop, 2'000'000U);
    expectRxFifoFill(receiver, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 2U);
    const std::uint32_t second = fil::stm32g4::FdcanMessageRam::rxFifo0Offset +
        fil::stm32g4::FdcanMessageRam::rxFifoElementSize;
    const std::uint32_t header1 = ram.loadWord(1U, second + 4U);
    EXPECT_EQ((header1 >> 16U) & 0x0fU, 15U);
    EXPECT_NE(header1 & (1U << 20U), 0U);
    EXPECT_NE(header1 & (1U << 21U), 0U);
    EXPECT_EQ(ram.loadWord(1U, second + 8U), 0x83828180U);
    EXPECT_EQ(ram.loadWord(1U, second + 68U), 0xbfbebdbcU);
}

// Spec: RM0440 §44.4.19 RXGFC.F0OM bit9/F1OM bit8, §44.4.22/24 RXF0S/RXF1S
// fill (3:0), get/put index, RFnL bit25; RXF0A/RXF1A acknowledge indexes.
TEST(FdcanTest, RxFifo0AndFifo1FillOverwriteAndLoseIndependently) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(1U, ram);
    startController(controller);
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset,
                  (2U << 30U) | (1U << 27U) | (0x100U << 16U) | 0x7ffU);
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset + 4U,
                  (2U << 30U) | (2U << 27U) | (0x200U << 16U) | 0x7ffU);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxgfcOffset,
              (2U << 16U) | (2U << 4U) | (2U << 2U));

    fil::devices::CanFrame to_fifo0;
    to_fifo0.id = 0x100U;
    to_fifo0.dlc = 1U;
    to_fifo0.data[0] = 0x11U;
    fil::devices::CanFrame to_fifo1 = to_fifo0;
    to_fifo1.id = 0x200U;
    to_fifo1.data[0] = 0x22U;
    for (std::uint32_t count = 0; count < 3U; ++count) {
        ASSERT_TRUE(controller.receiveFrame(to_fifo0, count));
        ASSERT_TRUE(controller.receiveFrame(to_fifo1, count));
    }
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 3U);
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset, 3U);
    EXPECT_FALSE(controller.receiveFrame(to_fifo0, 3U));
    EXPECT_FALSE(controller.receiveFrame(to_fifo1, 3U));
    EXPECT_NE(readWord(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & (1U << 25U), 0U);
    EXPECT_NE(readWord(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset) & (1U << 25U), 0U);

    // Enable independent overwrite modes: FIFO0 bit 9, FIFO1 bit 8.
    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxgfcOffset,
              (2U << 16U) | (2U << 4U) | (2U << 2U) | (1U << 9U) | (1U << 8U));
    to_fifo0.data[0] = 0x33U;
    ASSERT_TRUE(controller.receiveFrame(to_fifo0, 4U));
    to_fifo1.data[0] = 0x44U;
    ASSERT_TRUE(controller.receiveFrame(to_fifo1, 4U));
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 3U);
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset, 3U);
    const std::uint32_t fifo0_status =
        readWord(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset);
    const std::uint32_t fifo1_status =
        readWord(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset);
    EXPECT_EQ((fifo0_status >> 8U) & 0x3U, 1U);
    EXPECT_EQ((fifo1_status >> 8U) & 0x3U, 1U);
    EXPECT_NE(fifo0_status & (1U << 25U), 0U);
    EXPECT_NE(fifo1_status & (1U << 25U), 0U);

    writeWord(controller, fil::stm32g4::FdcanPeripheral::irOffset,
              fil::stm32g4::FdcanPeripheral::interruptRxFifo0Lost |
                  fil::stm32g4::FdcanPeripheral::interruptRxFifo1Lost);
    EXPECT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & (1U << 25U), 0U);
    EXPECT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset) & (1U << 25U), 0U);

    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxf1aOffset, 0U);
    EXPECT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset) & 0x0fU, 0U);
    EXPECT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset) & 0x0fU, 3U)
        << "FIFO acknowledgements are independent";
}

// Spec: RM0440 §44.3.6 acceptance filtering stops at the first matching
// element; SFEC=001 routes to FIFO0, 010 to FIFO1 (§44.3.11).
TEST(FdcanTest, FilterListFirstMatchAndFifo1Action) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(1U, ram);
    startController(controller);
    // Filter 0 accepts only 0x300 into FIFO1; filter 1 would accept it into FIFO0.
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset,
                  (2U << 30U) | (2U << 27U) | (0x300U << 16U) | 0x7ffU);
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset + 4U,
                  (2U << 30U) | (1U << 27U) | (0x300U << 16U) | 0x7ffU);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxgfcOffset,
              (2U << 16U) | (2U << 4U) | (2U << 2U));
    fil::devices::CanFrame frame;
    frame.id = 0x300U;
    frame.dlc = 1U;
    ASSERT_TRUE(controller.receiveFrame(frame, 1U));
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf1sOffset, 1U);
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 0U);
}

// Spec: RM0440 §44.3.11 SFEC=101 high priority; §44.4.21 HPMS.FLST bit15
// (0 = standard list), FIDX bits 12:8, BIDX bits 2:0; IR.HPM bit6 (§44.4.15).
TEST(FdcanTest, HighPriorityFilterActionReportsHpmsAndInterrupt) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(1U, ram);
    startController(controller);
    ram.storeWord(0U, fil::stm32g4::FdcanMessageRam::standardFilterOffset,
                  (2U << 30U) | (5U << 27U) | (0x55U << 16U) | 0x7ffU);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::rxgfcOffset,
              (1U << 16U) | (2U << 4U) | (2U << 2U));
    fil::devices::CanFrame frame;
    frame.id = 0x55U;
    frame.dlc = 1U;
    ASSERT_TRUE(controller.receiveFrame(frame, 1U));
    const std::uint32_t hpms = readWord(controller, fil::stm32g4::FdcanPeripheral::hpmsOffset);
    EXPECT_EQ(hpms & (1U << 15U), 0U) << "HPMS.FLST=0: standard filter list";
    EXPECT_EQ((hpms >> 8U) & 0x1fU, 0U) << "HPMS.FIDX reports the matching filter";
    EXPECT_EQ((hpms >> 6U) & 0x3U, 2U) << "HPMS.MSI=10: stored in RX FIFO0";
    EXPECT_NE(readWord(controller, fil::stm32g4::FdcanPeripheral::irOffset) &
                  fil::stm32g4::FdcanPeripheral::interruptHighPriority,
              0U);
    expectRxFifoFill(controller, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 1U);
}

// Spec: RM0440 §44.3.7 Tx handler starts the pending buffer with the lowest
// message ID; requests are scanned after each transmission.
TEST(FdcanTest, TransmitBuffersLeaveInPriorityOrder) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("priority", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 4U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    startController(sender);
    std::vector<std::uint32_t> transmitted;
    bus.setTraceCallback([&](const fil::devices::CanTraceRecord& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
            transmitted.push_back(record.frame.id);
    });
    storeTxElement(ram, 0U, 0U, 0x300U, 1U, {0x30U});
    storeTxElement(ram, 0U, 1U, 0x100U, 1U, {0x10U});
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 0x3U);
    runFor(loop, 2'000'000U);
    EXPECT_EQ(transmitted, std::vector<std::uint32_t>({0x100U, 0x300U}));
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x3U, 0x3U);
}

// Spec: RM0440 §44.4.35 TXEFS (EFFL bits 2:0, EFGI bits 9:8, EFPI bits
// 17:16, EFF bit24, TEFL bit25) and §44.3.10 Tx event element E1
// (MM 31:24, ET 23:22, EDL 21, BRS 20, DLC 19:16, TXTS 15:0).
TEST(FdcanTest, TxEventFifoOrdersEventsAndCarriesEofTimestamp) {
    fil::sim::EventLoop loop;
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("tx-events", 500'000U,
        fil::devices::VirtualCanBus::DeliveryMode::timed, 8U);
    bus.setEventLoop(&loop);
    fil::stm32g4::FdcanPeripheral sender(1U, ram, &loop);
    fil::stm32g4::FdcanPeripheral receiver(2U, ram, &loop);
    ASSERT_TRUE(sender.attachBus(bus, "sender"));
    ASSERT_TRUE(receiver.attachBus(bus, "receiver"));
    startController(sender);
    startController(receiver);

    std::vector<std::uint64_t> eof_times;
    bus.setTraceCallback([&](const fil::devices::CanTraceRecord& record) {
        if (record.direction == fil::devices::CanTraceRecord::Direction::transmit)
            eof_times.push_back(record.time_ns);
    });

    for (std::uint32_t buffer = 0; buffer < 3U; ++buffer) {
        storeTxElement(ram, 0U, buffer, 0x400U + buffer, 2U,
                       {static_cast<std::uint8_t>(buffer), 0xaaU});
        writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U << buffer);
        runFor(loop, 1'000'000U);
    }
    ASSERT_EQ(eof_times.size(), 3U);
    const std::uint32_t status = readWord(sender, fil::stm32g4::FdcanPeripheral::txefsOffset);
    EXPECT_EQ(status & 0x7U, 3U);
    EXPECT_EQ((status >> 8U) & 0x3U, 0U);
    for (std::uint32_t event = 0; event < 3U; ++event) {
        const std::uint32_t offset = fil::stm32g4::FdcanMessageRam::txEventFifoOffset +
            event * fil::stm32g4::FdcanMessageRam::txEventElementSize;
        EXPECT_EQ(ram.loadWord(0U, offset), (0x400U + event) << 18U);
        const std::uint32_t word1 = ram.loadWord(0U, offset + 4U);
        // E1: DLC[3:0] at bits 19:16, ET[1:0] at 23:22, TXTS[15:0] at 15:0
        // (RM0440 §44.3.10, Table 415).
        EXPECT_EQ((word1 >> 16U) & 0x0fU, 2U) << "DLC";
        EXPECT_EQ((word1 >> 22U) & 0x3U, 0U) << "ET (transmit event type)";
        fil::devices::CanFrame sent;
        sent.id = 0x400U + event;
        sent.dlc = 2U;
        const auto bits = fil::devices::canStuffedFrameBits(sent);
        ASSERT_TRUE(bits);
        const std::uint32_t start = static_cast<std::uint32_t>(eof_times[event] & 0xffffU);
        const std::uint32_t duration =
            static_cast<std::uint32_t>(bits.value() * 1'000'000'000ULL / 500'000U);
        const std::uint32_t timestamp = word1 & 0xffffU;
        // The tag is 16 bits, so compare the EOF delay modulo the tag width.
        const std::uint32_t delta = (timestamp - start) & 0xffffU;
        EXPECT_LE(delta, duration + 5U)
            << "TX event captures the frame end, not its request time";
    }

    storeTxElement(ram, 0U, 0U, 0x500U, 1U, {0x55U});
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);
    runFor(loop, 1'000'000U);
    EXPECT_NE(readWord(sender, fil::stm32g4::FdcanPeripheral::txefsOffset) & (1U << 25U), 0U)
        << "TXEFS.TEFL (bit 25) reports the lost event";
    writeWord(sender, fil::stm32g4::FdcanPeripheral::txefaOffset, 2U);
    EXPECT_EQ(readWord(sender, fil::stm32g4::FdcanPeripheral::txefsOffset) & 0x7U, 0U);
}

// Spec: RM0440 §44.3.10 / ISO 11898-1: RTR bit29 in the Tx/Rx element;
// a remote frame carries no payload. MODEL CONTRACT: automatic responder
// callback is a simulator convenience (real FDCAN requires software).
TEST(FdcanTest, RemoteRequestProducesRxElementAndAutomaticResponse) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::devices::VirtualCanBus bus("remote");
    fil::stm32g4::FdcanPeripheral requester(1U, ram);
    fil::stm32g4::FdcanPeripheral responder(2U, ram);
    ASSERT_TRUE(requester.attachBus(bus, "requester"));
    ASSERT_TRUE(responder.attachBus(bus, "responder"));
    startController(requester);
    startController(responder);
    responder.setRemoteResponseCallback([](const fil::devices::CanFrame& request)
        -> std::optional<fil::devices::CanFrame> {
        fil::devices::CanFrame response;
        response.id = request.id;
        response.dlc = 4U;
        response.data = {0x11U, 0x22U, 0x33U, 0x44U};
        return response;
    });

    storeTxElement(ram, 0U, 0U, 0x321U, 4U, {}, false, true);
    writeWord(requester, fil::stm32g4::FdcanPeripheral::txbarOffset, 1U);

    expectRxFifoFill(responder, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 1U);
    const std::uint32_t remote_header =
        ram.loadWord(1U, fil::stm32g4::FdcanMessageRam::rxFifo0Offset);
    EXPECT_EQ(remote_header, (0x321U << 18U) | (1U << 29U));
    expectRxFifoFill(requester, fil::stm32g4::FdcanPeripheral::rxf0sOffset, 1U);
    const std::uint32_t response_payload =
        ram.loadWord(0U, fil::stm32g4::FdcanMessageRam::rxFifo0Offset + 8U);
    EXPECT_EQ(response_payload, 0x44332211U);
    EXPECT_EQ(responder.transmitErrorCounter(), 0U);
    EXPECT_NE(readWord(responder, fil::stm32g4::FdcanPeripheral::txbtoOffset) & 0x7U, 0U);
}

// Spec: RM0440 §44.4.7 NBTP (NSJW 31:25, NBRP 24:16, NTSEG1 15:8,
// NTSEG2 6:0) and §44.4.3 DBTP (TDC 23, DBRP 20:16, DTSEG1 12:8,
// DTSEG2 7:4, DSJW 3:0). Both are writable only with INIT+CCE.
// MODEL CONTRACT: rejecting out-of-range TSEG values is simulator policy.
TEST(FdcanTest, DecodesBitTimingAndProtectsInitCceWrites) {
    fil::stm32g4::FdcanMessageRam ram;
    fil::stm32g4::FdcanPeripheral controller(1U, ram);
    controller.setClockHz(40'000'000U);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset,
              fil::stm32g4::FdcanPeripheral::cccrInit |
                  fil::stm32g4::FdcanPeripheral::cccrCce);
    // 40 MHz / (4 * 20) = 500 kbit/s, sample point 80%.
    const std::uint32_t nominal = (3U << 25U) | (3U << 16U) | (14U << 8U) | 3U;
    writeWord(controller, fil::stm32g4::FdcanPeripheral::nbtpOffset, nominal);
    ASSERT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::nbtpOffset), nominal);
    const auto decoded = controller.nominalBitTiming();
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(decoded->prescaler, 4U);
    EXPECT_EQ(decoded->tseg1, 15U);
    EXPECT_EQ(decoded->tseg2, 4U);
    EXPECT_EQ(decoded->sjw, 4U);
    EXPECT_EQ(decoded->bitrate_hz, 500'000U);
    EXPECT_EQ(decoded->sample_point_permille, 800U);
    EXPECT_EQ(controller.nominalBitTimeNs(), 2'000U);

    // Data phase: DBRP=1 (/2), DTSEG1=6 (+1=7 tq), DTSEG2=1 (+1=2 tq),
    // DSJW=1 (+1=2 tq): 40 MHz / (2 * 10) = 2 Mbit/s, 80% sample point.
    // RM0440 §44.4.3: DBRP 20:16, DTSEG1 12:8, DTSEG2 7:4, DSJW 3:0.
    const std::uint32_t data = (1U << 16U) | (6U << 8U) | (1U << 4U) | 1U;
    writeWord(controller, fil::stm32g4::FdcanPeripheral::dbtpOffset, data);
    const auto data_decoded = controller.dataBitTiming();
    ASSERT_TRUE(data_decoded.has_value());
    EXPECT_EQ(data_decoded->bitrate_hz, 2'000'000U);
    EXPECT_EQ(data_decoded->sample_point_permille, 800U);

    // Invalid timing (TSEG1 encoded as 0 -> 1 time quantum) is ignored.
    writeWord(controller, fil::stm32g4::FdcanPeripheral::nbtpOffset, 3U);
    EXPECT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::nbtpOffset), nominal);

    // Writes outside INIT/CCE are ignored.
    writeWord(controller, fil::stm32g4::FdcanPeripheral::cccrOffset, 0U);
    writeWord(controller, fil::stm32g4::FdcanPeripheral::nbtpOffset, 0x00001234U);
    EXPECT_EQ(readWord(controller, fil::stm32g4::FdcanPeripheral::nbtpOffset), nominal);
}

} // namespace
