#include "fil/mem/memory_bus.hpp"
#include "fil/mem/mmio_router.hpp"
#include "fil/stm32g4/peripheral.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr fil::mem::AccessContext read_context{fil::mem::AccessType::data_read, 0};
constexpr fil::mem::AccessContext write_context{fil::mem::AccessType::data_write, 0};

TEST(PeripheralTest, MergesRegisterByteLanesAndRejectsOutOfBlockWrites) {
    fil::stm32g4::RegisterPeripheral registers("register-contract", 8U);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(registers.write(0U, word, 0x11223344U, write_context));
    ASSERT_TRUE(registers.write(4U, word, 0x55667788U, write_context));
    ASSERT_TRUE(registers.write(1U, fil::mem::AccessSize::byte, 0xabU, write_context));
    ASSERT_TRUE(registers.write(2U, fil::mem::AccessSize::halfword, 0xcdefU, write_context));
    EXPECT_EQ(registers.peekRegister(0U), 0xcdefab44U);
    // The generic backing supports cross-register lanes; individual device
    // access restrictions need their own tests rather than inheriting this rule.
    ASSERT_TRUE(registers.write(3U, fil::mem::AccessSize::halfword, 0x9876U, write_context));
    EXPECT_EQ(registers.peekRegister(0U), 0x76efab44U);
    EXPECT_EQ(registers.peekRegister(4U), 0x55667798U);
    EXPECT_EQ(registers.read(3U, fil::mem::AccessSize::halfword, read_context).value(), 0x9876U);
    EXPECT_FALSE(registers.write(7U, word, 0U, write_context));
    EXPECT_FALSE(registers.read(8U, word, read_context));
    EXPECT_EQ(registers.peekRegister(4U), 0x55667798U);
    registers.reset();
    EXPECT_EQ(registers.peekRegister(0U), 0U);
    EXPECT_EQ(registers.peekRegister(4U), 0U);
}

TEST(PeripheralTest, EveryReadWidthLoadsEachTouchedSideEffectfulWordOnce) {
    class ReadClear final : public fil::stm32g4::RegisterPeripheral {
    public:
        explicit ReadClear(std::uint32_t size) : RegisterPeripheral("read-clear", size) {
            for (std::uint32_t offset = 0U; offset < size; offset += 4U)
                setResetValue(offset, initialWord(offset / 4U));
            reset();
        }
        static std::uint32_t initialWord(std::uint32_t index) { return 0x44332211U ^ (index * 0x01010101U); }
        std::array<unsigned,66U> touches{};
    protected:
        std::uint32_t loadRegister(std::uint32_t offset, const fil::mem::AccessContext&) override {
            ++touches[offset / 4U];
            const auto value = registerValue(offset); setRegister(offset, 0U); return value;
        }
        void onReset() override { touches.fill(0U); }
    };
    for (const auto block_size : {12U,264U}) {
        ReadClear device(block_size); // inline storage and overflow storage
        for (const auto size : {fil::mem::AccessSize::byte,fil::mem::AccessSize::halfword,
                                fil::mem::AccessSize::word,fil::mem::AccessSize::doubleword}) {
            const auto width = fil::mem::byteCount(size);
            for (std::uint32_t offset = 0U; offset + width <= block_size; ++offset) {
                device.reset();
                std::uint64_t expected = 0U;
                for (std::uint32_t byte = 0U; byte < width; ++byte) {
                    const auto address = offset + byte;
                    const auto value = (ReadClear::initialWord(address / 4U) >> ((address % 4U) * 8U)) & 0xffU;
                    expected |= static_cast<std::uint64_t>(value) << (byte * 8U);
                }
                const auto result = device.read(offset, size, read_context); ASSERT_TRUE(result);
                EXPECT_EQ(result.value(), expected);
                for (std::uint32_t word = 0U; word < block_size / 4U; ++word)
                    EXPECT_EQ(device.touches[word], word >= offset / 4U && word <= (offset + width - 1U) / 4U ? 1U : 0U);
            }
        }
        device.reset();
        EXPECT_FALSE(device.read(block_size - 1U, fil::mem::AccessSize::halfword, read_context));
        EXPECT_TRUE(std::all_of(device.touches.begin(), device.touches.end(), [](auto count) { return count == 0U; }));
    }
}

TEST(PeripheralTest, UnalignedStoresMergeAgainstEarlierRegisterSideEffectsInWordOrder) {
    class Probe final : public fil::stm32g4::RegisterPeripheral {
    public:
        Probe() : RegisterPeripheral("word-order", 12U) {
            setResetValue(0U, 0x11223344U); setResetValue(4U, 0x55667788U);
            setResetValue(8U, 0x99aabbccU); reset();
        }
        struct Call { std::uint32_t offset, previous, value, mask; };
        std::array<Call,3U> calls{};
        unsigned count{0U};
    protected:
        void storeRegister(std::uint32_t offset, std::uint32_t previous, std::uint32_t value,
            std::uint32_t mask, const fil::mem::AccessContext&) override {
            calls[count++] = {offset,previous,value,mask};
            if (offset == 0U) setRegister(4U, 0xdeadbeefU);
            if (offset == 4U) setRegister(8U, 0x01020304U);
        }
        void onReset() override { count = 0U; }
    } device;
    ASSERT_TRUE(device.write(1U, fil::mem::AccessSize::doubleword, 0x8877665544332211ULL, write_context));
    ASSERT_EQ(device.count, 3U);
    EXPECT_EQ(device.calls[0].offset, 0U); EXPECT_EQ(device.calls[0].previous, 0x11223344U);
    EXPECT_EQ(device.calls[0].value, 0x33221144U); EXPECT_EQ(device.calls[0].mask, 0xffffff00U);
    EXPECT_EQ(device.calls[1].offset, 4U); EXPECT_EQ(device.calls[1].previous, 0xdeadbeefU);
    EXPECT_EQ(device.calls[1].value, 0x77665544U); EXPECT_EQ(device.calls[1].mask, 0xffffffffU);
    EXPECT_EQ(device.calls[2].offset, 8U); EXPECT_EQ(device.calls[2].previous, 0x01020304U);
    EXPECT_EQ(device.calls[2].value, 0x01020388U); EXPECT_EQ(device.calls[2].mask, 0xffU);
    EXPECT_EQ(device.peekRegister(0U), 0x33221144U);
    EXPECT_EQ(device.peekRegister(4U), 0x77665544U);
    EXPECT_EQ(device.peekRegister(8U), 0x01020388U);
    device.reset();
    EXPECT_FALSE(device.write(6U, fil::mem::AccessSize::doubleword, UINT64_MAX, write_context));
    EXPECT_EQ(device.count, 0U); EXPECT_EQ(device.peekRegister(4U), 0x55667788U);
}

TEST(PeripheralTest, StoresRegistersAndUnknownMmio) {
    fil::stm32g4::PwrPeripheral pwr;
    EXPECT_TRUE(pwr.write(0, fil::mem::AccessSize::word, 0x11223344U, write_context).hasValue())
        << "writes a register word";
    EXPECT_TRUE(pwr.write(1, fil::mem::AccessSize::byte, 0xaaU, write_context).hasValue())
        << "merges a partial register write";
    const auto merged = pwr.read(0, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(merged && merged.value() == 0x1122aa44U)
        << "register storage merges little-endian byte writes";
    pwr.reset();
    const auto reset = pwr.read(0, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(reset && reset.value() == (1U << 9U))
        << "register reset restores STM32G4 voltage-scaling range 1";

    fil::stm32g4::UnknownMmioDevice unknown("fallback", 0x40000000U);
    EXPECT_TRUE(unknown.write(3, fil::mem::AccessSize::halfword, 0xabcdU, write_context).hasValue())
        << "lenient unknown MMIO accepts writes";
    const auto unknown_read = unknown.read(3, fil::mem::AccessSize::halfword, read_context);
    EXPECT_TRUE(unknown_read && unknown_read.value() == 0xabcdU)
        << "unknown MMIO preserves sparse written bytes";
    unknown.setStrict(true);
    const auto strict = unknown.read(0, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(!strict && strict.fault().address == 0x40000000U)
        << "strict unknown MMIO returns an absolute device fault";
}

TEST(PeripheralTest, ModelsRangeOneBoostControl) {
    fil::stm32g4::PwrPeripheral pwr;
    const auto normal = pwr.read(0x80U, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(normal);
    EXPECT_EQ(normal.value(), 1U << 8U);
    ASSERT_TRUE(pwr.write(0x80U, fil::mem::AccessSize::word,
                          normal.value() & ~(1U << 8U), write_context));
    const auto boost = pwr.read(0x80U, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(boost);
    EXPECT_EQ(boost.value(), 0U);
    pwr.reset();
    const auto reset = pwr.read(0x80U, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(reset);
    // RM0440 §6.4.22: CR5 is reset by power-on reset only, so a system
    // reset preserves the cleared R1MODE (boost) selection.
    EXPECT_EQ(reset.value(), 0U);
    EXPECT_FALSE(pwr.read(0x84U, fil::mem::AccessSize::word, read_context));
}

TEST(PeripheralTest, ModelsClockFlashAndGpioStartup) {
    fil::stm32g4::RccPeripheral rcc;
    // PLLSRC=10 (HSI16), PLLN=16, PLLREN=1, PLLR=00 (/2): 16 MHz*16/2 = 128 MHz.
    // A PLL with PLLSRC=00 cannot lock, so configure it before PLLON (§7.4.4).
    EXPECT_TRUE(rcc.write(0x0c, fil::mem::AccessSize::word,
                          2U | (16U << 8U) | (1U << 24U), write_context).hasValue());
    EXPECT_TRUE(rcc.write(0, fil::mem::AccessSize::word, (1U << 16U) | (1U << 24U), write_context)
            .hasValue())
        << "writes RCC CR";
    const auto clock_ready = rcc.read(0, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(clock_ready &&
                (clock_ready.value() & ((1U << 17U) | (1U << 25U))) == ((1U << 17U) | (1U << 25U)))
        << "RCC reflects HSE and PLL ready bits";
    EXPECT_TRUE(rcc.write(8, fil::mem::AccessSize::word, 3U, write_context).hasValue())
        << "selects PLL system clock";
    const auto selected = rcc.read(8, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(selected && (selected.value() & 0x0fU) == 0x0fU) << "RCC reflects SW in SWS";

    fil::stm32g4::FlashPeripheral flash;
    const auto locked = flash.read(0x14, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(locked && (locked.value() & (1U << 31U)) != 0U) << "FLASH control starts locked";
    EXPECT_TRUE(
        flash.write(0x08, fil::mem::AccessSize::word, 0x45670123U, write_context).hasValue())
        << "accepts first FLASH key";
    EXPECT_TRUE(
        flash.write(0x08, fil::mem::AccessSize::word, 0xcdef89abU, write_context).hasValue())
        << "accepts second FLASH key";
    const auto unlocked = flash.read(0x14, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(unlocked && (unlocked.value() & (1U << 31U)) == 0U)
        << "FLASH key sequence clears LOCK";

    fil::sim::EventLoop loop;
    fil::stm32g4::GpioPeripheral gpio("GPIOC", &loop);
    std::vector<fil::stm32g4::GpioTransition> callbacks;
    gpio.setOutputCallback([&](const std::uint32_t pin, const bool high, const fil::sim::SimTimeNs time) {
        callbacks.push_back({time, pin, high});
    });
    EXPECT_TRUE(
        gpio.write(0, fil::mem::AccessSize::word, 1U << (13U * 2U), write_context).hasValue())
        << "configures GPIO output mode";
    EXPECT_TRUE(gpio.write(0x18, fil::mem::AccessSize::word, 1U << 13U, write_context).hasValue())
        << "GPIO BSRR sets an output";
    const auto output = gpio.read(0x14, fil::mem::AccessSize::word, read_context);
    const auto mirrored = gpio.read(0x10, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(output && (output.value() & (1U << 13U)) != 0U) << "GPIO stores ODR state";
    EXPECT_TRUE(mirrored && (mirrored.value() & (1U << 13U)) != 0U)
        << "GPIO IDR mirrors an undriven output";
    gpio.setInput(13, false);
    const auto driven = gpio.read(0x10, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(driven && (driven.value() & (1U << 13U)) == 0U)
        << "external GPIO input overrides output mirroring";
    EXPECT_TRUE(callbacks.size() == 1 && callbacks.front().pin == 13U)
        << "GPIO reports output transitions once";
}

TEST(PeripheralTest, ModelsUsartAndSpiDataPaths) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::UsartPeripheral usart("USART1", &loop, &trace);
    std::int32_t usart_interrupts = 0;
    usart.setInterruptCallback([&]() { ++usart_interrupts; });
    EXPECT_TRUE(usart
            .write(0, fil::mem::AccessSize::word, 1U | (1U << 2U) | (1U << 3U) | (1U << 5U),
                write_context)
            .hasValue())
        << "enables USART RX interrupt";
    usart.injectRx(0x42);
    const auto status = usart.read(0x1c, fil::mem::AccessSize::word, read_context);
    const auto received = usart.read(0x24, fil::mem::AccessSize::byte, read_context);
    EXPECT_TRUE(status && (status.value() & (1U << 5U)) != 0U)
        << "USART sets RXNE for queued input";
    EXPECT_TRUE(received && received.value() == 0x42U) << "USART RDR pops scripted input";
    EXPECT_TRUE(usart.write(0x28, fil::mem::AccessSize::byte, 'A', write_context).hasValue())
        << "USART accepts a transmit byte";
    EXPECT_TRUE(usart.txLog().size() == 1 && usart.txLog().front().value == 'A')
        << "USART records transmitted bytes";
    EXPECT_TRUE(usart_interrupts > 0) << "USART signals enabled receive interrupts";

    fil::stm32g4::SpiPeripheral spi("SPI1", &loop, &trace);
    spi.setEcho(true);
    // 16-bit frames via CR2.DS=1111 with software NSS held high: RM0440 §42.9.1.
    EXPECT_TRUE(spi.write(0x00, fil::mem::AccessSize::word,
                          (1U << 6U) | (1U << 2U) | (1U << 11U) | (1U << 9U) | (1U << 8U),
                          write_context).hasValue())
        << "configures an SPI master for 16-bit frames";
    EXPECT_TRUE(spi.write(0x04, fil::mem::AccessSize::word, 0xfU << 8U, write_context).hasValue())
        << "CR2.DS=1111 selects 16-bit frames";
    EXPECT_TRUE(spi.write(0x0c, fil::mem::AccessSize::halfword, 0x1234U, write_context).hasValue())
        << "SPI accepts a frame";
    // SPE selects the timed engine: advance one full 16-bit frame before reading.
    static_cast<void>(loop.runDueEvents(loop.now() + spi.sckPeriodNs() * 32U));
    const auto response = spi.read(0x0c, fil::mem::AccessSize::halfword, read_context);
    EXPECT_TRUE(response && response.value() == 0x1234U)
        << "SPI echo device returns the transmitted frame";
    EXPECT_TRUE(spi.transferLog().size() == 1) << "SPI records complete transactions";
    EXPECT_TRUE(trace.records().size() >= 3) << "USART and SPI emit device-facing trace records";
}

TEST(PeripheralTest, SignalsUsartDmaRequestsForTxAndRx) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::UsartPeripheral usart("USART1", &loop, &trace);
    std::int32_t tx_requests = 0;
    std::int32_t rx_requests = 0;
    usart.setDmaRequestCallback([&](const bool transmit) {
        if (transmit) ++tx_requests;
        else ++rx_requests;
    });
    // No DMA enabled: RX data must not request DMA.
    usart.injectRx(0x42);
    EXPECT_EQ(tx_requests, 0);
    EXPECT_EQ(rx_requests, 0);
    // Enable DMAR (CR3.6): existing RXNE should request once, and RDR pop
    // with remaining data should request again.
    EXPECT_TRUE(usart.write(0x08, fil::mem::AccessSize::word, 1U << 6U, write_context).hasValue())
        << "enables USART RX DMA";
    EXPECT_EQ(rx_requests, 1) << "RX DMA requested for queued input";
    EXPECT_EQ(tx_requests, 0);
    usart.injectRx(0x43);
    EXPECT_EQ(rx_requests, 2) << "RX DMA requested for newly injected byte";
    const auto first = usart.read(0x24, fil::mem::AccessSize::byte, read_context);
    EXPECT_TRUE(first && first.value() == 0x42U);
    EXPECT_EQ(rx_requests, 3) << "RX DMA requested after RDR pop with data remaining";
    // Enable DMAT (CR3.7): TXE ready should request TX DMA once. RX also
    // re-requests once because one byte (0x43) still remains queued.
    EXPECT_TRUE(usart.write(0x08, fil::mem::AccessSize::word, (1U << 6U) | (1U << 7U), write_context).hasValue())
        << "enables USART TX DMA";
    EXPECT_EQ(tx_requests, 1) << "TX DMA requested when DMAT enabled with TXE ready";
    EXPECT_EQ(rx_requests, 4) << "RX DMA re-requested for remaining queued byte on CR3 update";
    // Suppress during burst: no callbacks while suppressed.
    usart.setDmaSuppress(true);
    usart.injectRx(0x44);
    EXPECT_EQ(rx_requests, 4) << "DMA suppressed during burst";
    usart.setDmaSuppress(false);
}

TEST(PeripheralTest, DrivesTimerAndAdcFromSimulatedTime) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1000000, &loop);
    std::int32_t timer_interrupts = 0;
    timer.setInterruptCallback([&]() { ++timer_interrupts; });
    EXPECT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9, write_context).hasValue())
        << "sets timer auto-reload";
    EXPECT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word, 1, write_context).hasValue())
        << "enables timer update interrupt";
    EXPECT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1, write_context).hasValue())
        << "starts timer";
    EXPECT_TRUE(loop.runDueEvents(9999).events_executed == 0)
        << "timer does not update before its period";
    EXPECT_TRUE(loop.runDueEvents(10000).events_executed == 1)
        << "timer schedules an update at its exact period";
    const auto timer_status = timer.read(0x10, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(timer_status && (timer_status.value() & 1U) != 0U && timer_interrupts == 1)
        << "timer sets UIF and signals UIE";

    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(5'000);
    adc.setChannelValue(2, 2048);
    EXPECT_TRUE(adc.write(0x30, fil::mem::AccessSize::word, 2U << 6U, write_context).hasValue())
        << "selects ADC channel";
    EXPECT_TRUE(
        adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue())
        << "enables and starts ADC";
    EXPECT_TRUE(loop.runDueEvents(14999).events_executed == 0)
        << "ADC conversion waits for configured delay";
    EXPECT_TRUE(loop.runDueEvents(15000).events_executed == 1)
        << "ADC completes conversion deterministically";
    const auto adc_status = adc.read(0, fil::mem::AccessSize::word, read_context);
    const auto adc_data = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(adc_status && (adc_status.value() & ((1U << 2U) | (1U << 3U))) != 0U)
        << "ADC sets EOC/EOS";
    EXPECT_TRUE(adc_data && adc_data.value() == 2048) << "ADC DR returns configured channel value";
}

TEST(PeripheralTest, SequencesAdcChannelsWithRegisterDerivedTiming) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setInputClockHz(16'000'000U);
    adc.setChannelValue(2, 2002U);
    adc.setChannelValue(3, 3003U);
    const std::uint32_t sequence = 1U | (2U << 6U) | (3U << 12U);
    EXPECT_TRUE(adc.write(0x14, fil::mem::AccessSize::word, (7U << 6U) | (7U << 9U), write_context)
                    .hasValue() &&
                adc.write(0x30, fil::mem::AccessSize::word, sequence, write_context).hasValue())
        << "configures a two-rank ADC sequence with 640.5-cycle sampling";
    // OVRMOD lets the second rank overwrite the first in DR (no DR read between ranks).
    EXPECT_TRUE(adc.write(0x0c, fil::mem::AccessSize::word,
                          (1U << 12U) | (1U << 31U), write_context).hasValue())
        << "overrun overwrites DR";
    EXPECT_TRUE(
        adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue())
        << "starts a register-timed ADC sequence";
    EXPECT_TRUE(loop.runDueEvents(40'812U).events_executed == 0U)
        << "first ADC rank waits for sample and conversion cycles";
    EXPECT_TRUE(loop.runDueEvents(40'813U).events_executed == 1U && adc.samples().size() == 1U &&
                adc.samples()[0].channel == 2U)
        << "first ADC rank completes at its clock-derived deadline";
    EXPECT_TRUE(loop.runDueEvents(81'626U).events_executed == 1U && adc.samples().size() == 2U &&
                adc.samples()[1].channel == 3U)
        << "ADC advances through the configured channel sequence";
    const auto data = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(data && data.value() == 3003U)
        << "ADC data register contains the final sequence rank";
}

TEST(PeripheralTest, LazilySynchronizesUnobservedContinuousAdc) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    trace.setEnabled(false);
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop, &trace);
    adc.setSampleHistoryEnabled(false);
    adc.setConversionDelay(5'000);
    std::vector<fil::sim::SimTimeNs> provider_times;
    adc.setChannelProvider([&](const std::uint32_t, const fil::sim::SimTimeNs now) {
        provider_times.push_back(now);
        return static_cast<std::uint16_t>(now / 5'000U);
    });

    EXPECT_TRUE(adc.write(0x0c, fil::mem::AccessSize::word, 1U << 13U, write_context).hasValue())
        << "enables ADC continuous mode for lazy conversion test";
    EXPECT_TRUE(
        adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue())
        << "starts unobserved continuous ADC conversion";
    EXPECT_TRUE(loop.pending() == 0)
        << "unobserved continuous ADC does not enqueue conversion callbacks";
    EXPECT_TRUE(loop.runDueEvents(25'000).events_executed == 0)
        << "virtual time crosses lazy ADC conversions without callbacks";
    EXPECT_TRUE(provider_times.empty())
        << "lazy ADC defers provider sampling until firmware observes registers";

    const auto status = adc.read(0x00, fil::mem::AccessSize::word, read_context);
    const auto data = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(status && (status.value() & ((1U << 2U) | (1U << 3U))) != 0U)
        << "lazy ADC synchronizes EOC and EOS on MMIO access";
    EXPECT_TRUE(
        data && data.value() == 5U && provider_times == std::vector<fil::sim::SimTimeNs>{25'000})
        << "lazy ADC samples only the most recent due conversion timestamp";
    EXPECT_TRUE(adc.samples().empty() && trace.records().empty())
        << "lazy ADC does not synthesize disabled history or trace diagnostics";

    adc.setSampleHistoryEnabled(true);
    EXPECT_TRUE(loop.pending() == 1)
        << "enabling ADC history restores the exact next conversion event";
    EXPECT_TRUE(loop.runDueEvents(29'999).events_executed == 0)
        << "observable ADC retains its original next deadline";
    EXPECT_TRUE(loop.runDueEvents(30'000).events_executed == 1)
        << "observable continuous ADC fires at the exact next deadline";
    EXPECT_TRUE(adc.samples().size() == 1 && adc.samples().front().time_ns == 30'000)
        << "newly enabled ADC history begins with future conversions only";
}

TEST(PeripheralTest, PreservesObservableAndSingleShotAdcEvents) {
    fil::sim::EventLoop interrupt_loop;
    fil::sim::TraceRecorder interrupt_trace;
    interrupt_trace.setEnabled(false);
    fil::stm32g4::AdcPeripheral interrupt_adc("ADC1", &interrupt_loop, &interrupt_trace);
    interrupt_adc.setConversionDelay(5'000);
    interrupt_adc.setSampleHistoryEnabled(false);
    std::int32_t interrupts = 0;
    interrupt_adc.setInterruptCallback([&]() { ++interrupts; });
    EXPECT_TRUE(
        interrupt_adc.write(0x04, fil::mem::AccessSize::word, 1U << 2U, write_context).hasValue())
        << "enables ADC EOC interrupt";
    EXPECT_TRUE(
        interrupt_adc.write(0x0c, fil::mem::AccessSize::word, 1U << 13U, write_context).hasValue())
        << "enables interrupt-observed continuous ADC mode";
    EXPECT_TRUE(
        interrupt_adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context)
            .hasValue())
        << "starts interrupt-observed continuous ADC";
    EXPECT_TRUE(interrupt_loop.pending() == 1 &&
                interrupt_loop.runDueEvents(5'000).events_executed == 1 && interrupts == 1)
        << "enabled EOC interrupt retains per-conversion scheduling";

    fil::sim::EventLoop single_loop;
    fil::sim::TraceRecorder single_trace;
    single_trace.setEnabled(false);
    fil::stm32g4::AdcPeripheral single_adc("ADC2", &single_loop, &single_trace);
    single_adc.setConversionDelay(5'000);
    single_adc.setSampleHistoryEnabled(false);
    single_adc.setChannelValue(0, 1234);
    EXPECT_TRUE(single_adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context)
            .hasValue())
        << "starts unobserved single-shot ADC";
    EXPECT_TRUE(single_loop.pending() == 1 && single_loop.runDueEvents(5'000).events_executed == 1)
        << "single-shot ADC always retains its exact completion event";
    const auto single_data = single_adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(single_data && single_data.value() == 1234U)
        << "unobserved single-shot ADC still materializes DR";
}

TEST(PeripheralTest, ReportsPeripheralInterruptLevelsAndRependsOnEnable) {
    std::vector<std::pair<std::uint32_t, bool>> levels;

    fil::stm32g4::TimerPeripheral timer("TIM1");
    timer.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });
    levels.clear();
    EXPECT_TRUE(timer.write(0x14, fil::mem::AccessSize::word, 1U, write_context).hasValue());
    EXPECT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word, 1U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 1U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, true));
    EXPECT_TRUE(timer.write(0x10, fil::mem::AccessSize::word, 0U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 2U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, false));

    fil::stm32g4::SpiPeripheral spi;
    levels.clear();
    spi.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });
    levels.clear();
    EXPECT_TRUE(spi.write(0x04, fil::mem::AccessSize::word, 1U << 7U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 1U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, true));
    EXPECT_TRUE(spi.write(0x04, fil::mem::AccessSize::word, 0U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 2U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, false));

    fil::stm32g4::AdcPeripheral adc;
    levels.clear();
    adc.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });
    levels.clear();
    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue());
    EXPECT_TRUE(adc.write(0x04, fil::mem::AccessSize::word, 1U << 2U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 1U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, true));
    EXPECT_TRUE(adc.write(0x04, fil::mem::AccessSize::word, 0U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 2U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, false));

    fil::stm32g4::DmaPeripheral dma("DMA1", 1);
    levels.clear();
    dma.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        levels.emplace_back(line, asserted);
    });
    levels.clear();
    EXPECT_TRUE(dma.write(0x0c, fil::mem::AccessSize::word, 1U, write_context).hasValue());
    EXPECT_TRUE(dma.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 3U), write_context).hasValue());
    EXPECT_TRUE(dma.request(1U));
    ASSERT_EQ(levels.size(), 1U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, true));
    EXPECT_TRUE(dma.write(0x04, fil::mem::AccessSize::word, 1U << 3U, write_context).hasValue());
    ASSERT_EQ(levels.size(), 2U);
    EXPECT_TRUE(levels.back() == std::make_pair(0U, false));
}

TEST(PeripheralTest, AdcInterruptLevelMatchesEnabledStatusBits) {
    fil::sim::EventLoop events;
    fil::stm32g4::AdcPeripheral adc("ADC1", &events);
    adc.setConversionDelay(100U);
    std::vector<bool> levels;
    adc.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        if (line == 0U) levels.push_back(asserted);
    });
    EXPECT_EQ(levels, std::vector<bool>{false});
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(adc.write(0x30U, word, 1U, {})); // Two ranks.
    ASSERT_TRUE(adc.write(0x04U, word, 1U << 3U, {})); // Only EOSIE, not EOCIE.
    ASSERT_TRUE(adc.write(0x08U, word, 1U | (1U << 2U), {}));
    EXPECT_EQ(events.runDueEvents(100U).events_executed, 1U);
    EXPECT_EQ(levels, std::vector<bool>{false}); // First rank: EOC, but no EOS.
    ASSERT_TRUE(adc.write(0x04U, word, 1U << 3U, {}));
    EXPECT_EQ(levels, std::vector<bool>{false}); // IER write must not confuse EOC/EOS.
    EXPECT_EQ(events.runDueEvents(200U).events_executed, 1U);
    EXPECT_EQ(levels, (std::vector<bool>{false, true}));
    ASSERT_TRUE(adc.write(0U, word, 1U << 3U, {})); // W1C EOS leaves EOC set.
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false}));
    ASSERT_TRUE(adc.write(0x04U, word, 1U << 2U, {})); // Enable already-set EOC.
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false, true}));
    ASSERT_TRUE(adc.read(0x40U, word, {})); // DR read acknowledges conversion.
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false, true, false}));
}

TEST(PeripheralTest, DmaOwnerLocalAdcTransferRejectsPublicObserversAndSubstitutions) {
    fil::mem::MemoryBus memory;
    ASSERT_TRUE(memory.mapRam(0x20000000U, 0x100U, "dma-local-ram"));
    fil::sim::TraceRecorder trace;
    fil::stm32g4::DmaPeripheral dma("DMA1", 7U, &memory, nullptr, &trace);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint32_t source = 0x50000040U;
    const auto trusted_generation = dma.interruptLevelCallbackGeneration();
    ASSERT_TRUE(dma.write(0x0cU, word, 2U, {}));
    ASSERT_TRUE(dma.write(0x10U, word, source, {}));
    ASSERT_TRUE(dma.write(0x14U, word, 0x20000000U, {}));
    // Halfword peripheral-to-memory, with a writable-RAM destination.
    ASSERT_TRUE(dma.write(0x08U, word, 1U | (1U << 8U) | (1U << 10U), {}));

    EXPECT_TRUE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, trusted_generation))
        << "diagnostic history alone does not prevent trusted owner-local DMA";
    dma.setTransferHistoryEnabled(false);
    EXPECT_TRUE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, trusted_generation));

    dma.setInterruptCallback([](std::uint32_t) {});
    EXPECT_FALSE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, trusted_generation))
        << "legacy DMA interrupt callback is arbitrary user code";
    dma.setInterruptCallback({});

    dma.setInterruptLevelCallback([](std::uint32_t, bool) {});
    EXPECT_FALSE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, trusted_generation))
        << "public IRQ-level callback replacement invalidates the trusted generation";
    dma.setInterruptLevelCallback({});
    const auto refreshed_generation = dma.interruptLevelCallbackGeneration();
    ASSERT_NE(refreshed_generation, trusted_generation);

    trace.setObserver([](const fil::sim::TraceRecord&) {});
    EXPECT_FALSE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, refreshed_generation))
        << "a real trace observer is an external callback even without retained history";
    trace.setObserver({});
    EXPECT_TRUE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, refreshed_generation));

    fil::mem::MemoryBus replacement;
    ASSERT_TRUE(replacement.mapRam(0x20000000U, 0x100U, "replacement-ram"));
    EXPECT_FALSE(dma.ownerLocalAdcTransferSafe(1U, &replacement, source, refreshed_generation))
        << "the exact MemoryBus identity is part of the transfer certificate";
    dma.setMemory(&replacement);
    EXPECT_FALSE(dma.ownerLocalAdcTransferSafe(1U, &memory, source, refreshed_generation));
    EXPECT_TRUE(dma.ownerLocalAdcTransferSafe(1U, &replacement, source, refreshed_generation));
}

TEST(PeripheralTest, DirectDmaStatusBindingUsesLiveStorageAndPreservesBusReadAccounting) {
    fil::mem::MemoryBus bus;
    fil::stm32g4::DmaPeripheral dma("DMA1", 8U);
    fil::stm32g4::UsartPeripheral usart;
    fil::mem::MmioRouter router(0x40020000U, 0x1000U, "router");
    ASSERT_TRUE(router.map(0U, dma.size(), dma, "dma"));
    ASSERT_TRUE(router.map(0x800U, usart.size(), usart, "usart"));
    ASSERT_TRUE(bus.mapMmio(0x40020000U, 0x1000U, router, "peripherals"));
    ASSERT_TRUE(bus.mapAlias(0x50000000U, 0x40020000U, 0x1000U, "alias"));
    fil::mem::MemoryBus::DirectMmioReadWord word;
    fil::mem::MemoryBus::DirectMmioEffects effects;
    const auto checkpoint = bus.sideEffectCheckpoint();
    const auto generation = bus.sideEffectGeneration();
    ASSERT_TRUE(bus.directMmioReadWord(0x40020000U, word, effects));
    ASSERT_NE(word.value, nullptr); EXPECT_EQ(*word.value, 0U);
    EXPECT_EQ(bus.sideEffectCheckpoint().mmio_generation, checkpoint.mmio_generation);
    EXPECT_EQ(bus.sideEffectGeneration(), generation);
    for (const auto address : {0x40020001U,0x40020004U,0x400207fcU,0x40020800U,0x50000000U,0xfffffffcU}) {
        EXPECT_FALSE(bus.directMmioReadWord(address, word, effects));
        EXPECT_EQ(word.address, 0x40020000U);
    }
    EXPECT_TRUE(router.unknownAccesses().empty());
    fil::mem::MemoryBus::DirectMmioWriteWord write;
    ASSERT_TRUE(bus.directMmioWriteWord(0x40020004U, write, effects));
    ASSERT_NE(write.operation.execute, nullptr);
    for (const auto address : {0x40020000U,0x40020005U,0x40020800U,0x50000004U}) {
        EXPECT_FALSE(bus.directMmioWriteWord(address, write, effects));
        EXPECT_EQ(write.address, 0x40020004U);
    }
    bus.setReversibleRamOnly(true);
    EXPECT_FALSE(bus.directMmioWriteWord(0x40020004U, write, effects));
    bus.setReversibleRamOnly(false);
    bus.setSharedMmioTrapping(true);
    EXPECT_FALSE(bus.directMmioWriteWord(0x40020004U, write, effects));
    EXPECT_FALSE(bus.directMmioReadWord(0x40020000U, word, effects));
    bus.setSharedMmioTrapping(false); bus.setAllMmioTrapping(true);
    EXPECT_FALSE(bus.directMmioWriteWord(0x40020004U, write, effects));
    EXPECT_FALSE(bus.directMmioReadWord(0x40020000U, word, effects));
    bus.setAllMmioTrapping(false);
    constexpr auto width = fil::mem::AccessSize::word;
    ASSERT_TRUE(dma.write(0x0cU, width, 1U, {})); ASSERT_TRUE(dma.write(0x08U, width, 1U, {}));
    ASSERT_TRUE(dma.request(1U)); // Missing bus produces live TEIF/GIF.
    EXPECT_EQ(*word.value, 9U);
    const auto before = bus.sideEffectCheckpoint(); const auto side = bus.sideEffectGeneration();
    EXPECT_EQ(bus.read32(0x40020000U).value(), 9U);
    EXPECT_EQ(bus.sideEffectCheckpoint().mmio_generation, before.mmio_generation + 1U);
    EXPECT_EQ(bus.sideEffectGeneration(), side + 1U);
    const auto direct = *word.value;
    ++*effects.mmio_generation; ++*effects.side_effect_generation;
    EXPECT_EQ(direct, 9U);
    EXPECT_EQ(bus.sideEffectCheckpoint().mmio_generation, before.mmio_generation + 2U);
    EXPECT_EQ(bus.sideEffectGeneration(), side + 2U);
    EXPECT_EQ(bus.sideEffectCheckpoint().mutation_sequence, before.mutation_sequence);
    ASSERT_TRUE(dma.write(4U, width, 1U, {})); EXPECT_EQ(*word.value, 0U);
    const auto* storage = word.value; dma.reset();
    ASSERT_TRUE(bus.directMmioReadWord(0x40020000U, word, effects));
    EXPECT_EQ(word.value, storage); EXPECT_EQ(*storage, 0U);
}

TEST(PeripheralTest, GuardedDmaClearMatchesCheckedWritesAndRechecksLiveInterruptEnables) {
    for (const auto channels : {1U,7U,8U}) {
        fil::stm32g4::DmaPeripheral direct("DMA", channels), checked("DMA", channels);
        auto operation = direct.directWriteWord(4U); ASSERT_NE(operation.execute, nullptr);
        EXPECT_EQ(direct.directWriteWord(0U).execute, nullptr);
        auto* status = const_cast<std::uint32_t*>(direct.directReadWord(0U));
        auto* reference = const_cast<std::uint32_t*>(checked.directReadWord(0U));
        std::uint32_t seed = 0xabcdef12U;
        for (unsigned i = 0U; i < 2048U; ++i) {
            seed = seed * 1664525U + 1013904223U; *status = *reference = seed;
            seed = seed * 1664525U + 1013904223U;
            ASSERT_TRUE(operation.execute(operation.context, seed));
            ASSERT_TRUE(checked.write(4U, fil::mem::AccessSize::word, seed, {}));
            EXPECT_EQ(*status, *reference) << channels << '/' << i;
            EXPECT_EQ(direct.peekRegister(4U), checked.peekRegister(4U));
        }
        unsigned events = 0U;
        direct.setInterruptLevelCallback([&](std::uint32_t, bool) { ++events; });
        *status = 9U;
        ASSERT_TRUE(direct.write(8U, fil::mem::AccessSize::word, 8U, {})); // Live TEIE after binding.
        const auto before = events;
        EXPECT_FALSE(operation.execute(operation.context, 15U));
        EXPECT_EQ(*status, 9U); EXPECT_EQ(events, before);
        ASSERT_TRUE(direct.write(4U, fil::mem::AccessSize::word, 15U, {}));
        EXPECT_EQ(*status, 0U); EXPECT_EQ(events, before + 1U);
        EXPECT_TRUE(operation.execute(operation.context, 0U)); // No level changes, so no callback is needed.
        ASSERT_TRUE(direct.write(8U, fil::mem::AccessSize::word, 0U, {}));
        EXPECT_TRUE(operation.execute(operation.context, 15U));
    }
}

TEST(PeripheralTest, DeviceLocalDmaClearsDeassertInOrderAndObserverReplacementRevokesPermission) {
    for (const auto channels : {1U,7U,8U}) {
        fil::stm32g4::DmaPeripheral dma("DMA", channels);
        std::array<std::uint32_t,64U> events{}; std::size_t count = 0U;
        dma.setDeviceLocalInterruptLevelCallback([&](std::uint32_t line, bool asserted) {
            events[count++] = line * 2U + (asserted ? 1U : 0U);
        });
        auto operation = dma.directWriteWord(4U); ASSERT_NE(operation.execute, nullptr);
        auto* status = const_cast<std::uint32_t*>(dma.directReadWord(0U));
        *status = 0x99999999U;
        for (std::uint32_t channel = 0U; channel < channels; ++channel)
            ASSERT_TRUE(dma.write(8U + channel * 20U, fil::mem::AccessSize::word, 8U, {}));
        const auto start = count;
        ASSERT_TRUE(operation.execute(operation.context, 0x11111111U));
        EXPECT_EQ(count - start, channels);
        for (std::uint32_t channel = 0U; channel < channels; ++channel) EXPECT_EQ(events[start + channel], channel * 2U);
        const auto active = UINT32_MAX >> (32U - channels * 4U);
        EXPECT_EQ(*status & active, 0U);
        // An unexpected assertion is refused even with trusted routing.
        *status |= 9U; const auto before = count;
        EXPECT_FALSE(operation.execute(operation.context, 0U)); EXPECT_EQ(count, before);
        EXPECT_EQ(*status & 15U, 9U);
        ASSERT_TRUE(operation.execute(operation.context, 15U));
        bool replace = true;
        unsigned observed = 0U;
        dma.setDeviceLocalInterruptLevelCallback([&](std::uint32_t, bool) {
            if (replace) {
                replace = false;
                dma.setInterruptLevelCallback([&](std::uint32_t, bool) { ++observed; });
            }
        });
        *status |= 9U;
        ASSERT_TRUE(dma.write(8U, fil::mem::AccessSize::word, 8U, {}));
        const auto observations = observed;
        EXPECT_FALSE(operation.execute(operation.context, 15U));
        EXPECT_EQ(observed, observations); EXPECT_EQ(*status & 15U, 9U);
        ASSERT_TRUE(dma.write(4U, fil::mem::AccessSize::word, 15U, {}));
        EXPECT_EQ(observed, observations + 1U);
    }
}

TEST(PeripheralTest, DmaGlobalFlagClearDeassertsOnlySelectedChannel) {
    fil::stm32g4::DmaPeripheral dma("DMA1", 8U);
    std::uint32_t levels = 0U;
    dma.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        if (asserted) levels |= 1U << line;
        else levels &= ~(1U << line);
    });
    constexpr auto word = fil::mem::AccessSize::word;
    for (const std::uint32_t channel : {1U, 8U}) {
        const std::uint32_t base = 0x08U + (channel - 1U) * 0x14U;
        ASSERT_TRUE(dma.write(base + 4U, word, 1U, {}));
        ASSERT_TRUE(dma.write(base, word, 1U, {}));
        ASSERT_TRUE(dma.request(channel)); // No memory attached: TEIF, interrupt disabled.
        EXPECT_EQ(levels & (1U << (channel - 1U)), 0U);
        ASSERT_TRUE(dma.write(base, word, 1U << 3U, {})); // Enable TEIE after flag set.
        EXPECT_NE(levels & (1U << (channel - 1U)), 0U);
    }
    EXPECT_EQ(levels, 0x81U);
    ASSERT_TRUE(dma.write(0x04U, word, 1U, {})); // CGIF1 clears TEIF1 as well.
    EXPECT_EQ(levels, 0x80U);
    EXPECT_EQ(dma.peekRegister(0U), 0x90000000U);
    ASSERT_TRUE(dma.write(0x07U, fil::mem::AccessSize::byte, 0x10U, {})); // CGIF8.
    EXPECT_EQ(levels, 0U);
    EXPECT_EQ(dma.peekRegister(0U), 0U);
}

TEST(PeripheralTest, UsartTransmissionCompleteCanBeAcknowledged) {
    fil::stm32g4::UsartPeripheral usart;
    std::vector<bool> levels;
    usart.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        if (line == 0U) levels.push_back(asserted);
    });
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(usart.write(0U, word, 1U | (1U << 6U), {})); // TCIE and UE.
    EXPECT_EQ(levels, (std::vector<bool>{false, true}));
    ASSERT_TRUE(usart.write(0x20U, word, 1U << 6U, {})); // TCCF.
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false}));
    ASSERT_TRUE(usart.read(0x1cU, word, {})); // Status read must not reassert TC.
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false}));
    ASSERT_TRUE(usart.write(0x28U, word, 0x42U, {}));
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false, true}));
    usart.reset();
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false, true, false}));
}

TEST(PeripheralTest, CompletesDmaAndWatchdogSideEffects) {
    fil::mem::MemoryBus memory;
    EXPECT_TRUE(memory.mapRam(0x20000000U, 64, "dma-ram").hasValue()) << "maps DMA test RAM";
    EXPECT_TRUE(memory.write32(0x20000000U, 0x11223344U).hasValue()) << "initializes DMA source";
    fil::stm32g4::DmaPeripheral dma("DMA1", 7, &memory);
    std::int32_t dma_interrupts = 0;
    dma.setInterruptCallback([&](const std::uint32_t channel) {
        if (channel == 1U) ++dma_interrupts;
    });
    EXPECT_TRUE(dma.write(0x0c, fil::mem::AccessSize::word, 1, write_context).hasValue())
        << "sets DMA item count";
    EXPECT_TRUE(dma.write(0x10, fil::mem::AccessSize::word, 0x20000020U, write_context).hasValue())
        << "sets DMA peripheral address";
    EXPECT_TRUE(dma.write(0x14, fil::mem::AccessSize::word, 0x20000000U, write_context).hasValue())
        << "sets DMA memory address";
    const std::uint32_t control = 1U | (1U << 1U) | (1U << 4U) | (2U << 8U) | (2U << 10U);
    EXPECT_TRUE(dma.write(0x08, fil::mem::AccessSize::word, control, write_context).hasValue())
        << "enables a request-driven DMA channel";
    EXPECT_TRUE(dma.request(1)) << "peripheral request services the DMA channel";
    const auto copied = memory.read32(0x20000020U);
    const auto dma_status = dma.read(0, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(copied && copied.value() == 0x11223344U)
        << "DMA copies configured data through MemoryBus";
    EXPECT_TRUE(dma_status && (dma_status.value() & (1U << 1U)) != 0U)
        << "DMA sets channel transfer-complete flag";
    EXPECT_TRUE(dma_interrupts == 1 && dma.transferLog().front().success)
        << "DMA signals completion callback";
    dma.setTransferHistoryEnabled(false);
    EXPECT_TRUE(dma.write(0x0c, fil::mem::AccessSize::word, 1, write_context).hasValue() &&
                dma.write(0x08, fil::mem::AccessSize::word, control, write_context).hasValue() &&
                dma.request(1) && dma.transferLog().size() == 1U)
        << "DMA can service requests without retaining diagnostic history";

    fil::stm32g4::DmamuxPeripheral dmamux;
    const std::uint64_t initial_routing = dmamux.routingGeneration();
    EXPECT_TRUE(dmamux.write(0, fil::mem::AccessSize::word, 36, write_context).hasValue())
        << "stores DMAMUX request selection";
    EXPECT_TRUE(dmamux.requestForChannel(0) == 36 && dmamux.routingGeneration() > initial_routing)
        << "DMAMUX exposes and versions the selected request";

    fil::sim::EventLoop loop;
    fil::stm32g4::IwdgPeripheral watchdog(true, &loop);
    std::int32_t resets = 0;
    watchdog.setResetCallback([&]() { ++resets; });
    EXPECT_TRUE(watchdog.write(0, fil::mem::AccessSize::word, 0x5555U, write_context).hasValue())
        << "unlocks watchdog registers";
    EXPECT_TRUE(watchdog.write(8, fil::mem::AccessSize::word, 0, write_context).hasValue())
        << "sets watchdog reload counter";
    EXPECT_TRUE(watchdog.write(0, fil::mem::AccessSize::word, 0xccccU, write_context).hasValue())
        << "starts watchdog";
    EXPECT_TRUE(loop.runDueEvents(124999).events_executed == 0)
        << "watchdog remains armed before timeout";
    // RM0440 §35.3.1: 0xCCCC starts counting from 0xFFF (0x1000 ticks at /4).
    EXPECT_TRUE(loop.runDueEvents(512'000'000U).events_executed == 1 && resets == 1)
        << "watchdog requests reset at deterministic timeout";
}

TEST(PeripheralTest, DecimatesContinuousAdcScansWithoutDriftingSchedule) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    trace.setEnabled(false);
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop, &trace);
    adc.setConversionDelay(5'000);
    adc.setDecimation(4);
    EXPECT_TRUE(adc.decimation() == 4U) << "decimation factor is retained";
    adc.setChannelProvider([&](const std::uint32_t, const fil::sim::SimTimeNs now) {
        return static_cast<std::uint16_t>(now / 5'000U);
    });
    std::int32_t interrupts = 0;
    adc.setInterruptCallback([&]() { ++interrupts; });
    EXPECT_TRUE(
        adc.write(0x04, fil::mem::AccessSize::word, (1U << 2U) | (1U << 3U), write_context)
                .hasValue() &&
            adc.write(0x0c, fil::mem::AccessSize::word,
                      (1U << 13U) | (1U << 12U) | (1U << 31U), write_context).hasValue())
        << "enables EOC/EOS interrupts and continuous mode";
    EXPECT_TRUE(
        adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue())
        << "starts decimated continuous ADC";

    EXPECT_TRUE(loop.runDueEvents(5'000).events_executed == 1 && interrupts == 1)
        << "kept scan zero materializes on schedule";
    const auto first = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(first && first.value() == 1U) << "DR holds scan zero value";
    // DR acknowledges EOC only; EOS requires its explicit W1C acknowledgement.
    ASSERT_TRUE(adc.write(0U, fil::mem::AccessSize::word, 1U << 3U, write_context));
    EXPECT_TRUE(loop.runDueEvents(19'999).events_executed == 0)
        << "skipped scans enqueue no per-conversion events";
    EXPECT_TRUE(loop.runDueEvents(20'000).events_executed == 1 && interrupts == 1)
        << "decimation gap lands without side effects";
    const auto flags = adc.read(0, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(flags && (flags.value() & ((1U << 2U) | (1U << 3U))) == 0U)
        << "skipped scans raise no EOC/EOS flags";
    EXPECT_TRUE(loop.runDueEvents(25'000).events_executed == 1 && interrupts == 2)
        << "kept scan four materializes without phase drift";
    const auto kept = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(kept && kept.value() == 5U)
        << "kept scans observe exact scheduled timestamps";
    EXPECT_TRUE(adc.samples().size() == 2U && adc.samples()[1].time_ns == 25'000)
        << "sample history records kept scans only";
}

TEST(PeripheralTest, DecimationSkipsMultiRankScansAsWholeScans) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    trace.setEnabled(false);
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop, &trace);
    adc.setConversionDelay(5'000);
    adc.setDecimation(2);
    adc.setChannelValue(2, 2002U);
    adc.setChannelValue(3, 3003U);
    std::vector<std::uint32_t> converted;
    adc.setSampleCallback([&](const fil::stm32g4::AdcSample& sample) {
        converted.push_back(sample.channel);
    });
    const std::uint32_t sequence = 1U | (2U << 6U) | (3U << 12U);
    EXPECT_TRUE(
        adc.write(0x0c, fil::mem::AccessSize::word,
                  (1U << 13U) | (1U << 12U) | (1U << 31U), write_context).hasValue() &&
        adc.write(0x30, fil::mem::AccessSize::word, sequence, write_context).hasValue())
        << "configures continuous two-rank ADC sequence";
    EXPECT_TRUE(
        adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context).hasValue())
        << "starts decimated ADC sequence";

    EXPECT_TRUE(loop.runDueEvents(10'000).events_executed == 2 && converted.size() == 2U)
        << "kept scan converts every rank in order";
    EXPECT_TRUE((converted == std::vector<std::uint32_t>{2U, 3U}))
        << "rank order matches the configured sequence";
    EXPECT_TRUE(loop.runDueEvents(20'000).events_executed == 1 && converted.size() == 2U)
        << "skipped scan jumps in one event without DMA requests";
    EXPECT_TRUE(loop.runDueEvents(30'000).events_executed == 2 && converted.size() == 4U)
        << "next kept scan resumes on schedule";
    EXPECT_TRUE((converted == std::vector<std::uint32_t>{2U, 3U, 2U, 3U}))
        << "decimation preserves multi-rank DMA alignment";
    const auto data = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(data && data.value() == 3003U) << "DR holds the last kept rank value";
}

TEST(PeripheralTest, DecimationNeverSkipsSingleShotAdc) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    trace.setEnabled(false);
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop, &trace);
    adc.setConversionDelay(5'000);
    adc.setDecimation(4);
    adc.setChannelValue(0, 1234);
    std::int32_t interrupts = 0;
    adc.setInterruptCallback([&]() { ++interrupts; });
    EXPECT_TRUE(
        adc.write(0x04, fil::mem::AccessSize::word, 1U << 2U, write_context).hasValue())
        << "enables single-shot EOC interrupt";
    for (std::int32_t shot = 0; shot < 3; ++shot) {
        EXPECT_TRUE(
            adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context)
                .hasValue())
            << "starts single-shot ADC";
        EXPECT_TRUE(loop.runDueEvents(loop.now() + 5'000).events_executed == 1)
            << "single-shot conversion keeps its exact event";
    }
    EXPECT_TRUE(interrupts == 3) << "decimation never skips single-shot conversions";
    const auto data = adc.read(0x40, fil::mem::AccessSize::word, read_context);
    EXPECT_TRUE(data && data.value() == 1234U) << "single-shot DR is unaffected";
}

TEST(PeripheralTest, DecimationFactorZeroMeansOne) {
    fil::stm32g4::AdcPeripheral adc;
    adc.setDecimation(0);
    EXPECT_TRUE(adc.decimation() == 1U) << "zero decimation clamps to exact mode";
}

// RM0440 §7.4.1: ON is software controlled; RDY is read-only hardware status.
TEST(PeripheralTest, RccReadyFlagsMirrorEnableAndHonorAbsentHse) {
    fil::stm32g4::RccPeripheral present(true), absent(false);
    constexpr auto word = fil::mem::AccessSize::word;
    // Valid PLL source so PLLRDY is meaningful (RM0440 §7.4.4 PLLSRC=10).
    ASSERT_TRUE(present.write(0x0c, word, 2U | (16U << 8U) | (1U << 24U), write_context));
    ASSERT_TRUE(present.write(0, word, (1U << 8U) | (1U << 16U) | (1U << 24U), write_context));
    auto cr = present.read(0, word, read_context);
    ASSERT_TRUE(cr);
    EXPECT_EQ(cr.value() & ((1U << 8U) | (1U << 10U) | (1U << 16U) | (1U << 17U) |
                            (1U << 24U) | (1U << 25U)),
              (1U << 8U) | (1U << 10U) | (1U << 16U) | (1U << 17U) |
                  (1U << 24U) | (1U << 25U));
    ASSERT_TRUE(present.write(0, word, 0, write_context));
    cr = present.read(0, word, read_context);
    ASSERT_TRUE(cr);
    // RM0440 §7.4.1: HSION is set by hardware while HSI16 is used directly or
    // indirectly as SYSCLK, so clearing it is ignored and HSIRDY stays high.
    // HSE and PLL are ordinary software enables and do drop.
    // CONFLICT: model clears HSION/HSIRDY because it does not enforce the
    // hardware override (implementation yields 0 for all four bits).
    EXPECT_EQ(cr.value() & ((1U << 8U) | (1U << 10U) | (1U << 17U) | (1U << 25U)),
              (1U << 8U) | (1U << 10U));
    ASSERT_TRUE(absent.write(0, word, 1U << 16U, write_context));
    cr = absent.read(0, word, read_context);
    ASSERT_TRUE(cr);
    EXPECT_EQ(cr.value() & (1U << 16U), 1U << 16U);
    EXPECT_EQ(cr.value() & (1U << 17U), 0U);
}

// RM0440 §7.4.27–29: ON is writable; LSERDY/LSIRDY/HSI48RDY are status fields.
TEST(PeripheralTest, RccLowSpeedAndRecoveryOscillatorsMirrorOnAndHardwareReady) {
    fil::stm32g4::RccPeripheral rcc;
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(rcc.write(0x90, word, 1U, write_context));
    ASSERT_TRUE(rcc.write(0x94, word, 1U, write_context));
    ASSERT_TRUE(rcc.write(0x98, word, 1U, write_context));
    EXPECT_EQ(rcc.read(0x90, word, read_context).value() & 3U, 3U);
    EXPECT_EQ(rcc.read(0x94, word, read_context).value() & 3U, 3U);
    EXPECT_EQ(rcc.read(0x98, word, read_context).value() & 3U, 3U);
    // Writing RDY alone cannot keep it high when its matching ON control is zero.
    ASSERT_TRUE(rcc.write(0x90, word, 2U, write_context));
    ASSERT_TRUE(rcc.write(0x94, word, 2U, write_context));
    ASSERT_TRUE(rcc.write(0x98, word, 2U, write_context));
    EXPECT_EQ(rcc.read(0x90, word, read_context).value() & 3U, 0U);
    EXPECT_EQ(rcc.read(0x94, word, read_context).value() & 3U, 0U);
    EXPECT_EQ(rcc.read(0x98, word, read_context).value() & 3U, 0U);
    ASSERT_TRUE(rcc.write(0x90, word, 1U, write_context));
    EXPECT_EQ(rcc.read(0x90, word, read_context).value() & 3U, 3U);
}

// RM0440 §7.2.4, §7.4.3–4: actual SW encodings are HSI16/HSE/PLL for 01/10/11.
TEST(PeripheralTest, RccSysclkPllCalculationIsExplicitlyPermissive) {
    fil::stm32g4::RccPeripheral rcc(true, 8'000'000U);
    constexpr auto word = fil::mem::AccessSize::word;
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);
    // PLLSRC=11 (HSE), PLLN=20, PLLR=01 (/4), PLLREN=1. RM0440 §7.4.4.
    ASSERT_TRUE(rcc.write(0x0c, word, 3U | (20U << 8U) | (1U << 24U) | (1U << 25U), write_context));
    ASSERT_TRUE(rcc.write(0, word, 1U << 24U, write_context)); // PLLON; model makes PLLRDY immediate.
    ASSERT_TRUE(rcc.write(0x08, word, 3U, write_context));
    EXPECT_EQ(rcc.systemClockHz(), 40'000'000U); // HSE(8 MHz) * N(20) / R(4).
    ASSERT_TRUE(rcc.write(0x08, word, 2U, write_context));
    EXPECT_EQ(rcc.systemClockHz(), 8'000'000U);
    ASSERT_TRUE(rcc.write(0x08, word, 1U, write_context));
    EXPECT_EQ(rcc.systemClockHz(), 16'000'000U);

    fil::stm32g4::RccPeripheral no_hse(false, 8'000'000U);
    ASSERT_TRUE(no_hse.write(0x08, word, 2U, write_context));
    EXPECT_EQ(no_hse.systemClockHz(), 16'000'000U); // HSE never ready: stay on HSI16.
    // RM0440 §7.4.3: SWS is set by hardware to the clock actually used. With no
    // HSE the switch cannot complete, so SWS must remain 01 (HSI16).
    // CONFLICT: model reports SWS=10 (implementation yields 0x08).
    EXPECT_EQ(no_hse.read(0x08, word, read_context).value() & 0x0cU, 0x04U);
}

// RM0440 §7.4.6–7: CICR write-one-to-clear corresponding CIFR flags.
TEST(PeripheralTest, RccCicrClearsOnlyWrittenFlagsAndResetRestoresStartup) {
    constexpr auto word = fil::mem::AccessSize::word;
    // CIFR is hardware-owned status: software writes cannot seed flags.
    fil::stm32g4::RccPeripheral seeded;
    ASSERT_TRUE(seeded.write(0x1c, word, 0x3fU, write_context));
    EXPECT_EQ(seeded.read(0x1c, word, read_context).value(), 0U)
        << "RM0440 §7.4.6 CIFR is read-only";
    ASSERT_TRUE(seeded.write(0x20, word, 1U << 3U, write_context));
    EXPECT_EQ(seeded.read(0x1c, word, read_context).value(), 0U)
        << "clearing an unset flag has no effect";

    // CSSF (bit 8) is set by hardware on an HSE failure while CSS is enabled.
    // An absent HSE is such a failure; CICR must clear only the written flag.
    fil::stm32g4::RccPeripheral rcc(false);
    ASSERT_TRUE(rcc.write(0, word, (1U << 16U) | (1U << 19U), write_context)); // HSEON|CSSON
    ASSERT_TRUE(rcc.write(0x08, word, 2U, write_context));                    // request HSE
    auto flags = rcc.read(0x1c, word, read_context);
    ASSERT_TRUE(flags);
    ASSERT_NE(flags.value() & (1U << 8U), 0U) << "CSSF set by HSE failure";
    ASSERT_TRUE(rcc.write(0x20, word, 1U << 3U, write_context)); // clear unrelated
    EXPECT_NE(rcc.read(0x1c, word, read_context).value() & (1U << 8U), 0U);
    ASSERT_TRUE(rcc.write(0x20, word, 1U << 8U, write_context)); // clear CSSF
    EXPECT_EQ(rcc.read(0x1c, word, read_context).value() & (1U << 8U), 0U);

    rcc.reset();
    EXPECT_EQ(rcc.read(0x1c, word, read_context).value(), 0U);
    EXPECT_EQ(rcc.read(0, word, read_context).value() & ((1U << 8U) | (1U << 10U)),
              (1U << 8U) | (1U << 10U));
}

// RM0440 §6.4.1, §6.4.9, §6.4.22: reset VOS=01, VOSF read-only, CR5.R1MODE.
TEST(PeripheralTest, PwrResetVoltageRangeAndBoostFieldAreStable) {
    fil::stm32g4::PwrPeripheral pwr;
    constexpr auto word = fil::mem::AccessSize::word;
    EXPECT_EQ(pwr.read(0, word, read_context).value() & (3U << 9U), 1U << 9U);
    EXPECT_EQ(pwr.read(0x14, word, read_context).value() & (1U << 10U), 0U);
    ASSERT_TRUE(pwr.write(0, word, 2U << 9U, write_context));
    EXPECT_EQ(pwr.read(0, word, read_context).value() & (3U << 9U), 2U << 9U);
    EXPECT_EQ(pwr.read(0x14, word, read_context).value() & (1U << 10U), 0U);
    ASSERT_TRUE(pwr.write(0x80, word, 0U, write_context));
    EXPECT_EQ(pwr.read(0x80, word, read_context).value() & (1U << 8U), 0U);
    pwr.reset();
    EXPECT_EQ(pwr.read(0, word, read_context).value(), 1U << 9U);
    // CR5 survives system reset (POR-only); R1MODE stays cleared.
    EXPECT_EQ(pwr.read(0x80, word, read_context).value(), 0U);
    // VOSF is deliberately simplified to always complete immediately; no regulator delay modeled.
}

// RM0440 §9.3.5, §9.4.5–7, §9.4.11: set wins simultaneous BSRR set/reset.
TEST(PeripheralTest, GpioBsrrPriorityBrrSubwordAndExternalRelease) {
    fil::stm32g4::GpioPeripheral gpio("GPIOC");
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr auto half = fil::mem::AccessSize::halfword;
    constexpr auto byte = fil::mem::AccessSize::byte;
    ASSERT_TRUE(gpio.write(0x14, half, 0U, write_context));
    ASSERT_TRUE(gpio.write(0x18, word, (1U << 2U) | (1U << (16U + 2U)) | (1U << 4U), write_context));
    EXPECT_EQ(gpio.read(0x14, word, read_context).value(), (1U << 2U) | (1U << 4U));
    ASSERT_TRUE(gpio.write(0x28, byte, 1U << 4U, write_context));
    EXPECT_EQ(gpio.read(0x14, word, read_context).value(), 1U << 2U);
    EXPECT_EQ(gpio.read(0x18, word, read_context).value(), 0U);
    ASSERT_TRUE(gpio.write(0, word, 1U << 2U, write_context)); // pin 1 output
    ASSERT_TRUE(gpio.write(0x14, word, 1U << 1U, write_context));
    gpio.setInput(1, false);
    EXPECT_EQ(gpio.read(0x10, word, read_context).value() & (1U << 1U), 0U);
    gpio.releaseInput(1);
    EXPECT_EQ(gpio.read(0x10, word, read_context).value() & (1U << 1U), 1U << 1U);
    EXPECT_EQ(gpio.read(0x10, word, read_context).value() & 0xffff0000U, 0U);
}

// RM0440 §9.4.1: GPIOA=ABFFFFFF, GPIOB=FFFFFEBF, ports C–G=FFFFFFFF.
TEST(PeripheralTest, GpioResetRestoresPortSpecificDebugPinModes) {
    fil::stm32g4::GpioPeripheral port_a("GPIOA"), port_b("GPIOB"), port_c("GPIOC");
    constexpr auto word = fil::mem::AccessSize::word;
    EXPECT_EQ(port_a.read(0, word, read_context).value(), 0xabffffffU);
    EXPECT_EQ(port_b.read(0, word, read_context).value(), 0xfffffebfU);
    EXPECT_EQ(port_c.read(0, word, read_context).value(), 0xffffffffU);
    port_a.reset();
    EXPECT_EQ(port_a.read(0, word, read_context).value(), 0xabffffffU);
}

TEST(PeripheralTest, AdcControlFlagsAndStatusClearing) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(10U);
    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, (1U << 31U), write_context));
    EXPECT_EQ(adc.read(0x08, fil::mem::AccessSize::word, read_context).value() & (1U << 31U), 0U)
        << "ADCAL is modeled as immediate calibration completion";
    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_NE(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "ADEN immediately reports ADRDY in this model";

    EXPECT_TRUE(adc.write(0x04, fil::mem::AccessSize::word, (1U << 2U) | (1U << 3U), write_context));
    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context));
    ASSERT_EQ(loop.runDueEvents(10U).events_executed, 1U);
    EXPECT_NE(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 0x0cU, 0U);
    EXPECT_TRUE(adc.write(0x00, fil::mem::AccessSize::word, 1U << 3U, write_context));
    EXPECT_EQ(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 0x0cU, 1U << 2U)
        << "clearing EOS leaves EOC asserted";
    EXPECT_TRUE(adc.write(0x00, fil::mem::AccessSize::word, 1U << 2U, write_context));
    EXPECT_EQ(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 0x0cU, 0U)
        << "clearing EOC leaves EOS clear";

    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context));
    ASSERT_EQ(loop.runDueEvents(20U).events_executed, 1U);
    EXPECT_NE(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 0x0cU, 0U);
    EXPECT_EQ(adc.read(0x40, fil::mem::AccessSize::word, read_context).value(), 0U);
    EXPECT_EQ(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 0x0cU, 1U << 3U)
        << "a DR read clears EOC but not EOS; EOS requires ISR W1C";
    EXPECT_TRUE(adc.write(0x00, fil::mem::AccessSize::word, 1U << 3U, write_context));
    EXPECT_EQ(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 0x0cU, 0U);

    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context));
    EXPECT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 1U), write_context));
    EXPECT_EQ(adc.read(0x08, fil::mem::AccessSize::word, read_context).value() & 7U, 0U);
    EXPECT_EQ(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "ADDIS clears ADEN/ADSTART and ADRDY, and cancels conversion";
    EXPECT_EQ(loop.pending(), 0U);
}

TEST(PeripheralTest, AdcSamplingSelectorsAndResolutionTimingCoverSmprBoundary) {
    constexpr std::array<std::uint32_t, 8> sample_half_cycles{5U, 13U, 25U, 49U, 95U, 185U, 495U, 1281U};
    constexpr std::array<std::uint32_t, 4> conversion_half_cycles{25U, 21U, 17U, 13U};
    for (std::uint32_t resolution = 0; resolution < 4U; ++resolution) {
        for (std::uint32_t selector = 0; selector < 8U; ++selector) {
            fil::sim::EventLoop loop;
            fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
            adc.setInputClockHz(16'000'000U);
            std::vector<fil::stm32g4::AdcSample> samples;
            adc.setSampleCallback([&](const fil::stm32g4::AdcSample& sample) { samples.push_back(sample); });
            const std::uint32_t exact_half_cycles = sample_half_cycles[selector] + conversion_half_cycles[resolution];
            const std::uint32_t delay_ns = (exact_half_cycles * 500U + 15U) / 16U;
            ASSERT_TRUE(adc.write(0x0c, fil::mem::AccessSize::word, resolution << 3U, write_context));
            ASSERT_TRUE(adc.write(0x14, fil::mem::AccessSize::word,
                selector << 27U, write_context)); // CH9
            ASSERT_TRUE(adc.write(0x18, fil::mem::AccessSize::word, selector, write_context)); // CH10
            ASSERT_TRUE(adc.write(0x30, fil::mem::AccessSize::word, 1U | (9U << 6U) | (10U << 12U), write_context));
            ASSERT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context));
            ASSERT_EQ(loop.runDueEvents(delay_ns - 1U).events_executed, 0U)
                << "selector=" << selector << " RES=" << resolution;
            ASSERT_EQ(loop.runDueEvents(delay_ns).events_executed, 1U)
                << "selector=" << selector << " RES=" << resolution;
            ASSERT_EQ(samples.size(), 1U);
            EXPECT_EQ(samples[0].channel, 9U);
            EXPECT_EQ(samples[0].time_ns, delay_ns);
            ASSERT_EQ(loop.runDueEvents(delay_ns * 2U).events_executed, 1U);
            ASSERT_EQ(samples.size(), 2U);
            EXPECT_EQ(samples[1].channel, 10U)
                << "validates SMPR1 channel 9 / SMPR2 channel 10 boundary";
            EXPECT_EQ(samples[1].time_ns, delay_ns * 2U);
        }
    }
}

// RM0440 21.7.6: SMPPLUS affects the shortest selection in both SMPR banks.
TEST(PeripheralTest, AdcSamplePlusAddsOneCycleToShortestSample) {
    // Channels 0-9 use SMPR1, 10-18 use SMPR2; channel 19 does not exist.
    for (const std::uint32_t channel : {0U, 9U, 10U, 18U}) {
        fil::sim::EventLoop loop;
        fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
        adc.setInputClockHz(16'000'000U);
        ASSERT_TRUE(adc.write(0x30U, fil::mem::AccessSize::word, channel << 6U, write_context));
        ASSERT_TRUE(adc.write(0x14U, fil::mem::AccessSize::word, 1U << 31U, write_context));
        ASSERT_TRUE(adc.write(0x08U, fil::mem::AccessSize::word, 5U, write_context));
        EXPECT_EQ(loop.runDueEvents(999U).events_executed, 0U);
        EXPECT_EQ(loop.runDueEvents(1'000U).events_executed, 1U)
            << "SMPPLUS adds one sample cycle for channel " << channel;
    }
}

TEST(PeripheralTest, AdcRegularSequenceCoversAllSixteenRanks) {
    fil::sim::EventLoop loop;
    fil::stm32g4::AdcPeripheral adc("ADC1", &loop);
    adc.setConversionDelay(1U);
    std::vector<std::uint32_t> seen;
    std::vector<std::uint32_t> flags;
    adc.setSampleCallback([&](const fil::stm32g4::AdcSample& sample) {
        seen.push_back(sample.channel);
        flags.push_back(static_cast<std::uint32_t>(adc.read(0x00, fil::mem::AccessSize::word, read_context).value()) & 0x0cU);
    });
    std::array<std::uint32_t, 4> sqr{};
    sqr[0] = 15U; // L = 15 means sixteen ranks.
    for (std::uint32_t rank = 0; rank < 16U; ++rank) {
        const std::uint32_t channel = rank;
        const std::uint32_t reg = rank < 4U ? 0U : rank < 9U ? 1U : rank < 14U ? 2U : 3U;
        const std::uint32_t shift = rank < 4U ? 6U + rank * 6U
            : rank < 9U ? (rank - 4U) * 6U
            : rank < 14U ? (rank - 9U) * 6U : (rank - 14U) * 6U;
        sqr[reg] |= channel << shift;
        adc.setChannelValue(channel, static_cast<std::uint16_t>(0x100U + channel));
    }
    for (std::uint32_t i = 0; i < 4U; ++i)
        ASSERT_TRUE(adc.write(0x30U + i * 4U, fil::mem::AccessSize::word, sqr[i], write_context));
    // OVRMOD keeps every rank visible in DR; JQDIS preserves the reset default.
    ASSERT_TRUE(adc.write(0x0c, fil::mem::AccessSize::word,
                          (1U << 12U) | (1U << 31U), write_context));
    ASSERT_TRUE(adc.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context));
    ASSERT_EQ(loop.runDueEvents(16U).events_executed, 16U);
    ASSERT_EQ(seen.size(), 16U);
    ASSERT_EQ(flags.size(), 16U);
    for (std::uint32_t i = 0; i < 16U; ++i) {
        EXPECT_EQ(seen[i], i);
        EXPECT_EQ(flags[i], i == 15U ? 0x0cU : 0x04U)
            << "EOC marks each rank; EOS only marks the end of sequence";
    }
    EXPECT_NE(adc.read(0x00, fil::mem::AccessSize::word, read_context).value() & (1U << 3U), 0U)
        << "EOS occurs at final rank";
    EXPECT_EQ(adc.read(0x40, fil::mem::AccessSize::word, read_context).value(), 0x10fU);
}

TEST(PeripheralTest, TimerForcedUpdateStatusAndOnePulseRestart) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    std::uint32_t callbacks = 0;
    timer.setUpdateCallback([&](fil::sim::SimTimeNs) { ++callbacks; });
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(timer.write(0x28, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U | (1U << 3U), write_context));
    ASSERT_EQ(loop.runDueEvents(19'999U).events_executed, 0U);
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 9U);
    ASSERT_EQ(loop.runDueEvents(20'000U).events_executed, 1U);
    EXPECT_EQ(callbacks, 1U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
    EXPECT_EQ(timer.read(0x00, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "OPM clears CEN on update";
    ASSERT_TRUE(timer.write(0x10, fil::mem::AccessSize::word, 0U, write_context));
    EXPECT_EQ(timer.read(0x10, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "UIF uses write-zero-to-clear semantics";
    ASSERT_TRUE(timer.write(0x14, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_EQ(callbacks, 2U);
    EXPECT_NE(timer.read(0x10, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "EGR.UG generates an update while stopped";
}

TEST(PeripheralTest, IwdgLockedWritesAndExactReloadDeadline) {
    fil::sim::EventLoop loop;
    fil::stm32g4::IwdgPeripheral watchdog(true, &loop);
    std::uint32_t resets = 0;
    watchdog.setResetCallback([&]() { ++resets; });
    ASSERT_TRUE(watchdog.write(0x04, fil::mem::AccessSize::word, 0U, write_context));
    ASSERT_TRUE(watchdog.write(0x08, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_EQ(watchdog.read(0x08, fil::mem::AccessSize::word, read_context).value(), 0x0fffU)
        << "PR/RLR writes are ignored until key 0x5555";
    ASSERT_TRUE(watchdog.write(0x00, fil::mem::AccessSize::word, 0x5555U, write_context));
    ASSERT_TRUE(watchdog.write(0x04, fil::mem::AccessSize::word, 0U, write_context));
    ASSERT_TRUE(watchdog.write(0x08, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(watchdog.write(0x00, fil::mem::AccessSize::word, 0xccccU, write_context));
    EXPECT_TRUE(watchdog.running());
    ASSERT_EQ(loop.runDueEvents(249'999U).events_executed, 0U);
    ASSERT_TRUE(watchdog.write(0x00, fil::mem::AccessSize::word, 0xaaaaU, write_context));
    ASSERT_EQ(loop.runDueEvents(499'998U).events_executed, 0U);
    EXPECT_EQ(loop.runDueEvents(499'999U).events_executed, 1U);
    EXPECT_EQ(resets, 1U);
}

TEST(PeripheralTest, TimerPrescalerClockChangeCntWriteAndStopRestartRephase) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 99U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(20'000U).events_executed, 0U);
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 20U);

    ASSERT_TRUE(timer.write(0x28, fil::mem::AccessSize::word, 1U, write_context));
    // RM0440 §30.4.3: PSC is buffered; the new /2 ratio is loaded at the next
    // update (t=100 us), not immediately.
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 20U)
        << "PSC write does not disturb the running count";
    ASSERT_EQ(loop.runDueEvents(99'999U).events_executed, 0U);
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 99U);
    ASSERT_EQ(loop.runDueEvents(100'000U).events_executed, 1U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U)
        << "update reloads CNT and activates the /2 prescaler";

    timer.setInputClockHz(2'000'000U); // /2 prescaler -> 1 MHz tick
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U)
        << "clock change preserves current count";
    ASSERT_EQ(loop.runDueEvents(110'000U).events_executed, 0U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 10U);
    ASSERT_TRUE(timer.write(0x24, fil::mem::AccessSize::word, 10U, write_context));
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 10U)
        << "software CNT write is visible immediately";

    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 0U, write_context));
    ASSERT_EQ(loop.runDueEvents(130'000U).events_executed, 0U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 10U)
        << "stopped counter holds CNT";
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    // 89 remaining ticks at the 1 MHz post-prescaler rate -> update at 219 us.
    ASSERT_EQ(loop.runDueEvents(218'999U).events_executed, 0U);
    EXPECT_EQ(loop.runDueEvents(219'000U).events_executed, 1U)
        << "restart schedules the remaining ARR ticks at the new PSC/clock";
}

TEST(PeripheralTest, IwdgPrescalerCodesProduceNominalTimeoutDeadlines) {
    for (std::uint32_t code = 0; code <= 7U; ++code) {
        fil::sim::EventLoop loop;
        fil::stm32g4::IwdgPeripheral watchdog(true, &loop);
        std::uint32_t resets = 0;
        watchdog.setResetCallback([&]() { ++resets; });
        ASSERT_TRUE(watchdog.write(0x00, fil::mem::AccessSize::word, 0x5555U, write_context));
        ASSERT_TRUE(watchdog.write(0x04, fil::mem::AccessSize::word, code, write_context));
        ASSERT_TRUE(watchdog.write(0x08, fil::mem::AccessSize::word, 0U, write_context));
        ASSERT_TRUE(watchdog.write(0x00, fil::mem::AccessSize::word, 0xccccU, write_context));
        EXPECT_EQ(watchdog.read(0x0c, fil::mem::AccessSize::word, read_context).value(), 0U)
            << "the modeled IWDG status register reports no synchronization flags";
        // RM0440 §35.3.1: starting the watchdog counts down from the reset
        // value 0xFFF (0x1000 ticks), not RLR; RLR applies to 0xAAAA reloads.
        // Prescaler codes 6-7 both select /256 (RM0440 §35.4.3).
        const std::uint64_t deadline_ns = 0x1000U * (std::uint64_t{4} << std::min(code, 6U))
            * 1'000'000'000U / 32'000U;
        EXPECT_EQ(loop.runDueEvents(deadline_ns - 1U).events_executed, 0U) << "PR=" << code;
        EXPECT_EQ(loop.runDueEvents(deadline_ns).events_executed, 1U) << "PR=" << code;
        EXPECT_EQ(resets, 1U) << "PR=" << code;
    }
}

TEST(PeripheralTest, WwdgCounterAndCfrPrescalerSetTimeoutDeadline) {
    fil::sim::EventLoop loop;
    fil::stm32g4::WwdgPeripheral watchdog(true, 16'000'000U, &loop);
    std::uint32_t resets = 0;
    watchdog.setResetCallback([&]() { ++resets; });
    // T[6:0]=0x41: RM0440 timeout is (T[5:0]+1) = 2 ticks at 4096/16 MHz.
    ASSERT_TRUE(watchdog.write(0x04, fil::mem::AccessSize::word, 1U << 7U, write_context));
    ASSERT_TRUE(watchdog.write(0x00, fil::mem::AccessSize::word, (1U << 7U) | 0x41U, write_context));
    ASSERT_EQ(loop.runDueEvents(511'999U).events_executed, 0U);
    EXPECT_EQ(loop.runDueEvents(512'000U).events_executed, 1U);
    EXPECT_EQ(resets, 1U);

    fil::sim::EventLoop refresh_loop;
    fil::stm32g4::WwdgPeripheral refreshed(true, 16'000'000U, &refresh_loop);
    std::uint32_t refresh_resets = 0;
    refreshed.setResetCallback([&]() { ++refresh_resets; });
    ASSERT_TRUE(refreshed.write(0x00, fil::mem::AccessSize::word, (1U << 7U) | 0x41U, write_context));
    ASSERT_EQ(refresh_loop.runDueEvents(100'000U).events_executed, 0U);
    ASSERT_TRUE(refreshed.write(0x00, fil::mem::AccessSize::word, (1U << 7U) | 0x41U, write_context));
    EXPECT_EQ(refresh_loop.runDueEvents(511'999U).events_executed, 0U)
        << "a WDGA CR write refreshes the model timeout deadline";
    EXPECT_EQ(refresh_loop.runDueEvents(612'000U).events_executed, 1U);
    EXPECT_EQ(refresh_resets, 1U);

    fil::sim::EventLoop stop_loop;
    fil::stm32g4::WwdgPeripheral stopped(true, 16'000'000U, &stop_loop);
    std::uint32_t stopped_resets = 0;
    stopped.setResetCallback([&]() { ++stopped_resets; });
    ASSERT_TRUE(stopped.write(0x00, fil::mem::AccessSize::word, (1U << 7U) | 0x41U, write_context));
    // RM0440 §36.4.1: WDGA is set by software and cleared only by hardware,
    // so rewriting CR without WDGA refreshes T but does not stop the watchdog.
    ASSERT_TRUE(stopped.write(0x00, fil::mem::AccessSize::word, 0x41U, write_context));
    EXPECT_TRUE(stopped.running());
    EXPECT_EQ(stop_loop.runDueEvents(511'999U).events_executed, 0U);
    EXPECT_EQ(stop_loop.runDueEvents(512'000U).events_executed, 1U);
    EXPECT_EQ(stopped_resets, 1U) << "WDGA cannot be cleared by software";

    fil::sim::EventLoop disabled_loop;
    fil::stm32g4::WwdgPeripheral no_reset(false, 16'000'000U, &disabled_loop);
    no_reset.setResetCallback([&]() { ++resets; });
    ASSERT_TRUE(no_reset.write(0x00, fil::mem::AccessSize::word, (1U << 7U) | 0x40U, write_context));
    EXPECT_EQ(disabled_loop.runDueEvents(256'000U).events_executed, 1U);
    EXPECT_EQ(resets, 1U) << "timeout requests no reset when reset option is disabled";
}


TEST(PeripheralTest, UsartAcknowledgementsIdleRefillAndInterruptGates) {
    fil::sim::EventLoop loop;
    fil::stm32g4::UsartPeripheral uart("USART1", &loop);
    ASSERT_TRUE(uart.write(0, fil::mem::AccessSize::word, 1U | (1U << 2U) | (1U << 3U), write_context)); // UE, RE, TE
    auto status = uart.read(0x1c, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & ((1U << 21U) | (1U << 22U)), 0U);
    EXPECT_EQ(status.value() & ((1U << 21U) | (1U << 22U)), (1U << 21U) | (1U << 22U));

    uart.setIdleGap(10U);
    uart.injectRx(0x31U);
    ASSERT_EQ(loop.runDueEvents(10U).events_executed, 1U);
    status = uart.read(0x1c, fil::mem::AccessSize::word, read_context);
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & (1U << 4U), 0U); // IDLE
    ASSERT_TRUE(uart.write(0x20, fil::mem::AccessSize::word, 1U << 4U, write_context)); // IDLECF
    EXPECT_EQ(uart.peekRegister(0x1c) & (1U << 4U), 0U);
    ASSERT_TRUE(uart.write(0x18, fil::mem::AccessSize::word, 1U << 3U, write_context)); // RXFRQ
    EXPECT_FALSE(uart.hasRxData());
    EXPECT_EQ(uart.peekRegister(0x1c) & (1U << 5U), 0U);

    unsigned int provider_calls = 0;
    uart.setRxProvider([&](std::uint64_t) -> std::optional<std::uint8_t> {
        return provider_calls++ == 0U ? std::optional<std::uint8_t>{0x5aU} : std::nullopt;
    });
    status = uart.read(0x1c, fil::mem::AccessSize::word, read_context); // status observation refills an empty RDR
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & (1U << 5U), 0U);
    auto received = uart.read(0x24, fil::mem::AccessSize::byte, read_context);
    ASSERT_TRUE(received);
    EXPECT_EQ(received.value(), 0x5aU);

}

TEST(PeripheralTest, UsartInterruptEnablesIndependentlyAssertAndDeassert) {
    const std::array<std::pair<std::uint32_t, std::uint32_t>, 4> gates{{
        {1U << 4U, 1U << 4U}, {1U << 5U, 1U << 5U},
        {1U << 6U, 1U << 6U}, {1U << 7U, 1U << 7U},
    }};
    for (const auto& [enable, flag] : gates) {
        fil::sim::EventLoop loop;
        fil::stm32g4::UsartPeripheral uart("USART1", &loop);
        std::vector<bool> levels;
        uart.setInterruptLevelCallback([&](std::uint32_t line, bool asserted) {
            if (line == 0U) levels.push_back(asserted);
        });
        levels.clear();
        ASSERT_TRUE(uart.write(0U, fil::mem::AccessSize::word, 1U, write_context)); // UE, no source enable
        ASSERT_TRUE(uart.write(0x20U, fil::mem::AccessSize::word, 0xffffffffU, write_context)); // clear TC/IDLE/etc.
        ASSERT_TRUE(uart.write(0U, fil::mem::AccessSize::word, 1U | enable, write_context));
        if (flag == (1U << 4U)) {
            uart.setIdleGap(10U);
            uart.injectRx(0x11U);
            ASSERT_EQ(loop.runDueEvents(10U).events_executed, 1U);
        } else if (flag == (1U << 5U)) {
            uart.injectRx(0x11U);
        } else if (flag == (1U << 6U)) {
            ASSERT_TRUE(uart.write(0x28U, fil::mem::AccessSize::byte, 0x55U, write_context));
        }
        ASSERT_EQ(levels, (std::vector<bool>{true})) << "CR1 enable " << enable << " asserts only its pending source";
        ASSERT_TRUE(uart.write(0U, fil::mem::AccessSize::word, 1U, write_context)); // disable only interrupt gate; status remains
        EXPECT_EQ(levels, (std::vector<bool>{true, false}));
        EXPECT_NE(uart.peekRegister(0x1cU) & flag, 0U) << "status survives interrupt masking";
    }
}

TEST(PeripheralTest, SpiConsumesFramesAndSignalsReceiveDma) {
    fil::stm32g4::SpiPeripheral spi("SPI1");
    std::vector<bool> requests;
    spi.setDmaRequestCallback([&](bool tx) { requests.push_back(tx); });
    std::vector<std::uint8_t> seen;
    spi.setTransferCallback([&](std::span<const std::uint8_t> tx, std::uint64_t) {
        seen.assign(tx.begin(), tx.end());
        return std::vector<std::uint8_t>{0xa5U, 0x5aU};
    });
    // 16-bit frames via CR2.DS=1111 so the halfword DR access in this test
    // matches the configured data frame size; software NSS held high (RM0440 §42.9.1).
    ASSERT_TRUE(spi.write(0x00, fil::mem::AccessSize::word,
                          (1U << 6U) | (1U << 2U) | (1U << 11U) | (1U << 9U) | (1U << 8U),
                          write_context));
    ASSERT_TRUE(spi.write(0x04, fil::mem::AccessSize::word, (0xfU << 8U) | 1U, write_context)); // DS + RXDMAEN
    ASSERT_TRUE(spi.write(0x0c, fil::mem::AccessSize::halfword, 0x1234U, write_context));
    // The callback receives the frame buffer in model byte order (low byte first).
    EXPECT_EQ(seen, (std::vector<std::uint8_t>{0x34U, 0x12U}));
    ASSERT_TRUE(spi.read(0x08, fil::mem::AccessSize::word, read_context));
    EXPECT_NE(spi.peekRegister(0x08) & 1U, 0U);
    auto rx = spi.read(0x0c, fil::mem::AccessSize::halfword, read_context);
    ASSERT_TRUE(rx);
    EXPECT_EQ(rx.value(), 0x5aa5U);
    EXPECT_EQ(spi.peekRegister(0x08) & 1U, 0U);
    EXPECT_EQ(requests, (std::vector<bool>{false}));
    EXPECT_EQ(spi.transferLog().size(), 1U);
}

TEST(PeripheralTest, DmaWidthsIncrementsCircularAndFailureFlags) {
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "dma-contract"));
    ASSERT_TRUE(bus.write16(0x20000000U, 0x1234U));
    ASSERT_TRUE(bus.write16(0x20000002U, 0x5678U));
    fil::stm32g4::DmaPeripheral dma("DMA1", 2U, &bus);
    // Channel 1: memory-to-peripheral, halfword widths, both address increments.
    ASSERT_TRUE(dma.write(0x0c, fil::mem::AccessSize::word, 2U, write_context));
    ASSERT_TRUE(dma.write(0x10, fil::mem::AccessSize::word, 0x20000020U, write_context));
    ASSERT_TRUE(dma.write(0x14, fil::mem::AccessSize::word, 0x20000000U, write_context));
    const std::uint32_t ccr = 1U | (1U << 4U) | (1U << 5U) | (1U << 6U) | (1U << 7U) |
                              (1U << 8U) | (1U << 10U);
    ASSERT_TRUE(dma.write(0x08, fil::mem::AccessSize::word, ccr, write_context));
    ASSERT_TRUE(dma.request(1U));
    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(bus.read16(0x20000020U).value(), 0x1234U);
    EXPECT_EQ(bus.read16(0x20000022U).value(), 0x5678U);
    // CIRC was selected in CCR: terminal count reloads and EN remains asserted.
    EXPECT_EQ(dma.peekRegister(0x0c), 2U);
    EXPECT_NE(dma.peekRegister(0x08) & 1U, 0U);
    EXPECT_NE(dma.peekRegister(0) & (1U << 1U), 0U);

    fil::stm32g4::DmaPeripheral circular("DMA1-CIRC", 1U, &bus);
    ASSERT_TRUE(circular.write(0x0c, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(circular.write(0x10, fil::mem::AccessSize::word, 0x20000030U, write_context));
    ASSERT_TRUE(circular.write(0x14, fil::mem::AccessSize::word, 0x20000000U, write_context));
    ASSERT_TRUE(circular.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 5U), write_context)); // CIRC, fil::mem::AccessSize::byte widths
    ASSERT_TRUE(circular.request(1U));
    EXPECT_EQ(circular.peekRegister(0x0c), 1U); // CNDTR reloads at TC
    EXPECT_NE(circular.peekRegister(0x08) & 1U, 0U); // EN remains set
    EXPECT_TRUE(circular.request(1U)); // next circular cycle

    // No attached memory is a modeled transfer error: TEIF, disable, TEIE IRQ.
    fil::stm32g4::DmaPeripheral failing("DMA2", 1U);
    std::vector<bool> irq;
    failing.setInterruptLevelCallback([&](std::uint32_t, bool value) { irq.push_back(value); });
    ASSERT_TRUE(failing.write(0x0c, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(failing.write(0x10, fil::mem::AccessSize::word, 0x50000000U, write_context));
    ASSERT_TRUE(failing.write(0x14, fil::mem::AccessSize::word, 0x20000000U, write_context));
    ASSERT_TRUE(failing.write(0x08, fil::mem::AccessSize::word, 1U | (1U << 3U), write_context));
    ASSERT_TRUE(failing.request(1U));
    EXPECT_NE(failing.peekRegister(0) & (1U << 3U), 0U);
    EXPECT_EQ(failing.peekRegister(0x08) & 1U, 0U);
    ASSERT_TRUE(failing.write(0x04, fil::mem::AccessSize::word, 1U << 3U, write_context)); // CTEIF1
    EXPECT_EQ(failing.peekRegister(0), 0U);
    EXPECT_FALSE(irq.empty());
    EXPECT_FALSE(irq.back());
}

TEST(PeripheralTest, DmaByteHalfwordWordAndBothDirectionsHonorIncrementBits) {
    struct WidthCase { std::uint32_t selector; std::uint32_t width; };
    constexpr std::array widths{WidthCase{0U, 1U}, WidthCase{1U, 2U}, WidthCase{2U, 4U}};
    constexpr std::array increment_modes{
        std::pair{false, false}, std::pair{true, false},
        std::pair{false, true}, std::pair{true, true},
    };
    for (const WidthCase width : widths) {
        for (const bool memory_to_peripheral : {false, true}) {
            for (const auto& [pinc, minc] : increment_modes) {
                fil::mem::MemoryBus bus;
                ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "dma-width-matrix"));
                fil::stm32g4::DmaPeripheral dma("DMA", 1U, &bus);
                const std::uint32_t peripheral = 0x20000040U;
                const std::uint32_t memory = 0x20000000U;
                const std::array<std::uint32_t, 2> values{0x12345678U, 0x9abcdef0U};
                const bool input_increment = memory_to_peripheral ? minc : pinc;
                const auto writeItem = [&](const std::uint32_t address, const std::uint32_t value) {
                    if (width.width == 1U) return bus.write8(address, static_cast<std::uint8_t>(value));
                    if (width.width == 2U) return bus.write16(address, static_cast<std::uint16_t>(value));
                    return bus.write32(address, value);
                };
                for (std::uint32_t i = 0; i < 2U; ++i) {
                    const std::uint32_t input = memory_to_peripheral ? memory : peripheral;
                    ASSERT_TRUE(writeItem(input + (input_increment ? i * width.width : 0U), values[i]));
                }
                ASSERT_TRUE(dma.write(0x0cU, fil::mem::AccessSize::word, 2U, write_context));
                ASSERT_TRUE(dma.write(0x10U, fil::mem::AccessSize::word, peripheral, write_context));
                ASSERT_TRUE(dma.write(0x14U, fil::mem::AccessSize::word, memory, write_context));
                std::uint32_t ccr = 1U | (width.selector << 8U) | (width.selector << 10U);
                if (memory_to_peripheral) ccr |= 1U << 4U;
                if (pinc) ccr |= 1U << 6U;
                if (minc) ccr |= 1U << 7U;
                ASSERT_TRUE(dma.write(0x08U, fil::mem::AccessSize::word, ccr, write_context));
                ASSERT_TRUE(dma.request(1U));
                ASSERT_TRUE(dma.request(1U));
                const std::uint32_t output = memory_to_peripheral ? peripheral : memory;
                const bool output_increment = memory_to_peripheral ? pinc : minc;
                const std::uint32_t expected_items = output_increment ? 2U : 1U;
                for (std::uint32_t i = 0; i < expected_items; ++i) {
                    const std::uint32_t index = output_increment ? i : 0U;
                    auto actual = width.width == 1U
                        ? fil::mem::MemoryResult<std::uint64_t>{bus.read8(output + index * width.width).value()}
                        : width.width == 2U
                            ? fil::mem::MemoryResult<std::uint64_t>{bus.read16(output + index * width.width).value()}
                            : fil::mem::MemoryResult<std::uint64_t>{bus.read32(output + index * width.width).value()};
                    ASSERT_TRUE(actual);
                    const std::uint32_t source_index = output_increment && input_increment ? i : 1U;
                    const std::uint64_t width_mask = width.width == 1U ? 0xffU
                        : width.width == 2U ? 0xffffU : 0xffffffffU;
                    EXPECT_EQ(actual.value(), values[source_index] & width_mask)
                        << "width=" << width.width << " DIR=" << memory_to_peripheral
                        << " PINC=" << pinc << " MINC=" << minc;
                }
            }
        }
    }
}

TEST(PeripheralTest, DmamuxRequestSelectorAndReadOnlyClearStatus) {
    fil::stm32g4::DmamuxPeripheral mux("DMAMUX", 2U);
    ASSERT_TRUE(mux.write(0x00, fil::mem::AccessSize::word, 0x55U, write_context));
    EXPECT_EQ(mux.requestForChannel(0U), 0x55U);
    const auto generation = mux.routingGeneration();
    ASSERT_TRUE(mux.write(0x00, fil::mem::AccessSize::word, 0x55U, write_context));
    EXPECT_EQ(mux.routingGeneration(), generation);
    // CSR is read-only, with no modeled source that can raise SOFx.
    ASSERT_TRUE(mux.write(0x80, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_EQ(mux.peekRegister(0x80), 0U);
}

class ExposedRegisterPeripheral final : public fil::stm32g4::RegisterPeripheral {
public:
    using RegisterPeripheral::RegisterPeripheral;
    using RegisterPeripheral::setRegister;
    using RegisterPeripheral::setResetValue;
};

TEST(PeripheralTest, RegisterLayerMasksPreserveUnwrittenLanes) {
    ExposedRegisterPeripheral device("register-masks", 32U);
    device.setResetValue(0x00U, 0x1234abcdU);
    device.setResetValue(0x04U, 0x00000000U);
    device.setResetValue(0x08U, 0x12345678U);
    device.setResetValue(0x0cU, 0x12345678U);
    device.setResetValue(0x10U, 0xaaaa5555U);
    device.reset();

    // A 16-bit write to CCR1 must merge only its low half.
    device.setWriteOneToClearMask(0x00U, 0x0000ffffU);
    ASSERT_TRUE(device.write(0x00U, fil::mem::AccessSize::halfword, 0xffffU, write_context));
    EXPECT_EQ(device.peekRegister(0x00U), 0x12340000U);
    ASSERT_TRUE(device.write(0x01U, fil::mem::AccessSize::byte, 0x00U, write_context));
    EXPECT_EQ(device.peekRegister(0x00U), 0x12340000U)
        << "a zero write-one-to-clear lane is a no-op";

    device.setWriteOneToSetMask(0x04U, 0x000000ffU);
    ASSERT_TRUE(device.write(0x04U, fil::mem::AccessSize::halfword, 0x00f0U, write_context));
    ASSERT_TRUE(device.write(0x05U, fil::mem::AccessSize::byte, 0x0fU, write_context));
    EXPECT_EQ(device.peekRegister(0x04U), 0x00000ff0U);

    device.setReadOnlyMask(0x08U, 0xffffffffU);
    ASSERT_TRUE(device.write(0x08U, fil::mem::AccessSize::word, 0xffffffffU, write_context));
    EXPECT_EQ(device.peekRegister(0x08U), 0x12345678U);
    EXPECT_EQ(device.read(0x08U, fil::mem::AccessSize::word, read_context).value(),
              0x12345678U);

    device.setReadAsZeroMask(0x0cU, 0xffff0000U);
    ASSERT_TRUE(device.write(0x0cU, fil::mem::AccessSize::word, 0xffffffffU, write_context));
    EXPECT_EQ(device.peekRegister(0x0cU), 0x1234ffffU)
        << "read-as-zero bits ignore writes while ordinary bits still update";
    EXPECT_EQ(device.read(0x0cU, fil::mem::AccessSize::word, read_context).value(),
              0x0000ffffU);

    device.setWritableMask(0x10U, 0x000000ffU);
    ASSERT_TRUE(device.write(0x10U, fil::mem::AccessSize::word, 0U, write_context));
    EXPECT_EQ(device.peekRegister(0x10U), 0xaaaa5500U);
}

TEST(PeripheralTest, RegisterLayerHooksObserveFinalStateAndSupportClearOnRead) {
    ExposedRegisterPeripheral device("register-hooks", 8U);
    device.setResetValue(0x00U, 0x11223344U);
    device.setResetValue(0x04U, 0x55667788U);
    device.reset();

    struct WriteCall {
        std::uint32_t offset;
        std::uint32_t previous;
        std::uint32_t value;
        std::uint32_t mask;
        std::uint32_t pc;
    };
    std::vector<WriteCall> writes;
    device.setRegisterWriteHook(
        0x00U,
        [&](const std::uint32_t offset, const std::uint32_t previous,
            const std::uint32_t value, const std::uint32_t mask,
            const fil::mem::AccessContext& context) {
            writes.push_back({offset, previous, value, mask, context.pc});
            device.setRegister(0x04U, value ^ previous);
        }
    );
    fil::mem::AccessContext context{fil::mem::AccessType::data_write, 0x08000123U};
    ASSERT_TRUE(device.write(0x00U, fil::mem::AccessSize::halfword, 0xabcdU, context));
    ASSERT_EQ(writes.size(), 1U);
    EXPECT_EQ(writes[0].offset, 0x00U);
    EXPECT_EQ(writes[0].previous, 0x11223344U);
    EXPECT_EQ(writes[0].value, 0x1122abcdU);
    EXPECT_EQ(writes[0].mask, 0x0000ffffU);
    EXPECT_EQ(writes[0].pc, 0x08000123U);
    EXPECT_EQ(device.peekRegister(0x04U), 0x1122abcdU ^ 0x11223344U);

    device.setRegisterReadHook(
        0x00U,
        [&](const std::uint32_t offset, const std::uint32_t value,
            const fil::mem::AccessContext&) {
            device.setRegister(offset, 0U);
            return value | 0x80000000U;
        }
    );
    EXPECT_EQ(device.read(0x00U, fil::mem::AccessSize::word, read_context).value(),
              0x1122abcdU | 0x80000000U);
    EXPECT_EQ(device.peekRegister(0x00U), 0U);
    EXPECT_EQ(device.read(0x00U, fil::mem::AccessSize::word, read_context).value(),
              0x80000000U);
    device.clearRegisterReadHook(0x00U);
    ASSERT_TRUE(device.write(0x00U, fil::mem::AccessSize::word, 0x01020304U, write_context));
    EXPECT_EQ(device.read(0x00U, fil::mem::AccessSize::word, read_context).value(),
              0x01020304U);
}

TEST(PeripheralTest, RegisterLayerDiagnosesReservedBitWrites) {
    fil::sim::TraceRecorder trace;
    ExposedRegisterPeripheral device("register-reserved", 32U, nullptr, &trace);
    device.setReservedMask(0x00U, 0x0000f0f0U);

    fil::mem::AccessContext context{fil::mem::AccessType::data_write, 0x08000400U};
    ASSERT_TRUE(device.write(0x00U, fil::mem::AccessSize::word, 0x00005010U, context));
    ASSERT_EQ(device.reservedWriteCount(), 1U);
    ASSERT_TRUE(device.lastReservedWrite().has_value());
    const auto& diagnostic = *device.lastReservedWrite();
    EXPECT_EQ(diagnostic.offset, 0x00U);
    EXPECT_EQ(diagnostic.value, 0x00005010U);
    EXPECT_EQ(diagnostic.write_mask, 0xffffffffU);
    EXPECT_EQ(diagnostic.reserved_mask, 0x0000f0f0U);
    EXPECT_EQ(diagnostic.pc, 0x08000400U);
    ASSERT_EQ(trace.records().size(), 1U);
    EXPECT_EQ(trace.records().front().type, "register_reserved_write");

    ASSERT_TRUE(device.write(0x00U, fil::mem::AccessSize::byte, 0x0fU, context));
    EXPECT_EQ(device.reservedWriteCount(), 1U) << "non-reserved writes stay quiet";

    ASSERT_TRUE(device.write(0x01U, fil::mem::AccessSize::byte, 0x10U, context));
    EXPECT_EQ(device.reservedWriteCount(), 2U);
    ASSERT_TRUE(device.lastReservedWrite().has_value());
    EXPECT_EQ(device.lastReservedWrite()->offset, 0x00U);
    EXPECT_EQ(device.lastReservedWrite()->value, 0x00001000U)
        << "subword writes keep their byte lane position";
    EXPECT_EQ(device.lastReservedWrite()->write_mask, 0x0000ff00U);

    device.clearReservedWriteDiagnostics();
    EXPECT_EQ(device.reservedWriteCount(), 0U);
    EXPECT_FALSE(device.lastReservedWrite().has_value());
}

TEST(PeripheralTest, RegisterLayerDeterministicWidthOffsetFuzz) {
    constexpr std::uint32_t block_size = 64U;
    constexpr std::uint32_t word_count = block_size / 4U;
    constexpr std::array<fil::mem::AccessSize, 4> sizes{
        fil::mem::AccessSize::byte,
        fil::mem::AccessSize::halfword,
        fil::mem::AccessSize::word,
        fil::mem::AccessSize::doubleword,
    };

    ExposedRegisterPeripheral device("register-fuzz", block_size);
    std::array<std::uint32_t, word_count> reset_values{};
    std::array<fil::stm32g4::RegisterAccess, word_count> policies{};
    std::uint64_t seed = 0x9e3779b97f4a7c15ULL;
    const auto next = [&]() {
        seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
        return seed;
    };

    for (std::uint32_t word = 0U; word < word_count; ++word) {
        reset_values[word] = static_cast<std::uint32_t>(next() >> 32U);
        device.setResetValue(word * 4U, reset_values[word]);

        auto& access = policies[word];
        access.read_as_zero = static_cast<std::uint32_t>(next() >> 32U);
        access.read_only = static_cast<std::uint32_t>(next() >> 32U) & ~access.read_as_zero;
        access.write_one_to_clear = static_cast<std::uint32_t>(next() >> 32U)
            & ~(access.read_as_zero | access.read_only);
        access.write_one_to_set = static_cast<std::uint32_t>(next() >> 32U)
            & ~(access.read_as_zero | access.read_only | access.write_one_to_clear);
        access.writable = ~(access.read_as_zero | access.read_only
            | access.write_one_to_clear | access.write_one_to_set);
        device.configureRegister(word * 4U, access);
    }
    device.reset();

    const auto referenceWord = [](const std::uint32_t previous, const std::uint32_t written,
                                  const std::uint32_t mask,
                                  const fil::stm32g4::RegisterAccess& access) {
        const auto in_lane = written & mask;
        auto next = (previous & ~(access.writable & mask)) | (in_lane & access.writable);
        next &= ~(in_lane & access.write_one_to_clear);
        next |= in_lane & access.write_one_to_set;
        return next;
    };

    std::array<std::uint32_t, word_count> expected = reset_values;
    for (std::uint32_t iteration = 0U; iteration < 8192U; ++iteration) {
        const auto size = sizes[next() % sizes.size()];
        const std::uint32_t width = fil::mem::byteCount(size);
        const std::uint32_t max_offset = block_size - width;
        const std::uint32_t offset = static_cast<std::uint32_t>(next() % (max_offset + 1U));
        const std::uint64_t value = next() & fil::mem::accessWidthMask(size);

        ASSERT_TRUE(device.write(offset, size, value, write_context))
            << "iteration=" << iteration << " offset=" << offset << " width=" << width;
        for (std::uint32_t word = offset / 4U; word <= (offset + width - 1U) / 4U; ++word) {
            const std::uint32_t word_start = word * 4U;
            const std::uint32_t start = std::max(offset, word_start);
            const std::uint32_t end = std::min(offset + width, word_start + 4U);
            const std::uint32_t lane_bytes = end - start;
            const std::uint32_t low_mask = lane_bytes == 4U
                ? 0xffffffffU : (std::uint32_t{1U} << (lane_bytes * 8U)) - 1U;
            const std::uint32_t shift = (start - word_start) * 8U;
            const std::uint32_t lane_mask = low_mask << shift;
            const std::uint32_t written = static_cast<std::uint32_t>(
                value >> ((start - offset) * 8U)) & low_mask;
            expected[word] = referenceWord(
                expected[word], written << shift, lane_mask, policies[word]
            );
        }
        for (std::uint32_t word = 0U; word < word_count; ++word) {
            ASSERT_EQ(device.peekRegister(word * 4U), expected[word])
                << "iteration=" << iteration << " word=" << word
                << " offset=" << offset << " width=" << width;
        }

        std::uint64_t expected_read = 0U;
        for (std::uint32_t byte = 0U; byte < width; ++byte) {
            const std::uint32_t address = offset + byte;
            const std::uint32_t word = address / 4U;
            const auto visible = expected[word] & ~policies[word].read_as_zero;
            const auto lane = static_cast<std::uint8_t>(
                (visible >> ((address % 4U) * 8U)) & 0xffU
            );
            expected_read |= static_cast<std::uint64_t>(lane) << (byte * 8U);
        }
        const auto result = device.read(offset, size, read_context);
        ASSERT_TRUE(result) << "iteration=" << iteration;
        EXPECT_EQ(result.value(), expected_read)
            << "iteration=" << iteration << " offset=" << offset << " width=" << width;

        if ((iteration % 257U) == 256U) {
            device.reset();
            expected = reset_values;
            for (std::uint32_t word = 0U; word < word_count; ++word) {
                ASSERT_EQ(device.peekRegister(word * 4U), expected[word])
                    << "reset iteration=" << iteration << " word=" << word;
            }
        }
    }
}

TEST(PeripheralTest, TimerPwm1Pwm2DutyAndPolarity) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral pwm1("TIM1", 1'000'000U, &loop);
    // ARR=9 (10us), CCR1=3, PWM1, CC1E, MOE.
    ASSERT_TRUE(pwm1.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(pwm1.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(pwm1.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(pwm1.write(0x34, fil::mem::AccessSize::word, 3U, write_context));
    ASSERT_TRUE(pwm1.write(0x44, fil::mem::AccessSize::word, 1U << 15U, write_context));
    ASSERT_TRUE(pwm1.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_TRUE(pwm1.channelOutput(0)) << "PWM1 is active at counter zero";
    ASSERT_EQ(loop.runDueEvents(2'999U).events_executed, 0U);
    EXPECT_TRUE(pwm1.channelOutput(0));
    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 1U);
    EXPECT_FALSE(pwm1.channelOutput(0)) << "CCR match turns PWM1 off";
    ASSERT_EQ(loop.runDueEvents(9'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_TRUE(pwm1.channelOutput(0)) << "update reloads the PWM1 active phase";

    // CC1P flips the electrical level for the same active-high reference.
    ASSERT_TRUE(pwm1.write(0x20, fil::mem::AccessSize::word, 1U | (1U << 1U), write_context));
    EXPECT_FALSE(pwm1.channelOutput(0)) << "active-low polarity drives the active phase low";
    ASSERT_EQ(loop.runDueEvents(12'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(13'000U).events_executed, 1U);
    EXPECT_TRUE(pwm1.channelOutput(0)) << "active-low polarity drives the inactive phase high";

    fil::sim::EventLoop pwm2_loop;
    fil::stm32g4::TimerPeripheral pwm2("TIM2", 1'000'000U, &pwm2_loop);
    ASSERT_TRUE(pwm2.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(pwm2.write(0x18, fil::mem::AccessSize::word, 7U << 4U, write_context));
    ASSERT_TRUE(pwm2.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(pwm2.write(0x34, fil::mem::AccessSize::word, 3U, write_context));
    ASSERT_TRUE(pwm2.write(0x44, fil::mem::AccessSize::word, 1U << 15U, write_context));
    ASSERT_TRUE(pwm2.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_FALSE(pwm2.channelOutput(0)) << "PWM2 is inactive at counter zero";
    ASSERT_EQ(pwm2_loop.runDueEvents(3'000U).events_executed, 1U);
    EXPECT_TRUE(pwm2.channelOutput(0)) << "CCR match turns PWM2 on";
    ASSERT_EQ(pwm2_loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_FALSE(pwm2.channelOutput(0)) << "update resets PWM2 to inactive";
}

TEST(PeripheralTest, TimerComparePreloadTransfersOnlyOnUpdate) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1'000'000U, &loop);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 2U, write_context));
    // PWM1 plus OC1PE preload; the active CCR keeps the value written above.
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, (6U << 4U) | (1U << 3U),
                            write_context));
    ASSERT_TRUE(timer.write(0x44, fil::mem::AccessSize::word, 1U << 15U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(1'000U).events_executed, 0U);
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 8U, write_context));
    ASSERT_EQ(timer.channelState(0).ccr, 2U) << "preload write leaves the active CCR untouched";
    ASSERT_EQ(loop.runDueEvents(2'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0)) << "compare still uses the preloaded active CCR";
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_TRUE(timer.channelOutput(0)) << "update transfers the CCR preload";
    ASSERT_EQ(loop.runDueEvents(17'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(18'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0)) << "new duty takes effect in the next period";
}

TEST(PeripheralTest, TimerComplementaryOutputsInsertDeadTime) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1'000'000U, &loop);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 99U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    // CC1E and CC1NE.
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U | (1U << 2U), write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 50U, write_context));
    // MOE with DTG=4 tDTS.
    ASSERT_TRUE(timer.write(0x44, fil::mem::AccessSize::word, (1U << 15U) | 4U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    // The first rising edge is delayed by DTG even from the idle state.
    EXPECT_FALSE(timer.channelOutput(0));
    EXPECT_FALSE(timer.complementaryOutput(0));
    ASSERT_EQ(loop.runDueEvents(3'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(4'000U).events_executed, 1U);
    EXPECT_TRUE(timer.channelOutput(0));
    EXPECT_FALSE(timer.complementaryOutput(0));

    ASSERT_EQ(loop.runDueEvents(49'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(50'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0))
        << "main falls immediately at the reference falling edge";
    EXPECT_FALSE(timer.complementaryOutput(0))
        << "complementary waits for the dead time before turning on";
    ASSERT_EQ(loop.runDueEvents(53'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(54'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0));
    EXPECT_TRUE(timer.complementaryOutput(0))
        << "complementary rises after DTG x tDTS = 4 us";

    ASSERT_EQ(loop.runDueEvents(99'999U).events_executed, 0U);
    EXPECT_FALSE(timer.channelOutput(0));
    EXPECT_TRUE(timer.complementaryOutput(0));
    ASSERT_EQ(loop.runDueEvents(100'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0))
        << "main rising edge is delayed by the dead time";
    EXPECT_FALSE(timer.complementaryOutput(0))
        << "complementary falls immediately at the reference rising edge";
    ASSERT_EQ(loop.runDueEvents(103'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(104'000U).events_executed, 1U);
    EXPECT_TRUE(timer.channelOutput(0))
        << "main rises after DTG x tDTS";
    EXPECT_FALSE(timer.complementaryOutput(0));
}

TEST(PeripheralTest, TimerBreakForcesIdleAndAoeRestoresAtUpdate) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1'000'000U, &loop);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 99U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 50U, write_context));
    // BKE | AOE | MOE with active-low break input.
    ASSERT_TRUE(timer.write(0x44, fil::mem::AccessSize::word,
                            (1U << 12U) | (1U << 14U) | (1U << 15U), write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    EXPECT_TRUE(timer.channelOutput(0));
    EXPECT_TRUE(timer.outputEnabled());

    timer.setBreakInput(false);
    EXPECT_TRUE(timer.breakActive());
    EXPECT_FALSE(timer.outputEnabled());
    EXPECT_FALSE(timer.channelOutput(0));
    EXPECT_NE(timer.read(0x10, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 7U), 0U) << "BIF records the break event";

    timer.setBreakInput(true);
    EXPECT_FALSE(timer.breakActive());
    EXPECT_FALSE(timer.outputEnabled()) << "MOE stays cleared until the next update";
    ASSERT_EQ(loop.runDueEvents(99'999U).events_executed, 1U)
        << "compare still occurs while outputs are forced idle";
    EXPECT_FALSE(timer.outputEnabled());
    ASSERT_EQ(loop.runDueEvents(100'000U).events_executed, 1U);
    EXPECT_TRUE(timer.outputEnabled()) << "AOE restores MOE at update";
    EXPECT_TRUE(timer.channelOutput(0));

    ASSERT_TRUE(timer.write(0x10, fil::mem::AccessSize::word, 0U, write_context));
    EXPECT_EQ(timer.read(0x10, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 7U), 0U) << "BIF is write-zero-to-clear";
}

TEST(PeripheralTest, TimerCapturePrescalerFilterAndOvercapture) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1'000'000U, &loop);
    // CC1S=01 selects input capture on TI1.
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(1'000U).events_executed, 0U);

    timer.setCaptureInput(0U, true);
    EXPECT_EQ(timer.channelState(0).captured, 1U);
    EXPECT_NE(timer.read(0x10, fil::mem::AccessSize::word, read_context).value() & (1U << 1U),
              0U);
    EXPECT_EQ(timer.read(0x34, fil::mem::AccessSize::word, read_context).value(), 1U);
    EXPECT_EQ(timer.read(0x10, fil::mem::AccessSize::word, read_context).value() & (1U << 1U),
              0U) << "reading CCR1 clears CC1IF";

    ASSERT_EQ(loop.runDueEvents(2'000U).events_executed, 0U);
    timer.setCaptureInput(0U, false);
    timer.setCaptureInput(0U, true);
    EXPECT_EQ(timer.channelState(0).captured, 2U);
    EXPECT_FALSE(timer.channelState(0).overcapture)
        << "the previous CC1IF was cleared by reading CCR1";
    timer.setCaptureInput(0U, false);
    timer.setCaptureInput(0U, true);
    EXPECT_TRUE(timer.channelState(0).overcapture);
    EXPECT_NE(timer.read(0x10, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 9U), 0U) << "unread capture sets CC1OF";

    fil::sim::EventLoop prescale_loop;
    fil::stm32g4::TimerPeripheral prescaled("TIM2", 1'000'000U, &prescale_loop);
    // CC1S=01 with IC1PSC=01 (capture every second edge).
    ASSERT_TRUE(prescaled.write(0x18, fil::mem::AccessSize::word, 1U | (1U << 2U),
                                write_context));
    ASSERT_TRUE(prescaled.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(prescale_loop.runDueEvents(1'000U).events_executed, 0U);
    prescaled.setCaptureInput(0U, true);
    EXPECT_EQ(prescaled.read(0x10, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 1U), 0U);
    ASSERT_EQ(prescale_loop.runDueEvents(2'000U).events_executed, 0U);
    prescaled.setCaptureInput(0U, false);
    ASSERT_EQ(prescale_loop.runDueEvents(3'000U).events_executed, 0U);
    prescaled.setCaptureInput(0U, true);
    EXPECT_EQ(prescaled.channelState(0).captured, 3U) << "second active edge captures";

    fil::sim::EventLoop filter_loop;
    fil::stm32g4::TimerPeripheral filtered("TIM3", 1'000'000U, &filter_loop);
    // CC1S=01 with IC1F=0010; the approximation needs the level to persist.
    ASSERT_TRUE(filtered.write(0x18, fil::mem::AccessSize::word, 1U | (2U << 4U),
                               write_context));
    ASSERT_TRUE(filtered.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(filter_loop.runDueEvents(1'000U).events_executed, 0U);
    filtered.setCaptureInput(0U, true);
    EXPECT_EQ(filtered.read(0x10, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 1U), 0U) << "short pulse is filtered";
    filtered.setCaptureInput(0U, true);
    filtered.setCaptureInput(0U, true);
    filtered.setCaptureInput(0U, true);
    EXPECT_EQ(filtered.channelState(0).captured, 1U)
        << "IC1F=0010 requires four consecutive samples";
}

TEST(PeripheralTest, TimerTriggerOutputAndSameTimeCompareUpdateOrdering) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1'000'000U, &loop);
    std::vector<std::string> order;
    std::vector<std::pair<std::uint32_t, fil::sim::SimTimeNs>> triggers;
    timer.setCompareCallback([&](const fil::stm32g4::TimerCompareMatch&) {
        order.emplace_back("compare");
    });
    timer.setUpdateCallback([&](fil::sim::SimTimeNs) { order.emplace_back("update"); });
    timer.setTriggerCallback([&](const std::uint32_t source, fil::sim::SimTimeNs now) {
        triggers.emplace_back(source, now);
    });

    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 4U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 0U, write_context));
    ASSERT_TRUE(timer.write(0x44, fil::mem::AccessSize::word, 1U << 15U, write_context));
    // TRGO update.
    ASSERT_TRUE(timer.write(0x04, fil::mem::AccessSize::word, 2U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(5'000U).events_executed, 1U);
    ASSERT_EQ(order.size(), 2U);
    EXPECT_EQ(order[0], "compare") << "compare precedes update at the same deadline";
    EXPECT_EQ(order[1], "update");
    ASSERT_EQ(triggers.size(), 1U);
    EXPECT_EQ(triggers[0].first, 2U);
    EXPECT_EQ(triggers[0].second, 5'000U);

    fil::sim::EventLoop pulse_loop;
    fil::stm32g4::TimerPeripheral pulse("TIM2", 1'000'000U, &pulse_loop);
    std::vector<std::uint32_t> pulse_sources;
    pulse.setTriggerCallback([&](const std::uint32_t source, fil::sim::SimTimeNs) {
        pulse_sources.push_back(source);
    });
    ASSERT_TRUE(pulse.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(pulse.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(pulse.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(pulse.write(0x34, fil::mem::AccessSize::word, 3U, write_context));
    ASSERT_TRUE(pulse.write(0x44, fil::mem::AccessSize::word, 1U << 15U, write_context));
    ASSERT_TRUE(pulse.write(0x04, fil::mem::AccessSize::word, 3U << 4U, write_context));
    ASSERT_TRUE(pulse.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(pulse_loop.runDueEvents(3'000U).events_executed, 1U);
    ASSERT_EQ(pulse_sources.size(), 1U);
    EXPECT_EQ(pulse_sources[0], 3U) << "MMS=compare pulse emits on CC1 match";
}

TEST(PeripheralTest, TimerRepetitionCounterDirectionDownAndArrPreload) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral repeated("TIM1", 1'000'000U, &loop);
    ASSERT_TRUE(repeated.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(repeated.write(0x30, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(repeated.write(0x0c, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(repeated.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(9'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_EQ(repeated.read(0x10, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "RCR=1 defers UIF to the second update";
    ASSERT_EQ(loop.runDueEvents(20'000U).events_executed, 1U);
    EXPECT_NE(repeated.read(0x10, fil::mem::AccessSize::word, read_context).value() & 1U, 0U);
    EXPECT_EQ(repeated.updates().size(), 2U) << "both period boundaries run update logic";

    fil::sim::EventLoop down_loop;
    fil::stm32g4::TimerPeripheral down("TIM2", 1'000'000U, &down_loop);
    ASSERT_TRUE(down.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(down.write(0x24, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(down.write(0x00, fil::mem::AccessSize::word, 1U | (1U << 4U), write_context));
    ASSERT_EQ(down_loop.runDueEvents(5'000U).events_executed, 0U);
    EXPECT_EQ(down.read(0x24, fil::mem::AccessSize::word, read_context).value(), 4U)
        << "DIR=1 counts down from the rephased CNT";
    ASSERT_EQ(down_loop.runDueEvents(9'999U).events_executed, 0U);
    ASSERT_EQ(down_loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_EQ(down.read(0x24, fil::mem::AccessSize::word, read_context).value(), 9U)
        << "down-count underflow reloads ARR";

    fil::sim::EventLoop arr_loop;
    fil::stm32g4::TimerPeripheral preloaded("TIM3", 1'000'000U, &arr_loop);
    ASSERT_TRUE(preloaded.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(preloaded.write(0x00, fil::mem::AccessSize::word, 1U | (1U << 7U),
                                write_context));
    ASSERT_EQ(arr_loop.runDueEvents(1'000U).events_executed, 0U);
    ASSERT_TRUE(preloaded.write(0x2c, fil::mem::AccessSize::word, 19U, write_context));
    ASSERT_EQ(arr_loop.runDueEvents(9'999U).events_executed, 0U);
    ASSERT_EQ(arr_loop.runDueEvents(10'000U).events_executed, 1U)
        << "ARPE keeps the old period until update";
    ASSERT_EQ(arr_loop.runDueEvents(29'999U).events_executed, 0U);
    ASSERT_EQ(arr_loop.runDueEvents(30'000U).events_executed, 1U)
        << "ARR preload extends the next period";
}

TEST(PeripheralTest, TimerCenterAlignedCounterDirectionAndUpdateCadence) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    std::vector<fil::sim::SimTimeNs> updates;
    timer.setUpdateCallback([&](fil::sim::SimTimeNs now) { updates.push_back(now); });
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 4U, write_context));
    // CMS=01 center-aligned.
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U | (1U << 5U),
                            write_context));
    ASSERT_EQ(loop.runDueEvents(3'999U).events_executed, 0U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 3U);
    ASSERT_EQ(loop.runDueEvents(4'000U).events_executed, 1U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 4U);
    EXPECT_NE(timer.read(0x00, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 4U), 0U) << "peak update flips DIR down";
    ASSERT_EQ(loop.runDueEvents(7'999U).events_executed, 0U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 1U);
    ASSERT_EQ(loop.runDueEvents(8'000U).events_executed, 1U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
    EXPECT_EQ(timer.read(0x00, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 4U), 0U) << "underflow update flips DIR up";
    ASSERT_EQ(loop.runDueEvents(11'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(12'000U).events_executed, 1U);
    EXPECT_EQ(updates, (std::vector<fil::sim::SimTimeNs>{4'000U, 8'000U, 12'000U}));
}

TEST(PeripheralTest, TimerCenterAlignedPwmAndGeneralPurposeMoeIndependence) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 4U, write_context));
    // CMS=01, no BDTR.MOE: general-purpose TIM2 must still drive.
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U | (1U << 5U),
                            write_context));
    EXPECT_TRUE(timer.isAdvancedTimer() == false);
    EXPECT_TRUE(timer.outputEnabled()) << "MOE is not required on TIM2";
    EXPECT_TRUE(timer.channelOutput(0));
    ASSERT_EQ(loop.runDueEvents(3'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(4'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0)) << "up-slope compare match";
    ASSERT_EQ(loop.runDueEvents(8'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(9'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0)) << "peak update keeps PWM1 inactive";
    ASSERT_EQ(loop.runDueEvents(13'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(14'000U).events_executed, 1U);
    EXPECT_FALSE(timer.channelOutput(0)) << "down-slope compare match";
    ASSERT_EQ(loop.runDueEvents(17'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(18'000U).events_executed, 1U);
    EXPECT_TRUE(timer.channelOutput(0)) << "underflow restarts the high phase";
}

TEST(PeripheralTest, TimerEncoderQuadratureCountsAndDirection) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM3", 1'000'000U, &loop);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 99U, write_context));
    // CC1S=01, CC2S=01 (both in CCMR1), SMS=011 (encoder mode 3).
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 1U | (1U << 8U), write_context));
    ASSERT_TRUE(timer.write(0x08, fil::mem::AccessSize::word, 3U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));

    // Forward 00 -> 10 -> 11 -> 01 -> 00.
    timer.setCaptureInput(0U, true);
    timer.setCaptureInput(1U, true);
    timer.setCaptureInput(0U, false);
    timer.setCaptureInput(1U, false);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 4U);
    EXPECT_EQ(timer.read(0x00, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 4U), 0U);

    // Reverse 00 -> 01 -> 11 -> 10 -> 00.
    timer.setCaptureInput(1U, true);
    timer.setCaptureInput(0U, true);
    timer.setCaptureInput(1U, false);
    timer.setCaptureInput(0U, false);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
    EXPECT_NE(timer.read(0x00, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 4U), 0U) << "encoder direction is exposed in DIR";

    // No internal clock may advance an encoder counter.
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 0U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);

    // Encoder mode 1 (SMS=001) counts TI1 edges; TI2 only selects direction.
    ASSERT_TRUE(timer.write(0x08, fil::mem::AccessSize::word, 1U, write_context));
    timer.setCaptureInput(1U, true);  // TI2 only: ignored
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
    timer.setCaptureInput(1U, false);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
    timer.setCaptureInput(0U, true);  // TI1 rising: +1
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 1U);
    timer.setCaptureInput(0U, false); // TI1 falling: -1
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
}

TEST(PeripheralTest, TimerDmaRequestsFollowDierEnables) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    std::vector<std::pair<fil::stm32g4::TimerDmaRequest, fil::sim::SimTimeNs>> requests;
    timer.setDmaRequestCallback([&](fil::stm32g4::TimerDmaRequest request,
                                    fil::sim::SimTimeNs now) {
        requests.emplace_back(request, now);
    });
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 3U, write_context));
    // UDE | CC1DE.
    ASSERT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word, (1U << 8U) | (1U << 9U),
                            write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));

    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 1U);
    ASSERT_EQ(requests.size(), 1U);
    EXPECT_EQ(requests[0].first, fil::stm32g4::TimerDmaRequest::Compare1);
    EXPECT_EQ(requests[0].second, 3'000U);
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    ASSERT_EQ(requests.size(), 2U);
    EXPECT_EQ(requests[1].first, fil::stm32g4::TimerDmaRequest::Update);
    EXPECT_EQ(requests[1].second, 10'000U);

    // COMDE | TDE.
    ASSERT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word,
                            (1U << 8U) | (1U << 9U) | (1U << 13U) | (1U << 14U),
                            write_context));
    ASSERT_TRUE(timer.write(0x14, fil::mem::AccessSize::word, (1U << 5U) | (1U << 6U),
                            write_context));
    ASSERT_EQ(requests.size(), 4U);
    EXPECT_EQ(requests[2].first, fil::stm32g4::TimerDmaRequest::Commutation);
    EXPECT_EQ(requests[3].first, fil::stm32g4::TimerDmaRequest::Trigger);
    EXPECT_EQ(requests[2].second, 10'000U);
    EXPECT_EQ(requests[3].second, 10'000U);
}

TEST(PeripheralTest, TimerInternalTriggerSourcesAndGatedMode) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral reset_mode("TIM2", 1'000'000U, &loop);
    ASSERT_TRUE(reset_mode.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    // SMS=100 reset mode, TS=ITR0 (0).
    ASSERT_TRUE(reset_mode.write(0x08, fil::mem::AccessSize::word, 4U, write_context));
    ASSERT_TRUE(reset_mode.write(0x24, fil::mem::AccessSize::word, 5U, write_context));
    ASSERT_TRUE(reset_mode.write(0x00, fil::mem::AccessSize::word, 1U, write_context));    ASSERT_EQ(loop.runDueEvents(2'000U).events_executed, 0U);
    ASSERT_EQ(reset_mode.read(0x24, fil::mem::AccessSize::word, read_context).value(), 7U);
    reset_mode.setInternalTriggerInput(0U, true);
    EXPECT_EQ(reset_mode.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U);
    EXPECT_NE(reset_mode.read(0x10, fil::mem::AccessSize::word, read_context).value() & 1U, 0U)
        << "reset slave mode generates an update";

    fil::sim::EventLoop gated_loop;
    fil::stm32g4::TimerPeripheral gated("TIM3", 1'000'000U, &gated_loop);
    ASSERT_TRUE(gated.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    // SMS=101 gated, TS=ITR1 (1), so ITR0 must not start it.
    ASSERT_TRUE(gated.write(0x08, fil::mem::AccessSize::word, 5U | (1U << 4U),
                            write_context));
    // Gated mode requires CEN armed by software; the trigger only gates.
    ASSERT_TRUE(gated.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    gated.setInternalTriggerInput(0U, true);
    ASSERT_EQ(gated_loop.runDueEvents(1'000U).events_executed, 0U);
    EXPECT_EQ(gated.read(0x24, fil::mem::AccessSize::word, read_context).value(), 0U)
        << "ITR1 is not selected";
    gated.setInternalTriggerInput(1U, true);
    ASSERT_EQ(gated_loop.runDueEvents(3'000U).events_executed, 0U);
    EXPECT_EQ(gated.read(0x24, fil::mem::AccessSize::word, read_context).value(), 2U)
        << "gated ITR1 level enables counting";
    gated.setInternalTriggerInput(1U, false);
    const auto held = gated.read(0x24, fil::mem::AccessSize::word, read_context).value();
    ASSERT_EQ(gated_loop.runDueEvents(5'000U).events_executed, 0U);
    EXPECT_EQ(gated.read(0x24, fil::mem::AccessSize::word, read_context).value(), held)
        << "gated low freezes the count";
}

TEST(PeripheralTest, TimerCaptureFilterUsesEncodedSampleCount) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    // CC1S=01, IC1F=0001 (2 samples).
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 1U | (1U << 4U),
                            write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(1'000U).events_executed, 0U);
    timer.setCaptureInput(0U, true);
    EXPECT_EQ(timer.read(0x10, fil::mem::AccessSize::word, read_context).value()
                  & (1U << 1U), 0U);
    timer.setCaptureInput(0U, true);
    EXPECT_EQ(timer.channelState(0).captured, 1U)
        << "IC1F=0001 captures on the second sample";
}

TEST(PeripheralTest, TimerSplitAdvancedInterruptLines) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM1", 1'000'000U, &loop);
    bool line0 = false;
    bool line1 = false;
    timer.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        if (line == 0U) line0 = asserted;
        else if (line == 1U) line1 = asserted;
    });
    timer.setIrqLayout(fil::stm32g4::TimerIrqLayout::SplitAdvanced);
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(timer.write(0x18, fil::mem::AccessSize::word, 6U << 4U, write_context));
    ASSERT_TRUE(timer.write(0x20, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x34, fil::mem::AccessSize::word, 3U, write_context));
    ASSERT_TRUE(timer.write(0x44, fil::mem::AccessSize::word, 1U << 15U, write_context));
    // UIE | CC1IE.
    ASSERT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word, 1U | (1U << 1U),
                            write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));

    ASSERT_EQ(loop.runDueEvents(3'000U).events_executed, 1U);
    EXPECT_FALSE(line0);
    EXPECT_TRUE(line1) << "capture/compare uses the CC IRQ line";
    ASSERT_TRUE(timer.write(0x10, fil::mem::AccessSize::word, 0U, write_context));
    EXPECT_FALSE(line1);
    ASSERT_EQ(loop.runDueEvents(10'000U).events_executed, 1U);
    EXPECT_TRUE(line0) << "update uses the BRK/UP/TRG/COM IRQ line";
    EXPECT_FALSE(line1);
}

TEST(PeripheralTest, TimerClockGateFreezesAndResumesCount) {
    fil::sim::EventLoop loop;
    fil::stm32g4::TimerPeripheral timer("TIM2", 1'000'000U, &loop);
    std::uint32_t updates = 0;
    timer.setUpdateCallback([&](fil::sim::SimTimeNs) { ++updates; });
    ASSERT_TRUE(timer.write(0x2c, fil::mem::AccessSize::word, 9U, write_context));
    ASSERT_TRUE(timer.write(0x0c, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_TRUE(timer.write(0x00, fil::mem::AccessSize::word, 1U, write_context));
    ASSERT_EQ(loop.runDueEvents(2'000U).events_executed, 0U);
    ASSERT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 2U);

    timer.setInputClockHz(0U); // RCC gate: freeze, do not throw.
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 2U);
    ASSERT_EQ(loop.runDueEvents(100'000U).events_executed, 0U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 2U);
    EXPECT_EQ(updates, 0U);

    timer.setInputClockHz(1'000'000U);
    EXPECT_EQ(timer.read(0x24, fil::mem::AccessSize::word, read_context).value(), 2U);
    ASSERT_EQ(loop.runDueEvents(107'999U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(108'000U).events_executed, 1U);
    EXPECT_EQ(updates, 1U);
}

TEST(PeripheralTest, DmaHalfAndFullFlagsFollowExactTransferBoundaries) {
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "dma-half-boundaries"));
    for (std::uint32_t index = 0; index < 4U; ++index) {
        ASSERT_TRUE(bus.write8(0x20000000U + index, static_cast<std::uint8_t>(0x10U + index)));
    }
    fil::stm32g4::DmaPeripheral dma("DMA1", 1U, &bus);
    std::vector<std::uint32_t> interrupts;
    dma.setInterruptCallback([&](const std::uint32_t channel) { interrupts.push_back(channel); });
    std::vector<bool> levels;
    dma.setInterruptLevelCallback([&](const std::uint32_t line, const bool asserted) {
        if (line == 0U) levels.push_back(asserted);
    });
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(dma.write(0x0cU, word, 4U, write_context));
    ASSERT_TRUE(dma.write(0x10U, word, 0x20000040U, write_context));
    ASSERT_TRUE(dma.write(0x14U, word, 0x20000000U, write_context));
    const std::uint32_t control = 1U | (1U << 1U) | (1U << 2U) | (1U << 4U)
        | (1U << 6U) | (1U << 7U);
    ASSERT_TRUE(dma.write(0x08U, word, control, write_context));

    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(dma.peekRegister(0U) & 0x0fU, 0x0U) << "no flag before half transfer";
    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(dma.peekRegister(0U) & 0x0fU, 0x5U) << "HTIF at half of an even count";
    EXPECT_EQ(interrupts, (std::vector<std::uint32_t>{1U}));
    EXPECT_EQ(levels, (std::vector<bool>{false, true}));
    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(dma.peekRegister(0U) & 0x0fU, 0x5U) << "HTIF is not re-pulsed per beat";
    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(dma.peekRegister(0U) & 0x0fU, 0x7U) << "TCIF joins the still-set HTIF";
    EXPECT_EQ(interrupts, (std::vector<std::uint32_t>{1U, 1U}));
    EXPECT_EQ(dma.peekRegister(0x08U) & 1U, 0U) << "normal completion disables the channel";
    EXPECT_EQ(bus.read8(0x20000040U).value(), 0x10U);
    EXPECT_EQ(bus.read8(0x20000043U).value(), 0x13U);

    ASSERT_TRUE(dma.write(0x04U, word, 1U << 2U, write_context));
    EXPECT_EQ(dma.peekRegister(0U) & 0x0fU, 0x3U);
    EXPECT_EQ(levels, (std::vector<bool>{false, true}))
        << "TCIF keeps the level asserted after HTIF is cleared";
    ASSERT_TRUE(dma.write(0x04U, word, 1U << 1U, write_context));
    EXPECT_EQ(dma.peekRegister(0U) & 0x0fU, 0x0U);
    EXPECT_EQ(levels, (std::vector<bool>{false, true, false}));

    // An odd count reaches half at ceil(total/2), matching CNDTR == total/2.
    fil::stm32g4::DmaPeripheral odd("DMA1-ODD", 1U, &bus);
    ASSERT_TRUE(odd.write(0x0cU, word, 3U, write_context));
    ASSERT_TRUE(odd.write(0x10U, word, 0x20000050U, write_context));
    ASSERT_TRUE(odd.write(0x14U, word, 0x20000000U, write_context));
    ASSERT_TRUE(odd.write(0x08U, word, 1U | (1U << 4U) | (1U << 6U) | (1U << 7U),
                          write_context));
    ASSERT_TRUE(odd.request(1U));
    EXPECT_EQ(odd.peekRegister(0U) & 0x0eU, 0x0U);
    ASSERT_TRUE(odd.request(1U));
    EXPECT_EQ(odd.peekRegister(0U) & 0x0eU, 0x4U)
        << "three items cross half when two have completed";
    ASSERT_TRUE(odd.request(1U));
    EXPECT_EQ(odd.peekRegister(0U) & 0x0eU, 0x6U);
}

TEST(PeripheralTest, DmaQueuedRequestsArbitrateByPriorityThenChannelIndex) {
    fil::sim::EventLoop loop;
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "dma-arbitration"));
    fil::stm32g4::DmaPeripheral dma("DMA1", 4U, &bus, &loop);
    fil::stm32g4::DmaTiming timing;
    timing.hclk_hz = 1'000'000'000U; // one cycle per simulated nanosecond
    timing.setup_cycles = 0U;
    dma.setTiming(timing);

    constexpr auto word = fil::mem::AccessSize::word;
    const auto configure = [&](const std::uint32_t channel, const std::uint32_t priority) {
        const std::uint32_t base = 0x08U + (channel - 1U) * 0x14U;
        const std::uint32_t source = 0x20000000U + channel * 4U;
        const std::uint32_t destination = 0x20000080U + channel * 4U;
        ASSERT_TRUE(dma.write(base + 4U, word, 1U, write_context));
        ASSERT_TRUE(dma.write(base + 8U, word, destination, write_context));
        ASSERT_TRUE(dma.write(base + 12U, word, source, write_context));
        ASSERT_TRUE(dma.write(base, word, 1U | (1U << 4U) | (priority << 12U),
                              write_context));
    };
    configure(1U, 0U); // low
    configure(2U, 2U); // high
    configure(3U, 1U); // medium
    configure(4U, 2U); // high, lower priority than channel 2 by index
    ASSERT_TRUE(dma.request(1U));
    ASSERT_TRUE(dma.request(2U));
    ASSERT_TRUE(dma.request(3U));
    ASSERT_TRUE(dma.request(4U));
    EXPECT_EQ(dma.nextDeadline(), std::optional<fil::sim::SimTimeNs>{2U});
    ASSERT_EQ(loop.runDueEvents(100U).events_executed, 4U);
    ASSERT_EQ(dma.transferLog().size(), 4U);
    EXPECT_EQ(dma.transferLog()[0].channel, 2U);
    EXPECT_EQ(dma.transferLog()[1].channel, 4U);
    EXPECT_EQ(dma.transferLog()[2].channel, 3U);
    EXPECT_EQ(dma.transferLog()[3].channel, 1U);
    EXPECT_EQ(dma.transferLog()[0].time_ns, 2U);
    EXPECT_EQ(dma.transferLog()[3].time_ns, 8U);

    // Optional rotating arbitration changes only equal-priority tie breaking.
    fil::sim::EventLoop round_loop;
    fil::stm32g4::DmaPeripheral round("DMA1-RR", 4U, &bus, &round_loop);
    round.setTiming(timing);
    round.setRoundRobinArbitration(true);
    bool rearmed = false;
    round.setBeatCallback([&](const std::uint32_t channel) {
        if (channel == 1U && !rearmed) {
            rearmed = true;
            ASSERT_TRUE(round.request(1U));
        }
    });
    const auto configure_round = [&](const std::uint32_t channel, const std::uint32_t count) {
        const std::uint32_t base = 0x08U + (channel - 1U) * 0x14U;
        ASSERT_TRUE(round.write(base + 4U, word, count, write_context));
        ASSERT_TRUE(round.write(base + 8U, word, 0x20000080U + channel * 4U, write_context));
        ASSERT_TRUE(round.write(base + 12U, word, 0x20000000U + channel * 4U, write_context));
        ASSERT_TRUE(round.write(base, word, 1U | (1U << 4U) | (2U << 12U),
                                write_context));
    };
    configure_round(1U, 2U);
    configure_round(4U, 1U);
    ASSERT_TRUE(round.request(1U));
    ASSERT_TRUE(round.request(4U));
    ASSERT_EQ(round_loop.runDueEvents(100U).events_executed, 3U);
    ASSERT_EQ(round.transferLog().size(), 3U);
    EXPECT_EQ(round.transferLog()[0].channel, 1U);
    EXPECT_EQ(round.transferLog()[1].channel, 4U)
        << "equal-priority scanning resumes after the last serviced channel";
    EXPECT_EQ(round.transferLog()[2].channel, 1U);
}

TEST(PeripheralTest, DmaTimedBeatsFollowBusCostAndClockChanges) {
    fil::sim::EventLoop loop;
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "dma-timing"));
    fil::stm32g4::DmaPeripheral dma("DMA1", 1U, &bus, &loop);
    fil::stm32g4::DmaTiming timing;
    timing.hclk_hz = 100'000'000U; // ten simulated nanoseconds per cycle
    timing.pclk_hz = 100'000'000U;
    timing.setup_cycles = 1U;
    dma.setTiming(timing);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(dma.write(0x0cU, word, 1U, write_context));
    ASSERT_TRUE(dma.write(0x10U, word, 0x20000040U, write_context));
    ASSERT_TRUE(dma.write(0x14U, word, 0x20000000U, write_context));
    ASSERT_TRUE(dma.write(0x08U, word, 1U | (1U << 4U), write_context));
    ASSERT_TRUE(dma.request(1U));
    // Setup plus one AHB read and one AHB write: three cycles at 100 MHz.
    EXPECT_EQ(dma.nextDeadline(), std::optional<fil::sim::SimTimeNs>{30U});
    ASSERT_EQ(loop.runDueEvents(29U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(30U).events_executed, 1U);
    ASSERT_EQ(dma.transferLog().size(), 1U);
    EXPECT_EQ(dma.transferLog().front().time_ns, 30U);

    ASSERT_TRUE(dma.write(0x0cU, word, 1U, write_context));
    ASSERT_TRUE(dma.write(0x08U, word, 1U | (1U << 4U), write_context));
    dma.setClockHz(200'000'000U, 200'000'000U);
    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(dma.nextDeadline(), std::optional<fil::sim::SimTimeNs>{45U})
        << "clock changes rescale the same cycle cost";
    ASSERT_EQ(loop.runDueEvents(44U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(45U).events_executed, 1U);
    EXPECT_EQ(dma.transferLog().back().time_ns, 45U);

    fil::stm32g4::DmaPeripheral apb("DMA1-APB", 1U, &bus, &loop);
    apb.setTiming(timing);
    fil::stm32g4::UnknownMmioDevice peripheral("apb-target", 0x40000000U);
    ASSERT_TRUE(bus.mapMmio(0x40000000U, 0x100U, peripheral, "apb-target"));
    ASSERT_TRUE(apb.write(0x0cU, word, 1U, write_context));
    ASSERT_TRUE(apb.write(0x10U, word, 0x40000000U, write_context));
    ASSERT_TRUE(apb.write(0x14U, word, 0x20000000U, write_context));
    ASSERT_TRUE(apb.write(0x08U, word, 1U | (1U << 4U) | (2U << 8U) | (2U << 10U),
                          write_context));
    const auto before_apb = loop.now();
    ASSERT_TRUE(apb.request(1U));
    EXPECT_EQ(apb.nextDeadline(), std::optional<fil::sim::SimTimeNs>{before_apb + 40U})
        << "the APB bridge adds one cycle to the 32-bit destination beat";
    ASSERT_EQ(loop.runDueEvents(before_apb + 40U).events_executed, 1U);
    EXPECT_EQ(apb.transferLog().front().time_ns, before_apb + 40U);
    ASSERT_TRUE(apb.write(0x0cU, word, 1U, write_context));
    ASSERT_TRUE(apb.write(0x08U, word, 1U | (1U << 4U) | (2U << 8U) | (2U << 10U),
                          write_context));
    apb.setClockHz(100'000'000U, 25'000'000U);
    ASSERT_TRUE(apb.request(1U));
    EXPECT_EQ(apb.nextDeadline(), before_apb + 40U + 70U);
}

TEST(PeripheralTest, DmaTimedBusFaultSetsTransferErrorAndStopsTheBurst) {
    fil::sim::EventLoop loop;
    fil::mem::MemoryBus bus;
    ASSERT_TRUE(bus.mapRam(0x20000000U, 0x100U, "dma-fault"));
    fil::stm32g4::DmaPeripheral dma("DMA1", 1U, &bus, &loop);
    fil::stm32g4::DmaTiming timing;
    timing.hclk_hz = 100'000'000U;
    timing.setup_cycles = 1U;
    dma.setTiming(timing);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(dma.write(0x0cU, word, 2U, write_context));
    ASSERT_TRUE(dma.write(0x10U, word, 0x20000040U, write_context));
    ASSERT_TRUE(dma.write(0x14U, word, 0x30000000U, write_context)); // unmapped source
    ASSERT_TRUE(dma.write(0x08U, word, 1U | (1U << 4U) | (1U << 3U), write_context));
    ASSERT_TRUE(dma.request(1U));
    EXPECT_EQ(dma.pendingRequests(), 1U);
    ASSERT_EQ(loop.runDueEvents(100U).events_executed, 1U);
    EXPECT_NE(dma.peekRegister(0U) & (1U << 3U), 0U) << "TEIF";
    EXPECT_EQ(dma.peekRegister(0x08U) & 1U, 0U) << "failure disables the channel";
    EXPECT_EQ(dma.pendingRequests(), 0U);
    ASSERT_EQ(dma.transferLog().size(), 1U);
    EXPECT_FALSE(dma.transferLog().front().success);
    ASSERT_EQ(loop.runDueEvents(200U).events_executed, 0U)
        << "no remaining beats run after a transfer error";
}

TEST(PeripheralTest, DmamuxSignalsOverrunUntilClearedAndAcknowledgementReopens) {
    fil::stm32g4::DmamuxPeripheral mux("DMAMUX", 4U);
    constexpr auto word = fil::mem::AccessSize::word;
    EXPECT_TRUE(mux.signalRequest(2U));
    EXPECT_TRUE(mux.requestPending(2U));
    EXPECT_FALSE(mux.overrun(2U));
    EXPECT_EQ(mux.peekRegister(0x80U), 0U);
    ASSERT_TRUE(mux.signalRequest(2U));
    EXPECT_TRUE(mux.overrun(2U));
    EXPECT_EQ(mux.peekRegister(0x80U), 1U << 2U);
    ASSERT_TRUE(mux.signalRequest(3U));
    EXPECT_FALSE(mux.overrun(3U));
    EXPECT_EQ(mux.peekRegister(0x80U), 1U << 2U);
    ASSERT_TRUE(mux.write(0x84U, word, 1U << 2U, write_context)); // CFR W1C
    EXPECT_FALSE(mux.overrun(2U));
    EXPECT_EQ(mux.peekRegister(0x80U), 0U);
    EXPECT_TRUE(mux.requestPending(2U)) << "CFR clears only the overrun flag";
    ASSERT_TRUE(mux.signalRequest(2U));
    EXPECT_TRUE(mux.overrun(2U)) << "still unserviced, so a new request overruns again";
    ASSERT_TRUE(mux.write(0x84U, word, 1U << 2U, write_context));
    mux.acknowledgeRequest(2U);
    EXPECT_FALSE(mux.requestPending(2U));
    ASSERT_TRUE(mux.signalRequest(2U));
    EXPECT_FALSE(mux.overrun(2U));
    EXPECT_FALSE(mux.signalRequest(4U)) << "channel outside the configured count";
    mux.reset();
    EXPECT_FALSE(mux.requestPending(2U));
    EXPECT_FALSE(mux.overrun(2U));
    EXPECT_EQ(mux.peekRegister(0x80U), 0U);
}

// RM0440 §6.4.1/§6.4.6: a VOS change sets SR2.VOSF only until the regulator
// reaches the requested range; forbidden encodings leave the range unchanged.
TEST(PeripheralTest, PwrVoltageScalingFlagTracksRegulatorTiming) {
    fil::sim::EventLoop loop;
    fil::stm32g4::PwrPeripheral pwr(&loop);
    constexpr auto word = fil::mem::AccessSize::word;
    pwr.setVoltageScalingDelay(100U);
    ASSERT_TRUE(pwr.write(0x00, word, 2U << 9U, write_context));
    auto status = pwr.read(0x14, word, read_context);
    ASSERT_TRUE(status);
    EXPECT_NE(status.value() & (1U << 10U), 0U) << "VOSF set during the transition";
    ASSERT_EQ(loop.runDueEvents(99U).events_executed, 0U);
    EXPECT_NE(pwr.read(0x14, word, read_context).value() & (1U << 10U), 0U);
    ASSERT_EQ(loop.runDueEvents(100U).events_executed, 1U);
    EXPECT_EQ(pwr.read(0x14, word, read_context).value() & (1U << 10U), 0U);

    ASSERT_TRUE(pwr.write(0x00, word, 3U << 9U, write_context));
    EXPECT_EQ(pwr.read(0x00, word, read_context).value() & (3U << 9U), 2U << 9U)
        << "VOS=11 is forbidden and leaves Range 2 programmed";
    EXPECT_EQ(pwr.read(0x08, word, read_context).value(), 1U << 15U)
        << "CR3.EIWUL has its documented reset value";
}

// RM0440 §6.3.6: LPR switches the regulator to low-power mode and REGLPF stays
// set until the main regulator has restarted.
TEST(PeripheralTest, PwrLowPowerRegulatorEntryAndWakeDelay) {
    fil::sim::EventLoop loop;
    fil::stm32g4::PwrPeripheral pwr(&loop);
    constexpr auto word = fil::mem::AccessSize::word;
    pwr.setRegulatorWakeupDelay(200U);
    constexpr std::uint32_t lpr = 1U << 14U;
    ASSERT_TRUE(pwr.write(0x00, word, lpr | (1U << 9U), write_context));
    EXPECT_NE(pwr.read(0x14, word, read_context).value() & (1U << 9U), 0U)
        << "REGLPF set while in low-power run";

    ASSERT_TRUE(pwr.write(0x00, word, 1U << 9U, write_context));
    EXPECT_NE(pwr.read(0x14, word, read_context).value() & (1U << 9U), 0U)
        << "REGLPF remains set during wakeup";
    ASSERT_EQ(loop.runDueEvents(199U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(200U).events_executed, 1U);
    EXPECT_EQ(pwr.read(0x14, word, read_context).value() & (1U << 9U), 0U)
        << "REGLPF clears when the main regulator is ready";
}

// RM0440 §6.3.7–8/§6.4.3–7: enabled wakeup pins and the internal line wake
// Stop/Standby according to CR4 polarity and latch SR1 flags until SCR clears.
TEST(PeripheralTest, PwrWakeupSourcesModeStateAndFlags) {
    fil::sim::EventLoop loop;
    fil::stm32g4::PwrPeripheral pwr(&loop);
    constexpr auto word = fil::mem::AccessSize::word;
    std::uint32_t wakes = 0U;
    std::uint32_t exits = 0U;
    fil::stm32g4::PwrPeripheral::WakeupSource last_source{};
    std::vector<fil::stm32g4::PwrPeripheral::LowPowerMode> entered_modes;
    pwr.setWakeupCallback([&](const auto source, const auto) {
        ++wakes;
        last_source = source;
    });
    pwr.setPowerModeCallback([&](const auto mode, const bool entered) {
        if (entered) entered_modes.push_back(mode);
        else ++exits;
    });

    ASSERT_TRUE(pwr.write(0x08, word, (1U << 15U) | 1U, write_context)); // EWUP1
    ASSERT_TRUE(pwr.write(0x00, word, (1U << 9U) | 3U, write_context));  // Standby
    EXPECT_EQ(pwr.configuredLowPowerMode(),
              fil::stm32g4::PwrPeripheral::LowPowerMode::standby);
    ASSERT_TRUE(pwr.enterLowPower());
    EXPECT_TRUE(pwr.inLowPower());
    EXPECT_TRUE(pwr.standbyFlag()) << "entering Standby sets SBF";
    ASSERT_EQ(entered_modes.size(), 1U);
    EXPECT_EQ(entered_modes.front(),
              fil::stm32g4::PwrPeripheral::LowPowerMode::standby);

    EXPECT_FALSE(pwr.setWakeupPinLevel(2U, true)) << "WKUP2 is disabled";
    EXPECT_EQ(pwr.wakeupFlags(), 0U);
    EXPECT_TRUE(pwr.setWakeupPinLevel(1U, true));
    EXPECT_FALSE(pwr.inLowPower());
    EXPECT_TRUE(pwr.standbyFlag()) << "SBF remains until SCR clears it";
    EXPECT_EQ(pwr.wakeupFlags(), 1U);
    EXPECT_EQ(wakes, 1U);
    EXPECT_EQ(exits, 1U);
    EXPECT_EQ(last_source, fil::stm32g4::PwrPeripheral::WakeupSource::wakeup_pin1);

    ASSERT_TRUE(pwr.write(0x18, word, 1U | (1U << 8U), write_context)); // CWUF1|CSBF
    EXPECT_EQ(pwr.wakeupFlags(), 0U);
    EXPECT_FALSE(pwr.standbyFlag());

    // Falling-edge polarity on WKUP1.
    ASSERT_TRUE(pwr.write(0x0c, word, 1U, write_context));
    ASSERT_TRUE(pwr.enterLowPower());
    EXPECT_FALSE(pwr.setWakeupPinLevel(1U, true));
    EXPECT_TRUE(pwr.inLowPower());
    EXPECT_TRUE(pwr.setWakeupPinLevel(1U, false));
    EXPECT_FALSE(pwr.inLowPower());

    // The internal wakeup line (RTC/USART/EXTI aggregation) uses WUFI.
    ASSERT_TRUE(pwr.write(0x00, word, 1U << 9U, write_context)); // Stop 0
    ASSERT_TRUE(pwr.enterLowPower());
    EXPECT_TRUE(pwr.setInternalWakeup(true));
    EXPECT_FALSE(pwr.inLowPower());
    EXPECT_NE(pwr.wakeupFlags(), 0U);
    EXPECT_NE(pwr.read(0x10, word, read_context).value() & (1U << 15U), 0U);
    EXPECT_FALSE(pwr.setInternalWakeup(false));
    EXPECT_EQ(pwr.read(0x10, word, read_context).value() & (1U << 15U), 0U)
        << "WUFI drops when internal wakeup sources clear";
}

// RM0440 §35.3.5/§35.4.3–4: refreshing before WINR opens is a reset event;
// refreshing after it rearms the exact nominal timeout.
TEST(PeripheralTest, IwdgWindowRefreshOrdersResetAndReload) {
    fil::sim::EventLoop loop;
    fil::stm32g4::IwdgPeripheral watchdog(true, &loop);
    std::uint32_t resets = 0U;
    watchdog.setResetCallback([&]() { ++resets; });
    constexpr auto word = fil::mem::AccessSize::word;

    ASSERT_TRUE(watchdog.write(0x00, word, 0x5555U, write_context));
    ASSERT_TRUE(watchdog.write(0x04, word, 0U, write_context)); // /4
    ASSERT_TRUE(watchdog.write(0x08, word, 0x0fU, write_context));
    ASSERT_TRUE(watchdog.write(0x10, word, 0x05U, write_context));
    ASSERT_TRUE(watchdog.write(0x00, word, 0xccccU, write_context));
    EXPECT_TRUE(watchdog.running());
    EXPECT_EQ(watchdog.counterValue(), 0x0fffU);
    EXPECT_EQ(watchdog.window(), 0x05U);

    // 4096 ticks at 32 kHz / 4; refreshing at t=0 is before the window.
    ASSERT_TRUE(watchdog.write(0x00, word, 0xaaaaU, write_context));
    EXPECT_FALSE(watchdog.running());
    EXPECT_EQ(resets, 1U);
    EXPECT_EQ(watchdog.lastResetCounter(), 0x0fffU);

    fil::sim::EventLoop refresh_loop;
    fil::stm32g4::IwdgPeripheral refreshed(true, &refresh_loop);
    std::uint32_t refresh_resets = 0U;
    refreshed.setResetCallback([&]() { ++refresh_resets; });
    ASSERT_TRUE(refreshed.write(0x00, word, 0x5555U, write_context));
    ASSERT_TRUE(refreshed.write(0x04, word, 0U, write_context));
    ASSERT_TRUE(refreshed.write(0x08, word, 0x0fU, write_context));
    ASSERT_TRUE(refreshed.write(0x10, word, 0x05U, write_context));
    ASSERT_TRUE(refreshed.write(0x00, word, 0xccccU, write_context));
    // 4090 ticks elapse (counter 0xFFF -> 0x5), still short of the 4096-tick
    // timeout; the counter has entered the refresh window (<= 0x05).
    ASSERT_EQ(refresh_loop.runDueEvents(511'250'000U).events_executed, 0U);
    EXPECT_LE(refreshed.counterValue(), refreshed.window())
        << "counter has entered the refresh window";
    ASSERT_TRUE(refreshed.write(0x00, word, 0xaaaaU, write_context));
    EXPECT_TRUE(refreshed.running());
    EXPECT_EQ(refresh_resets, 0U);
    // Reloaded RLR=0x0f gives 16 ticks at 125 us from the refresh instant.
    ASSERT_EQ(refresh_loop.runDueEvents(513'249'999U).events_executed, 0U);
    ASSERT_EQ(refresh_loop.runDueEvents(513'250'000U).events_executed, 1U);
    EXPECT_EQ(refresh_resets, 1U);
    EXPECT_FALSE(refreshed.running());
}

// RM0440 §36.3.2–4/§36.4/§36.5: EWI fires when T[6:0] reaches 0x40, before
// the 0x3F reset, and SR.EWIF is level-routed and clearable by writing zero.
TEST(PeripheralTest, WwdgEarlyWakeupPrecedesResetAndClears) {
    fil::sim::EventLoop loop;
    fil::stm32g4::WwdgPeripheral watchdog(true, 16'000'000U, &loop);
    constexpr auto word = fil::mem::AccessSize::word;
    constexpr std::uint64_t period = 256'000U; // 4096 * 2^WDGTB(0) / 16 MHz
    std::uint32_t resets = 0U;
    std::uint32_t early = 0U;
    bool asserted = false;
    watchdog.setResetCallback([&]() { ++resets; });
    watchdog.setEarlyWakeupCallback([&](const fil::sim::SimTimeNs) { ++early; });
    watchdog.setInterruptLevelCallback([&](std::uint32_t line, const bool level) {
        if (line != 0U) return;
        asserted = level;
    });

    // W[6:0]=0x20, WDGTB=/2, EWI enabled.
    ASSERT_TRUE(watchdog.write(0x04, word, 0x20U | (1U << 7U) | (1U << 9U), write_context));
    ASSERT_TRUE(watchdog.write(0x00, word, (1U << 7U) | 0x42U, write_context));

    ASSERT_EQ(loop.runDueEvents(period).events_executed, 0U);
    EXPECT_EQ(watchdog.counterValue(), 0x41U)
        << "CR read exposes the live down-counter";
    ASSERT_EQ(loop.runDueEvents(2U * period - 1U).events_executed, 0U);
    ASSERT_EQ(loop.runDueEvents(2U * period).events_executed, 1U);
    EXPECT_EQ(early, 1U);
    EXPECT_TRUE(asserted) << "EWI raises the WWDG interrupt line";
    EXPECT_NE(watchdog.read(0x08, word, read_context).value() & 1U, 0U);
    EXPECT_EQ(resets, 0U) << "early wakeup is not a timeout";

    ASSERT_TRUE(watchdog.write(0x08, word, 0U, write_context));
    EXPECT_FALSE(asserted) << "writing zero clears EWIF";

    ASSERT_EQ(loop.runDueEvents(3U * period).events_executed, 1U);
    EXPECT_EQ(resets, 1U);
    EXPECT_FALSE(watchdog.running());
    EXPECT_EQ(watchdog.lastResetCounter(), 0x3fU);
}

// RM0440 §36.3.3: refreshing while T[6:0] is still above the window value
// causes an immediate reset; the window opens as the counter decrements.
TEST(PeripheralTest, WwdgRefreshOutsideWindowResetsImmediately) {
    fil::sim::EventLoop loop;
    fil::stm32g4::WwdgPeripheral watchdog(true, 16'000'000U, &loop);
    constexpr auto word = fil::mem::AccessSize::word;
    std::uint32_t resets = 0U;
    watchdog.setResetCallback([&]() { ++resets; });

    ASSERT_TRUE(watchdog.write(0x04, word, 0x20U | (1U << 7U), write_context));
    ASSERT_TRUE(watchdog.write(0x00, word, (1U << 7U) | 0x7fU, write_context));
    ASSERT_TRUE(watchdog.write(0x00, word, (1U << 7U) | 0x7fU, write_context));
    EXPECT_EQ(resets, 1U) << "refresh at 0x7f is above window 0x20";
    EXPECT_FALSE(watchdog.running());
    EXPECT_EQ(watchdog.lastResetCounter(), 0x7fU);

    fil::sim::EventLoop allowed_loop;
    fil::stm32g4::WwdgPeripheral allowed(true, 16'000'000U, &allowed_loop);
    std::uint32_t allowed_resets = 0U;
    allowed.setResetCallback([&]() { ++allowed_resets; });
    ASSERT_TRUE(allowed.write(0x04, word, 0x40U | (1U << 7U), write_context));
    ASSERT_TRUE(allowed.write(0x00, word, (1U << 7U) | 0x42U, write_context));
    // Two decrements from 0x42 reach 0x40, exactly the window value; the
    // reset boundary is one tick later (timeout is (T[5:0]+1) ticks).
    ASSERT_EQ(allowed_loop.runDueEvents(2U * 256'000U).events_executed, 0U);
    EXPECT_EQ(allowed.counterValue(), 0x40U);
    ASSERT_TRUE(allowed.write(0x00, word, (1U << 7U) | 0x42U, write_context));
    EXPECT_EQ(allowed_resets, 0U) << "refresh at the window boundary is allowed";
    EXPECT_TRUE(allowed.running());
}

// Trace boundaries: reload, early wakeup and reset are emitted in simulated
// time order with monotonic sequence numbers.
TEST(PeripheralTest, WwdgTraceOrdersReloadEarlyWakeupAndReset) {
    fil::sim::EventLoop loop;
    fil::sim::TraceRecorder trace;
    fil::stm32g4::WwdgPeripheral watchdog(true, 16'000'000U, &loop, &trace);
    constexpr auto word = fil::mem::AccessSize::word;
    ASSERT_TRUE(watchdog.write(0x04, word, 0x20U | (1U << 7U) | (1U << 9U), write_context));
    ASSERT_TRUE(watchdog.write(0x00, word, (1U << 7U) | 0x41U, write_context));
    ASSERT_EQ(loop.runDueEvents(2U * 512'000U).events_executed, 2U)
        << "the early-wakeup event precedes the reset event";

    std::vector<std::string> types;
    std::vector<std::uint64_t> sequences;
    for (const auto& record : trace.records()) {
        if (record.source != "WWDG") continue;
        types.push_back(record.type);
        sequences.push_back(record.sequence);
    }
    ASSERT_GE(types.size(), 3U);
    EXPECT_EQ(types[0], "watchdog_reload");
    EXPECT_EQ(types[1], "watchdog_early_wakeup");
    EXPECT_EQ(types[2], "watchdog_timeout");
    for (std::size_t index = 1U; index < sequences.size(); ++index) {
        EXPECT_LT(sequences[index - 1U], sequences[index]);
    }
}

} // namespace

/** @brief Runs STM32G4 peripheral foundation unit tests. */
