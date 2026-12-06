#include "fil/stm32g4/stm32g4.hpp"

#include "fil/cortexm/system_control.hpp"

#include <array>
#include <bit>
#include <cassert>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <type_traits>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t peripheral_base = 0x40000000U;
constexpr std::uint32_t adc_data_offset = 0x40U;

struct PeripheralSpec {
    std::string_view name;
    std::uint32_t base;
    std::uint16_t irq{};
    std::uint8_t dma_request{}; // Receive request for serial devices (transmit is the next ID).
};

constexpr PeripheralSpec gpio_specs[]{
    {"GPIOA", 0x48000000U}, {"GPIOB", 0x48000400U}, {"GPIOC", 0x48000800U},
    {"GPIOD", 0x48000c00U}, {"GPIOE", 0x48001000U}, {"GPIOF", 0x48001400U},
    {"GPIOG", 0x48001800U},
};
constexpr PeripheralSpec usart_specs[]{
    {"USART1", 0x40013800U, 37U, 24U}, {"USART2", 0x40004400U, 38U, 26U},
    {"USART3", 0x40004800U, 39U, 28U},
};
constexpr PeripheralSpec spi_specs[]{
    {"SPI1", 0x40013000U, 35U, 10U}, {"SPI2", 0x40003800U, 36U, 12U},
    {"SPI3", 0x40003c00U, 51U, 14U},
};
constexpr PeripheralSpec timer_specs[]{
    {"TIM2", 0x40000000U, 28U}, {"TIM3", 0x40000400U, 29U}, {"TIM4", 0x40000800U, 30U},
    {"TIM6", 0x40001000U, 54U}, {"TIM7", 0x40001400U, 55U}, {"TIM1", 0x40012c00U, 25U},
    {"TIM8", 0x40013400U, 44U}, {"TIM15", 0x40014000U, 24U}, {"TIM16", 0x40014400U, 25U},
    {"TIM17", 0x40014800U, 26U}, {"TIM20", 0x40015000U, 78U}, {"TIM5", 0x40000c00U, 50U},
};
constexpr PeripheralSpec adc_specs[]{
    {"ADC1", 0x50000000U, 18U, 5U}, {"ADC2", 0x50000100U, 18U, 36U},
    {"ADC3", 0x50000400U, 47U, 37U}, {"ADC4", 0x50000500U, 61U, 38U},
    {"ADC5", 0x50000600U, 62U, 39U},
};

Error configError(std::string message) {
    return Error{ErrorCategory::config, std::move(message), std::nullopt};
}

template <typename T>
T* named(std::vector<std::unique_ptr<T>>& devices, const std::string_view name) noexcept {
    for (auto& device : devices) {
        if (device->name() == name) return device.get();
    }
    return nullptr;
}

} // namespace

Stm32G4::Stm32G4(
    sim::EventLoop& event_loop,
    sim::TraceRecorder& trace,
    cortexm::SystemControl& system,
    const bool hse_present,
    const std::uint64_t hse_hz
) : system_(system),
    router_(peripheral_base, 0x20000000U, "stm32g4-peripherals", true, 0),
    rcc_(hse_present, hse_hz, &event_loop, &trace),
    flash_(&event_loop, &trace),
    crc_(&event_loop, &trace),
    pwr_(&event_loop, &trace),
    dma1_("DMA1", 8, nullptr, &event_loop, &trace),
    dma2_("DMA2", 8, nullptr, &event_loop, &trace),
    dmamux_("DMAMUX", 16, &event_loop, &trace),
    iwdg_(false, &event_loop, &trace),
    wwdg_(false, 16000000U, &event_loop, &trace),
    syscfg_("SYSCFG", &event_loop, &trace),
    exti_("EXTI", &event_loop, &trace) {
    const auto createDevices = [&]<typename Device>(std::vector<std::unique_ptr<Device>>& devices,
        const std::span<const PeripheralSpec> specs, const auto... args) {
        devices.reserve(specs.size());
        for (const auto& spec : specs) {
            devices.push_back(std::make_unique<Device>(std::string(spec.name), args..., &event_loop, &trace));
        }
    };
    createDevices(gpio_, gpio_specs);
    createDevices(usart_, usart_specs);
    createDevices(timers_, timer_specs, 16'000'000U);
    createDevices(adc_, adc_specs);
    adc_common_.push_back(std::make_unique<AdcCommonPeripheral>(
        "ADC12_COMMON", std::vector<AdcPeripheral*>{adc_[0].get(), adc_[1].get()}, &event_loop, &trace));
    adc_common_.push_back(std::make_unique<AdcCommonPeripheral>(
        "ADC345_COMMON", std::vector<AdcPeripheral*>{adc_[2].get(), adc_[3].get(), adc_[4].get()}, &event_loop, &trace));

    createDevices(spi_, spi_specs);

    for (std::uint32_t instance = 1U; instance <= FdcanMessageRam::controllerCount; ++instance) {
        fdcan_.push_back(std::make_unique<FdcanPeripheral>(instance, fdcan_message_ram_, &event_loop, &trace));
    }

    exti_.setSyscfg(&syscfg_);
}

Stm32G4::~Stm32G4() {
    clearInterruptLines();
}

Result<std::unique_ptr<Stm32G4>> Stm32G4::create(
    sim::EventLoop& event_loop,
    sim::TraceRecorder& trace,
    cortexm::SystemControl& system,
    const bool hse_present,
    const std::uint64_t hse_hz
) {
    auto mcu = std::unique_ptr<Stm32G4>(
        new Stm32G4(event_loop, trace, system, hse_present, hse_hz)
    );
    auto mapped = mcu->mapDevices();
    if (!mapped) return mapped.error();
    mcu->wireInterrupts();
    return mcu;
}

Result<void> Stm32G4::map(const std::uint32_t absolute_address, RegisterPeripheral& device) {
    return router_.map(absolute_address - peripheral_base, device.size(), device, std::string(device.name()));
}

Result<void> Stm32G4::mapDevices() {
    if (mapped_) return Error{ErrorCategory::internal, "STM32G4 peripherals already mapped", std::nullopt};
    const auto mapFamily = [&](auto& devices, const std::span<const PeripheralSpec> specs) -> Result<void> {
        for (std::size_t i = 0; i < specs.size(); ++i) {
            const auto result = map(specs[i].base, *devices[i]);
            if (!result) return result.error();
        }
        return {};
    };

    for (auto entry : std::array<std::pair<std::uint32_t, RegisterPeripheral*>, 11>{
        std::pair{0x40021000U, static_cast<RegisterPeripheral*>(&rcc_)},
        {0x40022000U, &flash_}, {0x40023000U, &crc_}, {0x40007000U, &pwr_},
        {0x40020000U, &dma1_}, {0x40020400U, &dma2_}, {0x40020800U, &dmamux_},
        {0x40003000U, &iwdg_}, {0x40002c00U, &wwdg_},
        {0x40010000U, &syscfg_}, {0x40010400U, &exti_},
    }) {
        auto result = map(entry.first, *entry.second);
        if (!result) return result.error();
    }

    if (auto result = mapFamily(gpio_, gpio_specs); !result) return result.error();
    if (auto result = mapFamily(usart_, usart_specs); !result) return result.error();
    if (auto result = mapFamily(timers_, timer_specs); !result) return result.error();
    if (auto result = mapFamily(adc_, adc_specs); !result) return result.error();
    if (auto result = mapFamily(spi_, spi_specs); !result) return result.error();
    for (std::size_t index = 0; index < fdcan_.size(); ++index) {
        auto result = map(FdcanPeripheral::baseAddresses[index], *fdcan_[index]);
        if (!result) return result.error();
    }
    {
        auto result = router_.map(
            FdcanMessageRam::baseAddress - peripheral_base,
            FdcanMessageRam::sizeBytes,
            fdcan_message_ram_,
            std::string(fdcan_message_ram_.name())
        );
        if (!result) return result.error();
    }
    constexpr std::array<std::uint32_t, 2> adc_common_bases{0x50000300U, 0x50000700U};
    for (std::size_t index = 0; index < adc_common_.size(); ++index) {
        auto result = map(adc_common_bases[index], *adc_common_[index]);
        if (!result) return result.error();
    }
    mapped_ = true;
    return {};
}

void Stm32G4::wireInterrupts() {
    std::uint32_t source = 0U;
    const auto connect = [this, &source](RegisterPeripheral& peripheral, const auto irqs,
                                       const bool device_local = false) {
        assert(source < 64U);
        const auto source_bit = std::uint64_t{1} << source++;
        auto callback = [this, irqs, source_bit](const std::uint32_t line, const bool asserted) {
            if (line >= irqs.size()) return;
            const std::uint16_t irq = irqs[line];
            auto& sources = irq_sources_[irq];
            const bool was_asserted = sources != 0U;
            if (asserted) sources |= source_bit;
            else sources &= ~source_bit;
            const bool is_asserted = sources != 0U;
            if (is_asserted != was_asserted) system_.setInterruptLine(irq, is_asserted);
        };
        if (device_local) peripheral.setDeviceLocalInterruptLevelCallback(std::move(callback));
        else peripheral.setInterruptLevelCallback(std::move(callback));
    };
    const auto connectFamily = [&](auto& devices, const std::span<const PeripheralSpec> specs) {
        for (std::size_t i = 0; i < specs.size(); ++i) connect(*devices[i], std::array{specs[i].irq});
    };
    connectFamily(usart_, usart_specs);
    connectFamily(spi_, spi_specs);
    connectFamily(timers_, timer_specs);
    for (std::size_t index = 0; index < adc_.size(); ++index) {
        connect(*adc_[index], std::array{adc_specs[index].irq});
        adc_[index]->setCertifiedSampleCallback(
            [this, request = adc_specs[index].dma_request](const AdcSample&) {
                serviceDmaRequest(request);
            },
            [this, index]() { return adcOwnerLocalSafe(index); }
        );
        adc_[index]->setCertifiedChannelProvider({});
    }
    constexpr std::array<std::array<std::uint16_t, 2>, 3> fdcan_irqs{{
        {{21U, 22U}}, {{86U, 87U}}, {{88U, 89U}},
    }};
    for (std::size_t index = 0; index < fdcan_.size(); ++index) {
        connect(*fdcan_[index], fdcan_irqs[index]);
    }
    // DMA channels use unshared IRQ lines. Their deassertions cannot introduce
    // new pending edges through another peripheral sharing the same IRQ.
    connect(dma1_, std::array<std::uint16_t, 8>{11U, 12U, 13U, 14U, 15U, 16U, 17U, 96U}, true);
    dma_interrupt_generations_[0] = dma1_.interruptLevelCallbackGeneration();
    connect(dma2_, std::array<std::uint16_t, 8>{56U, 57U, 58U, 59U, 60U, 97U, 98U, 99U}, true);
    dma_interrupt_generations_[1] = dma2_.interruptLevelCallbackGeneration();
    connect(exti_, std::array<std::uint16_t, 7>{6U, 7U, 8U, 9U, 10U, 23U, 40U});
    for (std::size_t port = 0; port < gpio_.size(); ++port) {
        gpio_[port]->setEdgeCallback([this, port](const std::uint32_t pin, const bool high, const sim::SimTimeNs) {
            exti_.notifyGpioEdge(static_cast<std::uint32_t>(port), pin, high);
        });
    }
    // RM0440 Table 91 DMAMUX requests: USART1-3 RX 24/26/28 TX 25/27/29,
    // SPI1-3 RX 10/12/14 TX 11/13/15. Bursts drain the channel synchronously
    // with suppression so TDR/DR writes do not recurse.
    const auto connectSerialDma = [&](auto& devices, const std::span<const PeripheralSpec> specs) {
        for (std::size_t i = 0; i < specs.size(); ++i) {
            devices[i]->setDmaRequestCallback(
                [this, port = devices[i].get(), rx = specs[i].dma_request](const bool transmit) {
                    serviceSerialDma(*port, rx, transmit);
                });
        }
    };
    connectSerialDma(usart_, usart_specs);
    connectSerialDma(spi_, spi_specs);
    const auto dma_enable_trigger = [this](const std::uint32_t) { serviceAllSerialDma(); };
    dma1_.setEnableCallback(dma_enable_trigger);
    dma2_.setEnableCallback(dma_enable_trigger);
    rcc_.setClockChangedCallback([this](const std::uint64_t frequency) {
        for (auto& timer : timers_) timer->setInputClockHz(frequency);
    });
    rcc_.setAdcClockChangedCallback(
        [this](const std::uint64_t hclk, const std::uint64_t adc12, const std::uint64_t adc345,
               const bool adc12_enabled, const bool adc345_enabled, const bool hpre_div1) {
            adc_common_[0]->setClockInputs(hclk, adc12, adc12_enabled, hpre_div1);
            adc_common_[1]->setClockInputs(hclk, adc345, adc345_enabled, hpre_div1);
        }
    );
    rcc_.setAdcResetChangedCallback([this](const bool adc12_reset, const bool adc345_reset) {
        adc_common_[0]->setGroupReset(adc12_reset);
        adc_common_[1]->setGroupReset(adc345_reset);
    });
    iwdg_.setResetCallback([this] {
        if (!watchdog_reset_) watchdog_reset_ = WatchdogReset::independent;
    });
    wwdg_.setResetCallback([this] {
        if (!watchdog_reset_) watchdog_reset_ = WatchdogReset::window;
    });
}

void Stm32G4::serviceDmaRequest(const std::uint8_t request) {
    static_cast<void>(serviceDmaRequestOnce(request));
}

bool Stm32G4::adcOwnerLocalSafe(const std::size_t adc_index) const {
    if (adc_index >= adc_.size() || memory_ == nullptr) return false;
    const auto& adc = adc_specs[adc_index];
    const auto source = adc.base + adc_data_offset;
    if (!memory_->isMmioDeviceRange(source, 2U, router_, source - peripheral_base)) return false;
    bool found_channel = false;
    for (std::uint32_t mux = 0U; mux < 16U; ++mux) {
        if (dmamux_.requestForChannel(mux) != adc.dma_request) continue;
        const bool second_dma = mux >= 8U;
        const DmaPeripheral& dma = second_dma ? dma2_ : dma1_;
        const std::uint32_t channel = second_dma ? mux - 7U : mux + 1U;
        if (!dma.ownerLocalAdcTransferSafe(
                channel, memory_, source, dma_interrupt_generations_[second_dma ? 1U : 0U])) return false;
        found_channel = true;
    }
    return found_channel;
}

bool Stm32G4::serviceDmaRequestOnce(const std::uint8_t request) {
    const std::uint64_t generation = dmamux_.routingGeneration();
    if (dma_route_generation_ != generation) {
        dma_request_routes_.fill(0U);
        for (std::uint32_t channel = 0U; channel < 16U; ++channel) {
            const std::uint8_t selected = dmamux_.requestForChannel(channel);
            dma_request_routes_[selected] |= static_cast<std::uint16_t>(1U << channel);
        }
        dma_route_generation_ = generation;
    }

    bool progressed = false;
    std::uint16_t routes = dma_request_routes_[request];
    while (routes != 0U) {
        const auto mux_channel = static_cast<std::uint32_t>(std::countr_zero(routes));
        routes &= static_cast<std::uint16_t>(routes - 1U);
        bool ok = false;
        if (mux_channel < 8U) {
            ok = dma1_.request(mux_channel + 1U);
        } else {
            ok = dma2_.request(mux_channel - 7U);
        }
        progressed = progressed || ok;
    }
    return progressed;
}

template <typename Port>
void Stm32G4::serviceSerialDma(Port& port, const std::uint8_t rx_request, const bool transmit) {
    port.setDmaSuppress(true);
    if (transmit) {
        // TXE is already ready in the instantaneous serial model.
        const auto tx_request = static_cast<std::uint8_t>(rx_request + 1U);
        for (std::uint32_t i = 0; i < 65536U; ++i) {
            if (!serviceDmaRequestOnce(tx_request)) break;
        }
    }
    // Full-duplex SPI also produces receive data during a transmit burst.
    if (!transmit || std::is_same_v<Port, SpiPeripheral>) {
        for (std::uint32_t i = 0; i < 65536U && port.hasRxData(); ++i) {
            if (!serviceDmaRequestOnce(rx_request)) break;
        }
    }
    port.setDmaSuppress(false);
}

void Stm32G4::serviceAllSerialDma() {
    // Called on DMA channel enable: a peripheral already ready (TXE/RXNE with
    // DMAT/DMAR) should start even though its enable edge already passed.
    // Bursts are safe no-ops when the peripheral or DMA channel is not ready.
    for (std::size_t i = 0; i < usart_.size(); ++i) {
        auto& port = *usart_[i];
        const auto rx = usart_specs[i].dma_request;
        if (port.dmaTxEnabled()) serviceSerialDma(port, rx, true);
        if (port.dmaRxEnabled() && port.hasRxData()) serviceSerialDma(port, rx, false);
    }
    for (std::size_t i = 0; i < spi_.size(); ++i) {
        auto& port = *spi_[i];
        const auto rx = spi_specs[i].dma_request;
        serviceSerialDma(port, rx, true);
        if (port.hasRxData()) serviceSerialDma(port, rx, false);
    }
}

void Stm32G4::attachMemory(mem::MemoryBus& memory) noexcept {
    memory_ = &memory;
    dma1_.setMemory(&memory);
    dma2_.setMemory(&memory);

    std::uint32_t flash_base = 0x08000000U;
    std::uint32_t flash_size = 0U;
    for (const auto& region : memory.regions()) {
        if (region.name == "flash") {
            flash_base = region.base;
            flash_size = region.size;
        }
    }
    if (flash_size == 0U) {
        flash_size = 512U * 1024U;
    }
    // STM32G4 default OPTR.DBANK=0: one 512 KiB bank of 4 KiB pages.
    flash_.setEraseGeometry(flash_base, 4096U, flash_size);
    flash_.setPageEraseCallback(
        [&memory](const std::uint32_t page_base, const std::uint32_t page_size) {
            const std::vector<std::uint8_t> erased(page_size, 0xffU);
            return memory.loadBytes(page_base, erased);
        }
    );
}

GpioPeripheral* Stm32G4::gpio(const std::string_view name) noexcept { return named(gpio_, name); }
UsartPeripheral* Stm32G4::usart(const std::string_view name) noexcept { return named(usart_, name); }
AdcPeripheral* Stm32G4::adc(const std::string_view name) noexcept { return named(adc_, name); }
SpiPeripheral* Stm32G4::spi(const std::string_view name) noexcept { return named(spi_, name); }
FdcanPeripheral* Stm32G4::fdcan(const std::string_view name) noexcept { return named(fdcan_, name); }

Result<void> Stm32G4::configure(const config::BoardConfig& board) {
    for (auto& device : usart_) device->setTxCallback({});
    usart_tx_files_.clear();
    for (const config::GpioPinConfig& pin : board.gpio) {
        if (pin.pin.size() < 3 || pin.pin[0] != 'P' || pin.pin[1] < 'A' || pin.pin[1] > 'G') {
            return configError("invalid GPIO pin name '" + pin.pin + "'");
        }
        std::uint32_t number = 0;
        const auto conversion = std::from_chars(pin.pin.data() + 2, pin.pin.data() + pin.pin.size(), number);
        if (conversion.ec != std::errc{} || conversion.ptr != pin.pin.data() + pin.pin.size() || number > 15U) {
            return configError("invalid GPIO pin number in '" + pin.pin + "'");
        }
        GpioPeripheral* port = gpio_[static_cast<std::size_t>(pin.pin[1] - 'A')].get();
        port->setInput(number, pin.value);
    }

    for (const config::UsartConfig& config : board.usart) {
        UsartPeripheral* device = usart(config.instance);
        if (device == nullptr) return configError("unknown USART instance '" + config.instance + "'");
        device->injectRx(config.scripted_rx);
        if (config.tx_log) {
            auto output = std::make_unique<std::ofstream>(
                *config.tx_log, std::ios::binary | std::ios::trunc
            );
            if (!*output) {
                return configError("unable to open USART TX log '" + config.tx_log->string() + "'");
            }
            std::ofstream* sink = output.get();
            device->setTxCallback([sink](const std::uint8_t byte, const sim::SimTimeNs) {
                sink->put(static_cast<char>(byte));
                sink->flush();
            });
            usart_tx_files_.push_back(std::move(output));
        }
    }
    for (const config::SpiConfig& config : board.spi) {
        SpiPeripheral* device = spi(config.instance);
        if (device == nullptr) return configError("unknown SPI instance '" + config.instance + "'");
        if (config.device == "echo") device->setEcho(true);
        else if (config.device != "zero") return configError("unknown SPI device model '" + config.device + "'");
    }
    for (const config::CanControllerConfig& config : board.can) {
        if (fdcan(config.instance) == nullptr) {
            return configError("unknown FDCAN instance '" + config.instance + "'");
        }
    }
    for (const config::AdcConfig& config : board.adc) {
        AdcPeripheral* device = adc(config.instance);
        if (device == nullptr) return configError("unknown ADC instance '" + config.instance + "'");
        for (const auto& [channel, source] : config.channels) {
            if (source.kind == config::AdcChannelConfig::Kind::constant) device->setChannelValue(channel, source.value);
        }
        const auto channels = config.channels;
        device->setCertifiedChannelProvider([channels](const std::uint32_t channel, const sim::SimTimeNs now) {
            const auto found = channels.find(static_cast<std::uint8_t>(channel));
            if (found == channels.end()) return std::uint16_t{0};
            const auto& source = found->second;
            if (source.kind == config::AdcChannelConfig::Kind::constant) return source.value;
            const double period_ns = static_cast<double>(source.period_ms) * 1000000.0;
            const double phase = static_cast<double>(now % static_cast<std::uint64_t>(period_ns)) / period_ns;
            const double normalized = (std::sin(phase * 2.0 * std::numbers::pi) + 1.0) * 0.5;
            const double span = static_cast<double>(source.maximum - source.minimum);
            return static_cast<std::uint16_t>(static_cast<double>(source.minimum) + normalized * span + 0.5);
        });
    }
    return {};
}

void Stm32G4::setAdcDiagnosticsEnabled(const bool enabled) {
    for (auto& device : adc_) device->setSampleHistoryEnabled(enabled);
    dma1_.setTransferHistoryEnabled(enabled);
    dma2_.setTransferHistoryEnabled(enabled);
}

void Stm32G4::disableDiagnosticHistory() {
    setAdcDiagnosticsEnabled(false);
    for (auto& device : gpio_) device->setRetainTransitions(false);
    for (auto& device : usart_) device->setRetainTxLog(false);
    for (auto& device : timers_) device->setRetainUpdates(false);
    for (auto& device : spi_) device->setRetainTransferLog(false);
}

void Stm32G4::setAdcDecimation(const std::uint32_t factor) {
    for (auto& device : adc_) device->setDecimation(factor);
}

void Stm32G4::setTraceSourcePrefix(const std::string_view prefix) {
    for (RegisterPeripheral* device : std::array<RegisterPeripheral*, 11>{
             &rcc_, &flash_, &crc_, &pwr_, &dma1_, &dma2_, &dmamux_, &iwdg_, &wwdg_,
             &syscfg_, &exti_,
         }) {
        device->setTraceSourcePrefix(prefix);
    }
    const auto qualify = [prefix](auto& devices) {
        for (auto& device : devices) device->setTraceSourcePrefix(prefix);
    };
    qualify(gpio_);
    qualify(usart_);
    qualify(timers_);
    qualify(adc_);
    qualify(adc_common_);
    qualify(spi_);
    qualify(fdcan_);
}

void Stm32G4::clearInterruptLines() {
    for (std::uint16_t irq = 0U; irq < irq_sources_.size(); ++irq) {
        if (irq_sources_[irq] != 0U) system_.setInterruptLine(irq, false);
    }
    irq_sources_.fill(0U);
}

void Stm32G4::reset() {
    // Drop shared-source state together, before individual devices reset. This
    // avoids reasserting stale sources when SystemControl has already reset.
    clearInterruptLines();
    rcc_.reset();
    flash_.reset();
    crc_.reset();
    pwr_.reset();
    dma1_.reset();
    dma2_.reset();
    dmamux_.reset();
    dma_route_generation_ = 0U;
    iwdg_.reset();
    wwdg_.reset();
    syscfg_.reset();
    exti_.reset();
    for (auto& device : gpio_) device->reset();
    for (auto& device : usart_) device->reset();
    for (auto& device : timers_) device->reset();
    for (auto& device : adc_) device->reset();
    for (auto& device : adc_common_) device->reset();
    for (auto& device : spi_) device->reset();
    fdcan_message_ram_.reset();
    for (auto& device : fdcan_) device->reset();
    watchdog_reset_.reset();
}

void Stm32G4::setWatchdogResetEnabled(const bool enabled) {
    iwdg_.setResetEnabled(enabled);
    wwdg_.setResetEnabled(enabled);
}

bool Stm32G4::consumeResetRequest() noexcept {
    return takeWatchdogResetRequest().has_value();
}

std::optional<WatchdogReset> Stm32G4::takeWatchdogResetRequest() noexcept {
    return std::exchange(watchdog_reset_, std::nullopt);
}

} // namespace fil::stm32g4
