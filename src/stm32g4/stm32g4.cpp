#include "fil/stm32g4/stm32g4.hpp"
#include "adc_trigger_routes.hpp"
#include "fil/cortexm/system_control.hpp"
#include "fil/stm32g4/hrtim.hpp"
#include "pin_routes.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <memory>
#include <numbers>
#include <string>
#include <type_traits>
#include <utility>

namespace fil::stm32g4 {
namespace {

constexpr std::uint32_t peripheral_base = 0x40000000U, gpio_base = 0x48000000U, gpio_port_count = 7U;
constexpr std::uint32_t adc_data_offset = 0x40U;
constexpr std::uint32_t apb1_enr1 = 0x58U, apb1_enr2 = 0x5cU, apb2_enr = 0x60U;

struct DeviceSpec {
    std::string_view name;
    std::uint32_t base;
    std::uint16_t irq{};
    std::uint8_t dma_request{}; // RX request for serial devices (TX is the next ID).
    std::uint32_t enr{};
    std::uint8_t clock_bit{};
    std::string_view domain{};
};

struct TimerSpec {
    std::string_view name;
    std::uint32_t base;
    std::uint16_t irq;
    std::uint8_t clock_bit;
    bool apb2;
    std::uint8_t dma[7]; // RM0440 DMAMUX requests in TimerDmaRequest order.
};

constexpr DeviceSpec usart_specs[]{
    {"USART1", 0x40013800U, 37U, 24U, apb2_enr, 14U, "usart1_clk"},
    {"USART2", 0x40004400U, 38U, 26U, apb1_enr1, 17U, "usart2_clk"},
    {"USART3", 0x40004800U, 39U, 28U, apb1_enr1, 18U, "usart3_clk"},
};
constexpr DeviceSpec spi_specs[]{
    {"SPI1", 0x40013000U, 35U, 10U, apb2_enr, 12U, "pclk2"},
    {"SPI2", 0x40003800U, 36U, 12U, apb1_enr1, 14U, "pclk1"},
    {"SPI3", 0x40003c00U, 51U, 14U, apb1_enr1, 15U, "pclk1"},
};
constexpr DeviceSpec i2c_specs[]{
    {"I2C1", 0x40005400U, 31U, 16U, apb1_enr1, 21U, "pclk1"},
    {"I2C2", 0x40005800U, 33U, 18U, apb1_enr1, 22U, "pclk1"},
    {"I2C3", 0x40007800U, 92U, 20U, apb1_enr1, 23U, "pclk1"},
    {"I2C4", 0x40008400U, 82U, 22U, apb1_enr2, 1U, "pclk1"},
};
constexpr TimerSpec timer_specs[]{
    {"TIM2",  0x40000000U, 28U, 0U,  false, {60, 56, 57, 58, 59, 0, 0}},
    {"TIM3",  0x40000400U, 29U, 1U,  false, {65, 61, 62, 63, 64, 0, 66}},
    {"TIM4",  0x40000800U, 30U, 2U,  false, {71, 67, 68, 69, 70, 0, 0}},
    {"TIM6",  0x40001000U, 54U, 4U,  false, {8, 0, 0, 0, 0, 0, 0}},
    {"TIM7",  0x40001400U, 55U, 5U,  false, {9, 0, 0, 0, 0, 0, 0}},
    {"TIM1",  0x40012c00U, 25U, 11U, true,  {46, 42, 43, 44, 45, 48, 47}},
    {"TIM8",  0x40013400U, 44U, 13U, true,  {53, 49, 50, 51, 52, 55, 54}},
    {"TIM15", 0x40014000U, 24U, 16U, true,  {79, 78, 0, 0, 0, 81, 80}},
    {"TIM16", 0x40014400U, 25U, 17U, true,  {83, 82, 0, 0, 0, 0, 0}},
    {"TIM17", 0x40014800U, 26U, 18U, true,  {85, 84, 0, 0, 0, 0, 0}},
    {"TIM20", 0x40015000U, 78U, 20U, true,  {90, 86, 87, 88, 89, 94, 93}},
    {"TIM5",  0x40000c00U, 50U, 3U,  false, {76, 72, 73, 74, 75, 0, 77}},
};
constexpr DeviceSpec adc_specs[]{
    {"ADC1", 0x50000000U, 18U, 5U},  {"ADC2", 0x50000100U, 18U, 36U},
    {"ADC3", 0x50000400U, 47U, 37U}, {"ADC4", 0x50000500U, 61U, 38U}, {"ADC5", 0x50000600U, 62U, 39U},
};

std::size_t portIndex(const detail::AlternatePin& pin) noexcept { return static_cast<std::size_t>(pin.port - 'A'); }
void refreshAfPin(std::vector<std::unique_ptr<GpioPeripheral>>& gpio, const detail::AlternatePin& pin) {
    if (auto& p = *gpio[portIndex(pin)]; p.activeAlternateFunction(pin.pin) == pin.af) p.refreshPin(pin.pin);
}
Error configError(std::string message) { return {ErrorCategory::config, std::move(message), std::nullopt}; }
template <typename T>
T* named(std::vector<std::unique_ptr<T>>& devices, const std::string_view name) noexcept {
    for (auto& d : devices) if (d->name() == name) return d.get();
    return nullptr;
}
template <typename Fn, typename... Vecs>
void forEachDevice(Fn&& fn, Vecs&... vecs) {
    (([&](auto& v) { for (auto& d : v) fn(*d); }(vecs)), ...);
}

} // namespace

Stm32G4::Stm32G4(sim::EventLoop& event_loop, sim::TraceRecorder& trace, cortexm::SystemControl& system,
                 const bool hse_present, const std::uint64_t hse_hz)
    : system_(system), event_loop_(event_loop), router_(peripheral_base, 0x20000000U, "stm32g4-peripherals", true, 0),
      rcc_(hse_present, hse_hz, &event_loop, &trace), flash_(&event_loop, &trace), crc_(&event_loop, &trace),
      pwr_(&event_loop, &trace), dma1_("DMA1", 8, nullptr, &event_loop, &trace),
      dma2_("DMA2", 8, nullptr, &event_loop, &trace), dmamux_("DMAMUX", 16, &event_loop, &trace),
      iwdg_(false, &event_loop, &trace), wwdg_(false, 16'000'000U, &event_loop, &trace),
      syscfg_("SYSCFG", &event_loop, &trace), exti_("EXTI", &event_loop, &trace) {
    const auto create = [&]<typename D>(std::vector<std::unique_ptr<D>>& out, const auto& specs, auto... args) {
        out.reserve(std::size(specs));
        for (const auto& s : specs) out.push_back(std::make_unique<D>(std::string(s.name), args..., &event_loop, &trace));
    };
    gpio_.reserve(gpio_port_count);
    for (std::uint32_t i = 0U; i < gpio_port_count; ++i) {
        gpio_.push_back(std::make_unique<GpioPeripheral>(std::string("GPIO") + static_cast<char>('A' + i), &event_loop, &trace));
    }
    create(usart_, usart_specs); create(timers_, timer_specs, 16'000'000U); create(adc_, adc_specs);
    create(spi_, spi_specs); create(i2c_, i2c_specs);
    adc_common_.push_back(std::make_unique<AdcCommonPeripheral>(
        "ADC12_COMMON", std::vector<AdcPeripheral*>{adc_[0].get(), adc_[1].get()}, &event_loop, &trace));
    adc_common_.push_back(std::make_unique<AdcCommonPeripheral>(
        "ADC345_COMMON", std::vector<AdcPeripheral*>{adc_[2].get(), adc_[3].get(), adc_[4].get()}, &event_loop, &trace));
    for (std::uint32_t inst = 1U; inst <= FdcanMessageRam::controllerCount; ++inst) {
        fdcan_.push_back(std::make_unique<FdcanPeripheral>(inst, fdcan_message_ram_, &event_loop, &trace));
    }
    exti_.setSyscfg(&syscfg_);
    hrtim_ = std::make_unique<HrtimPeripheral>("HRTIM1", 16'000'000U, &event_loop, &trace);
}

Stm32G4::~Stm32G4() { cancelQueuedAdcTriggers(); clearInterruptLines(); }

Result<std::unique_ptr<Stm32G4>> Stm32G4::create(sim::EventLoop& event_loop, sim::TraceRecorder& trace,
                                                 cortexm::SystemControl& system,
                                                 const bool hse_present, const std::uint64_t hse_hz) {
    auto mcu = std::unique_ptr<Stm32G4>(new Stm32G4(event_loop, trace, system, hse_present, hse_hz));
    if (auto mapped = mcu->mapDevices(); !mapped) return mapped.error();
    mcu->wireInterrupts(); mcu->wireClockTree(); mcu->wireAdcTriggers(); mcu->wireTimerPins(); mcu->wireUsartPins();
    return mcu;
}

Result<void> Stm32G4::map(const std::uint32_t absolute_address, RegisterPeripheral& device) {
    return router_.map(absolute_address - peripheral_base, device.size(), device, std::string(device.name()));
}

Result<void> Stm32G4::mapDevices() {
    if (mapped_) return Error{ErrorCategory::internal, "STM32G4 peripherals already mapped", std::nullopt};
    const auto mapFamily = [&](auto& devices, const auto& specs) -> Result<void> {
        for (std::size_t i = 0; i < std::size(specs); ++i) if (auto r = map(specs[i].base, *devices[i]); !r) return r.error();
        return {};
    };
    const std::pair<std::uint32_t, RegisterPeripheral*> fixed[]{
        {0x40021000U, &rcc_}, {0x40022000U, &flash_}, {0x40023000U, &crc_}, {0x40007000U, &pwr_},
        {0x40020000U, &dma1_}, {0x40020400U, &dma2_}, {0x40020800U, &dmamux_},
        {0x40003000U, &iwdg_}, {0x40002c00U, &wwdg_}, {0x40010000U, &syscfg_}, {0x40010400U, &exti_},
        {0x40016800U, hrtim_.get()}, {0x50000300U, adc_common_[0].get()}, {0x50000700U, adc_common_[1].get()},
    };
    for (auto [base, dev] : fixed) if (auto r = map(base, *dev); !r) return r.error();
    for (std::uint32_t i = 0U; i < gpio_.size(); ++i) if (auto r = map(gpio_base + i * 0x400U, *gpio_[i]); !r) return r.error();
    if (auto r = mapFamily(usart_, usart_specs); !r) return r.error();
    if (auto r = mapFamily(timers_, timer_specs); !r) return r.error();
    if (auto r = mapFamily(adc_, adc_specs); !r) return r.error();
    if (auto r = mapFamily(spi_, spi_specs); !r) return r.error();
    if (auto r = mapFamily(i2c_, i2c_specs); !r) return r.error();
    for (std::size_t i = 0; i < fdcan_.size(); ++i) if (auto r = map(FdcanPeripheral::baseAddresses[i], *fdcan_[i]); !r) return r.error();
    if (auto r = router_.map(FdcanMessageRam::baseAddress - peripheral_base, FdcanMessageRam::sizeBytes,
                             fdcan_message_ram_, std::string(fdcan_message_ram_.name())); !r) return r.error();
    mapped_ = true;
    return {};
}

void Stm32G4::wireInterrupts() {
    std::uint32_t source = 0U;
    const auto connect = [this, &source](RegisterPeripheral& peripheral, const auto irqs, const bool device_local = false) {
        assert(source < 64U);
        const auto bit = std::uint64_t{1U} << source++;
        auto cb = [this, irqs, bit](const std::uint32_t line, const bool asserted) {
            if (line >= irqs.size()) return;
            const std::uint16_t irq = irqs[line];
            auto& sources = irq_sources_[irq];
            const bool was = sources != 0U;
            if (asserted) sources |= bit; else sources &= ~bit;
            if ((sources != 0U) != was) system_.setInterruptLine(irq, sources != 0U);
        };
        if (device_local) peripheral.setDeviceLocalInterruptLevelCallback(std::move(cb));
        else peripheral.setInterruptLevelCallback(std::move(cb));
    };
    const auto wireSerial = [&](auto& devices, const auto& specs) {
        for (std::size_t i = 0; i < std::size(specs); ++i) {
            connect(*devices[i], std::array{specs[i].irq});
            devices[i]->setDmaRequestCallback([this, p = devices[i].get(), rx = specs[i].dma_request](const bool tx) {
                serviceSerialDma(*p, rx, tx);
            });
        }
    };
    wireSerial(usart_, usart_specs);
    wireSerial(spi_, spi_specs);
    for (std::size_t i = 0; i < timers_.size(); ++i) connect(*timers_[i], std::array{timer_specs[i].irq});
    for (std::size_t i = 0; i < i2c_.size(); ++i) {
        const auto irq = i2c_specs[i].irq;
        connect(*i2c_[i], std::array{irq, static_cast<std::uint16_t>(irq + 1U)});
        i2c_[i]->setDmaRequestCallback([this, i](const bool tx) { serviceI2cDma(*i2c_[i], i2c_specs[i].dma_request, tx); });
    }
    for (std::size_t i = 0; i < adc_.size(); ++i) {
        connect(*adc_[i], std::array{adc_specs[i].irq});
        adc_[i]->setCertifiedSampleCallback(
            [this, req = adc_specs[i].dma_request](const AdcSample&) { serviceDmaRequest(req); },
            [this, i] { return adcOwnerLocalSafe(i); });
        adc_[i]->setCertifiedChannelProvider({});
    }
    constexpr std::array<std::uint16_t, 2> fdcan_irqs[3]{{{21U, 22U}}, {{86U, 87U}}, {{88U, 89U}}};
    for (std::size_t i = 0; i < fdcan_.size(); ++i) connect(*fdcan_[i], fdcan_irqs[i]);

    // DMA channels use unshared IRQ lines so device-local routing is safe.
    struct DmaWiring { DmaPeripheral* dma; std::array<std::uint16_t, 8> irqs; std::uint32_t mux_base; };
    const DmaWiring dmas[]{
        {&dma1_, {11U, 12U, 13U, 14U, 15U, 16U, 17U, 96U}, 0U},
        {&dma2_, {56U, 57U, 58U, 59U, 60U, 97U, 98U, 99U}, 8U},
    };
    const auto dma_enable = [this](std::uint32_t) { serviceAllSerialDma(); };
    for (std::size_t i = 0; i < std::size(dmas); ++i) {
        const auto& d = dmas[i];
        connect(*d.dma, d.irqs, true);
        dma_interrupt_generations_[i] = d.dma->interruptLevelCallbackGeneration();
        d.dma->setBeatCallback([this, base = d.mux_base](const std::uint32_t ch) { dmamux_.acknowledgeRequest(base + ch - 1U); });
        d.dma->setEnableCallback(dma_enable);
    }
    connect(exti_, std::array<std::uint16_t, 7>{6U, 7U, 8U, 9U, 10U, 23U, 40U});
    connect(flash_, std::array<std::uint16_t, 1>{4U});
    connect(wwdg_, std::array<std::uint16_t, 1>{0U});
    connect(*hrtim_, std::array<std::uint16_t, 8>{67U, 68U, 69U, 70U, 71U, 72U, 74U, 73U});
    for (std::size_t port = 0; port < gpio_.size(); ++port) {
        gpio_[port]->setEdgeCallback([this, port](const std::uint32_t pin, const bool high, const sim::SimTimeNs at) {
            exti_.notifyGpioEdge(static_cast<std::uint32_t>(port), pin, high);
            if (syscfg_.portForLine(pin) == static_cast<std::int32_t>(port)) queueAdcTrigger("EXTI", pin, at, high);
        });
    }
    iwdg_.setResetCallback([this] { if (!watchdog_reset_) watchdog_reset_ = WatchdogReset::independent; });
    wwdg_.setResetCallback([this] { if (!watchdog_reset_) watchdog_reset_ = WatchdogReset::window; });
}

void Stm32G4::wireClockTree() {
    struct GateState { bool enabled; bool ignore_initial_disable; };
    const auto bindReset = [this](RegisterPeripheral& dev, const std::uint32_t rstr, const std::uint32_t bit) {
        rcc_.subscribePeripheralReset(dev.name(), rstr, bit, [&dev] { dev.reset(); });
    };
    const auto bindGated = [this, &bindReset](RegisterPeripheral& dev, const std::string_view domain,
                                              const std::uint32_t enr, const std::uint32_t bit,
                                              const bool legacy, auto apply) {
        auto gate = std::make_shared<GateState>(GateState{legacy, legacy});
        rcc_.subscribeClockDomain(domain, [gate, apply](const ClockDomain& c) { apply(c, gate->enabled, true); });
        rcc_.subscribeClockGate(dev.name(), enr, bit, [this, gate, domain, apply](const bool en) {
            if (std::exchange(gate->ignore_initial_disable, false) && !en) return;
            gate->enabled = en;
            apply(rcc_.clockDomain(domain), en, false);
        });
        bindReset(dev, enr - 0x20U, bit);
    };
    const auto bindSerialFamily = [&](auto& devices, const auto& specs, const bool legacy) {
        for (std::size_t i = 0; i < std::size(specs); ++i) {
            auto& d = *devices[i];
            bindGated(d, specs[i].domain, specs[i].enr, specs[i].clock_bit, legacy,
                      [&d](const ClockDomain& c, const bool en, const bool dom) {
                          if (dom) d.setInputClockHz(c.hz);
                          d.setClockEnabled(en && c.enabled);
                      });
        }
    };
    for (std::size_t i = 0; i < timers_.size(); ++i) {
        auto& t = *timers_[i];
        const auto& s = timer_specs[i];
        bindGated(t, s.apb2 ? "tim_clk_apb2" : "tim_clk_apb1", s.apb2 ? apb2_enr : apb1_enr1, s.clock_bit, true,
                  [&t](const ClockDomain& c, const bool en, bool) { t.setInputClockHz(en ? c.hz : 0U); });
    }
    bindGated(*hrtim_, "tim_clk_apb2", apb2_enr, 26U, false,
              [this](const ClockDomain& c, const bool en, bool) { hrtim_->setInputClockHz(en ? c.hz : 0U); });
    bindSerialFamily(usart_, usart_specs, true);
    bindSerialFamily(spi_, spi_specs, true);
    bindSerialFamily(i2c_, i2c_specs, false);
    for (std::size_t i = 0; i < gpio_.size(); ++i) bindReset(*gpio_[i], 0x2cU, static_cast<std::uint32_t>(i));
    struct ResetSpec { RegisterPeripheral* dev; std::uint32_t rstr; std::uint32_t bit; };
    for (const auto& r : std::array<ResetSpec, 7>{{
        {&crc_, 0x28U, 12U}, {&pwr_, 0x38U, 28U}, {&wwdg_, 0x38U, 11U}, {&syscfg_, 0x40U, 0U},
        {&dma1_, 0x28U, 0U}, {&dma2_, 0x28U, 1U}, {&dmamux_, 0x28U, 2U},
    }}) bindReset(*r.dev, r.rstr, r.bit);

    const auto dma_rates = [this](DmaPeripheral& dma) {
        dma.setClockHz(rcc_.clockDomain("hclk").hz, rcc_.clockDomain("pclk1").hz);
    };
    DmaPeripheral* const dmas[]{&dma1_, &dma2_};
    for (std::uint32_t i = 0U; i < 2U; ++i) {
        auto* dma = dmas[i];
        rcc_.subscribeClockGate(dma->name(), 0x48U, i,
            [dma, dma_rates, init = std::make_shared<bool>(true)](const bool en) {
                if (std::exchange(*init, false) && !en) return;
                if (en) dma_rates(*dma);
                dma->setClockGateEnabled(en);
            });
        for (const auto dom : {"hclk", "pclk1"}) {
            rcc_.subscribeClockDomain(dom, [dma, dma_rates](const ClockDomain&) { if (dma->timingEnabled()) dma_rates(*dma); });
        }
    }
    rcc_.subscribePeripheralReset("FDCAN", 0x38U, 25U, [this] { for (auto& c : fdcan_) c->reset(); });
    rcc_.subscribeClockDomain("fdcan_clk", [this](const ClockDomain& clk) { for (auto& c : fdcan_) c->setClockHz(clk.hz); });
    rcc_.setAdcClockChangedCallback(
        [this](const std::uint64_t hclk, const std::uint64_t a12, const std::uint64_t a345,
               const bool e12, const bool e345, const bool hpre_div1) {
            adc_common_[0]->setClockInputs(hclk, a12, e12, hpre_div1);
            adc_common_[1]->setClockInputs(hclk, a345, e345, hpre_div1);
        });
    rcc_.setAdcResetChangedCallback([this](const bool r12, const bool r345) {
        adc_common_[0]->setGroupReset(r12); adc_common_[1]->setGroupReset(r345);
    });
}

void Stm32G4::wireAdcTriggers() {
    for (std::size_t i = 0; i < timers_.size(); ++i) {
        const auto name = timer_specs[i].name;
        timers_[i]->setTriggerCallback([this, name](std::uint32_t, const sim::SimTimeNs at) { queueAdcTrigger(name, 0U, at); });
        timers_[i]->setCompareCallback([this, name](const TimerCompareMatch& m) { queueAdcTrigger(name, m.channel + 1U, m.time_ns); });
        timers_[i]->setCaptureCallback([this, name](const TimerCaptureEvent& c) { queueAdcTrigger(name, c.channel + 1U, c.time_ns); });
        timers_[i]->setDmaRequestCallback([this, i](const TimerDmaRequest src, const sim::SimTimeNs at) {
            if (const auto req = timer_specs[i].dma[static_cast<std::size_t>(src)]; req != 0U) {
                queuePeripheralEvent(at, [this, req](sim::SimTimeNs) { serviceDmaRequest(req); });
            }
        });
    }
    hrtim_->setAdcTriggerCallback([this](const std::uint32_t line, const sim::SimTimeNs at) { queueAdcTrigger("HRTIM1", line, at); });
}

void Stm32G4::wireTimerPins() {
    using detail::TimerPinSignal;
    for (std::size_t i = 0; i < timers_.size(); ++i) {
        auto* timer = timers_[i].get();
        std::array<std::vector<detail::AlternatePin>, 12> outputs;
        for (const auto& route : detail::timer_pin_routes) {
            if (route.timer != timer_specs[i].name) continue;
            GpioAfSignal binding;
            const auto ch = route.channel - 1U;
            const auto makeOut = [timer, ch](const bool comp) {
                return [timer, ch, comp](sim::SimTimeNs) -> std::optional<bool> {
                    const auto s = timer->channelState(ch);
                    if (s.capture_mode || !(comp ? s.complementary : s.enabled)) return std::nullopt;
                    return comp ? timer->complementaryOutput(ch) : timer->channelOutput(ch);
                };
            };
            switch (route.signal) {
            case TimerPinSignal::channel:
                binding.input = [timer, ch](const bool high, sim::SimTimeNs) { timer->setCaptureInput(ch, high); };
                binding.output = makeOut(false);
                outputs[ch * 2U].push_back(route.pin);
                break;
            case TimerPinSignal::complementary:
                binding.output = makeOut(true);
                outputs[ch * 2U + 1U].push_back(route.pin);
                break;
            case TimerPinSignal::external_trigger:
                binding.input = [timer](const bool high, sim::SimTimeNs) { timer->setExternalTriggerInput(high); };
                break;
            case TimerPinSignal::break_input:
                binding.input = [timer](const bool high, sim::SimTimeNs) { timer->setBreakInput(high); };
                break;
            }
            gpio_[portIndex(route.pin)]->attachAlternateFunction(route.pin.pin, route.pin.af, std::move(binding));
        }
        timer->setOutputCallback([this, outputs = std::move(outputs)](const std::uint32_t ch, const bool comp, bool, sim::SimTimeNs) {
            for (const auto& pin : outputs[ch * 2U + (comp ? 1U : 0U)]) refreshAfPin(gpio_, pin);
        });
    }
    constexpr auto hrtim_oenr = HrtimPeripheral::commonBase + 0x14U;
    for (std::uint32_t u = 0U; u < HrtimPeripheral::unitCount; ++u) {
        for (std::uint32_t o = 0U; o < 2U; ++o) {
            const auto& pin = detail::hrtim_pins[u][o];
            gpio_[portIndex(pin)]->attachAlternateFunction(pin.pin, pin.af, {
                [this, u, o](sim::SimTimeNs) -> std::optional<bool> {
                    return (hrtim_->peekRegister(hrtim_oenr) & (1U << (u * 2U + o))) != 0U
                        ? std::optional{hrtim_->pinLevel(u, o)} : std::nullopt;
                }, {},
            });
        }
    }
    hrtim_->setOutputCallback([this](const std::uint32_t u, const std::uint32_t o, bool, sim::SimTimeNs) {
        refreshAfPin(gpio_, detail::hrtim_pins[u][o]);
    });
}

void Stm32G4::wireUsartPins() {
    using detail::UsartPinSignal;
    const auto refreshAll = [this](const std::vector<detail::AlternatePin>& pins) {
        for (const auto& pin : pins) refreshAfPin(gpio_, pin);
    };
    for (std::size_t i = 0; i < usart_.size(); ++i) {
        auto* uart = usart_[i].get();
        std::vector<detail::AlternatePin> tx_pins, rts_pins;
        for (const auto& route : detail::usart_pin_routes) {
            if (route.instance != i + 1U) continue;
            GpioAfSignal binding;
            switch (route.signal) {
            case UsartPinSignal::tx:
                binding.output = [uart](sim::SimTimeNs) -> std::optional<bool> {
                    constexpr std::uint32_t ue_te = (1U << 0U) | (1U << 3U);
                    return (uart->peekRegister(0x00U) & ue_te) == ue_te ? std::optional{uart->txLineLevel()} : std::nullopt;
                };
                tx_pins.push_back(route.pin);
                break;
            case UsartPinSignal::rx:
                binding.input = [uart](const bool high, const sim::SimTimeNs at) { uart->setRxLine(high, at); };
                break;
            case UsartPinSignal::cts:
                binding.input = [uart](const bool high, sim::SimTimeNs) { uart->setCts(!high); };
                break;
            case UsartPinSignal::rts:
                binding.output = [uart](sim::SimTimeNs) -> std::optional<bool> {
                    return (uart->peekRegister(0x08U) & (1U << 8U)) != 0U ? std::optional{!uart->rtsAsserted()} : std::nullopt;
                };
                rts_pins.push_back(route.pin);
                break;
            }
            gpio_[portIndex(route.pin)]->attachAlternateFunction(route.pin.pin, route.pin.af, std::move(binding));
        }
        uart->setTxLineCallback([refreshAll, pins = std::move(tx_pins)](bool, sim::SimTimeNs) { refreshAll(pins); });
        uart->setRtsCallback([refreshAll, pins = std::move(rts_pins)](bool) { refreshAll(pins); });
    }
}

void Stm32G4::queueAdcTrigger(const std::string_view producer, const unsigned signal,
                              const sim::SimTimeNs at, const std::optional<bool> level) {
    const auto route = std::ranges::find_if(detail::adc_trigger_routes, [&](const auto& c) {
        return c.source == producer && c.signal == signal;
    });
    if (route == detail::adc_trigger_routes.end()) return;
    if (!level) {
        bool connected = false;
        for (std::size_t i = 0; i < adc_.size(); ++i) {
            const auto g = i < 2U ? 0U : 1U;
            const auto cfgr = adc_[i]->peekRegister(0x0cU), jsqr = adc_[i]->peekRegister(0x4cU);
            connected |= (((cfgr >> 10U) & 3U) != 0U && static_cast<int>((cfgr >> 5U) & 31U) == route->selectors[g]);
            connected |= (((jsqr >> 7U) & 3U) != 0U && static_cast<int>((jsqr >> 2U) & 31U) == route->selectors[2U + g]);
        }
        if (!connected) return;
    }
    queuePeripheralEvent(at, [this, route, level](const sim::SimTimeNs deadline) {
        const auto live = adc_trigger_generation_;
        const auto gen = *live;
        for (std::size_t i = 0; i < adc_.size(); ++i) {
            const auto g = i < 2U ? 0U : 1U;
            for (const bool inj : {false, true}) {
                const auto sel = route->selectors[g + (inj ? 2U : 0U)];
                if (sel == detail::no_adc_route) continue;
                const auto idx = static_cast<std::uint8_t>(sel);
                adc_[i]->notifyTrigger(inj, idx, level.value_or(true), deadline);
                if (*live != gen) return;
                if (!level) adc_[i]->notifyTrigger(inj, idx, false, deadline);
                if (*live != gen) return;
            }
        }
    });
}

void Stm32G4::queuePeripheralEvent(const sim::SimTimeNs at, std::function<void(sim::SimTimeNs)> callback) {
    const auto gen = *adc_trigger_generation_;
    const std::weak_ptr<const std::uint64_t> life = adc_trigger_generation_;
    const auto pending = adc_trigger_events_.insert(adc_trigger_events_.end(), 0U);
    const auto deadline = std::max(at, event_loop_.now());
    try {
        *pending = event_loop_.scheduleAt(deadline, [this, cb = std::move(callback), deadline, gen, life, pending] {
            if (const auto live = life.lock(); !live || *live != gen) return;
            adc_trigger_events_.erase(pending);
            cb(deadline);
        });
    } catch (...) {
        adc_trigger_events_.erase(pending);
        throw;
    }
}

void Stm32G4::cancelQueuedAdcTriggers() {
    ++*adc_trigger_generation_;
    for (const auto pending : adc_trigger_events_) static_cast<void>(event_loop_.cancel(pending));
    adc_trigger_events_.clear();
}

void Stm32G4::serviceDmaRequest(const std::uint8_t request) { static_cast<void>(serviceDmaRequestOnce(request)); }
void Stm32G4::serviceI2cDma(I2cPeripheral& port, const std::uint8_t rx_request, const bool transmit) {
    port.setDmaSuppress(true);
    serviceDmaRequest(static_cast<std::uint8_t>(rx_request + (transmit ? 1U : 0U)));
    port.setDmaSuppress(false);
}

bool Stm32G4::adcOwnerLocalSafe(const std::size_t adc_index) const {
    if (adc_index >= adc_.size() || memory_ == nullptr) return false;
    const auto& spec = adc_specs[adc_index];
    const auto source = spec.base + adc_data_offset;
    if (!memory_->isMmioDeviceRange(source, 2U, router_, source - peripheral_base)) return false;
    bool found = false;
    for (std::uint32_t mux = 0U; mux < 16U; ++mux) {
        if (dmamux_.requestForChannel(mux) != spec.dma_request) continue;
        const bool second = mux >= 8U;
        const DmaPeripheral& dma = second ? dma2_ : dma1_;
        if (dma.timingEnabled() || !dma.ownerLocalAdcTransferSafe(
                (mux % 8U) + 1U, memory_, source, dma_interrupt_generations_[second ? 1U : 0U])) return false;
        found = true;
    }
    return found;
}

bool Stm32G4::serviceDmaRequestOnce(const std::uint8_t request) {
    if (const std::uint64_t gen = dmamux_.routingGeneration(); dma_route_generation_ != gen) {
        dma_request_routes_.fill(0U);
        for (std::uint32_t ch = 0U; ch < 16U; ++ch) {
            dma_request_routes_[dmamux_.requestForChannel(ch)] |= static_cast<std::uint16_t>(1U << ch);
        }
        dma_route_generation_ = gen;
    }
    bool progressed = false;
    for (std::uint16_t routes = dma_request_routes_[request]; routes != 0U; routes &= static_cast<std::uint16_t>(routes - 1U)) {
        const auto mux = static_cast<std::uint32_t>(std::countr_zero(routes));
        auto& ctrl = mux < 8U ? dma1_ : dma2_;
        const std::uint32_t ch = (mux % 8U) + 1U;
        const bool timed = ctrl.timingEnabled();
        if (timed && (ctrl.pendingRequests() & (1U << (ch - 1U))) != 0U) {
            static_cast<void>(dmamux_.signalRequest(mux));
            continue;
        }
        if (timed) dmamux_.acknowledgeRequest(mux);
        const bool ok = ctrl.request(ch);
        if (ok && timed) static_cast<void>(dmamux_.signalRequest(mux));
        progressed = progressed || ok;
    }
    return progressed;
}

template <typename Port>
void Stm32G4::serviceSerialDma(Port& port, const std::uint8_t rx_request, const bool transmit) {
    port.setDmaSuppress(true);
    const std::uint32_t limit = (dma1_.timingEnabled() || dma2_.timingEnabled()) ? 1U : 65536U;
    const auto drain = [&](const std::uint8_t req, auto ready) {
        for (std::uint32_t i = 0U; i < limit && ready(); ++i) if (!serviceDmaRequestOnce(req)) break;
    };
    if (transmit) {
        drain(static_cast<std::uint8_t>(rx_request + 1U), [&] {
            if constexpr (std::is_same_v<Port, UsartPeripheral>) return (port.peekRegister(0x1cU) & (1U << 7U)) != 0U;
            else return (port.peekRegister(0x08U) & (1U << 1U)) != 0U;
        });
    }
    if (!transmit || std::is_same_v<Port, SpiPeripheral>) drain(rx_request, [&] { return port.hasRxData(); });
    port.setDmaSuppress(false);
}

void Stm32G4::serviceAllSerialDma() {
    for (std::size_t i = 0; i < usart_.size(); ++i) {
        if (usart_[i]->dmaTxEnabled()) serviceSerialDma(*usart_[i], usart_specs[i].dma_request, true);
        if (usart_[i]->dmaRxEnabled() && usart_[i]->hasRxData()) serviceSerialDma(*usart_[i], usart_specs[i].dma_request, false);
    }
    for (std::size_t i = 0; i < spi_.size(); ++i) {
        const auto cr2 = spi_[i]->peekRegister(0x04U);
        if ((cr2 & (1U << 1U)) != 0U) serviceSerialDma(*spi_[i], spi_specs[i].dma_request, true);
        if ((cr2 & 1U) != 0U && spi_[i]->hasRxData()) serviceSerialDma(*spi_[i], spi_specs[i].dma_request, false);
    }
    for (std::size_t i = 0; i < i2c_.size(); ++i) {
        const auto cr1 = i2c_[i]->peekRegister(0x00U), isr = i2c_[i]->peekRegister(0x18U);
        if ((cr1 & (1U << 14U)) != 0U && (isr & (1U << 1U)) != 0U) serviceI2cDma(*i2c_[i], i2c_specs[i].dma_request, true);
        if ((cr1 & (1U << 15U)) != 0U && (isr & (1U << 2U)) != 0U) serviceI2cDma(*i2c_[i], i2c_specs[i].dma_request, false);
    }
}

void Stm32G4::attachMemory(mem::MemoryBus& memory) {
    memory_ = &memory;
    dma1_.setMemory(&memory); dma2_.setMemory(&memory);
    memory.setFlashDataLatency(static_cast<std::uint8_t>(flash_.waitStates()));
    flash_.setRegisterWriteHook(0x00U, [this](auto, auto, auto, auto, const auto&) {
        memory_->setFlashDataLatency(static_cast<std::uint8_t>(flash_.waitStates()));
    });
    const std::weak_ptr<const std::uint64_t> life = adc_trigger_generation_;
    memory.setFlashProgramHook([this, life, bus = &memory](auto addr, auto size, auto val) {
        if (!life.expired() && memory_ == bus) flash_.programData(addr, size, val);
    });
    flash_.setProgramCallback([&memory](const std::uint32_t addr, const std::uint64_t data) -> Result<void> {
        constexpr mem::AccessContext backing{mem::AccessType::debug};
        const auto old = memory.read64(addr, backing);
        if (!old) return Error{ErrorCategory::runtime, mem::formatBusFault(old.fault()), std::nullopt};
        if ((data & ~old.value()) != 0U) return Error{ErrorCategory::runtime, "flash programming cannot restore erased bits", std::nullopt};
        if (const auto w = memory.write64(addr, data, backing); !w) return Error{ErrorCategory::runtime, mem::formatBusFault(w.fault()), std::nullopt};
        return {};
    });
    std::uint32_t flash_base = 0x08000000U, flash_size = 0U;
    for (const auto& r : memory.regions()) if (r.name == "flash") { flash_base = r.base; flash_size = r.size; }
    flash_.setEraseGeometry(flash_base, 4096U, flash_size == 0U ? 512U * 1024U : flash_size);
    flash_.setPageEraseCallback([&memory](const std::uint32_t base, const std::uint32_t size) {
        return memory.loadBytes(base, std::vector<std::uint8_t>(size, 0xffU));
    });
}

GpioPeripheral* Stm32G4::gpio(const std::string_view name) noexcept { return named(gpio_, name); }
UsartPeripheral* Stm32G4::usart(const std::string_view name) noexcept { return named(usart_, name); }
AdcPeripheral* Stm32G4::adc(const std::string_view name) noexcept { return named(adc_, name); }
SpiPeripheral* Stm32G4::spi(const std::string_view name) noexcept { return named(spi_, name); }
I2cPeripheral* Stm32G4::i2c(const std::string_view name) noexcept { return named(i2c_, name); }
FdcanPeripheral* Stm32G4::fdcan(const std::string_view name) noexcept { return named(fdcan_, name); }

Result<void> Stm32G4::configure(const config::BoardConfig& board) {
    for (auto& d : usart_) d->setTxCallback({});
    usart_tx_files_.clear();
    for (const auto& pin : board.gpio) {
        if (pin.pin.size() < 3U || pin.pin[0] != 'P' || pin.pin[1] < 'A' || pin.pin[1] > 'G') {
            return configError("invalid GPIO pin name '" + pin.pin + "'");
        }
        std::uint32_t num = 0U;
        const auto conv = std::from_chars(pin.pin.data() + 2, pin.pin.data() + pin.pin.size(), num);
        if (conv.ec != std::errc{} || conv.ptr != pin.pin.data() + pin.pin.size() || num > 15U) {
            return configError("invalid GPIO pin number in '" + pin.pin + "'");
        }
        gpio_[static_cast<std::size_t>(pin.pin[1] - 'A')]->setInput(num, pin.value);
    }
    for (const auto& cfg : board.usart) {
        UsartPeripheral* dev = usart(cfg.instance);
        if (dev == nullptr) return configError("unknown USART instance '" + cfg.instance + "'");
        dev->injectRx(cfg.scripted_rx);
        if (cfg.tx_log) {
            auto out = std::make_unique<std::ofstream>(*cfg.tx_log, std::ios::binary | std::ios::trunc);
            if (!*out) return configError("unable to open USART TX log '" + cfg.tx_log->string() + "'");
            dev->setTxCallback([sink = out.get()](const std::uint8_t byte, sim::SimTimeNs) {
                sink->put(static_cast<char>(byte)); sink->flush();
            });
            usart_tx_files_.push_back(std::move(out));
        }
    }
    for (const auto& cfg : board.spi) {
        SpiPeripheral* dev = spi(cfg.instance);
        if (dev == nullptr) return configError("unknown SPI instance '" + cfg.instance + "'");
        if (cfg.device == "echo") dev->setEcho(true);
        else if (cfg.device != "zero") return configError("unknown SPI device model '" + cfg.device + "'");
    }
    for (const auto& cfg : board.can) {
        if (fdcan(cfg.instance) == nullptr) return configError("unknown FDCAN instance '" + cfg.instance + "'");
    }
    for (const auto& cfg : board.adc) {
        AdcPeripheral* dev = adc(cfg.instance);
        if (dev == nullptr) return configError("unknown ADC instance '" + cfg.instance + "'");
        for (const auto& [ch, src] : cfg.channels) {
            if (src.kind == config::AdcChannelConfig::Kind::constant) dev->setChannelValue(ch, src.value);
        }
        dev->setCertifiedChannelProvider([channels = cfg.channels](const std::uint32_t ch, const sim::SimTimeNs now) {
            const auto it = channels.find(static_cast<std::uint8_t>(ch));
            if (it == channels.end()) return std::uint16_t{0U};
            const auto& src = it->second;
            if (src.kind == config::AdcChannelConfig::Kind::constant) return src.value;
            const double period_ns = static_cast<double>(src.period_ms) * 1'000'000.0;
            const double phase = static_cast<double>(now % static_cast<std::uint64_t>(period_ns)) / period_ns;
            const double norm = (std::sin(phase * 2.0 * std::numbers::pi) + 1.0) * 0.5;
            return static_cast<std::uint16_t>(
                static_cast<double>(src.minimum) + norm * static_cast<double>(src.maximum - src.minimum) + 0.5);
        });
    }
    return {};
}

void Stm32G4::setAdcDiagnosticsEnabled(const bool enabled) {
    for (auto& d : adc_) d->setSampleHistoryEnabled(enabled);
    dma1_.setTransferHistoryEnabled(enabled); dma2_.setTransferHistoryEnabled(enabled);
}

void Stm32G4::disableDiagnosticHistory() {
    setAdcDiagnosticsEnabled(false);
    for (auto& d : gpio_) d->setRetainTransitions(false);
    for (auto& d : usart_) d->setRetainTxLog(false);
    for (auto& d : timers_) d->setRetainUpdates(false);
    for (auto& d : spi_) d->setRetainTransferLog(false);
}

void Stm32G4::setAdcDecimation(const std::uint32_t factor) { for (auto& d : adc_) d->setDecimation(factor); }

void Stm32G4::setTraceSourcePrefix(const std::string_view prefix) {
    const std::initializer_list<RegisterPeripheral*> fixed{&rcc_,    &flash_, &crc_,   &pwr_,    &dma1_, &dma2_,
                                                           &dmamux_, &iwdg_,  &wwdg_,  &syscfg_, &exti_, hrtim_.get()};
    for (RegisterPeripheral* p : fixed) p->setTraceSourcePrefix(prefix);
    forEachDevice([prefix](auto& d) { d.setTraceSourcePrefix(prefix); },
                  gpio_, usart_, timers_, adc_, adc_common_, spi_, i2c_, fdcan_);
}

void Stm32G4::clearInterruptLines() {
    for (std::uint16_t irq = 0U; irq < irq_sources_.size(); ++irq) {
        if (irq_sources_[irq] != 0U) system_.setInterruptLine(irq, false);
    }
    irq_sources_.fill(0U);
}

void Stm32G4::reset() {
    clearInterruptLines();
    const std::initializer_list<RegisterPeripheral*> fixed{&rcc_,    &flash_, &crc_,  &pwr_,    &dma1_, &dma2_,
                                                           &dmamux_, &iwdg_,  &wwdg_, &syscfg_, &exti_};
    for (RegisterPeripheral* p : fixed) p->reset();
    if (memory_ != nullptr) memory_->setFlashDataLatency(static_cast<std::uint8_t>(flash_.waitStates()));
    dma_route_generation_ = 0U;
    forEachDevice([](auto& d) { d.reset(); }, gpio_, usart_, timers_, adc_, adc_common_, spi_, i2c_);
    fdcan_message_ram_.reset();
    forEachDevice([](auto& d) { d.reset(); }, fdcan_);
    hrtim_->reset();
    cancelQueuedAdcTriggers();
    watchdog_reset_.reset();
}

void Stm32G4::setWatchdogResetEnabled(const bool enabled) { iwdg_.setResetEnabled(enabled); wwdg_.setResetEnabled(enabled); }
bool Stm32G4::consumeResetRequest() noexcept { return takeWatchdogResetRequest().has_value(); }
std::optional<WatchdogReset> Stm32G4::takeWatchdogResetRequest() noexcept { return std::exchange(watchdog_reset_, std::nullopt); }

} // namespace fil::stm32g4
