#pragma once

/** @file stm32g4.hpp
 *  @brief Integrated STM32G474 peripheral aperture and board-config binding.
 */

#include "fil/common/result.hpp"
#include "fil/config/config.hpp"
#include "fil/mem/mmio_router.hpp"
#include "fil/stm32g4/fdcan.hpp"
#include "fil/stm32g4/peripheral.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <fstream>
#include <list>
#include <optional>
#include <string_view>
#include <vector>

namespace fil::cortexm {
class SystemControl;
}
namespace fil::mem {
class MemoryBus;
}

namespace fil::stm32g4 {

enum class WatchdogReset { independent, window };
class HrtimPeripheral;

/**
 * @brief Owns and routes the peripheral models for one STM32G474 instance.
 *
 * Device lifetimes are stable after construction, allowing MmioRouter to hold
 * non-owning pointers. Peripheral interrupt levels are ORed for shared IRQs
 * and drive the caller-owned Cortex-M NVIC model.
 */
class Stm32G4 {
public:
    /** @brief Constructs, routes, and IRQ-wires a complete peripheral set. */
    [[nodiscard]] static Result<std::unique_ptr<Stm32G4>> create(
        sim::EventLoop& event_loop,
        sim::TraceRecorder& trace,
        cortexm::SystemControl& system,
        bool hse_present = true,
        std::uint64_t hse_hz = 8'000'000U
    );

    ~Stm32G4();
    Stm32G4(const Stm32G4&) = delete;
    Stm32G4& operator=(const Stm32G4&) = delete;

    /** @brief Gets the device mapped across the STM32 peripheral aperture. */
    [[nodiscard]] mem::MmioDevice& mmio() noexcept { return router_; }
    [[nodiscard]] mem::MmioRouter& router() noexcept { return router_; }

    /** @brief Installs the finalized memory bus used by DMA transfers. */
    void attachMemory(mem::MemoryBus& memory);

    /** @brief Applies external pin, UART, ADC, and SPI behavior from board config. */
    [[nodiscard]] Result<void> configure(const config::BoardConfig& board);

    /** @brief Enables or disables retained per-conversion ADC sample history on every ADC. */
    void setAdcDiagnosticsEnabled(bool enabled);

    /** @brief Stops collecting passive peripheral histories for a streaming session. */
    void disableDiagnosticHistory();

    /**
     * @brief Sets the continuous-scan decimation factor on every ADC.
     *
     * Factor 1 preserves current behavior. Higher factors keep conversion
     * timing but skip DR/ISR, DMA, interrupt, and history side effects for
     * N-1 of N scans (see AdcPeripheral::setDecimation). Persists across
     * peripheral resets like other host-side attachments.
     */
    void setAdcDecimation(std::uint32_t factor);

    /** @brief Qualifies every peripheral trace source as `prefix.device`. */
    void setTraceSourcePrefix(std::string_view prefix);

    /** @brief Resets register-backed devices while retaining host attachments. */
    void reset();

    [[nodiscard]] RccPeripheral& rcc() noexcept { return rcc_; }
    [[nodiscard]] FlashPeripheral& flash() noexcept { return flash_; }
    [[nodiscard]] CrcPeripheral& crc() noexcept { return crc_; }
    [[nodiscard]] GpioPeripheral* gpio(std::string_view name) noexcept;
    [[nodiscard]] UsartPeripheral* usart(std::string_view name) noexcept;
    [[nodiscard]] AdcPeripheral* adc(std::string_view name) noexcept;
    [[nodiscard]] SpiPeripheral* spi(std::string_view name) noexcept;
    [[nodiscard]] I2cPeripheral* i2c(std::string_view name) noexcept;
    [[nodiscard]] FdcanPeripheral* fdcan(std::string_view name) noexcept;
    [[nodiscard]] HrtimPeripheral& hrtim() noexcept { return *hrtim_; }
    [[nodiscard]] SyscfgPeripheral& syscfg() noexcept { return syscfg_; }
    [[nodiscard]] ExtiPeripheral& exti() noexcept { return exti_; }
    /** @brief Enables MCU restarts requested by either guest watchdog. */
    void setWatchdogResetEnabled(bool enabled);
    [[nodiscard]] bool resetRequested() const noexcept { return watchdog_reset_.has_value(); }
    [[nodiscard]] bool consumeResetRequest() noexcept;
    [[nodiscard]] std::optional<WatchdogReset> takeWatchdogResetRequest() noexcept;

private:
    Stm32G4(
        sim::EventLoop& event_loop,
        sim::TraceRecorder& trace,
        cortexm::SystemControl& system,
        bool hse_present,
        std::uint64_t hse_hz
    );

    [[nodiscard]] Result<void> mapDevices();
    void wireInterrupts();
    void wireClockTree();
    void wireTimerPins();
    void wireUsartPins();
    void clearInterruptLines();
    void wireAdcTriggers();
    void queueAdcTrigger(std::string_view producer, unsigned signal, sim::SimTimeNs at,
                         std::optional<bool> level = std::nullopt);
    void queuePeripheralEvent(sim::SimTimeNs at, std::function<void(sim::SimTimeNs)> callback);
    void cancelQueuedAdcTriggers();
    void serviceDmaRequest(std::uint8_t request);
    void serviceI2cDma(I2cPeripheral& port, std::uint8_t rx_request, bool transmit);
    [[nodiscard]] bool serviceDmaRequestOnce(std::uint8_t request);
    template <typename Port>
    void serviceSerialDma(Port& port, std::uint8_t rx_request, bool transmit);
    void serviceAllSerialDma();
    [[nodiscard]] bool adcOwnerLocalSafe(std::size_t adc_index) const;
    [[nodiscard]] Result<void> map(
        std::uint32_t absolute_address,
        RegisterPeripheral& device
    );

    cortexm::SystemControl& system_;
    sim::EventLoop& event_loop_;
    std::list<sim::EventId> adc_trigger_events_;
    std::shared_ptr<std::uint64_t> adc_trigger_generation_{std::make_shared<std::uint64_t>(0)};
    mem::MmioRouter router_;
    std::array<std::uint64_t, 240> irq_sources_{};
    std::array<std::uint64_t, 2> dma_interrupt_generations_{};
    mem::MemoryBus* memory_{nullptr};

    RccPeripheral rcc_;
    FlashPeripheral flash_;
    CrcPeripheral crc_;
    PwrPeripheral pwr_;
    DmaPeripheral dma1_;
    DmaPeripheral dma2_;
    DmamuxPeripheral dmamux_;
    std::array<std::uint16_t, 128> dma_request_routes_{};
    std::uint64_t dma_route_generation_{0U};
    IwdgPeripheral iwdg_;
    WwdgPeripheral wwdg_;
    SyscfgPeripheral syscfg_;
    ExtiPeripheral exti_;
    FdcanMessageRam fdcan_message_ram_;
    std::vector<std::unique_ptr<GpioPeripheral>> gpio_;
    std::vector<std::unique_ptr<UsartPeripheral>> usart_;
    std::vector<std::unique_ptr<TimerPeripheral>> timers_;
    std::vector<std::unique_ptr<AdcPeripheral>> adc_;
    std::vector<std::unique_ptr<AdcCommonPeripheral>> adc_common_;
    std::vector<std::unique_ptr<SpiPeripheral>> spi_;
    std::vector<std::unique_ptr<I2cPeripheral>> i2c_;
    std::vector<std::unique_ptr<FdcanPeripheral>> fdcan_;
    std::unique_ptr<HrtimPeripheral> hrtim_;
    std::vector<std::unique_ptr<std::ofstream>> usart_tx_files_;
    bool mapped_{false};
    std::optional<WatchdogReset> watchdog_reset_;
};

} // namespace fil::stm32g4
