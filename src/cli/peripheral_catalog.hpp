#pragma once

/** @file peripheral_catalog.hpp
 *  @brief Read-only register catalog for the modeled STM32G4 peripherals.
 *
 *  Each entry pairs a modeled instance name with the byte offsets whose state
 *  lives in the generic register bank. Every listed offset is therefore safe
 *  to sample with RegisterPeripheral::peekRegister(): the peek never performs
 *  an MMIO access, never runs a read hook and never mutates device state.
 *
 *  Registers whose read value is synthesized on demand (data/FIFO windows such
 *  as ADC DR, USART RDR/TDR, GPIO IDR, CRC DR), command/acknowledge registers
 *  (BSRR, ICR, TXBAR, SWIER) and live counters are deliberately absent: their
 *  stored cell is not the architectural read value.
 */

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace fil::cli::detail {
/** @brief One named 32-bit register inside a peripheral register block. */
struct RegisterInfo {
    std::string_view name;
    std::uint32_t offset; ///< Byte offset from the peripheral base.
};

/** @brief One modeled peripheral instance and its inspectable registers. */
struct PeripheralInfo {
    std::string_view name;
    std::span<const RegisterInfo> registers;
};

// Shared register tables: every instance of a family has the same layout.

inline constexpr std::array<RegisterInfo, 8> gpioRegisters{{
    {"MODER", 0x00U},
    {"OTYPER", 0x04U},
    {"OSPEEDR", 0x08U},
    {"PUPDR", 0x0cU},
    {"ODR", 0x14U},
    {"LCKR", 0x1cU},
    {"AFRL", 0x20U},
    {"AFRH", 0x24U},
}};

inline constexpr std::array<RegisterInfo, 5> usartRegisters{{
    {"CR1", 0x00U},
    {"CR2", 0x04U},
    {"CR3", 0x08U},
    {"BRR", 0x0cU},
    {"ISR", 0x1cU},
}};

inline constexpr std::array<RegisterInfo, 4> spiRegisters{{
    {"CR1", 0x00U},
    {"CR2", 0x04U},
    {"SR", 0x08U},
    {"CRCPR", 0x10U},
}};

inline constexpr std::array<RegisterInfo, 4> i2cRegisters{{
    {"CR1", 0x00U},
    {"CR2", 0x04U},
    {"TIMINGR", 0x10U},
    {"ISR", 0x18U},
}};

inline constexpr std::array<RegisterInfo, 15> adcRegisters{{
    {"ISR", 0x00U},
    {"IER", 0x04U},
    {"CR", 0x08U},
    {"CFGR", 0x0cU},
    {"CFGR2", 0x10U},
    {"SMPR1", 0x14U},
    {"SMPR2", 0x18U},
    {"TR1", 0x20U},
    {"TR2", 0x24U},
    {"TR3", 0x28U},
    {"SQR1", 0x30U},
    {"JSQR", 0x4cU},
    {"OFR1", 0x60U},
    {"AWD2CR", 0xa0U},
    {"AWD3CR", 0xa4U},
}};

inline constexpr std::array<RegisterInfo, 21> fdcanRegisters{{
    {"CREL", 0x000U},  {"ENDN", 0x004U},   {"DBTP", 0x00cU},   {"CCCR", 0x018U}, {"NBTP", 0x01cU},  {"TOCC", 0x028U},
    {"TOCV", 0x02cU},  {"ECR", 0x040U},    {"TDCR", 0x048U},   {"IR", 0x050U},   {"IE", 0x054U},    {"ILS", 0x058U},
    {"ILE", 0x05cU},   {"RXGFC", 0x080U},  {"XIDAM", 0x084U},  {"TXBC", 0x0c0U}, {"TXBRP", 0x0c8U}, {"TXBTO", 0x0d4U},
    {"TXBCF", 0x0d8U}, {"TXBTIE", 0x0dcU}, {"TXBCIE", 0x0e0U},
}};

inline constexpr std::array<RegisterInfo, 20> rccRegisters{{
    {"CR", 0x00U},       {"CFGR", 0x08U},     {"PLLCFGR", 0x0cU},   {"CIFR", 0x1cU},      {"AHB1RSTR", 0x28U},
    {"AHB2RSTR", 0x2cU}, {"AHB3RSTR", 0x30U}, {"APB1RSTR1", 0x38U}, {"APB1RSTR2", 0x3cU}, {"APB2RSTR", 0x40U},
    {"AHB1ENR", 0x48U},  {"AHB2ENR", 0x4cU},  {"AHB3ENR", 0x50U},   {"APB1ENR1", 0x58U},  {"APB1ENR2", 0x5cU},
    {"APB2ENR", 0x60U},  {"CCIPR", 0x88U},    {"BDCR", 0x90U},      {"CSR", 0x94U},       {"CRRCR", 0x98U},
}};

inline constexpr std::array<RegisterInfo, 5> flashRegisters{{
    {"ACR", 0x00U},
    {"SR", 0x10U},
    {"CR", 0x14U},
    {"ECCR", 0x18U},
    {"OPTR", 0x20U},
}};

inline constexpr std::array<RegisterInfo, 4> crcRegisters{{
    {"IDR", 0x04U},
    {"CR", 0x08U},
    {"INIT", 0x10U},
    {"POL", 0x14U},
}};

inline constexpr std::array<RegisterInfo, 8> syscfgRegisters{{
    {"MEMRMP", 0x00U},
    {"CFGR1", 0x04U},
    {"EXTICR1", 0x08U},
    {"EXTICR2", 0x0cU},
    {"EXTICR3", 0x10U},
    {"EXTICR4", 0x14U},
    {"CFGR2", 0x1cU},
    {"SWPR", 0x20U},
}};

inline constexpr std::array<RegisterInfo, 10> extiRegisters{{
    {"IMR1", 0x00U},
    {"EMR1", 0x04U},
    {"RTSR1", 0x08U},
    {"FTSR1", 0x0cU},
    {"PR1", 0x14U},
    {"IMR2", 0x20U},
    {"EMR2", 0x24U},
    {"RTSR2", 0x28U},
    {"FTSR2", 0x2cU},
    {"PR2", 0x34U},
}};

// HRTIM1 master block at 0x000 and the shared common block at 0x380. The six
// timing units repeat one 0x080-stride window from 0x080; those windows are
// per-unit views of this one instance and are advertised by the model's
// HrtimPeripheral::unitBase() rather than as catalog instances.
inline constexpr std::array<RegisterInfo, 33> hrtimRegisters{{
    {"MCR", 0x000U},    {"MISR", 0x004U},    {"MDIER", 0x00cU},   {"MPER", 0x014U},  {"MREP", 0x018U},
    {"MCMP1", 0x01cU},  {"MCMP2", 0x020U},   {"MCMP3", 0x024U},   {"MCMP4", 0x028U}, {"CR1", 0x380U},
    {"CR2", 0x384U},    {"ISR", 0x388U},     {"IER", 0x390U},     {"OENR", 0x394U},  {"ODSR", 0x39cU},
    {"BMCR", 0x3a0U},   {"BMCMPR", 0x3a8U},  {"BMPER", 0x3acU},   {"EECR1", 0x3b0U}, {"EECR2", 0x3b4U},
    {"EECR3", 0x3b8U},  {"ADC1", 0x3bcU},    {"ADC2", 0x3c0U},    {"ADC3", 0x3c4U},  {"ADC4", 0x3c8U},
    {"DLLCR", 0x3ccU},  {"FLTINR1", 0x3d0U}, {"FLTINR2", 0x3d4U}, {"ADCER", 0x3f8U}, {"ADCPS1", 0x400U},
    {"ADCPS2", 0x404U}, {"FLTINR3", 0x408U}, {"FLTINR4", 0x40cU},
}};

/** @brief Every modeled instance that Stm32G4 exposes for inspection. */
inline constexpr std::array peripheralCatalog{
    PeripheralInfo{"GPIOA", gpioRegisters},    PeripheralInfo{"GPIOB", gpioRegisters},
    PeripheralInfo{"GPIOC", gpioRegisters},    PeripheralInfo{"GPIOD", gpioRegisters},
    PeripheralInfo{"GPIOE", gpioRegisters},    PeripheralInfo{"GPIOF", gpioRegisters},
    PeripheralInfo{"GPIOG", gpioRegisters},    PeripheralInfo{"USART1", usartRegisters},
    PeripheralInfo{"USART2", usartRegisters},  PeripheralInfo{"USART3", usartRegisters},
    PeripheralInfo{"SPI1", spiRegisters},      PeripheralInfo{"SPI2", spiRegisters},
    PeripheralInfo{"SPI3", spiRegisters},      PeripheralInfo{"I2C1", i2cRegisters},
    PeripheralInfo{"I2C2", i2cRegisters},      PeripheralInfo{"I2C3", i2cRegisters},
    PeripheralInfo{"I2C4", i2cRegisters},      PeripheralInfo{"ADC1", adcRegisters},
    PeripheralInfo{"ADC2", adcRegisters},      PeripheralInfo{"ADC3", adcRegisters},
    PeripheralInfo{"ADC4", adcRegisters},      PeripheralInfo{"ADC5", adcRegisters},
    PeripheralInfo{"FDCAN1", fdcanRegisters},  PeripheralInfo{"FDCAN2", fdcanRegisters},
    PeripheralInfo{"FDCAN3", fdcanRegisters},  PeripheralInfo{"RCC", rccRegisters},
    PeripheralInfo{"FLASH", flashRegisters},   PeripheralInfo{"CRC", crcRegisters},
    PeripheralInfo{"SYSCFG", syscfgRegisters}, PeripheralInfo{"EXTI", extiRegisters},
    PeripheralInfo{"HRTIM1", hrtimRegisters},
};

namespace catalog_detail {
/** @brief Guards the peekRegister() contract that offsets name whole words. */
constexpr bool offsetsAreWordAligned() noexcept {
    for (const PeripheralInfo& peripheral : peripheralCatalog) {
        for (const RegisterInfo& reg : peripheral.registers) {
            if ((reg.offset & 3U) != 0U) return false;
        }
    }
    return true;
}
} // namespace catalog_detail

static_assert(catalog_detail::offsetsAreWordAligned(),
              "peripheral catalog offsets must be 32-bit aligned register words");
} // namespace fil::cli::detail
