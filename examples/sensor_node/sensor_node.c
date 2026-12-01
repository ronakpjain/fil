#include <stdint.h>

#define REG32(address) (*(volatile uint32_t *)(uintptr_t)(address))

#define RCC_AHB2ENR   REG32(0x4002104c)
#define RCC_APB1ENR1  REG32(0x40021058)
#define GPIOA_MODER   REG32(0x48000000)
#define GPIOA_IDR     REG32(0x48000010)
#define GPIOA_BSRR    REG32(0x48000018)
#define ADC1_ISR      REG32(0x50000000)
#define ADC1_CR       REG32(0x50000008)
#define ADC1_SQR1     REG32(0x50000030)
#define ADC1_DR       REG32(0x50000040)
#define ADC12_CCR     REG32(0x50000308)
#define FDCAN1_CCCR   REG32(0x40006418)
#define FDCAN1_RXF0S  REG32(0x40006490)
#define FDCAN1_RXF0A  REG32(0x40006494)
#define FDCAN1_TXBRP  REG32(0x400064c8)
#define FDCAN1_TXBAR  REG32(0x400064cc)
#define SYSTICK_CSR   REG32(0xe000e010)
#define SYSTICK_RVR   REG32(0xe000e014)
#define SYSTICK_CVR   REG32(0xe000e018)

enum {
    sample_channel = 1,    // PA0: analog sensor
    enable_pin = 1,        // PA1: external alarm enable
    alarm_pin = 5,         // PA5: alarm output
    status_id = 0x320,
    threshold_id = 0x321,
};

static uint16_t threshold;

static void receive_threshold(void) {
    // The modeled G4 FDCAN uses fixed message RAM offsets and 72-byte elements.
    uint32_t status;
    while (((status = FDCAN1_RXF0S) & 0x0fU) != 0U) {
        const uint32_t index = (status >> 8U) & 3U;
        const uint32_t element = 0x4000a4b0U + index * 72U;
        const uint32_t header = REG32(element);
        const uint32_t length = (REG32(element + 4U) >> 16U) & 0x0fU;
        if (header == (threshold_id << 18U) && length == 2U) {
            const uint32_t candidate = REG32(element + 8U) & 0xffffU;
            if (candidate <= 4095U) threshold = (uint16_t)candidate;
        }
        FDCAN1_RXF0A = index;
    }
}

static uint16_t read_sensor(void) {
    ADC1_CR |= 1U << 2U; // ADSTART
    while ((ADC1_ISR & (1U << 2U)) == 0U) {}
    return (uint16_t)(ADC1_DR & 0xfffU);
}

static void send_status(uint16_t sample, uint32_t enabled, uint32_t alarm) {
    if ((FDCAN1_TXBRP & 1U) != 0U) return;

    REG32(0x4000a678U) = status_id << 18U;
    REG32(0x4000a67cU) = 6U << 16U; // Classic CAN, six data bytes.
    REG32(0x4000a680U) = (uint32_t)sample | ((uint32_t)threshold << 16U);
    REG32(0x4000a684U) = enabled | (alarm << 8U);
    FDCAN1_TXBAR = 1U;
}

void SysTick_Handler(void) {
    receive_threshold();
    const uint16_t sample = read_sensor();
    const uint32_t enabled = (GPIOA_IDR >> enable_pin) & 1U;
    const uint32_t alarm = enabled && sample >= threshold;
    GPIOA_BSRR = alarm ? 1U << alarm_pin : 1U << (alarm_pin + 16U);
    send_status(sample, enabled, alarm);
}

void Reset_Handler(void) {
    threshold = 2048U;
    RCC_AHB2ENR |= (1U << 13U) | 1U; // ADC12 and GPIOA
    RCC_APB1ENR1 |= 1U << 25U;       // FDCAN
    GPIOA_MODER = (GPIOA_MODER & ~((3U << (enable_pin * 2U)) | (3U << (alarm_pin * 2U))))
        | (1U << (alarm_pin * 2U));

    ADC12_CCR = 1U << 16U; // Synchronous HCLK, divided by one.
    ADC1_SQR1 = sample_channel << 6U;
    ADC1_CR = 1U;         // ADEN
    FDCAN1_CCCR = 0U;     // Leave initialization, accept unmatched frames in FIFO 0.

    SYSTICK_RVR = 1600000U - 1U; // 100 ms at the 16 MHz reset clock.
    SYSTICK_CVR = 0U;
    SYSTICK_CSR = 7U;
    for (;;) __asm__ volatile("wfi");
}
