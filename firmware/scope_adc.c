/*
 * SPI1 for the ADC, bias DAC and scope NOP exercise. The ADS8685 samples
 * on CONVST/CS rising; SDO during
 * this frame belongs to an earlier conversion if a powered ADC is attached.
 * TI SBAS633E sections 6.6, 6.8, 7.5; AD5761R/AD5721R Rev C Tables 3,8-10.
 */
#include "scope_adc.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_spi.h"
#include <stdbool.h>
#include <stdio.h>

#define ADC_CS GPIO_PIN_4  /* PE4 */
#define BIAS_CS GPIO_PIN_5 /* PF5 */

/* One call is ~2 us at the vendor SysTick's 1 ms period. The converter's
 * minimum CS setup/hold values are in ns, well below this guard time. */
static void select_guard(void) {
    uint32_t period = SysTick->LOAD + 1U;
    uint32_t ticks = (period + 499U) / 500U;
    uint32_t start = SysTick->VAL;
    uint32_t elapsed;
    do {
        uint32_t now = SysTick->VAL;
        elapsed = start >= now ? start - now : start + period - now;
    } while (elapsed < ticks);
}

void scope_adc_init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    /* Set the output latches before either pin becomes an output. */
    HAL_GPIO_WritePin(GPIOE, ADC_CS, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOF, BIAS_CS, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {
        .Pin = ADC_CS, .Mode = GPIO_MODE_OUTPUT_PP, .Speed = GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(GPIOE, &gpio);
    gpio.Pin = BIAS_CS;
    HAL_GPIO_Init(GPIOF, &gpio);

    /* scope_spi_init() has already selected HSI via CKPER for SPI123. */
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();
    SPI1->CR1 = SPI_CR1_SSI;
    SPI1->CFG1 = SPI_DATASIZE_8BIT | SPI_BAUDRATEPRESCALER_128;
    SPI1->CFG2 = SPI_MODE_MASTER | SPI_NSS_SOFT | SPI_MASTER_KEEP_IO_STATE_ENABLE;
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &gpio);
}

static bool transfer(bool bias_dac, const uint8_t *data, unsigned count, uint32_t *rx_bits) {
    GPIO_TypeDef *bank = bias_dac ? GPIOF : GPIOE;
    uint16_t chip_select = bias_dac ? BIAS_CS : ADC_CS;

    /* Mode 0 for ADC, mode 2 for DAC. Change polarity with SPE disabled
     * and both selects high so the transition clocks neither device. */
    MODIFY_REG(SPI1->CFG2, SPI_CFG2_CPOL, bias_dac ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW);
    SPI1->CR2 = count;
    SET_BIT(SPI1->CR1, SPI_CR1_SPE);
    volatile uint8_t *tx_fifo = (volatile uint8_t *)&SPI1->TXDR;
    for (unsigned i = 0; i < count; ++i) {
        *tx_fifo = data[i];
    }
    select_guard();
    HAL_GPIO_WritePin(bank, chip_select, GPIO_PIN_RESET);
    select_guard();
    uint32_t started = HAL_GetTick();
    SET_BIT(SPI1->CR1, SPI_CR1_CSTART);
    while (!(SPI1->SR & SPI_SR_EOT) && HAL_GetTick() - started < 3U) {
    }
    bool valid = (SPI1->SR & (SPI_SR_EOT | SPI_SR_OVR | SPI_SR_MODF)) == SPI_SR_EOT;
    select_guard();
    HAL_GPIO_WritePin(bank, chip_select, GPIO_PIN_SET);

    /* Four bytes fit in the RX FIFO. Save raw wire order before disabling SPI. */
    uint32_t value = 0;
    for (unsigned i = 0; i < count && valid; ++i) {
        if (!(SPI1->SR & SPI_SR_RXP)) {
            valid = false;
            break;
        }
        value = (value << 8) | *(volatile uint8_t *)&SPI1->RXDR;
    }
    CLEAR_BIT(SPI1->CR1, SPI_CR1_SPE);
    SPI1->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC | SPI_IFCR_MODFC;
    if (valid) {
        *rx_bits = value;
    }
    return valid;
}

bool scope_bias_write(uint8_t command, uint16_t value) {
    uint8_t data[] = {command, (uint8_t)(value >> 8), (uint8_t)value};
    uint32_t raw;
    return transfer(true, data, sizeof(data), &raw);
}

bool adc_frame(uint32_t word, uint32_t *raw) {
    uint8_t data[] = {word >> 24, word >> 16, word >> 8, word};
    return transfer(false, data, 4, raw);
}
