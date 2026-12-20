#include "scope_spi.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_spi.h"
#include <stdbool.h>

#define ALL_SYNC_PINS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3)

static bool ready;

/* The board's USB example runs a 1 ms SysTick. Use its live reload value
 * so setup/hold time stays >= 1 us across changes in the core clock. */
static void select_guard(void) {
    uint32_t period = SysTick->LOAD + 1U;
    uint32_t required = (period + 499U) / 500U; /* 2 us */
    uint32_t start = SysTick->VAL;
    uint32_t elapsed;
    do {
        uint32_t now = SysTick->VAL;
        elapsed = (start >= now) ? start - now : start + period - now;
    } while (elapsed < required);
}

void scope_spi_init(void) {
    ready = false;
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOE, ALL_SYNC_PINS, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {.Pin = ALL_SYNC_PINS,
                             .Mode = GPIO_MODE_OUTPUT_PP,
                             .Pull = GPIO_NOPULL,
                             .Speed = GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(GPIOE, &gpio);
    /* Park CLK high before switching its pin to idle-high SPI mode. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_10;
    HAL_GPIO_Init(GPIOB, &gpio);

    __HAL_RCC_HSI_ENABLE();
    uint32_t start = HAL_GetTick();
    while (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) == RESET) {
        if (HAL_GetTick() - start >= 10U) {
            return;
        }
    }
    __HAL_RCC_CLKP_CONFIG(RCC_CLKPSOURCE_HSI);
    __HAL_RCC_SPI123_CONFIG(RCC_SPI123CLKSOURCE_CLKP);
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_SPI2_FORCE_RESET();
    __HAL_RCC_SPI2_RELEASE_RESET();
    SPI2->CR1 = SPI_CR1_SSI;
    SPI2->CFG1 = SPI_DATASIZE_8BIT | SPI_BAUDRATEPRESCALER_128;
    SPI2->CFG2 = SPI_MODE_MASTER | SPI_DIRECTION_2LINES_TXONLY | SPI_NSS_SOFT | SPI_POLARITY_HIGH |
                 SPI_PHASE_1EDGE | SPI_MASTER_KEEP_IO_STATE_ENABLE;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF5_SPI2;
    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &gpio);
    ready = true;
}

bool scope_spi_write(unsigned channel, uint8_t command, uint16_t value) {
    if (!ready || channel < 1 || channel > 4) {
        return false;
    }
    uint16_t pin = (uint16_t)(GPIO_PIN_0 << (channel - 1));
    uint32_t now = HAL_GetTick();
    /* OpenSTM ad5761_write wire order, using the H723 SPI2 FIFO. */
    SPI2->CR2 = 3;
    SET_BIT(SPI2->CR1, SPI_CR1_SPE);
    volatile uint8_t *fifo = (volatile uint8_t *)&SPI2->TXDR;
    *fifo = command;
    *fifo = (uint8_t)(value >> 8);
    *fifo = (uint8_t)value;
    HAL_GPIO_WritePin(GPIOE, pin, GPIO_PIN_RESET);
    select_guard();
    SET_BIT(SPI2->CR1, SPI_CR1_CSTART);
    while (!(SPI2->SR & SPI_SR_EOT) && HAL_GetTick() - now < 3U) {
        /* USB remains interruptible; only wait for the on-chip SPI clock. */
    }
    bool complete = (SPI2->SR & (SPI_SR_EOT | SPI_SR_MODF)) == SPI_SR_EOT;
    select_guard();
    HAL_GPIO_WritePin(GPIOE, pin, GPIO_PIN_SET);
    CLEAR_BIT(SPI2->CR1, SPI_CR1_SPE);
    SPI2->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_MODFC;
    return complete;
}
