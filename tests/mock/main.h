// Small GPIO register model for compiling the production motor driver on a host.
#pragma once
#include <assert.h>
#include <stdint.h>
typedef struct { uint32_t BSRR, initialized, high; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Speed; } GPIO_InitTypeDef;
extern GPIO_TypeDef banks[7];
#define GPIOA (&banks[0])
#define GPIOB (&banks[1])
#define GPIOC (&banks[2])
#define GPIOD (&banks[3])
#define GPIOE (&banks[4])
#define GPIOF (&banks[5])
#define GPIOG (&banks[6])
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOF_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOG_CLK_ENABLE() ((void)0)
enum { GPIO_PIN_RESET, GPIO_PIN_SET, GPIO_MODE_OUTPUT_PP, GPIO_SPEED_FREQ_LOW };
typedef struct { uint32_t LOAD, VAL; } MockTick;
extern MockTick mock_tick;
#define SysTick (&mock_tick)
static inline void HAL_GPIO_WritePin(GPIO_TypeDef *bank, uint32_t pin, int value) {
    bank->high = (bank->high & ~pin) | (value ? pin : 0);
}
static inline void HAL_GPIO_Init(GPIO_TypeDef *bank, GPIO_InitTypeDef *init) {
    assert(init->Mode == GPIO_MODE_OUTPUT_PP && !(bank->high & init->Pin));
    bank->initialized |= init->Pin;
}
