/* Optional low-voltage logic outputs ONLY. No drive pins configured at boot.
 * Encoded pin = 16*port (A=0) + bit index. No SPI/USB/debug pins. */
#include "control.h"
#include "main.h"
static GPIO_TypeDef *const port[] = {GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG};
static int p[4], type, phase;
static void out(int i, int high) {
    HAL_GPIO_WritePin(port[p[i] / 16], 1u << (p[i] % 16), high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
// Update all four IN pins together on the PD8..PD11 harness. A remapped
// harness may span GPIO banks, so build one set/reset word per bank.
static void coils(unsigned mask) {
    uint32_t bsrr[7] = {0};
    for (int i = 0; i < 4; i++) {
        unsigned shift = (mask & (1u << i)) ? 0u : 16u;
        bsrr[p[i] / 16] |= 1u << (shift + p[i] % 16);
    }
    for (int bank = 0; bank < 7; bank++)
        if (bsrr[bank])
            port[bank]->BSRR = bsrr[bank];
}
void motor_off(void) {
    if (type == 1)
        coils(0);
    if (type >= 2) {
        out(0, 0);
        out(2, type == 2);
    }
}
bool motor_prepare(int driver, const int pins[4]) {
    static const unsigned allowed[] = {0x011f, 0x03c7, 0x1fff, 0xffff, 0xffe0, 0xffdf, 0xff7f};
    motor_off();
    type = 0;
    if (!driver)
        return true;
    if (driver < 1 || driver > 3)
        return false;
    int n = driver == 1 ? 4 : 3;
    for (int i = 0; i < n; i++) {
        int id = pins[i];
        if (id < 0 || id >= 112 || !(allowed[id / 16] & (1u << (id % 16))))
            return false;
        for (int j = 0; j < i; j++)
            if (pins[j] == id)
                return false;
    }
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    for (int i = n - 1; i >= 0; i--) {
        p[i] = pins[i];
        out(i, driver == 2 && i == 2);
        GPIO_InitTypeDef gpio = {
            .Pin = 1u << (p[i] % 16), .Mode = GPIO_MODE_OUTPUT_PP, .Speed = GPIO_SPEED_FREQ_LOW};
        HAL_GPIO_Init(port[p[i] / 16], &gpio);
    }
    type = driver;
    return true;
}
static void guard_us(unsigned us) {
    uint32_t period = SysTick->LOAD + 1, start = SysTick->VAL;
    while ((start + period - SysTick->VAL) % period < us * (period / 1000u)) {
    }
}
void motor_step(int direction) {
    if (direction != 1 && direction != -1) {
        motor_off();
        return;
    }
    if (type == 1) {
        // 28BYJ-48 + ULN2003 two-phase full steps in physical IN1..IN4 order.
        static const int patterns[] = {3, 6, 12, 9};
        phase = (phase + direction + 4) % 4;
        coils(patterns[phase]);
    } else if (type >= 2) {
        out(1, direction > 0);
        out(2, type == 3);
        guard_us(20);
        out(0, 1);
        guard_us(10);
        out(0, 0);
    }
}
