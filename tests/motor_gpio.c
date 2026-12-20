#include "control.h"
#include "main.h"

GPIO_TypeDef banks[7];
MockTick mock_tick = {999, 0};

static void check(unsigned mask) {
    // PD8..11 only. Upper BSRR bits reset every inactive phase.
    assert(GPIOD->BSRR == ((mask << 8) | ((15u ^ mask) << 24)));
    GPIOD->BSRR = 0;
}
int main(void) {
    const int pins[] = {56, 57, 58, 59};
    assert(motor_prepare(0, pins));
    motor_step(1);
    assert(!GPIOD->initialized && !GPIOD->BSRR);
    assert(!motor_prepare(1, (int[]){56, 56, 58, 59}));
    assert(!motor_prepare(1, (int[]){5, 57, 58, 59})); // SPI1
    assert(!motor_prepare(1, (int[]){11, 57, 58, 59})); // USB
    assert(!motor_prepare(4, pins));
    assert(motor_prepare(1, pins));
    assert(GPIOD->initialized == 0xf00);
    for (int i = 0; i < 7; i++)
        if (i != 3) assert(!banks[i].initialized);
    const unsigned forward[] = {6, 12, 9, 3}, reverse[] = {9, 12, 6, 3};
    for (int i = 0; i < 8; i++) {
        motor_step(1);
        check(forward[i % 4]);
    }
    motor_off();
    check(0);
    for (int i = 0; i < 8; i++) {
        motor_step(-1);
        check(reverse[i % 4]);
    }
    motor_step(0);
    check(0);
    assert(motor_prepare(1, (int[]){56, 57, 58, 22}));
    motor_step(1);
    assert(GPIOD->BSRR == 0x01000600 && GPIOB->BSRR == 0x00400000);
    motor_off();
    assert(GPIOD->BSRR == 0x07000000 && GPIOB->BSRR == 0x00400000);
}
