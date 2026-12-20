#pragma once
#include <stdint.h>
#include <stdbool.h>
void scope_adc_init(void);
bool adc_frame(uint32_t word, uint32_t *raw);
bool scope_bias_write(uint8_t command, uint16_t value);
