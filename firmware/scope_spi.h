#pragma once
#include <stdint.h>
#include <stdbool.h>
void scope_spi_init(void);
bool scope_spi_write(unsigned channel, uint8_t command, uint16_t value);
