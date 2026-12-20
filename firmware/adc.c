// ADS8685, TI SBAS633E, sections 7.5 and 7.6. Offset binary, internal 4.096 V.
#include "control.h"
#include "scope_adc.h"

static unsigned selected;
static bool set_register(unsigned address, unsigned value) {
    uint32_t result;
    return adc_frame(0xd0000000u | (address << 16) | value, &result) &&
           adc_frame(0xc8000000u | (address << 16), &result) && adc_frame(0, &result) &&
           result == (value << 16);
}
bool hw_adc_init(unsigned range) {
    selected = range;
    // Enable range flags so a floating SDO or a reset cannot look like valid data.
    return range >= 1 && range <= 4 && set_register(0x10, 0x100) && set_register(0x14, range);
}
bool hw_read(int *code) {
    // First CS rising edge starts a fresh conversion at the current position.
    // SPI guard before next CS low > 2 us. Discard previous position.
    uint32_t raw;
    if (!adc_frame(0, &raw) || !adc_frame(0, &raw) || (raw & 0xffffu) != (selected << 12))
        return false;
    *code = raw >> 16;
    return true;
}
