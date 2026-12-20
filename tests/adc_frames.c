#include "control.h"
#include "scope_adc.h"
#include <assert.h>
static uint32_t previous, data, range;
bool adc_frame(uint32_t word, uint32_t *raw) {
    *raw = previous;
    previous = 0x81230000 | (range << 12);
    switch (word >> 16) {
    case 0xd010:
        data = word & 65535;
        break;
    case 0xd014:
        range = word & 65535;
        break;
    case 0xc810:
        previous = data << 16;
        break;
    case 0xc814:
        previous = range << 16;
        break;
    default:
        assert(word == 0);
    }
    return true;
}
int main(void) {
    int code = 0;
    assert(hw_adc_init(1) && range == 1 && data == 256);
    previous = 0x77771000;
    assert(hw_read(&code) && code == 0x8123);
    range = 0;
    assert(!hw_read(&code));
}
