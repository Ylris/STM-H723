#include "control.h"
#include "main.h"
#include "openstm_usb.h"
#include "scope_adc.h"
#include "scope_spi.h"
#include "usb_device.h"
void SystemClock_Config(void);

static unsigned configured;
static bool dac(int ch, unsigned command, unsigned value) {
    return ch == 5 ? scope_bias_write(command, value) : scope_spi_write(ch, command, value);
}
bool hw_write(int ch, int code) {
    if (!(configured & (1u << ch)))
        return false;
    return dac(ch, 3, ch == 5 ? code << 4 : code);
}
bool hw_init(int park) {
    // Never initialize DACs in response to a USB connection or ADC monitor.
    configured = 0;
    for (int i = 1; i <= 5; i++)
        if (i != 4 && !dac(i, 15, 0))
            return false;
    HAL_Delay(100);
    for (int i = 1; i <= 5; i++) {
        if (i == 4) continue; // RF1 is not connected to the stepper.
        // AD5761R ±10 V, midscale clear. AD5721R 0..5 V, zero clear.
        if (!dac(i, 4, i == 5 ? 0x43 : 0x248))
            return false;
        HAL_Delay(1);
        configured |= 1u << i;
        if (!hw_write(i, i == 3 ? park : i == 5 ? 0 : 32768))
            return false;
    }
    return true;
}
bool hw_send(const char *data, int len) { return openstm_usb_write((const uint8_t *)data, len); }
int main(void) {
    SCB_EnableICache();
    SCB_EnableDCache();
    HAL_Init();
    SystemClock_Config();
    scope_spi_init();
    scope_adc_init();
    MX_USB_DEVICE_Init();
    while (1) {
        if (openstm_usb_take_reset())
            control_disconnect();
        control_tick(HAL_GetTick());
        uint8_t buf[64];
        int n = openstm_usb_read(buf, sizeof(buf));
        for (int i = 0; i < n; i++)
            control_input(buf[i]);
    }
}
