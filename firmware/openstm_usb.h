#ifndef OPENSTM_USB_H
#define OPENSTM_USB_H

#include <stdbool.h>
#include <stdint.h>

uint16_t openstm_usb_read(uint8_t *dst, uint16_t capacity);
bool openstm_usb_write(const uint8_t *data, uint16_t len);
bool openstm_usb_take_reset(void);

#endif
