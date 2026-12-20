/* Application callbacks for ST's course USB CDC stack. The USB core runs
 * without DMA and uses its embedded full-speed PHY (64-byte packets). */
#include "openstm_usb.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;

enum { packet_size = 64 };
static uint8_t rx[packet_size] __attribute__((aligned(4)));
static uint8_t tx[packet_size] __attribute__((aligned(4)));
static uint8_t line_coding[7] = {0x00, 0xe1, 0x00, 0x00, 0, 0, 8};
static volatile uint16_t rx_pos, rx_len;
static volatile bool new_session;

static int8_t cdc_init(void)
{
    rx_pos = rx_len = 0;
    new_session = true;
    USBD_CDC_SetTxBuffer(&hUsbDeviceHS, tx, 0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceHS, rx);
    return USBD_OK;
}

static int8_t cdc_deinit(void)
{
    rx_pos = rx_len = 0;
    new_session = true;
    return USBD_OK;
}

static int8_t cdc_control(uint8_t cmd, uint8_t *data, uint16_t len)
{
    if (len == sizeof(line_coding)) {
        if (cmd == CDC_SET_LINE_CODING) {
            memcpy(line_coding, data, len);
        } else if (cmd == CDC_GET_LINE_CODING) {
            memcpy(data, line_coding, len);
        }
    }
    return USBD_OK;
}

static int8_t cdc_receive(uint8_t *data, uint32_t *length)
{
    (void)data;
    rx_pos = 0;
    rx_len = *length;
    /* A busy OUT endpoint NAKs the next packet until the main loop consumes
     * this one. Never overwrite unread command fragments. */
    if (!rx_len) {
        USBD_CDC_ReceivePacket(&hUsbDeviceHS);
    }
    return USBD_OK;
}

USBD_CDC_ItfTypeDef USBD_Interface_fops_HS = {
    cdc_init, cdc_deinit, cdc_control, cdc_receive, NULL
};

bool openstm_usb_take_reset(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool reset = new_session;
    new_session = false;
    __set_PRIMASK(mask);
    return reset;
}

uint16_t openstm_usb_read(uint8_t *dst, uint16_t capacity)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint16_t count = rx_len - rx_pos;
    if (count > capacity) {
        count = capacity;
    }
    if (new_session || hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) {
        count = 0;
    }
    if (count) {
        memcpy(dst, rx + rx_pos, count);
        rx_pos += count;
        if (rx_pos == rx_len) {
            rx_pos = rx_len = 0;
            USBD_CDC_ReceivePacket(&hUsbDeviceHS);
        }
    }
    __set_PRIMASK(mask);
    return count;
}

bool openstm_usb_write(const uint8_t *data, uint16_t len)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    bool queued = false;
    if (len <= sizeof(tx) && !new_session && cdc && !cdc->TxState &&
        hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) {
        memcpy(tx, data, len);
        USBD_CDC_SetTxBuffer(&hUsbDeviceHS, tx, len);
        queued = USBD_CDC_TransmitPacket(&hUsbDeviceHS) == USBD_OK;
    }
    __set_PRIMASK(mask);
    return queued;
}
