#include "usb_tx.h"

static volatile uint8_t usb_tx_ring[USB_TX_RING_SIZE];
static volatile uint16_t usb_tx_head = 0U; /* producer index (main loop) */
static volatile uint16_t usb_tx_tail = 0U; /* consumer index (USB pump) */

void usb_tx_init(void)
{
    usb_tx_head = 0U;
    usb_tx_tail = 0U;
}

uint16_t usb_tx_count(void)
{
    return (uint16_t)(usb_tx_head - usb_tx_tail);
}

uint8_t usb_tx_is_empty(void)
{
    return (usb_tx_head == usb_tx_tail) ? 1U : 0U;
}

uint16_t usb_tx_write(const char *data, uint16_t len)
{
    uint16_t free_space;
    uint16_t i;

    if (data == 0 || len == 0U)
    {
        return 0U;
    }

    free_space = (uint16_t)(USB_TX_RING_SIZE - usb_tx_count());
    if (len > free_space)
    {
        len = free_space;
    }

    for (i = 0U; i < len; i++)
    {
        usb_tx_ring[usb_tx_head % USB_TX_RING_SIZE] = (uint8_t)data[i];
        usb_tx_head = (uint16_t)(usb_tx_head + 1U);
    }

    return len;
}

uint16_t usb_tx_read(uint8_t *out, uint16_t max_len)
{
    uint16_t available;
    uint16_t n;
    uint16_t i;

    if (out == 0 || max_len == 0U)
    {
        return 0U;
    }

    available = usb_tx_count();
    n = (available < max_len) ? available : max_len;

    for (i = 0U; i < n; i++)
    {
        out[i] = usb_tx_ring[usb_tx_tail % USB_TX_RING_SIZE];
        usb_tx_tail = (uint16_t)(usb_tx_tail + 1U);
    }

    return n;
}
