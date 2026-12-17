#include "usb_rx.h"

static volatile uint8_t usb_rx_ring[USB_RX_RING_SIZE];
static volatile uint16_t usb_rx_head = 0U; /* producer index (USB ISR) */
static volatile uint16_t usb_rx_tail = 0U; /* consumer index (main loop) */

void usb_rx_init(void)
{
    usb_rx_head = 0U;
    usb_rx_tail = 0U;
}

static uint16_t usb_rx_count(void)
{
    return (uint16_t)(usb_rx_head - usb_rx_tail);
}

void usb_rx_isr_push(uint8_t byte)
{
    if (usb_rx_count() >= USB_RX_RING_SIZE)
    {
        return; /* ring full: drop newest byte */
    }

    usb_rx_ring[usb_rx_head % USB_RX_RING_SIZE] = byte;
    usb_rx_head = (uint16_t)(usb_rx_head + 1U);
}

usb_rx_result_t usb_rx_get_line(char *out, uint16_t out_size)
{
    uint16_t t;
    uint16_t len = 0U;
    uint8_t overflow = 0U;
    uint8_t complete = 0U;

    if (out == 0 || out_size == 0U)
    {
        return USB_RX_NO_LINE;
    }

    t = usb_rx_tail;

    while (t != usb_rx_head)
    {
        uint8_t c = usb_rx_ring[t % USB_RX_RING_SIZE];
        t = (uint16_t)(t + 1U);

        if (c == '\r' || c == '\n')
        {
            if (len == 0U && !overflow)
            {
                /* empty line or the LF half of CRLF: consume and continue */
                usb_rx_tail = t;
                continue;
            }

            complete = 1U;
            break;
        }

        if (!overflow)
        {
            if (len < (uint16_t)(out_size - 1U))
            {
                out[len++] = (char)c;
            }
            else
            {
                overflow = 1U;
            }
        }
    }

    if (!complete)
    {
        if (usb_rx_count() >= USB_RX_RING_SIZE)
        {
            /* garbage without a delimiter filled the whole ring: discard it */
            usb_rx_tail = usb_rx_head;
            out[0] = '\0';
            return USB_RX_LINE_OVERFLOW;
        }

        /* partial line stays buffered until its delimiter arrives */
        return USB_RX_NO_LINE;
    }

    usb_rx_tail = t;
    out[len] = '\0';

    return overflow ? USB_RX_LINE_OVERFLOW : USB_RX_LINE_OK;
}
