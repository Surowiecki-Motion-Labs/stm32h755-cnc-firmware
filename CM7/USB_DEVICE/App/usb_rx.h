#ifndef USB_RX_H
#define USB_RX_H

#include <stdint.h>

/*
 * Lock-free single-producer / single-consumer ring buffer between the USB
 * CDC receive interrupt (producer) and the CM7 main loop (consumer).
 */

#define USB_RX_RING_SIZE 512U
#define USB_RX_LINE_MAX  128U /* including terminating NUL */

typedef enum
{
    USB_RX_NO_LINE = 0,
    USB_RX_LINE_OK = 1,
    USB_RX_LINE_OVERFLOW = 2
} usb_rx_result_t;

void usb_rx_init(void);

/* Called from the USB ISR for every received byte. Never blocks. */
void usb_rx_isr_push(uint8_t byte);

/*
 * Called from the main loop. Extracts one complete line (without CR/LF)
 * into out (NUL terminated). A partial line stays buffered until its
 * delimiter arrives. Returns USB_RX_LINE_OVERFLOW when the line did not
 * fit into out or the ring is full without a delimiter.
 */
usb_rx_result_t usb_rx_get_line(char *out, uint16_t out_size);

#endif /* USB_RX_H */
