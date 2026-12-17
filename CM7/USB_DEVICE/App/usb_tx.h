#ifndef USB_TX_H
#define USB_TX_H

#include <stdint.h>

/*
 * Non-blocking USB CDC transmit ring buffer (issue #32).
 * Responses are queued in the main loop and drained into the USB IN endpoint
 * by usb_tx_pump() whenever the endpoint is free. No busy-wait loops.
 */

#define USB_TX_RING_SIZE 512U

void usb_tx_init(void);

/* Appends up to len bytes; returns the number of bytes actually queued (0 if full). */
uint16_t usb_tx_write(const char *data, uint16_t len);

/* Removes up to max_len bytes; returns the number of bytes copied to out. */
uint16_t usb_tx_read(uint8_t *out, uint16_t max_len);

uint16_t usb_tx_count(void);
uint8_t usb_tx_is_empty(void);

#endif /* USB_TX_H */
