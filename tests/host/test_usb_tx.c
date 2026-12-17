#include "test_util.h"
#include "usb_tx.h"

#include <string.h>

static void setup(void)
{
    usb_tx_init();
}

static void empty_after_init(void)
{
    setup();

    CHECK_EQ(usb_tx_count(), 0);
    CHECK_EQ(usb_tx_is_empty(), 1);
    uint8_t buf[8];
    CHECK_EQ(usb_tx_read(buf, sizeof(buf)), 0);
}

static void fifo_order_and_count(void)
{
    uint8_t buf[32];

    setup();
    CHECK_EQ(usb_tx_write("OK:RUN\r\n", 8), 8);
    CHECK_EQ(usb_tx_write("VER:", 4), 4);
    CHECK_EQ(usb_tx_count(), 12);
    CHECK_EQ(usb_tx_is_empty(), 0);

    CHECK_EQ(usb_tx_read(buf, 5), 5);
    CHECK(memcmp(buf, "OK:RU", 5) == 0);
    CHECK_EQ(usb_tx_count(), 7);

    CHECK_EQ(usb_tx_read(buf, sizeof(buf)), 7);
    CHECK(memcmp(buf, "N\r\nVER:", 7) == 0);
    CHECK_EQ(usb_tx_count(), 0);
    CHECK_EQ(usb_tx_is_empty(), 1);
}

static void partial_read_respects_max_len(void)
{
    uint8_t buf[4];

    setup();
    CHECK_EQ(usb_tx_write("abcdefgh", 8), 8);

    CHECK_EQ(usb_tx_read(buf, 3), 3);
    CHECK(memcmp(buf, "abc", 3) == 0);
    CHECK_EQ(usb_tx_read(buf, 3), 3);
    CHECK(memcmp(buf, "def", 3) == 0);
    CHECK_EQ(usb_tx_read(buf, 3), 2);
    CHECK(memcmp(buf, "gh", 2) == 0);
    CHECK_EQ(usb_tx_count(), 0);
}

static void wraps_around_the_ring(void)
{
    uint8_t buf[64];
    char chunk[100];

    setup();

    /* fill most of the ring, drain it, then write across the wrap boundary */
    memset(chunk, 'A', sizeof(chunk));
    CHECK_EQ(usb_tx_write(chunk, 100), 100);
    CHECK_EQ(usb_tx_read(buf, 64), 64);
    CHECK_EQ(usb_tx_read(buf, 64), 36);

    memset(chunk, 'B', sizeof(chunk));
    CHECK_EQ(usb_tx_write(chunk, 100), 100);
    CHECK_EQ(usb_tx_count(), 100);
    CHECK_EQ(usb_tx_read(buf, 64), 64);
    CHECK_EQ(buf[0], 'B');
    CHECK_EQ(usb_tx_read(buf, 64), 36);
    CHECK_EQ(buf[0], 'B');
    CHECK_EQ(usb_tx_count(), 0);
}

static void full_ring_accepts_only_free_space(void)
{
    uint8_t buf[USB_TX_RING_SIZE];
    char chunk[256];

    setup();
    memset(chunk, 'X', sizeof(chunk));

    CHECK_EQ(usb_tx_write(chunk, 200), 200);
    CHECK_EQ(usb_tx_write(chunk, 200), 200);
    CHECK_EQ(usb_tx_count(), 400);

    /* only 112 bytes fit into the 512-byte ring */
    CHECK_EQ(usb_tx_write(chunk, 200), (uint16_t)(USB_TX_RING_SIZE - 400));
    CHECK_EQ(usb_tx_count(), USB_TX_RING_SIZE);

    /* make room and write again (wrap) */
    CHECK_EQ(usb_tx_read(buf, 100), 100);
    CHECK_EQ(usb_tx_write(chunk, 200), 100);
    CHECK_EQ(usb_tx_count(), USB_TX_RING_SIZE);
}

static void write_rejects_null_or_zero(void)
{
    setup();

    CHECK_EQ(usb_tx_write(0, 10), 0);
    CHECK_EQ(usb_tx_write("x", 0), 0);
    CHECK_EQ(usb_tx_count(), 0);
}

int main(void)
{
    RUN_TEST(empty_after_init);
    RUN_TEST(fifo_order_and_count);
    RUN_TEST(partial_read_respects_max_len);
    RUN_TEST(wraps_around_the_ring);
    RUN_TEST(full_ring_accepts_only_free_space);
    RUN_TEST(write_rejects_null_or_zero);

    return test_summary("usb_tx");
}
