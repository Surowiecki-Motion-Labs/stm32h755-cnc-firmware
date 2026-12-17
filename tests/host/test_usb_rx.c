#include "test_util.h"
#include "usb_rx.h"

#include <string.h>

static void push_str(const char *text)
{
    while (*text != '\0')
    {
        usb_rx_isr_push((uint8_t)*text);
        text++;
    }
}

static void setup(void)
{
    usb_rx_init();
}

static void single_line_in_one_chunk(void)
{
    char line[USB_RX_LINE_MAX];

    setup();
    push_str("GC:G0 X1;\r\n");

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "GC:G0 X1;") == 0);
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);
}

static void multiple_lines_in_one_packet(void)
{
    char line[USB_RX_LINE_MAX];

    setup();
    push_str("ADD:G91;\r\nADD:G1 X100 F100;\r\nRUN;\r\n");

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "ADD:G91;") == 0);

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "ADD:G1 X100 F100;") == 0);

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "RUN;") == 0);

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);
}

static void cr_lf_and_crlf_delimiters(void)
{
    char line[USB_RX_LINE_MAX];

    setup();
    push_str("A;\rB;\nC;\r\n");

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "A;") == 0);
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "B;") == 0);
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "C;") == 0);
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);
}

static void fragmented_line_across_packets(void)
{
    char line[USB_RX_LINE_MAX];

    setup();
    push_str("STAT");
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);

    push_str("US;\r");
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "STATUS;") == 0);

    push_str("\n");
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);
}

static void empty_lines_are_skipped(void)
{
    char line[USB_RX_LINE_MAX];

    setup();
    push_str("\r\n\r\nSTATUS;\r\n\r\n");

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "STATUS;") == 0);
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);
}

static void overlong_line_reports_overflow_and_recovers(void)
{
    char line[16];
    char big[210];

    setup();
    memset(big, 'A', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    push_str(big);
    push_str("\r\nOK;\r\n");

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OVERFLOW);
    CHECK_EQ(strlen(line), 15);

    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "OK;") == 0);
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_NO_LINE);
}

static void full_ring_without_delimiter_reports_overflow(void)
{
    char line[16];

    setup();
    for (int i = 0; i < (int)USB_RX_RING_SIZE + 50; i++)
    {
        usb_rx_isr_push((uint8_t)'B');
    }

    /* no delimiter in a full ring -> whole garbage chunk is discarded */
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OVERFLOW);

    /* ring is usable again */
    push_str("OK;\r\n");
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "OK;") == 0);
}

static void invalid_arguments_are_rejected(void)
{
    char line[8];

    setup();
    push_str("X;\r\n");

    CHECK_EQ(usb_rx_get_line(0, sizeof(line)), USB_RX_NO_LINE);
    CHECK_EQ(usb_rx_get_line(line, 0), USB_RX_NO_LINE);

    /* the buffered line is still intact */
    CHECK_EQ(usb_rx_get_line(line, sizeof(line)), USB_RX_LINE_OK);
    CHECK(strcmp(line, "X;") == 0);
}

int main(void)
{
    RUN_TEST(single_line_in_one_chunk);
    RUN_TEST(multiple_lines_in_one_packet);
    RUN_TEST(cr_lf_and_crlf_delimiters);
    RUN_TEST(fragmented_line_across_packets);
    RUN_TEST(empty_lines_are_skipped);
    RUN_TEST(overlong_line_reports_overflow_and_recovers);
    RUN_TEST(full_ring_without_delimiter_reports_overflow);
    RUN_TEST(invalid_arguments_are_rejected);

    return test_summary("usb_rx");
}
