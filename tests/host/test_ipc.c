#include "test_util.h"
#include "mock_hal.h"
#include "ipc_shared.h"
#include "ipc_mailbox.h"
#include "ipc_cm4.h"
#include "ipc_cm7.h"

#include <string.h>

/* Host-side storage replacing the fixed shared-memory mailbox address. */
ipc_mailbox_t g_ipc_mailbox_host;

static void setup(void)
{
    mock_hal_reset();
    memset(&g_ipc_mailbox_host, 0xAA, sizeof(g_ipc_mailbox_host));
    ipc_cm7_init();
}

static ipc_command_t make_cmd(ipc_cmd_type_t type)
{
    ipc_command_t cmd = ipc_command_t_default();
    cmd.type = type;
    return cmd;
}

static void send_pop_ack_roundtrip(void)
{
    ipc_command_t cmd = make_cmd(IPC_CMD_START_SEGMENT);
    ipc_command_t popped = ipc_command_t_default();
    uint32_t popped_id = 0;
    uint8_t accepted = 0xFF;
    uint32_t id;

    setup();
    cmd.segment.target_steps[AXIS_X] = 1280;
    cmd.segment.feed = 1000;

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 1);

    id = ipc_cm7_get_last_cmd_id();
    CHECK(id != 0);
    CHECK_EQ(g_ipc_mailbox.cmd_id, id);

    /* mailbox busy until CM4 pops the command */
    CHECK_EQ(ipc_cm7_send_command(&cmd), 0);

    /* no ack yet */
    CHECK_EQ(ipc_cm7_poll_ack(id, &accepted), 0);

    CHECK_EQ(ipc_cm4_pop_command(&popped, &popped_id), 1);
    CHECK_EQ(popped_id, id);
    CHECK_EQ(popped.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(popped.segment.target_steps[AXIS_X], 1280);
    CHECK_EQ(popped.segment.feed, 1000);
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 0);

    /* still no ack until CM4 explicitly acknowledges */
    CHECK_EQ(ipc_cm7_poll_ack(id, &accepted), 0);

    ipc_cm4_ack_command(id, IPC_ACK_OK);
    CHECK_EQ(ipc_cm7_poll_ack(id, &accepted), 1);
    CHECK_EQ(accepted, IPC_ACK_OK);
}

static void rejected_command_reports_nack(void)
{
    ipc_command_t cmd = make_cmd(IPC_CMD_START_SEGMENT);
    ipc_command_t popped = ipc_command_t_default();
    uint32_t id = 0;
    uint8_t accepted = 0xFF;

    setup();

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    id = ipc_cm7_get_last_cmd_id();
    CHECK_EQ(ipc_cm4_pop_command(&popped, &id), 1);

    ipc_cm4_ack_command(id, IPC_ACK_REJECTED);

    CHECK_EQ(ipc_cm7_poll_ack(id, &accepted), 1);
    CHECK_EQ(accepted, IPC_ACK_REJECTED);
}

static void stale_ack_does_not_complete_new_command(void)
{
    ipc_command_t cmd = make_cmd(IPC_CMD_SPINDLE_STOP);
    ipc_command_t popped = ipc_command_t_default();
    uint32_t popped_id = 0;
    uint8_t accepted = 0;
    uint32_t id1;
    uint32_t id2;

    setup();

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    id1 = ipc_cm7_get_last_cmd_id();
    CHECK_EQ(ipc_cm4_pop_command(&popped, &popped_id), 1);
    ipc_cm4_ack_command(id1, IPC_ACK_OK);

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    id2 = ipc_cm7_get_last_cmd_id();
    CHECK(id2 != id1);

    /* ack still belongs to the previous command */
    CHECK_EQ(ipc_cm7_poll_ack(id2, &accepted), 0);
    CHECK_EQ(ipc_cm7_poll_ack(id1, &accepted), 1);
    CHECK_EQ(accepted, IPC_ACK_OK);

    CHECK_EQ(ipc_cm4_pop_command(&popped, &popped_id), 1);
    CHECK_EQ(popped_id, id2);
    ipc_cm4_ack_command(id2, IPC_ACK_REJECTED);
    CHECK_EQ(ipc_cm7_poll_ack(id2, &accepted), 1);
    CHECK_EQ(accepted, IPC_ACK_REJECTED);
}

static void init_resets_mailbox_and_counter(void)
{
    ipc_command_t cmd = make_cmd(IPC_CMD_STOP);
    uint32_t id;
    uint8_t accepted = 0;

    setup();

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    id = ipc_cm7_get_last_cmd_id();

    ipc_cm7_init();

    CHECK_EQ(g_ipc_mailbox.cmd_pending, 0);
    CHECK_EQ(g_ipc_mailbox.cmd_id, 0);
    CHECK_EQ(g_ipc_mailbox.ack_id, 0);
    CHECK_EQ(g_ipc_mailbox.com.type, IPC_CMD_NONE);
    CHECK_EQ(ipc_cm7_poll_ack(id, &accepted), 0);
    rt_status_t snap;
    CHECK_EQ(ipc_cm7_read_status(&snap), 1);
    CHECK_EQ(snap.feed_override_percent, FEED_OVERRIDE_DEFAULT);
    CHECK_EQ(snap.spindle_override_percent, SPINDLE_OVERRIDE_DEFAULT);
    CHECK_EQ(g_ipc_mailbox.status_seq, 0);

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    CHECK_EQ(ipc_cm7_get_last_cmd_id(), 1);
}

static void pop_without_pending_command_fails(void)
{
    ipc_command_t popped = ipc_command_t_default();
    uint32_t id = 0;

    setup();

    CHECK_EQ(ipc_cm4_pop_command(&popped, &id), 0);
    CHECK_EQ(ipc_cm4_pop_command(0, &id), 0);
    CHECK_EQ(ipc_cm7_send_command(0), 0);
}

/*
 * Issue #8: CM4 publishes the RT status through a seqlock (status_seq even =
 * stable, odd = update in progress) and CM7 reads a consistent snapshot.
 */
static void status_push_and_snapshot(void)
{
    rt_status_t src = rt_status_t_default();
    rt_status_t out;

    setup();
    CHECK_EQ(g_ipc_mailbox.status_seq, 0);

    src.position_steps[AXIS_X] = 1280;
    src.position_um[AXIS_X] = 1000;
    src.target_steps[AXIS_X] = 2560;
    src.target_um[AXIS_X] = 2000;
    src.remaining_steps[AXIS_X] = 1280;
    src.remaining_um[AXIS_X] = 1000;
    src.base_feed = 1000;
    src.effective_feed = 800;
    src.feed_override_percent = 80;
    src.spindle_on = 1;
    src.spindle_base_rpm = 12000;
    src.spindle_effective_rpm = 9600;
    src.spindle_override_percent = 80;
    src.spindle_dir_cw = 1;
    src.spindle_pwm_permille = 600;
    src.spindle_ena = 1;
    src.fault_mask = 0x04; /* e.g. alarm Y / fault bits pass through IPC */
    src.busy = 1;
    src.homed[AXIS_X] = 1;

    ipc_cm4_push_status(&src);
    CHECK_EQ(g_ipc_mailbox.status_seq, 2);

    CHECK_EQ(ipc_cm7_read_status(&out), 1);
    CHECK_EQ(out.position_steps[AXIS_X], 1280);
    CHECK_EQ(out.position_um[AXIS_X], 1000);
    CHECK_EQ(out.target_steps[AXIS_X], 2560);
    CHECK_EQ(out.target_um[AXIS_X], 2000);
    CHECK_EQ(out.remaining_steps[AXIS_X], 1280);
    CHECK_EQ(out.remaining_um[AXIS_X], 1000);
    CHECK_EQ(out.base_feed, 1000);
    CHECK_EQ(out.effective_feed, 800);
    CHECK_EQ(out.feed_override_percent, 80);
    CHECK_EQ(out.spindle_on, 1);
    CHECK_EQ(out.spindle_base_rpm, 12000);
    CHECK_EQ(out.spindle_effective_rpm, 9600);
    CHECK_EQ(out.spindle_override_percent, 80);
    CHECK_EQ(out.spindle_dir_cw, 1);
    CHECK_EQ(out.spindle_pwm_permille, 600);
    CHECK_EQ(out.spindle_ena, 1);
    CHECK_EQ(out.fault_mask, 0x04);
    CHECK_EQ(out.busy, 1);
    CHECK_EQ(out.homed[AXIS_X], 1);

    /* second publish produces a newer even sequence */
    src.busy = 0;
    src.position_steps[AXIS_X] = 2560;
    src.feed_override_percent = 100;
    ipc_cm4_push_status(&src);
    CHECK_EQ(g_ipc_mailbox.status_seq, 4);

    CHECK_EQ(ipc_cm7_read_status(&out), 1);
    CHECK_EQ(out.position_steps[AXIS_X], 2560);
    CHECK_EQ(out.feed_override_percent, 100);
    CHECK_EQ(out.busy, 0);
}

static void status_snapshot_rejects_update_in_progress(void)
{
    rt_status_t out;

    setup();

    /* odd sequence = CM4 is in the middle of updating status */
    g_ipc_mailbox.status_seq = 7;
    CHECK_EQ(ipc_cm7_read_status(&out), 0);

    g_ipc_mailbox.status_seq = 8;
    g_ipc_mailbox.status.busy = 1;
    CHECK_EQ(ipc_cm7_read_status(&out), 1);
    CHECK_EQ(out.busy, 1);

    CHECK_EQ(ipc_cm7_read_status(0), 0);
}

static void busy_ack_is_distinct_from_rejected(void)
{
    ipc_command_t cmd = make_cmd(IPC_CMD_START_SEGMENT);
    ipc_command_t popped = ipc_command_t_default();
    uint32_t id = 0;
    uint8_t result = IPC_ACK_OK;

    setup();

    CHECK_EQ(ipc_cm7_send_command(&cmd), 1);
    id = ipc_cm7_get_last_cmd_id();
    CHECK_EQ(ipc_cm4_pop_command(&popped, &id), 1);

    ipc_cm4_ack_command(id, IPC_ACK_BUSY);

    CHECK_EQ(ipc_cm7_poll_ack(id, &result), 1);
    CHECK_EQ(result, IPC_ACK_BUSY);
    CHECK(IPC_ACK_BUSY != IPC_ACK_REJECTED);
    CHECK(IPC_ACK_BUSY != IPC_ACK_OK);
}

int main(void)
{
    RUN_TEST(send_pop_ack_roundtrip);
    RUN_TEST(rejected_command_reports_nack);
    RUN_TEST(busy_ack_is_distinct_from_rejected);
    RUN_TEST(stale_ack_does_not_complete_new_command);
    RUN_TEST(init_resets_mailbox_and_counter);
    RUN_TEST(pop_without_pending_command_fails);
    RUN_TEST(status_push_and_snapshot);
    RUN_TEST(status_snapshot_rejects_update_in_progress);

    return test_summary("ipc");
}
