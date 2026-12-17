#include "test_util.h"
#include "mock_hal.h"
#include "ipc_shared.h"
#include "ipc_mailbox.h"
#include "ipc_cm4.h"
#include "ipc_cm7.h"
#include "app.h"

#include <string.h>

/*
 * CM7 program-execution integration tests (issue #5).
 * The CM4 side is simulated: the test pops IPC commands from the host
 * mailbox, sends ACK/NACK and drives rt_status.busy as the real CM4 would.
 */

ipc_mailbox_t g_ipc_mailbox_host;

static void setup(void)
{
    mock_hal_reset();
    memset(&g_ipc_mailbox_host, 0xAA, sizeof(g_ipc_mailbox_host));
    app_init();
}

static uint8_t pop_command(ipc_command_t *out_cmd, uint32_t *out_id)
{
    return ipc_cm4_pop_command(out_cmd, out_id);
}

static void cm4_ack_next(uint8_t accepted)
{
    ipc_command_t com;
    uint32_t id = 0;

    if (pop_command(&com, &id))
    {
        ipc_cm4_ack_command(id, accepted);
    }
}

static void program_with_motion_line_runs_to_completion(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("G1 X1000 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    /* first app_run: line executed, IPC sent, waiting for ACK */
    app_run();
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 1);
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 1280);
    CHECK_EQ(com.segment.feed, 21333);

    /* not acknowledged yet -> program must not advance */
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_count(), 1);

    ipc_cm4_ack_command(id, 1);
    g_ipc_mailbox.status.busy = 1;
    app_run(); /* sees ACK, waits for busy edge 1 -> 0 */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);

    g_ipc_mailbox.status.busy = 0;
    app_run(); /* busy 0 -> line complete */
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_count(), 0);
    CHECK_EQ(app_get_program_index(), 1);
}

static void motion_waits_for_busy_to_be_visible(void)
{
    setup();

    CHECK_EQ(app_add_line("G1 X10 F100;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run();
    cm4_ack_next(1);

    /* ACK received but CM4 has not reported busy yet -> keep waiting */
    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_count(), 1);

    /* busy visible, then cleared -> only now the line completes */
    g_ipc_mailbox.status.busy = 1;
    app_run();
    CHECK_EQ(app_get_program_count(), 1);

    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_index(), 1);
}

static void homing_command_completes_after_busy_cycle(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("G28;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run();
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_HOME);
    ipc_cm4_ack_command(id, 1);

    g_ipc_mailbox.status.busy = 1;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);

    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_index(), 1);
}

static void rejected_segment_sets_program_error(void)
{
    setup();

    CHECK_EQ(app_add_line("G1 X1000 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* sends START_SEGMENT */
    cm4_ack_next(0); /* CM4 rejects (busy/alarm/zero move) */

    app_run();

    CHECK_EQ(app_get_program_state(), APP_PM_ERROR);
    CHECK_EQ(app_get_program_index(), 0);
}

static void consecutive_ipc_commands_wait_for_each_ack(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("M3 S5000;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("M5;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* sends SPINDLE_SET */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_SPINDLE_SET);
    CHECK_EQ(com.spindle.rpm, 5000);

    /* second app_run before ACK: must not send the next command yet */
    app_run();
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 0);
    CHECK_EQ(app_get_program_index(), 0);

    ipc_cm4_ack_command(id, 1);
    app_run(); /* ACK OK, not motion -> advances */
    CHECK_EQ(app_get_program_index(), 1);
    CHECK_EQ(app_get_program_count(), 1);

    app_run(); /* sends SPINDLE_STOP */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_SPINDLE_STOP);
    CHECK_EQ(app_get_program_index(), 1);

    ipc_cm4_ack_command(id, 1);
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_index(), 2);
}

static void modal_lines_advance_without_ipc(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("G91;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X100 F500;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* G91: no IPC, advances immediately */
    CHECK_EQ(app_get_program_index(), 1);
    CHECK_EQ(app_get_program_count(), 1);

    app_run(); /* G1 incremental: relative target 100 um -> 128 steps */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 128);
    CHECK_EQ(com.segment.feed, 10667);
}

static void manual_command_during_pending_ipc_is_reported(void)
{
    uint32_t id = 0;
    ipc_command_t com;

    setup();

    CHECK_EQ(app_add_line("G1 X1000 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* line 1 sent, waiting for ACK */

    /* manual GC while mailbox is still occupied -> IPC error, no corruption */
    app_proc_res_t res = app_process_line("G0 X5;");
    CHECK_EQ(res.res, APP_RES_IPC_ERR);
    CHECK_EQ(res.err, APP_ERR_IPC);

    /* program state is intact and completes normally */
    CHECK_EQ(pop_command(&com, &id), 1);
    ipc_cm4_ack_command(id, 1);
    g_ipc_mailbox.status.busy = 1;
    app_run();
    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_index(), 1);
}

static void stop_in_idle_returns_ok_and_resets(void)
{
    setup();

    /* issue #9: STOP in IDLE is allowed (idempotent) and still reaches CM4 */
    app_proc_res_t res = app_stop_program();
    CHECK_EQ(res.res, APP_RES_OK);
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);

    ipc_command_t com;
    uint32_t id = 0;
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_STOP);
    ipc_cm4_ack_command(id, 1);

    /* buffered lines are discarded by STOP */
    CHECK_EQ(app_add_line("G0 X1;").res, APP_RES_OK);
    CHECK_EQ(app_get_program_count(), 1);
    CHECK_EQ(app_stop_program().res, APP_RES_OK);
    CHECK_EQ(app_get_program_count(), 0);
    CHECK_EQ(app_run_program().res, APP_RES_STATE_ERR);
}

static void program_error_is_recovered_by_stop(void)
{
    setup();

    CHECK_EQ(app_add_line("G1 X1000 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run();          /* sends START_SEGMENT */
    cm4_ack_next(0);    /* CM4 rejects */
    app_run();          /* -> PM ERROR */
    CHECK_EQ(app_get_program_state(), APP_PM_ERROR);

    app_proc_res_t add_res = app_add_line("G0 X1;");
    CHECK_EQ(add_res.res, APP_RES_STATE_ERR);
    CHECK_EQ(add_res.err, APP_ERR_STATE);

    CHECK_EQ(app_stop_program().res, APP_RES_OK);
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_count(), 0);

    /* STOP was sent to CM4 */
    ipc_command_t com;
    uint32_t id = 0;
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_STOP);
    ipc_cm4_ack_command(id, 1);

    /* engine works again after recovery */
    CHECK_EQ(app_add_line("G0 X10;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);
    app_run();
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
}

int main(void)
{
    RUN_TEST(program_with_motion_line_runs_to_completion);
    RUN_TEST(motion_waits_for_busy_to_be_visible);
    RUN_TEST(homing_command_completes_after_busy_cycle);
    RUN_TEST(rejected_segment_sets_program_error);
    RUN_TEST(consecutive_ipc_commands_wait_for_each_ack);
    RUN_TEST(modal_lines_advance_without_ipc);
    RUN_TEST(manual_command_during_pending_ipc_is_reported);
    RUN_TEST(stop_in_idle_returns_ok_and_resets);
    RUN_TEST(program_error_is_recovered_by_stop);

    return test_summary("app_cm7");
}
