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

    ipc_cm4_ack_command(id, IPC_ACK_OK);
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
    cm4_ack_next(IPC_ACK_OK);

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
    ipc_cm4_ack_command(id, IPC_ACK_OK);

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
    cm4_ack_next(IPC_ACK_REJECTED); /* CM4 rejects (busy/alarm/zero move) */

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

    ipc_cm4_ack_command(id, IPC_ACK_OK);
    app_run(); /* ACK OK, not motion -> advances */
    CHECK_EQ(app_get_program_index(), 1);
    CHECK_EQ(app_get_program_count(), 1);

    app_run(); /* sends SPINDLE_STOP */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_SPINDLE_STOP);
    CHECK_EQ(app_get_program_index(), 1);

    ipc_cm4_ack_command(id, IPC_ACK_OK);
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
    ipc_cm4_ack_command(id, IPC_ACK_OK);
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
    ipc_cm4_ack_command(id, IPC_ACK_OK);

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
    cm4_ack_next(IPC_ACK_REJECTED);    /* CM4 rejects */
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
    ipc_cm4_ack_command(id, IPC_ACK_OK);

    /* engine works again after recovery */
    CHECK_EQ(app_add_line("G0 X10;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);
    app_run();
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
}

/*
 * Issue #29: pipelined segment execution. Non-final motion lines advance right
 * after CM4 accept (IPC_ACK_OK) without waiting for the busy cycle; the final
 * buffered line still waits for the busy 1 -> 0 completion; IPC_ACK_BUSY asks
 * CM7 to retry the same line later.
 */
static void pipelined_motion_lines_advance_without_waiting_for_busy(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("G91;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* G91 modal line, no IPC */
    CHECK_EQ(app_get_program_index(), 1);
    CHECK_EQ(app_get_program_count(), 3);

    /* line 1: acked OK while CM4 is busy; not the last line -> advance immediately */
    app_run();
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 128);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    g_ipc_mailbox.status.busy = 1;
    app_run();
    CHECK_EQ(app_get_program_index(), 2);
    CHECK_EQ(app_get_program_count(), 2);
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);

    /* line 2: dispatched while CM4 is still busy (queued on CM4) */
    app_run();
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 256);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    app_run();
    CHECK_EQ(app_get_program_index(), 3);
    CHECK_EQ(app_get_program_count(), 1);

    /* line 3 (last buffered line): waits for the busy cycle before completing */
    app_run();
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 384);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    app_run(); /* ACK OK, last line, busy=1 -> wait for busy 0 */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_index(), 3);
    app_run(); /* still busy */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);

    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_count(), 0);
    CHECK_EQ(app_get_program_index(), 4);
}

static void queue_full_ack_busy_retries_the_same_line(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("G91;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* G91 */
    app_run(); /* line 1 sent */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 128);

    /* CM4 segment queue full -> IPC_ACK_BUSY: no error, line stays pending */
    ipc_cm4_ack_command(id, IPC_ACK_BUSY);
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_index(), 1);
    CHECK_EQ(app_get_program_count(), 2);

    /* no free slot yet: nothing is re-sent */
    g_ipc_mailbox.status.seg_queue_free = 0;
    app_run();
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 0);
    CHECK_EQ(app_get_program_index(), 1);

    /* slot frees up: the same line is dispatched again with the same target */
    g_ipc_mailbox.status.seg_queue_free = 1;
    app_run(); /* retry condition satisfied -> wait cleared */
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 0);
    app_run(); /* line 1 dispatched again */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    CHECK_EQ(com.segment.target_steps[AXIS_X], 128);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    g_ipc_mailbox.status.busy = 1;
    app_run(); /* ACK OK, not last -> advance */
    CHECK_EQ(app_get_program_index(), 2);
    CHECK_EQ(app_get_program_count(), 1);
}

static void spindle_command_is_retried_until_machine_is_idle(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();

    CHECK_EQ(app_add_line("G1 X1000 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("M5;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* line 1 (G1) sent */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    g_ipc_mailbox.status.busy = 1;
    app_run(); /* ACK OK, not last -> advance */
    CHECK_EQ(app_get_program_index(), 1);

    app_run(); /* M5 dispatched while the machine is still busy */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_SPINDLE_STOP);
    /* ordering-sensitive command refused while moving -> retry when idle */
    ipc_cm4_ack_command(id, IPC_ACK_BUSY);
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_index(), 1);

    /* still busy: not re-sent */
    app_run();
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 0);
    CHECK_EQ(app_get_program_index(), 1);

    /* machine drains: M5 is dispatched again and accepted */
    g_ipc_mailbox.status.busy = 0;
    app_run(); /* retry condition satisfied */
    app_run(); /* M5 dispatched again */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_SPINDLE_STOP);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    app_run(); /* ACK OK -> advance -> IDLE */
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_index(), 2);
}

/*
 * Arc validation must use the same modal/position state that program
 * execution will use: live machine position for the first line and the
 * end-of-queued-lines state for lines appended while a program is running.
 */
static void arc_add_validation_tracks_live_and_queued_state(void)
{
    setup();

    /* machine was moved manually to (1000, 0) um */
    g_ipc_mailbox.status.position_um[AXIS_X] = 1000;
    g_ipc_mailbox.status.position_um[AXIS_Y] = 0;
    g_ipc_mailbox.status.position_um[AXIS_Z] = 0;

    /* first buffered line is an arc starting from the live position */
    app_proc_res_t res = app_add_line("G3 X0 Y1000 I-1000 J0 F6000;");
    CHECK_EQ(res.res, APP_RES_OK);
    CHECK_EQ(app_get_program_count(), 1);

    /* streaming refill after RUN: preserve the logical end position/modal */
    setup();
    CHECK_EQ(app_add_line("G90;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X1000 Y0 F6000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    res = app_add_line("G3 X0 Y1000 I-1000 J0 F6000;");
    CHECK_EQ(res.res, APP_RES_OK);

    /* incremental mode and modal feed survive into appended arc validation */
    setup();
    CHECK_EQ(app_add_line("G91;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G1 X1000 Y0 F6000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    res = app_add_line("G3 X-1000 Y1000 I-1000 J0;");
    CHECK_EQ(res.res, APP_RES_OK);
}

static void pause_waits_for_pending_ack_then_holds_and_resumes(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);
    app_run(); /* sends START_SEGMENT, waits ACK */

    CHECK_EQ(g_ipc_mailbox.cmd_pending, 1);
    CHECK_EQ(app_pause_program().res, APP_RES_OK);
    /* ACK of the in-flight command must not be lost to the HOLD command */
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 1);

    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    g_ipc_mailbox.status.busy = 1;

    app_run(); /* consumes ACK, last line -> waits for busy cycle */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    app_run(); /* sends the deferred HOLD */
    CHECK_EQ(app_get_program_state(), APP_PM_PAUSED);
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_HOLD);
    ipc_cm4_ack_command(id, IPC_ACK_OK);

    /* RESUME reaches CM4 and program completes after busy drops */
    CHECK_EQ(app_resume_program().res, APP_RES_OK);
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_RESUME);
    ipc_cm4_ack_command(id, IPC_ACK_OK);

    app_run(); /* busy still 1 */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_count(), 0);
}

static void stop_and_overrides_survive_busy_mailbox(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    /* STOP while an IPC command is still pending is queued, not lost */
    setup();
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);
    app_run();

    CHECK_EQ(app_stop_program().res, APP_RES_OK);
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_count(), 0);
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 1); /* previous command still pending */

    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    app_run(); /* mailbox free -> queued STOP goes to CM4 */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_STOP);
    ipc_cm4_ack_command(id, IPC_ACK_OK);

    /* FOVR during pending ACK is deferred and then delivered */
    setup();
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);
    app_run();

    CHECK_EQ(app_set_feed_override(50).res, APP_RES_OK);
    CHECK_EQ(g_ipc_mailbox.cmd_pending, 1); /* not overwritten */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    g_ipc_mailbox.status.busy = 1;

    app_run(); /* ACK consumed -> busy cycle */
    app_run(); /* deferred FOVR delivered */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_SET_FEED_OVERRIDE);
    CHECK_EQ(com.feed_override.percent, 50);
    ipc_cm4_ack_command(id, IPC_ACK_OK);

    g_ipc_mailbox.status.busy = 0;
    app_run();
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
}

static void failed_add_line_does_not_pollute_validation_state(void)
{
    setup();

    CHECK_EQ(app_add_line("G90;").res, APP_RES_OK);
    CHECK_EQ(app_get_program_count(), 1);

    /* invalid arc carries F9999: rejected, must not leak feed into add_state */
    app_proc_res_t res = app_add_line("G2 X1000 Y500 I500 J0 F9999;");
    CHECK_EQ(res.res, APP_RES_BUILD_ERR);
    CHECK_EQ(res.err, APP_ERR_BUILD);
    CHECK_EQ(app_get_program_count(), 1);

    /* feed was never set by an accepted line, so this must be NO_FEED */
    res = app_add_line("G1 X1000;");
    CHECK_EQ(res.res, APP_RES_BUILD_ERR);
    CHECK_EQ(res.err, APP_ERR_NO_FEED);
    CHECK_EQ(app_get_program_count(), 1);

    CHECK_EQ(app_add_line("G1 X1000 F6000;").res, APP_RES_OK);
    CHECK_EQ(app_get_program_count(), 2);
}

static void program_ending_with_modal_line_waits_for_motion_end(void)
{
    ipc_command_t com;
    uint32_t id = 0;

    setup();
    CHECK_EQ(app_add_line("G1 X100 F1000;").res, APP_RES_OK);
    CHECK_EQ(app_add_line("G90;").res, APP_RES_OK);
    CHECK_EQ(app_run_program().res, APP_RES_OK);

    app_run(); /* sends motion line */
    CHECK_EQ(pop_command(&com, &id), 1);
    CHECK_EQ(com.type, IPC_CMD_START_SEGMENT);
    ipc_cm4_ack_command(id, IPC_ACK_OK);
    g_ipc_mailbox.status.busy = 1;
    app_run(); /* ACK OK, not last line -> advances to G90 */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_count(), 1);

    /* trailing modal line must not report IDLE while the machine is moving */
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);
    CHECK_EQ(app_get_program_count(), 1);
    app_run(); /* busy still 1 */
    CHECK_EQ(app_get_program_state(), APP_PM_RUNNING);

    g_ipc_mailbox.status.busy = 0;
    app_run();
    CHECK_EQ(app_get_program_state(), APP_PM_IDLE);
    CHECK_EQ(app_get_program_count(), 0);
    CHECK_EQ(app_get_program_index(), 2);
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
    RUN_TEST(pipelined_motion_lines_advance_without_waiting_for_busy);
    RUN_TEST(queue_full_ack_busy_retries_the_same_line);
    RUN_TEST(spindle_command_is_retried_until_machine_is_idle);
    RUN_TEST(arc_add_validation_tracks_live_and_queued_state);
    RUN_TEST(pause_waits_for_pending_ack_then_holds_and_resumes);
    RUN_TEST(stop_and_overrides_survive_busy_mailbox);
    RUN_TEST(failed_add_line_does_not_pollute_validation_state);
    RUN_TEST(program_ending_with_modal_line_waits_for_motion_end);

    return test_summary("app_cm7");
}
