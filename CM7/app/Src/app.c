#include "gcode_parser.h"
#include "motion_cmd_builder.h"
#include "machine_state.h"
#include "ipc_cm7.h"
#include "program_manager.h"
#include "logger.h"
#include "config.h"


#include "axis_t.h"

#include <string.h>
#include <stdbool.h>
#include "rt_status.h"
#include "app.h"

static app_t global_app;

#define APP_CTX_VALIDATE 0U
#define APP_CTX_PROGRAM  1U
#define APP_CTX_MANUAL   2U

static app_proc_res_t app_ok(void)
{
    app_proc_res_t out;
    out.res = APP_RES_OK;
    out.err = APP_ERR_NONE;
    out.wait = 0;
    return out;
}

static app_proc_res_t app_make_err(app_res_t res, app_err_t err)
{
    app_proc_res_t out;
    out.res = res;
    out.err = err;
    out.wait = 0;
    return out;
}

static app_proc_res_t app_map_build_error(cmd_build_error_t build_err)
{
    switch (build_err)
    {
        case CMD_B_ERR_NO_FEED:
            return app_make_err(APP_RES_BUILD_ERR, APP_ERR_NO_FEED);
        case CMD_B_ERR_NO_SP:
            return app_make_err(APP_RES_BUILD_ERR, APP_ERR_NO_SP);
        case CMD_B_ERR_UNSUPP:
            return app_make_err(APP_RES_BUILD_ERR, APP_ERR_UNSUPP);
        case CMD_B_ERR_NULL:
            return app_make_err(APP_RES_BUILD_ERR, APP_ERR_NULL);
        default:
            return app_make_err(APP_RES_BUILD_ERR, APP_ERR_BUILD);
    }
}

static void app_clear_wait(void)
{
    global_app.wait_phase = APP_WAIT_NONE;
    global_app.wait_cmd_id = 0U;
    global_app.wait_is_motion = 0U;
    global_app.wait_needs_busy = 0U;
    global_app.wait_is_last_line = 0U;
    global_app.wait_needs_idle = 0U;
    global_app.wait_is_arc = 0U;
}

static void app_clear_arc(void)
{
    global_app.arc_active = 0U;
    global_app.arc_next_segment = 0U;
    global_app.arc_context = 0U;
}

static void app_set_pending_ctrl(app_pending_ctrl_t ctrl)
{
    global_app.pending_ctrl = ctrl;
}

/*
 * Service deferred control/override commands. Called at the start of
 * app_run() so a control command arriving while an IPC command is in flight
 * waits for the ACK instead of overwriting the mailbox or corrupting state.
 * Returns non-zero when app_run() must stop for this cycle.
 */
static uint8_t app_process_pending_ipc(void)
{
    if (global_app.pending_ctrl == APP_CTRL_STOP)
    {
        ipc_command_t cmd = ipc_command_t_default();
        cmd.type = IPC_CMD_STOP;
        if (ipc_cm7_send_command(&cmd))
        {
            app_set_pending_ctrl(APP_CTRL_NONE);
        }
        return 1U;
    }

    if (global_app.pending_ctrl == APP_CTRL_HOLD)
    {
        ipc_command_t cmd = ipc_command_t_default();

        /* let an in-flight ACK finish first (it must not be overwritten) */
        if (global_app.wait_phase == APP_WAIT_ACK)
        {
            return 0U;
        }
        if (pm_get_state() != APP_PM_RUNNING)
        {
            app_set_pending_ctrl(APP_CTRL_NONE);
            return 0U;
        }
        cmd.type = IPC_CMD_HOLD;
        if (ipc_cm7_send_command(&cmd))
        {
            app_set_pending_ctrl(APP_CTRL_NONE);
            (void)pm_pause();
        }
        return 1U;
    }

    if (global_app.pending_ctrl == APP_CTRL_RESUME)
    {
        ipc_command_t cmd = ipc_command_t_default();
        cmd.type = IPC_CMD_RESUME;
        if (ipc_cm7_send_command(&cmd))
        {
            app_set_pending_ctrl(APP_CTRL_NONE);
            (void)pm_resume();
        }
        return 1U;
    }

    /* overrides are also deferred while an ACK is pending */
    if (global_app.wait_phase == APP_WAIT_ACK)
    {
        return 0U;
    }
    if (global_app.pending_feed_override_valid != 0U)
    {
        ipc_command_t cmd = ipc_command_t_default();
        cmd.type = IPC_CMD_SET_FEED_OVERRIDE;
        cmd.feed_override.percent = global_app.pending_feed_override;
        if (ipc_cm7_send_command(&cmd))
        {
            global_app.pending_feed_override_valid = 0U;
        }
        return 1U;
    }
    if (global_app.pending_spindle_override_valid != 0U)
    {
        ipc_command_t cmd = ipc_command_t_default();
        cmd.type = IPC_CMD_SET_SPINDLE_OVERRIDE;
        cmd.spindle_override.percent = global_app.pending_spindle_override;
        if (ipc_cm7_send_command(&cmd))
        {
            global_app.pending_spindle_override_valid = 0U;
        }
        return 1U;
    }

    return 0U;
}

static void app_sync_add_state_live(void)
{
    rt_status_t snapshot;

    m_state_init(&global_app.add_state);
    if (ipc_cm7_read_status(&snapshot))
    {
        m_state_set_pos(&global_app.add_state,
                        snapshot.position_um[AXIS_X],
                        snapshot.position_um[AXIS_Y],
                        snapshot.position_um[AXIS_Z]);
    }
}

static void app_set_wait_from_last(void)
{
    global_app.wait_cmd_id = global_app.last_cmd_id;
    global_app.wait_is_motion = global_app.last_cmd_is_motion;
    global_app.wait_needs_busy = global_app.last_cmd_needs_busy;
    global_app.wait_needs_idle = global_app.last_cmd_needs_idle;
    global_app.wait_is_last_line = global_app.last_cmd_is_last_line;
    global_app.wait_is_arc = global_app.last_cmd_is_arc;
    global_app.wait_state_before = global_app.last_cmd_state_before;
    global_app.wait_phase = APP_WAIT_ACK;
}

static app_proc_res_t app_issue_arc_segment(void)
{
    ipc_command_t cmd = ipc_command_t_default();

    if (!global_app.arc_active ||
        global_app.arc_next_segment >= global_app.arc_plan.count)
    {
        return app_make_err(APP_RES_STATE_ERR, APP_ERR_STATE);
    }

    cmd.type = IPC_CMD_START_SEGMENT;
    cmd.segment = global_app.arc_plan.segments[global_app.arc_next_segment];

    if (!ipc_cm7_send_command(&cmd))
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

    global_app.last_cmd_id = ipc_cm7_get_last_cmd_id();
    global_app.last_cmd_is_motion = 1U;
    global_app.last_cmd_is_arc = 1U;
    global_app.last_cmd_needs_busy = 0U;
    global_app.last_cmd_needs_idle = 0U;
    global_app.arc_next_segment++;

    global_app.last_cmd_is_last_line =
        (global_app.arc_context == APP_CTX_PROGRAM &&
         global_app.arc_next_segment >= global_app.arc_plan.count &&
         pm_get_count() == 1U) ? 1U : 0U;

    app_proc_res_t out = app_ok();
    out.wait = 1U;
    return out;
}

static app_proc_res_t app_process_line_with_state(const char *line,
                                                  m_state_t *state,
                                                  uint8_t sync_live_position,
                                                  uint8_t context)
{
    if (line == 0 || state == 0)
    {
        return app_make_err(APP_RES_BUILD_ERR, APP_ERR_NULL);
    }

    if (context == APP_CTX_MANUAL &&
        state == &global_app.cm7_state &&
        global_app.arc_active != 0U)
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

    if (sync_live_position != 0U && state == &global_app.cm7_state)
    {
        rt_status_t snapshot;

        if (ipc_cm7_read_status(&snapshot))
        {
            m_state_set_pos(state,
                            snapshot.position_um[AXIS_X],
                            snapshot.position_um[AXIS_Y],
                            snapshot.position_um[AXIS_Z]);
        }
    }

    memset(&global_app.parsed_cmd, 0, sizeof(global_app.parsed_cmd));

    if (parse_line(line, &global_app.parsed_cmd) != PARSE_OK)
    {
        return app_make_err(APP_RES_PARSE_ERR, APP_ERR_PARSE);
    }

    cmd_build_error_t build_err = CMD_B_ERR_NONE;
    global_app.ipc_cmd = ipc_command_t_default();
    global_app.last_cmd_state_before = *state;
    global_app.last_cmd_is_arc = 0U;

    const uint8_t is_arc_line =
        (global_app.parsed_cmd.has_motion_code &&
         (global_app.parsed_cmd.motion_code == G_MOTION_G2 ||
          global_app.parsed_cmd.motion_code == G_MOTION_G3)) ? 1U : 0U;

    if (is_arc_line != 0U)
    {
        gcode_arc_plan_t *plan =
            (context == APP_CTX_VALIDATE || state == &global_app.add_state)
                ? &global_app.arc_scratch
                : &global_app.arc_plan;

        cmd_build_result_t arc_res = motion_cmd_build_arc(
            &global_app.parsed_cmd,
            state,
            plan,
            &build_err
        );

        if (arc_res == CMD_BUILD_ERR)
        {
            /* validation/execution state must not be polluted by a rejected line */
            *state = global_app.last_cmd_state_before;
            return app_map_build_error(build_err);
        }

        app_proc_res_t out = app_ok();

        if (arc_res == CMD_WITH_IPC && state == &global_app.cm7_state)
        {
            if (context == APP_CTX_MANUAL && global_app.arc_active != 0U)
            {
                return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
            }

            global_app.arc_active = 1U;
            global_app.arc_next_segment = 0U;
            global_app.arc_context = context;

            app_proc_res_t issue = app_issue_arc_segment();
            if (issue.res != APP_RES_OK)
            {
                app_clear_arc();
                return issue;
            }

            if (context == APP_CTX_MANUAL)
            {
                app_set_wait_from_last();
            }
            out.wait = 1U;
        }

        return out;
    }

    cmd_build_result_t build_res = motion_cmd_build(
        &global_app.parsed_cmd,
        state,
        &global_app.ipc_cmd,
        &build_err
    );

    if (build_res == CMD_BUILD_ERR)
    {
        /* e.g. rejected G28/feed line: keep modal state unchanged */
        *state = global_app.last_cmd_state_before;
        return app_map_build_error(build_err);
    }

    app_proc_res_t out = app_ok();

    if (build_res == CMD_WITH_IPC && state == &global_app.cm7_state)
    {
        if (!ipc_cm7_send_command(&global_app.ipc_cmd))
        {
            return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
        }

        global_app.last_cmd_id = ipc_cm7_get_last_cmd_id();
        global_app.last_cmd_is_motion =
            (global_app.ipc_cmd.type == IPC_CMD_START_SEGMENT) ? 1U : 0U;
        global_app.last_cmd_needs_busy =
            (global_app.ipc_cmd.type == IPC_CMD_HOME) ? 1U : 0U;
        global_app.last_cmd_needs_idle =
            (global_app.ipc_cmd.type == IPC_CMD_HOME ||
             global_app.ipc_cmd.type == IPC_CMD_SPINDLE_SET ||
             global_app.ipc_cmd.type == IPC_CMD_SPINDLE_STOP) ? 1U : 0U;
        global_app.last_cmd_is_last_line = (pm_get_count() == 1U) ? 1U : 0U;

        /* every IPC command waits for CM4 acknowledgement before advancing */
        out.wait = 1;
    }

    return out;
}

static app_proc_res_t app_validate_add_line(const char *line)
{
    return app_process_line_with_state(line, &global_app.add_state, 0U, APP_CTX_VALIDATE);
}

/* buffered program lines: positions are tracked logically (pipelined planning),
   the live machine position lags behind the segment queue */
static app_proc_res_t app_process_program_line(const char *line)
{
    return app_process_line_with_state(line, &global_app.cm7_state, 0U, APP_CTX_PROGRAM);
}

void app_init(void)
{
    global_app = app_t_default();

    m_state_init(&global_app.cm7_state);
    m_state_init(&global_app.add_state);
    ipc_cm7_init();
    pm_init();
    logger_init();
}

app_proc_res_t app_process_line(const char *line)
{
    /* manual GC line: anchor the modal position on the live machine position */
    return app_process_line_with_state(line, &global_app.cm7_state, 1U, APP_CTX_MANUAL);
}

app_proc_res_t app_add_line(const char *line)
{
    /* The first line of a new program starts from the live machine position
       (and the same default modal state that RUN will use). */
    if (pm_get_state() == APP_PM_IDLE && pm_get_count() == 0U)
    {
        app_sync_add_state_live();
    }

    app_proc_res_t res = pm_add_line(line, app_validate_add_line);

    logger_printf("[CM7][app_add_line] line=%s res=%u err=%u count=%u\r\n",
                  (line ? line : "NULL"),
                  (unsigned)res.res,
                  (unsigned)res.err,
                  (unsigned)pm_get_count());

    return res;
}

app_proc_res_t app_clear_program(void)
{
    app_proc_res_t res = pm_clear();

    if (res.res == APP_RES_OK)
    {
        m_state_init(&global_app.cm7_state);
        m_state_init(&global_app.add_state);

        app_clear_wait();
        app_clear_arc();
        global_app.program_end_pending = 0;
    }

    logger_printf("[CM7][app_clear_program] res=%u err=%u\r\n",
                  (unsigned)res.res,
                  (unsigned)res.err);

    return res;
}

app_proc_res_t app_run_program(void)
{
    app_proc_res_t res = pm_run();

    if (res.res == APP_RES_OK)
    {
        m_state_init(&global_app.cm7_state);
        /* add_state is intentionally preserved: lines appended while the
           program runs are validated against the state after the queued
           lines (position, G90/G91 modal, feed). */

        rt_status_t snapshot;

        if (ipc_cm7_read_status(&snapshot))
        {
            m_state_set_pos(&global_app.cm7_state,
                            snapshot.position_um[AXIS_X],
                            snapshot.position_um[AXIS_Y],
                            snapshot.position_um[AXIS_Z]);
        }

        app_clear_wait();
        app_clear_arc();
        global_app.program_end_pending = 0;
    }

    logger_printf("[CM7][app_run_program] res=%u err=%u count=%u\r\n",
                  (unsigned)res.res,
                  (unsigned)res.err,
                  (unsigned)pm_get_count());

    return res;
}

app_proc_res_t app_pause_program(void)
{
    app_proc_res_t pm_res;

    if (pm_get_state() != APP_PM_RUNNING)
    {
        return app_make_err(APP_RES_STATE_ERR, APP_ERR_STATE);
    }
    if (global_app.pending_ctrl == APP_CTRL_HOLD)
    {
        return app_ok();
    }

    /* never overwrite an in-flight IPC command / pending ACK */
    if (global_app.wait_phase != APP_WAIT_ACK &&
        global_app.pending_ctrl == APP_CTRL_NONE)
    {
        ipc_command_t hold_cmd = ipc_command_t_default();
        hold_cmd.type = IPC_CMD_HOLD;

        if (ipc_cm7_send_command(&hold_cmd))
        {
            pm_res = pm_pause();
            logger_printf("[CM7][app_pause_program] wait_phase=%u end_pending=%u\r\n",
                          (unsigned)global_app.wait_phase,
                          (unsigned)global_app.program_end_pending);
            return pm_res;
        }
    }

    app_set_pending_ctrl(APP_CTRL_HOLD);
    logger_printf("[CM7][app_pause_program] deferred hold\r\n");
    return app_ok();
}

app_proc_res_t app_resume_program(void)
{
    if (pm_get_state() != APP_PM_PAUSED)
    {
        return app_make_err(APP_RES_STATE_ERR, APP_ERR_STATE);
    }
    if (global_app.pending_ctrl == APP_CTRL_RESUME)
    {
        return app_ok();
    }

    if (global_app.pending_ctrl == APP_CTRL_NONE)
    {
        ipc_command_t resume_cmd = ipc_command_t_default();
        resume_cmd.type = IPC_CMD_RESUME;

        if (ipc_cm7_send_command(&resume_cmd))
        {
            return pm_resume();
        }
    }

    app_set_pending_ctrl(APP_CTRL_RESUME);
    logger_printf("[CM7][app_resume_program] deferred resume\r\n");
    return app_ok();
}

app_proc_res_t app_stop_program(void)
{
    ipc_command_t stop_cmd = ipc_command_t_default();
    stop_cmd.type = IPC_CMD_STOP;

    if (!ipc_cm7_send_command(&stop_cmd))
    {
        /* mailbox busy: STOP is queued and sent as soon as the CM4 pops the
           in-flight command; local state is reset immediately */
        app_set_pending_ctrl(APP_CTRL_STOP);
    }
    else
    {
        app_set_pending_ctrl(APP_CTRL_NONE);
    }

    app_clear_wait();
    app_clear_arc();
    global_app.program_end_pending = 0;

    app_proc_res_t pm_res = pm_stop();

    if (pm_res.res == APP_RES_OK)
    {
        m_state_init(&global_app.cm7_state);
        m_state_init(&global_app.add_state);
    }

    logger_printf("[CM7][app_stop_program] res=%u err=%u\r\n",
                  (unsigned)pm_res.res,
                  (unsigned)pm_res.err);

    return pm_res;
}

app_proc_res_t app_set_feed_override(uint16_t percent)
{
    if (percent < FEED_OVERRIDE_MIN) { percent = FEED_OVERRIDE_MIN; }
    if (percent > FEED_OVERRIDE_MAX) { percent = FEED_OVERRIDE_MAX; }

    if (global_app.pending_feed_override_valid == 0U &&
        global_app.wait_phase != APP_WAIT_ACK &&
        global_app.pending_ctrl == APP_CTRL_NONE)
    {
        ipc_command_t cmd = ipc_command_t_default();
        cmd.type = IPC_CMD_SET_FEED_OVERRIDE;
        cmd.feed_override.percent = percent;

        if (ipc_cm7_send_command(&cmd))
        {
            return app_ok();
        }
    }

    global_app.pending_feed_override = percent;
    global_app.pending_feed_override_valid = 1U;
    return app_ok();
}

app_proc_res_t app_set_spindle_override(uint16_t percent)
{
    if (percent < SPINDLE_OVERRIDE_MIN) { percent = SPINDLE_OVERRIDE_MIN; }
    if (percent > SPINDLE_OVERRIDE_MAX) { percent = SPINDLE_OVERRIDE_MAX; }

    if (global_app.pending_spindle_override_valid == 0U &&
        global_app.wait_phase != APP_WAIT_ACK &&
        global_app.pending_ctrl == APP_CTRL_NONE)
    {
        ipc_command_t cmd = ipc_command_t_default();
        cmd.type = IPC_CMD_SET_SPINDLE_OVERRIDE;
        cmd.spindle_override.percent = percent;

        if (ipc_cm7_send_command(&cmd))
        {
            return app_ok();
        }
    }

    global_app.pending_spindle_override = percent;
    global_app.pending_spindle_override_valid = 1U;
    return app_ok();
}

app_pm_state_t app_get_program_state(void)
{
    return pm_get_state();
}

uint16_t app_get_program_count(void)
{
    return pm_get_count();
}

uint32_t app_get_program_index(void)
{
    return pm_get_index();
}

uint16_t app_get_program_free(void)
{
    return pm_get_free();
}

void app_run(void)
{
    const char *line;
    app_proc_res_t res;
    rt_status_t snapshot;
    const rt_status_t *st = &snapshot;
    uint8_t manual_arc_active;

    if (!ipc_cm7_read_status(&snapshot))
    {
        return;
    }

    if (app_process_pending_ipc() != 0U)
    {
        return;
    }

    /* Issue #12: safety fault in CM4 aborts the running program (STOP/CLEAR
       resets the program state after the fault is released). */
    if (snapshot.estop || snapshot.alarm)
    {
        app_clear_wait();
        app_clear_arc();
        global_app.program_end_pending = 0;
        if (pm_get_state() == APP_PM_RUNNING)
        {
            pm_set_error();
        }
        return;
    }

    manual_arc_active =
        (global_app.arc_active != 0U &&
         global_app.arc_context == APP_CTX_MANUAL) ? 1U : 0U;

    if (pm_get_state() != APP_PM_RUNNING && manual_arc_active == 0U)
    {
        return;
    }

    if (global_app.wait_phase != APP_WAIT_NONE)
    {
        if (global_app.wait_phase == APP_WAIT_ACK)
        {
            uint8_t ack_result = IPC_ACK_REJECTED;

            if (!ipc_cm7_poll_ack(global_app.wait_cmd_id, &ack_result))
            {
                return;
            }

            if (ack_result == IPC_ACK_BUSY)
            {
                if (global_app.wait_is_arc != 0U)
                {
                    /* retry the same arc chord; modal state was updated once */
                    if (global_app.arc_next_segment > 0U)
                    {
                        global_app.arc_next_segment--;
                    }
                    global_app.wait_phase = APP_WAIT_RETRY;
                    return;
                }

                /* CM4 cannot accept now (segment queue full / ordering): undo the
                   tentative modal build and retry the same line later */
                global_app.cm7_state = global_app.wait_state_before;
                global_app.wait_phase = APP_WAIT_RETRY;
                return;
            }

            if (ack_result != IPC_ACK_OK)
            {
                const uint8_t was_program =
                    (pm_get_state() == APP_PM_RUNNING) ? 1U : 0U;
                app_clear_wait();
                app_clear_arc();
                global_app.program_end_pending = 0;
                if (was_program != 0U)
                {
                    pm_set_error();
                }
                return;
            }

            if (global_app.wait_is_arc != 0U)
            {
                const uint8_t arc_context = global_app.arc_context;
                const uint8_t more_segments =
                    (global_app.arc_active != 0U &&
                     global_app.arc_next_segment < global_app.arc_plan.count) ? 1U : 0U;

                if (more_segments != 0U)
                {
                    app_clear_wait();
                    if (global_app.pending_ctrl == APP_CTRL_HOLD)
                    {
                        /* pause requested: keep the plan, the next chord will
                           be issued after RESUME */
                        return;
                    }
                    res = app_issue_arc_segment();
                    if (res.res != APP_RES_OK)
                    {
                        app_clear_arc();
                        app_clear_wait();
                        if (arc_context == APP_CTX_PROGRAM)
                        {
                            global_app.program_end_pending = 0;
                            pm_set_error();
                        }
                        return;
                    }
                    app_set_wait_from_last();
                    return;
                }

                app_clear_arc();
                if (arc_context == APP_CTX_MANUAL)
                {
                    app_clear_wait();
                    return;
                }
                /* program arc finished: fall through to busy/advance handling */
            }

            const bool needs_busy_cycle =
                (global_app.wait_is_motion && global_app.wait_is_last_line) ||
                global_app.wait_needs_busy;

            if (needs_busy_cycle)
            {
                /* busy may already be visible in the same status snapshot */
                global_app.wait_phase = st->busy ? APP_WAIT_BUSY_OFF : APP_WAIT_BUSY_ON;
                return;
            }

            /* pipelined dispatch: non-final motion lines advance immediately */
            app_clear_wait();
            pm_advance();
            return;
        }

        if (global_app.wait_phase == APP_WAIT_RETRY)
        {
            const int ready = global_app.wait_needs_idle
                                  ? (!st->busy)
                                  : (st->seg_queue_free > 0U);

            if (!ready)
            {
                return;
            }

            /* clear the retry phase: the next app_run() re-executes the same line */
            app_clear_wait();
            return;
        }

        if (global_app.wait_phase == APP_WAIT_BUSY_ON)
        {
            if (!st->busy)
            {
                return;
            }

            global_app.wait_phase = APP_WAIT_BUSY_OFF;
            return;
        }

        /* APP_WAIT_BUSY_OFF */
        if (st->busy)
        {
            return;
        }

        app_clear_wait();
        pm_advance();
        return;
    }

    /* dispatch the next chord of an active arc (retry after BUSY or manual GC) */
    if (global_app.arc_active != 0U)
    {
        const uint8_t arc_context = global_app.arc_context;
        res = app_issue_arc_segment();
        if (res.res != APP_RES_OK)
        {
            app_clear_arc();
            app_clear_wait();
            if (arc_context == APP_CTX_PROGRAM)
            {
                global_app.program_end_pending = 0;
                pm_set_error();
            }
            return;
        }
        app_set_wait_from_last();
        return;
    }

    if (pm_get_state() != APP_PM_RUNNING)
    {
        return;
    }

    if (global_app.program_end_pending)
    {
        if (st->busy)
        {
            return;
        }

        global_app.program_end_pending = 0;
        pm_advance();
        return;
    }

    line = pm_get_current_line();

    if (line == 0)
    {
        global_app.program_end_pending = 1;
        return;
    }

    res = app_process_program_line(line);

    if (res.res != APP_RES_OK)
    {
        app_clear_wait();
        app_clear_arc();
        global_app.program_end_pending = 0;
        pm_set_error();
        return;
    }

    if (res.wait)
    {
        app_set_wait_from_last();
    }
    else if (pm_get_count() == 1U && st->busy)
    {
        /* Last buffered line is modal (G90/G91/F...): keep the program
           RUNNING until queued motion finishes, otherwise STATUS would report
           IDLE while the machine is still moving. The modal line has already
           been applied; consume it when busy drops in program_end_pending. */
        global_app.program_end_pending = 1;
    }
    else
    {
        pm_advance();

        if (pm_get_current_line() == 0)
        {
            global_app.program_end_pending = 1;
        }
    }
}