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

static void app_clear_wait(void)
{
    global_app.wait_phase = APP_WAIT_NONE;
    global_app.wait_cmd_id = 0U;
    global_app.wait_is_motion = 0U;
    global_app.wait_needs_busy = 0U;
    global_app.wait_is_last_line = 0U;
    global_app.wait_needs_idle = 0U;
}

static app_proc_res_t app_process_line_with_state(const char *line, m_state_t *state, uint8_t sync_live_position)
{
    if (line == 0 || state == 0)
    {
        return app_make_err(APP_RES_BUILD_ERR, APP_ERR_NULL);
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

    cmd_build_result_t build_res = motion_cmd_build(
        &global_app.parsed_cmd,
        state,
        &global_app.ipc_cmd,
        &build_err
    );

    if (build_res == CMD_BUILD_ERR)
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
    return app_process_line_with_state(line, &global_app.add_state, 0U);
}

/* buffered program lines: positions are tracked logically (pipelined planning),
   the live machine position lags behind the segment queue */
static app_proc_res_t app_process_program_line(const char *line)
{
    return app_process_line_with_state(line, &global_app.cm7_state, 0U);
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
    return app_process_line_with_state(line, &global_app.cm7_state, 1U);
}

app_proc_res_t app_add_line(const char *line)
{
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
        m_state_init(&global_app.add_state);

        rt_status_t snapshot;

        if (ipc_cm7_read_status(&snapshot))
        {
            m_state_set_pos(&global_app.cm7_state,
                            snapshot.position_um[AXIS_X],
                            snapshot.position_um[AXIS_Y],
                            snapshot.position_um[AXIS_Z]);

            m_state_set_pos(&global_app.add_state,
                            snapshot.position_um[AXIS_X],
                            snapshot.position_um[AXIS_Y],
                            snapshot.position_um[AXIS_Z]);
        }

        app_clear_wait();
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
    app_proc_res_t pm_res = pm_pause();
    if (pm_res.res != APP_RES_OK)
    {
        return pm_res;
    }

    ipc_command_t hold_cmd = ipc_command_t_default();
    hold_cmd.type = IPC_CMD_HOLD;

    if (!ipc_cm7_send_command(&hold_cmd))
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

    logger_printf("[CM7][app_pause_program] wait_phase=%u end_pending=%u\r\n",
                  (unsigned)global_app.wait_phase,
                  (unsigned)global_app.program_end_pending);

    return pm_res;
}

app_proc_res_t app_resume_program(void)
{
    app_proc_res_t pm_res = pm_resume();
    if (pm_res.res != APP_RES_OK)
    {
        return pm_res;
    }

    ipc_command_t resume_cmd = ipc_command_t_default();
    resume_cmd.type = IPC_CMD_RESUME;

    if (!ipc_cm7_send_command(&resume_cmd))
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

    logger_printf("[CM7][app_resume_program] wait_phase=%u end_pending=%u\r\n",
                  (unsigned)global_app.wait_phase,
                  (unsigned)global_app.program_end_pending);

    return pm_res;
}

app_proc_res_t app_stop_program(void)
{
    ipc_command_t stop_cmd = ipc_command_t_default();
    stop_cmd.type = IPC_CMD_STOP;

    if (!ipc_cm7_send_command(&stop_cmd))
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

    app_clear_wait();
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

    ipc_command_t cmd = ipc_command_t_default();
    cmd.type = IPC_CMD_SET_FEED_OVERRIDE;
    cmd.feed_override.percent = percent;

    if (!ipc_cm7_send_command(&cmd))
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

    return app_ok();
}

app_proc_res_t app_set_spindle_override(uint16_t percent)
{
    if (percent < SPINDLE_OVERRIDE_MIN) { percent = SPINDLE_OVERRIDE_MIN; }
    if (percent > SPINDLE_OVERRIDE_MAX) { percent = SPINDLE_OVERRIDE_MAX; }

    ipc_command_t cmd = ipc_command_t_default();
    cmd.type = IPC_CMD_SET_SPINDLE_OVERRIDE;
    cmd.spindle_override.percent = percent;

    if (!ipc_cm7_send_command(&cmd))
    {
        return app_make_err(APP_RES_IPC_ERR, APP_ERR_IPC);
    }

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

    if (pm_get_state() != APP_PM_RUNNING)
    {
        return;
    }

    if (!ipc_cm7_read_status(&snapshot))
    {
        return;
    }

    /* Issue #12: safety fault in CM4 aborts the running program (STOP/CLEAR
       resets the program state after the fault is released). */
    if (snapshot.estop || snapshot.alarm)
    {
        app_clear_wait();
        global_app.program_end_pending = 0;
        pm_set_error();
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
                /* CM4 cannot accept now (segment queue full / ordering): undo the
                   tentative modal build and retry the same line later */
                global_app.cm7_state = global_app.wait_state_before;
                global_app.wait_phase = APP_WAIT_RETRY;
                return;
            }

            if (ack_result != IPC_ACK_OK)
            {
                app_clear_wait();
                global_app.program_end_pending = 0;
                pm_set_error();
                return;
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
        global_app.program_end_pending = 0;
        pm_set_error();
        return;
    }

    if (res.wait)
    {
        global_app.wait_cmd_id = global_app.last_cmd_id;
        global_app.wait_is_motion = global_app.last_cmd_is_motion;
        global_app.wait_needs_busy = global_app.last_cmd_needs_busy;
        global_app.wait_needs_idle = global_app.last_cmd_needs_idle;
        global_app.wait_is_last_line = global_app.last_cmd_is_last_line;
        global_app.wait_state_before = global_app.last_cmd_state_before;
        global_app.wait_phase = APP_WAIT_ACK;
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
