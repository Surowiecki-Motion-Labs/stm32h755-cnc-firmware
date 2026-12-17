#include "test_util.h"
#include "program_manager.h"

#include <string.h>

static app_proc_res_t validator_ok(const char *line)
{
    app_proc_res_t out = { APP_RES_OK, APP_ERR_NONE, 0 };
    (void)line;
    return out;
}

static app_proc_res_t validator_reject(const char *line)
{
    app_proc_res_t out = { APP_RES_PARSE_ERR, APP_ERR_PARSE, 0 };
    (void)line;
    return out;
}

static void fresh_manager_is_empty_and_idle(void)
{
    pm_init();

    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
    CHECK_EQ(pm_get_free(), PM_MAX_LINES);
    CHECK_EQ(pm_get_index(), 0);
    CHECK(pm_get_current_line() == 0);
}

static void add_and_execute_single_line(void)
{
    pm_init();

    CHECK_EQ(pm_add_line("G1 X100 F100;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_get_count(), 1);
    CHECK_EQ(pm_get_free(), PM_MAX_LINES - 1);
    CHECK(pm_get_current_line() == 0); /* not running yet */

    CHECK_EQ(pm_run().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_RUNNING);
    CHECK(pm_get_current_line() != 0);
    CHECK(strcmp(pm_get_current_line(), "G1 X100 F100;") == 0);

    pm_advance();
    CHECK_EQ(pm_get_count(), 0);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_index(), 1);
    CHECK(pm_get_current_line() == 0);
}

static void buffer_capacity_is_enforced(void)
{
    char line[PM_LINE_LEN];
    int i;

    pm_init();

    for (i = 0; i < (int)PM_MAX_LINES; i++)
    {
        snprintf(line, sizeof(line), "G1 X%d F100;", i);
        CHECK_EQ(pm_add_line(line, validator_ok).res, APP_RES_OK);
    }

    CHECK_EQ(pm_get_count(), PM_MAX_LINES);
    CHECK_EQ(pm_get_free(), 0);

    app_proc_res_t res = pm_add_line("G1 X1 F100;", validator_ok);
    CHECK_EQ(res.res, APP_RES_FULL_ERR);
    CHECK_EQ(res.err, APP_ERR_FULL);
    CHECK_EQ(pm_get_count(), PM_MAX_LINES);
}

static void validator_errors_are_propagated(void)
{
    pm_init();

    app_proc_res_t res = pm_add_line("bad;", validator_reject);
    CHECK_EQ(res.res, APP_RES_PARSE_ERR);
    CHECK_EQ(res.err, APP_ERR_PARSE);
    CHECK_EQ(pm_get_count(), 0);
}

static void invalid_line_arguments_are_rejected(void)
{
    char long_line[PM_LINE_LEN + 4];

    pm_init();

    app_proc_res_t res = pm_add_line(0, validator_ok);
    CHECK_EQ(res.res, APP_RES_BUILD_ERR);
    CHECK_EQ(res.err, APP_ERR_NULL);

    res = pm_add_line("G1 X1 F100;", 0);
    CHECK_EQ(res.res, APP_RES_BUILD_ERR);
    CHECK_EQ(res.err, APP_ERR_NULL);

    res = pm_add_line("", validator_ok);
    CHECK_EQ(res.res, APP_RES_BUILD_ERR);

    memset(long_line, 'A', sizeof(long_line) - 1);
    long_line[sizeof(long_line) - 1] = '\0';
    res = pm_add_line(long_line, validator_ok);
    CHECK_EQ(res.res, APP_RES_BUILD_ERR);
    CHECK_EQ(pm_get_count(), 0);
}

static void state_transitions_are_guarded(void)
{
    pm_init();

    /* nothing to run yet */
    CHECK_EQ(pm_run().res, APP_RES_STATE_ERR);
    CHECK_EQ(pm_pause().res, APP_RES_STATE_ERR);
    CHECK_EQ(pm_resume().res, APP_RES_STATE_ERR);

    /* STOP is always allowed, even when idle */
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);

    CHECK_EQ(pm_add_line("G0 X0;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);

    /* cannot clear or run while running */
    CHECK_EQ(pm_clear().res, APP_RES_STATE_ERR);
    CHECK_EQ(pm_run().res, APP_RES_STATE_ERR);
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
    CHECK_EQ(pm_get_index(), 0);
}

static void pause_resume_and_stop_keep_state_consistent(void)
{
    pm_init();

    CHECK_EQ(pm_add_line("line1;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_add_line("line2;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_add_line("line3;", validator_ok).res, APP_RES_OK);

    CHECK_EQ(pm_run().res, APP_RES_OK);
    pm_advance();
    CHECK_EQ(pm_get_count(), 2);
    CHECK_EQ(pm_get_index(), 1);

    CHECK_EQ(pm_pause().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_PAUSED);
    CHECK_EQ(pm_run().res, APP_RES_STATE_ERR);

    CHECK_EQ(pm_resume().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_RUNNING);

    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
    CHECK_EQ(pm_get_index(), 0);
}

static void error_state_requires_clear(void)
{
    pm_init();

    CHECK_EQ(pm_add_line("line1;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);
    pm_set_error();
    CHECK_EQ(pm_get_state(), APP_PM_ERROR);

    CHECK_EQ(pm_run().res, APP_RES_STATE_ERR);
    CHECK_EQ(pm_pause().res, APP_RES_STATE_ERR);
    CHECK_EQ(pm_resume().res, APP_RES_STATE_ERR);

    /* issue #9: ERROR can be left with CLEAR ... */
    CHECK_EQ(pm_clear().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
}

static void error_state_is_left_by_stop_and_rejects_add(void)
{
    pm_init();

    CHECK_EQ(pm_add_line("line1;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_add_line("line2;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);
    pm_set_error();
    CHECK_EQ(pm_get_state(), APP_PM_ERROR);

    /* new lines cannot be appended while the program is in ERROR */
    app_proc_res_t add_res = pm_add_line("line3;", validator_ok);
    CHECK_EQ(add_res.res, APP_RES_STATE_ERR);
    CHECK_EQ(add_res.err, APP_ERR_STATE);
    CHECK_EQ(pm_get_count(), 2);

    /* ... but STOP aborts the failed program and returns to IDLE */
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
    CHECK_EQ(pm_get_index(), 0);

    /* and the manager is usable again */
    CHECK_EQ(pm_add_line("fresh;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);
    CHECK(strcmp(pm_get_current_line(), "fresh;") == 0);
}

static void stop_is_allowed_in_every_state(void)
{
    pm_init();

    /* IDLE: reset even when empty */
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);

    /* IDLE with buffered lines: STOP clears the buffer */
    CHECK_EQ(pm_add_line("line1;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_add_line("line2;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
    CHECK_EQ(pm_get_index(), 0);

    /* RUNNING */
    CHECK_EQ(pm_add_line("line1;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);

    /* PAUSED */
    CHECK_EQ(pm_add_line("line1;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);
    CHECK_EQ(pm_pause().res, APP_RES_OK);
    CHECK_EQ(pm_stop().res, APP_RES_OK);
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_count(), 0);
}

static void ring_buffer_wraps_around(void)
{
    char line[PM_LINE_LEN];
    int i;

    pm_init();

    /* fill, run and consume all lines to move the read/write pointers */
    for (i = 0; i < (int)PM_MAX_LINES; i++)
    {
        snprintf(line, sizeof(line), "G0 X%d F100;", i);
        CHECK_EQ(pm_add_line(line, validator_ok).res, APP_RES_OK);
    }
    CHECK_EQ(pm_run().res, APP_RES_OK);
    for (i = 0; i < (int)PM_MAX_LINES; i++)
    {
        pm_advance();
    }
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_index(), PM_MAX_LINES);

    /* new lines are appended and executed in order */
    CHECK_EQ(pm_add_line("first;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_add_line("second;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);
    CHECK(strcmp(pm_get_current_line(), "first;") == 0);
    pm_advance();
    CHECK(strcmp(pm_get_current_line(), "second;") == 0);
    pm_advance();
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
    CHECK_EQ(pm_get_index(), PM_MAX_LINES + 2);
}

static void lines_can_be_appended_while_running(void)
{
    pm_init();

    CHECK_EQ(pm_add_line("first;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_run().res, APP_RES_OK);

    /* streaming refill while the program is executing */
    CHECK_EQ(pm_add_line("second;", validator_ok).res, APP_RES_OK);
    CHECK_EQ(pm_get_count(), 2);

    pm_advance();
    CHECK(strcmp(pm_get_current_line(), "second;") == 0);
    pm_advance();
    CHECK_EQ(pm_get_state(), APP_PM_IDLE);
}

int main(void)
{
    RUN_TEST(fresh_manager_is_empty_and_idle);
    RUN_TEST(add_and_execute_single_line);
    RUN_TEST(buffer_capacity_is_enforced);
    RUN_TEST(validator_errors_are_propagated);
    RUN_TEST(invalid_line_arguments_are_rejected);
    RUN_TEST(state_transitions_are_guarded);
    RUN_TEST(pause_resume_and_stop_keep_state_consistent);
    RUN_TEST(error_state_requires_clear);
    RUN_TEST(error_state_is_left_by_stop_and_rejects_add);
    RUN_TEST(stop_is_allowed_in_every_state);
    RUN_TEST(ring_buffer_wraps_around);
    RUN_TEST(lines_can_be_appended_while_running);

    return test_summary("program_manager");
}
