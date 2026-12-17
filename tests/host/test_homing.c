#include "test_util.h"
#include "homing.h"
#include "axis.h"
#include "safety.h"

/*
 * Issue #3: CM7 waits for rt_status.busy 0 -> 1 -> 0 after IPC_CMD_HOME.
 * Logical homing completed in the same control cycle, so busy was never
 * visible in RTSTATUS and programs containing G28 hung forever.
 * Homing must keep busy high for one published status, then clear it.
 */
static void homing_all_keeps_busy_visible_for_one_cycle(void)
{
    axis_init();
    homing_init();

    CHECK_EQ(homing_is_busy(), 0);

    homing_start_all();
    CHECK_EQ(homing_is_busy(), 1);

    /* first control cycle: work is done, but busy must still be reported */
    homing_run();
    CHECK_EQ(axis_get_is_homed(AXIS_X), 1);
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 1);
    CHECK_EQ(axis_get_is_homed(AXIS_Z), 1);
    CHECK_EQ(axis_all_is_homed(), 1);
    CHECK_EQ(axis_get_pos(AXIS_X), axis_get_config_home_offset(AXIS_X));
    CHECK_EQ(axis_get_target(AXIS_X), axis_get_config_home_offset(AXIS_X));
    CHECK_EQ(homing_is_busy(), 1);

    /* second control cycle: completion edge 1 -> 0 */
    homing_run();
    CHECK_EQ(homing_is_busy(), 0);

    /* further cycles do nothing */
    homing_run();
    CHECK_EQ(homing_is_busy(), 0);
}

static void homing_selected_touches_only_requested_axes(void)
{
    axis_init();
    homing_init();

    homing_start_selected(1, 0, 1);
    CHECK_EQ(homing_is_busy(), 1);

    homing_run();
    CHECK_EQ(axis_get_is_homed(AXIS_X), 1);
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 0);
    CHECK_EQ(axis_get_is_homed(AXIS_Z), 1);
    CHECK_EQ(homing_is_busy(), 1);

    homing_run();
    CHECK_EQ(homing_is_busy(), 0);
}

static void homing_new_request_restarts_busy_cycle(void)
{
    axis_init();
    homing_init();

    homing_start_all();
    homing_run();
    homing_run();
    CHECK_EQ(homing_is_busy(), 0);

    /* re-homing a single axis must again expose busy 1 then 0 */
    homing_start_axis(AXIS_Y);
    CHECK_EQ(homing_is_busy(), 1);
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 0);
    CHECK_EQ(axis_get_is_homed(AXIS_X), 1);

    homing_run();
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 1);
    CHECK_EQ(homing_is_busy(), 1);

    homing_run();
    CHECK_EQ(homing_is_busy(), 0);
}

static void idle_homing_run_is_a_noop(void)
{
    axis_init();
    homing_init();

    homing_run();

    CHECK_EQ(homing_is_busy(), 0);
    CHECK_EQ(axis_all_is_homed(), 0);
}

int main(void)
{
    RUN_TEST(homing_all_keeps_busy_visible_for_one_cycle);
    RUN_TEST(homing_selected_touches_only_requested_axes);
    RUN_TEST(homing_new_request_restarts_busy_cycle);
    RUN_TEST(idle_homing_run_is_a_noop);

    return test_summary("homing");
}
