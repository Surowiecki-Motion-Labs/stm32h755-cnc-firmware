#include "test_util.h"
#include "axis.h"

static void init_zeroes_every_axis(void)
{
    axis_init();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        CHECK_EQ(axis_get_pos((axis_id_t)i), 0);
        CHECK_EQ(axis_get_target((axis_id_t)i), 0);
        CHECK_EQ(axis_get_is_homed((axis_id_t)i), 0);
    }
    CHECK_EQ(axis_all_is_homed(), 0);
}

static void setters_and_getters_work_per_axis(void)
{
    axis_init();

    axis_set_pos(AXIS_X, 100);
    axis_set_pos(AXIS_Y, -200);
    axis_set_pos(AXIS_Z, 300);
    axis_set_target(AXIS_X, 1280);
    axis_set_target(AXIS_Z, -640);

    CHECK_EQ(axis_get_pos(AXIS_X), 100);
    CHECK_EQ(axis_get_pos(AXIS_Y), -200);
    CHECK_EQ(axis_get_pos(AXIS_Z), 300);
    CHECK_EQ(axis_get_target(AXIS_X), 1280);
    CHECK_EQ(axis_get_target(AXIS_Y), 0);
    CHECK_EQ(axis_get_target(AXIS_Z), -640);
}

static void homed_flag_requires_all_axes(void)
{
    axis_init();

    axis_set_is_homed(AXIS_X, 1);
    axis_set_is_homed(AXIS_Y, 1);
    CHECK_EQ(axis_all_is_homed(), 0);

    axis_set_is_homed(AXIS_Z, 1);
    CHECK_EQ(axis_all_is_homed(), 1);

    axis_set_is_homed(AXIS_Y, 0);
    CHECK_EQ(axis_all_is_homed(), 0);
}

static void unit_conversion_matches_mechanics(void)
{
    /* 6400 pulses/rev, 5000 um/rev => 1280 steps/mm */
    CHECK_EQ(axis_um_to_steps(AXIS_X, 1000), 1280);
    CHECK_EQ(axis_um_to_steps(AXIS_X, -1000), -1280);
    CHECK_EQ(axis_um_to_steps(AXIS_X, 10000), 12800);
    CHECK_EQ(axis_um_to_steps(AXIS_X, 1), 1);    /* 1.28 -> 1 */
    CHECK_EQ(axis_um_to_steps(AXIS_X, 2), 3);    /* 2.56 -> 3 */
    CHECK_EQ(axis_um_to_steps(AXIS_X, -2), -3);  /* -2.56 -> -3 */
    CHECK_EQ(axis_um_to_steps(AXIS_X, 0), 0);

    CHECK_EQ(axis_steps_to_um(AXIS_X, 1280), 1000);
    CHECK_EQ(axis_steps_to_um(AXIS_X, -1280), -1000);
    CHECK_EQ(axis_steps_to_um(AXIS_X, 0), 0);
    CHECK_EQ(axis_steps_to_um(AXIS_X, 1), 1);    /* 0.78 -> 1 */
    CHECK_EQ(axis_steps_to_um(AXIS_X, -1), -1);  /* -0.78 -> -1 */
    CHECK_EQ(axis_steps_to_um(AXIS_X, 2), 2);    /* 1.56 -> 2 */
}

static void invalid_axis_is_ignored(void)
{
    axis_init();

    axis_set_pos(AXIS_ID_COUNT, 555);
    axis_set_target(AXIS_ID_COUNT, 555);
    axis_set_is_homed(AXIS_ID_COUNT, 1);

    CHECK_EQ(axis_check(AXIS_ID_COUNT), 0);
    CHECK_EQ(axis_check(AXIS_X), 1);
    CHECK_EQ(axis_get_pos(AXIS_ID_COUNT), 0);
    CHECK_EQ(axis_get_target(AXIS_ID_COUNT), 0);
    CHECK_EQ(axis_get_is_homed(AXIS_ID_COUNT), 0);
    CHECK_EQ(axis_um_to_steps(AXIS_ID_COUNT, 1000), 0);
    CHECK_EQ(axis_steps_to_um(AXIS_ID_COUNT, 1000), 0);
    CHECK_EQ(axis_get_config_home_offset(AXIS_ID_COUNT), 0);
}

static void home_offset_comes_from_config(void)
{
    CHECK_EQ(axis_get_config_home_offset(AXIS_X), 0);
    CHECK_EQ(axis_get_config_home_offset(AXIS_Y), 0);
    CHECK_EQ(axis_get_config_home_offset(AXIS_Z), 0);
}

int main(void)
{
    RUN_TEST(init_zeroes_every_axis);
    RUN_TEST(setters_and_getters_work_per_axis);
    RUN_TEST(homed_flag_requires_all_axes);
    RUN_TEST(unit_conversion_matches_mechanics);
    RUN_TEST(invalid_axis_is_ignored);
    RUN_TEST(home_offset_comes_from_config);

    return test_summary("axis");
}
