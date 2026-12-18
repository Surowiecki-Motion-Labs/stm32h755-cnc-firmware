#include "test_util.h"
#include "motion_planner.h"
#include "config.h"
#include "config_cm4.h"

static m_segment_t make_segment(uint32_t feed)
{
    m_segment_t seg = m_segment_t_default();
    seg.feed = feed;
    return seg;
}

static void accel_and_segment_speed_limits(void)
{
    m_segment_t seg = make_segment(300000U);
    const int32_t x_only[AXIS_COUNT] = { 1000, 0, 0 };
    const int32_t z_only[AXIS_COUNT] = { 0, 0, 1000 };
    const int32_t x_and_z[AXIS_COUNT] = { 1000, 0, 1000 };
    const int32_t small_z[AXIS_COUNT] = { 1000, 0, 500 };

    CHECK_EQ(planner_accel_steps_s2(),
             (uint32_t)(PLANNER_MAX_ACCEL_MM_S2 * STEPS_PER_MM));
    CHECK(planner_accel_steps_s2() > 0U);

    /* X limit allows the requested feed; Z axis has a lower limit */
    CHECK_EQ(planner_max_speed_for_segment(&seg, x_only, 1000U, 100U), 300000U);
    CHECK_EQ(planner_max_speed_for_segment(&seg, z_only, 1000U, 100U), 200000U);
    CHECK_EQ(planner_max_speed_for_segment(&seg, x_and_z, 1000U, 100U), 200000U);
    /* Z moves only 500 of 1000 major steps -> its component frequency is halved */
    CHECK_EQ(planner_max_speed_for_segment(&seg, small_z, 1000U, 100U), 300000U);

    /* feed override scales the planned speed */
    seg.feed = 10000U;
    CHECK_EQ(planner_max_speed_for_segment(&seg, x_only, 1000U, 50U), 5000U);
    CHECK_EQ(planner_max_speed_for_segment(&seg, x_only, 1000U, 150U), 15000U);

    /* feed == 0 falls back to STEPGEN_DEFAULT_FEED_HZ */
    seg.feed = 0U;
    CHECK_EQ(planner_max_speed_for_segment(&seg, x_only, 1000U, 100U),
             STEPGEN_DEFAULT_FEED_HZ);

    CHECK_EQ(planner_max_speed_for_segment(0, x_only, 1000U, 100U), 0U);
    CHECK_EQ(planner_max_speed_for_segment(&seg, x_only, 0U, 100U), 0U);
}

static void jerk_comes_from_config(void)
{
    CHECK_EQ(planner_jerk_steps_s3(),
             (uint64_t)PLANNER_MAX_JERK_MM_S3 * (uint64_t)STEPS_PER_MM);
    CHECK(planner_jerk_steps_s3() > 0U);
}

static void junction_speed_depends_on_angle_and_feed(void)
{
    m_plan_segment_t a = {0};
    m_plan_segment_t b = {0};

    a.delta_steps[AXIS_X] = 1000;
    a.length = 1000U;
    a.max_speed = 128000U;

    /* collinear same direction: full speed through the junction */
    b.delta_steps[AXIS_X] = 1000;
    b.length = 1000U;
    b.max_speed = 128000U;
    CHECK_EQ(planner_junction_speed(&a, &b), 128000U);

    /* junction speed is also capped by the slower segment */
    b.max_speed = 64000U;
    CHECK_EQ(planner_junction_speed(&a, &b), 64000U);
    b.max_speed = 128000U;

    /* 90 degree corner: junction deviation formula (~89.5k steps/s at defaults) */
    b.delta_steps[AXIS_X] = 0;
    b.delta_steps[AXIS_Y] = 1000;
    uint32_t v90 = planner_junction_speed(&a, &b);
    CHECK(v90 >= 86000U && v90 <= 93000U);
    CHECK(v90 < 128000U);

    /* 45 degree corner allows more than 90 degree */
    a.max_speed = 300000U;
    b.max_speed = 300000U;
    a.delta_steps[AXIS_X] = 1000;
    a.delta_steps[AXIS_Y] = 0;
    b.delta_steps[AXIS_X] = 1000;
    b.delta_steps[AXIS_Y] = 1000;
    b.length = 1000U;
    uint32_t v45 = planner_junction_speed(&a, &b);
    CHECK(v45 > v90);
    CHECK(v45 <= 300000U);

    /* reversal must stop */
    b.delta_steps[AXIS_X] = -1000;
    b.delta_steps[AXIS_Y] = 0;
    CHECK_EQ(planner_junction_speed(&a, &b), 0U);

    /* null safety */
    CHECK_EQ(planner_junction_speed(0, &b), 0U);
    CHECK_EQ(planner_junction_speed(&a, 0), 0U);
}

int main(void)
{
    RUN_TEST(accel_and_segment_speed_limits);
    RUN_TEST(jerk_comes_from_config);
    RUN_TEST(junction_speed_depends_on_angle_and_feed);

    return test_summary("motion_planner");
}
