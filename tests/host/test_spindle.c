#include "test_util.h"
#include "spindle.h"

static void defaults_are_off_at_100_percent(void)
{
    spindle_init();

    CHECK_EQ(spindle_is_on(), 0);
    CHECK_EQ(spindle_get_base_rpm(), 0);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
    CHECK_EQ(spindle_get_override_percent(), SPINDLE_OVERRIDE_DEFAULT);
    CHECK_EQ(spindle_get_direction_cw(), SPINDLE_DEFAULT_DIR_CW);
}

static void start_sets_rpm_and_direction(void)
{
    spindle_init();

    spindle_start(12000, 1);
    CHECK_EQ(spindle_is_on(), 1);
    CHECK_EQ(spindle_get_base_rpm(), 12000);
    CHECK_EQ(spindle_get_effective_rpm(), 12000);
    CHECK_EQ(spindle_get_direction_cw(), 1);

    spindle_start(6000, 0);
    CHECK_EQ(spindle_get_base_rpm(), 6000);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);
    CHECK_EQ(spindle_get_direction_cw(), 0);
}

static void base_rpm_is_clamped(void)
{
    spindle_init();
    spindle_start(0, 1);

    spindle_set_base_rpm(500);
    CHECK_EQ(spindle_get_base_rpm(), SPINDLE_RPM_MIN);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MIN);

    spindle_set_base_rpm(50000);
    CHECK_EQ(spindle_get_base_rpm(), SPINDLE_RPM_MAX);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MAX);

    spindle_set_base_rpm(-100);
    CHECK_EQ(spindle_get_base_rpm(), 0);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
}

static void override_scales_effective_rpm_and_is_clamped(void)
{
    spindle_init();
    spindle_start(12000, 1);

    spindle_set_override_percent(50);
    CHECK_EQ(spindle_get_override_percent(), 50);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);

    spindle_set_override_percent(150);
    CHECK_EQ(spindle_get_effective_rpm(), 18000);

    spindle_set_override_percent(10);
    CHECK_EQ(spindle_get_override_percent(), SPINDLE_OVERRIDE_MIN);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);

    spindle_set_override_percent(500);
    CHECK_EQ(spindle_get_override_percent(), SPINDLE_OVERRIDE_MAX);
    CHECK_EQ(spindle_get_effective_rpm(), 18000);
}

static void effective_rpm_respects_min_max_limits(void)
{
    spindle_init();
    spindle_start(5000, 1);

    /* 5000 * 50% = 2500 -> still above min */
    spindle_set_override_percent(50);
    CHECK_EQ(spindle_get_effective_rpm(), 2500);

    /* 20000 * 150% = 30000 -> clamped to max */
    spindle_set_base_rpm(20000);
    spindle_set_override_percent(150);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MAX);
}

static void stop_zeroes_effective_rpm_only(void)
{
    spindle_init();
    spindle_start(12000, 1);
    spindle_set_override_percent(80);
    CHECK_EQ(spindle_get_effective_rpm(), 9600);

    spindle_stop();
    CHECK_EQ(spindle_is_on(), 0);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
    CHECK_EQ(spindle_get_base_rpm(), 12000);
    CHECK_EQ(spindle_get_override_percent(), 80);

    /* override changes while stopped must not spin the spindle logically */
    spindle_set_override_percent(100);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
}

static void changing_override_before_start_is_remembered(void)
{
    spindle_init();

    spindle_set_override_percent(75);
    CHECK_EQ(spindle_get_override_percent(), 75);
    CHECK_EQ(spindle_get_effective_rpm(), 0);

    spindle_start(8000, 1);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);
}

int main(void)
{
    RUN_TEST(defaults_are_off_at_100_percent);
    RUN_TEST(start_sets_rpm_and_direction);
    RUN_TEST(base_rpm_is_clamped);
    RUN_TEST(override_scales_effective_rpm_and_is_clamped);
    RUN_TEST(effective_rpm_respects_min_max_limits);
    RUN_TEST(stop_zeroes_effective_rpm_only);
    RUN_TEST(changing_override_before_start_is_remembered);

    return test_summary("spindle");
}
