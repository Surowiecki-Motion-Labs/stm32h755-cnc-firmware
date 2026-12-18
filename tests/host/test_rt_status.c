#include "test_util.h"
#include "mock_hal.h"
#include "rt_status.h"
#include "axis.h"
#include "spindle.h"
#include "safety.h"
#include "stepgen.h"
#include "motion_exec.h"
#include "config.h"
#include "config_cm4.h"
#include "main.h"

static void setup(void)
{
    mock_hal_reset();
    axis_init();
    safety_init();
    m_exec_init();
    spindle_init();
    rt_status_init();
}

static void run_safety_samples(int samples)
{
    for (int i = 0; i < samples; i++)
    {
        safety_run();
    }
}

static void defaults_are_zeroed_with_100_percent_overrides(void)
{
    setup();

    const rt_status_t *st = rt_status_get();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        CHECK_EQ(st->position_steps[i], 0);
        CHECK_EQ(st->target_steps[i], 0);
        CHECK_EQ(st->remaining_steps[i], 0);
        CHECK_EQ(st->homed[i], 0);
    }
    CHECK_EQ(st->homed[0], 0);
    CHECK_EQ(st->all_homed, 0);
    CHECK_EQ(st->base_feed, 0);
    CHECK_EQ(st->effective_feed, 0);
    CHECK_EQ(st->feed_override_percent, FEED_OVERRIDE_DEFAULT);
    CHECK_EQ(st->spindle_on, 0);
    CHECK_EQ(st->spindle_base_rpm, 0);
    CHECK_EQ(st->spindle_effective_rpm, 0);
    CHECK_EQ(st->spindle_override_percent, SPINDLE_OVERRIDE_DEFAULT);
    CHECK_EQ(st->spindle_pwm_permille, 0);
    CHECK_EQ(st->spindle_ena, 0);
    CHECK_EQ(st->busy, 0);
    CHECK_EQ(st->alarm, 0);
    CHECK_EQ(st->estop, 0);
    CHECK_EQ(st->fault_mask, 0);
    CHECK_EQ(st->seg_queue_count, 0);
    CHECK_EQ(st->seg_queue_free, 0); /* before the first rt_status_update() */
}

static void update_mirrors_axis_spindle_and_feed_state(void)
{
    m_segment_t seg = m_segment_t_default();

    setup();

    axis_set_pos(AXIS_X, 1280);
    axis_set_pos(AXIS_Y, -640);
    axis_set_target(AXIS_X, 2560);
    axis_set_is_homed(AXIS_X, 1);
    spindle_start(12000, 1);

    sg_set_f_override(80);
    seg.target_steps[AXIS_X] = 2560;
    seg.feed = 1000;
    CHECK_EQ(sg_start(&seg), 1);

    rt_status_update();
    const rt_status_t *st = rt_status_get();

    CHECK_EQ(st->position_steps[AXIS_X], 1280);
    CHECK_EQ(st->position_steps[AXIS_Y], -640);
    CHECK_EQ(st->target_steps[AXIS_X], 2560);
    CHECK_EQ(st->remaining_steps[AXIS_X], 1280);
    CHECK_EQ(st->homed[AXIS_X], 1);
    CHECK_EQ(st->homed[AXIS_Y], 0);
    CHECK_EQ(st->all_homed, 0);

    CHECK_EQ(st->base_feed, 1000);
    CHECK_EQ(st->effective_feed, 800);
    CHECK_EQ(st->feed_override_percent, 80);

    CHECK_EQ(st->spindle_on, 1);
    CHECK_EQ(st->spindle_base_rpm, 12000);
    CHECK_EQ(st->spindle_effective_rpm, 12000);
    CHECK_EQ(st->spindle_override_percent, 100);
    CHECK_EQ(st->spindle_dir_cw, 1);
    CHECK_EQ(st->spindle_pwm_permille, 600); /* 12000 / 20000 rpm */
    CHECK_EQ(st->spindle_ena, 1);

    spindle_set_override_percent(50);
    rt_status_update();
    CHECK_EQ(st->spindle_effective_rpm, 6000);
    CHECK_EQ(st->spindle_pwm_permille, 300);

    spindle_stop();
    rt_status_update();
    CHECK_EQ(st->spindle_pwm_permille, 0);
    CHECK_EQ(st->spindle_ena, 0);

    CHECK_EQ(st->seg_queue_count, 0);
    CHECK_EQ(st->seg_queue_free, SEGMENT_QUEUE_LEN);
}

static void fault_mask_mirrors_safety_state(void)
{
    setup();

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    rt_status_set_estop(safety_get_estop());
    rt_status_update();
    CHECK_EQ(rt_status_get()->estop, 1);
    CHECK_EQ(rt_status_get()->fault_mask, (uint8_t)SAFETY_FAULT_ESTOP);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();
    rt_status_set_estop(safety_get_estop());
    rt_status_update();
    CHECK_EQ(rt_status_get()->fault_mask, 0);

    safety_raise_fault(SAFETY_FAULT_ALARM_Z);
    rt_status_set_alarm(safety_get_alarm());
    rt_status_update();
    CHECK_EQ(rt_status_get()->alarm, 1);
    CHECK_EQ(rt_status_get()->fault_mask, (uint8_t)SAFETY_FAULT_ALARM_Z);

    safety_reset();
    rt_status_set_alarm(safety_get_alarm());
    rt_status_update();
    CHECK_EQ(rt_status_get()->fault_mask, 0);
}

static void all_homed_flag_follows_axes(void)
{
    setup();

    axis_set_is_homed(AXIS_X, 1);
    axis_set_is_homed(AXIS_Y, 1);
    rt_status_update();
    CHECK_EQ(rt_status_get()->all_homed, 0);

    axis_set_is_homed(AXIS_Z, 1);
    rt_status_update();
    CHECK_EQ(rt_status_get()->all_homed, 1);
}

static void status_flags_are_set_and_kept_across_update(void)
{
    setup();

    rt_status_set_busy(1);
    rt_status_set_alarm(1);
    rt_status_set_estop(1);

    rt_status_update();

    const rt_status_t *st = rt_status_get();
    CHECK_EQ(st->busy, 1);
    CHECK_EQ(st->alarm, 1);
    CHECK_EQ(st->estop, 1);

    rt_status_set_busy(0);
    rt_status_set_alarm(0);
    rt_status_set_estop(0);
    rt_status_update();
    CHECK_EQ(st->busy, 0);
    CHECK_EQ(st->alarm, 0);
    CHECK_EQ(st->estop, 0);
}

int main(void)
{
    RUN_TEST(defaults_are_zeroed_with_100_percent_overrides);
    RUN_TEST(update_mirrors_axis_spindle_and_feed_state);
    RUN_TEST(fault_mask_mirrors_safety_state);
    RUN_TEST(all_homed_flag_follows_axes);
    RUN_TEST(status_flags_are_set_and_kept_across_update);

    return test_summary("rt_status");
}
