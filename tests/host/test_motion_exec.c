#include "test_util.h"
#include "mock_hal.h"
#include "motion_exec.h"
#include "stepgen.h"
#include "axis.h"
#include "safety.h"
#include "config.h"
#include "config_cm4.h"

#include <string.h>

extern void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

static void tick_tim1(void)
{
    HAL_TIM_PeriodElapsedCallback(mock_tim1());
}

static void tick_tim2(void)
{
    HAL_TIM_PeriodElapsedCallback(mock_tim2());
}

static void setup(void)
{
    mock_hal_reset();
    axis_init();
    m_exec_init();
}

static m_segment_t make_seg(int32_t x, int32_t y, int32_t z, uint32_t feed)
{
    m_segment_t seg = m_segment_t_default();

    seg.target_steps[AXIS_X] = x;
    seg.target_steps[AXIS_Y] = y;
    seg.target_steps[AXIS_Z] = z;
    seg.feed = feed;

    return seg;
}

/* Advance virtual milliseconds + control loop until TIM1 starts (staged start). */
static int settle_until_running(void)
{
    for (int i = 0; i < 1000 && !mock_hal.tim_running[0]; i++)
    {
        mock_hal.tick_ms += 1;
        m_exec_run();
    }

    return mock_hal.tim_running[0];
}

static void run_steps(int n)
{
    for (int i = 0; i < n; i++)
    {
        tick_tim1();
        tick_tim2();
    }
}

static void starts_immediately_when_idle_and_queues_while_busy(void)
{
    m_segment_t a = make_seg(2, 0, 0, 1000);
    m_segment_t b = make_seg(4, 0, 0, 1000);
    m_segment_t c = make_seg(6, 0, 0, 1000);

    setup();

    CHECK_EQ(m_exec_submit(&a), M_EXEC_STARTED);
    CHECK_EQ(m_exec_is_busy(), 1);
    CHECK_EQ(m_exec_queue_count(), 0);
    CHECK_EQ(m_exec_queue_free(), SEGMENT_QUEUE_LEN);

    CHECK_EQ(m_exec_submit(&b), M_EXEC_QUEUED);
    CHECK_EQ(m_exec_submit(&c), M_EXEC_QUEUED);
    CHECK_EQ(m_exec_queue_count(), 2);
    CHECK_EQ(m_exec_queue_free(), SEGMENT_QUEUE_LEN - 2);

    CHECK_EQ(settle_until_running(), 1);
    run_steps(2); /* segment a completes */
    CHECK_EQ(axis_get_pos(AXIS_X), 2);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(m_exec_is_busy(), 1); /* queue still has segments */

    /* next control-loop iteration starts the queued segment b immediately */
    m_exec_run();
    CHECK_EQ(m_exec_queue_count(), 1);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(settle_until_running(), 1);
    run_steps(2);
    CHECK_EQ(axis_get_pos(AXIS_X), 4);

    m_exec_run();
    CHECK_EQ(m_exec_queue_count(), 0);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(settle_until_running(), 1);
    run_steps(2);
    CHECK_EQ(axis_get_pos(AXIS_X), 6);

    m_exec_run(); /* queue empty, segment finished */
    CHECK_EQ(m_exec_is_busy(), 0);
    CHECK_EQ(m_exec_queue_count(), 0);
    CHECK_EQ(m_exec_queue_free(), SEGMENT_QUEUE_LEN);
    CHECK_EQ(sg_is_busy(), 0);
}

static void queue_full_is_reported(void)
{
    m_segment_t seg;

    setup();

    seg = make_seg(2, 0, 0, 1000);
    CHECK_EQ(m_exec_submit(&seg), M_EXEC_STARTED);

    for (int i = 0; i < (int)SEGMENT_QUEUE_LEN; i++)
    {
        seg = make_seg(4 + i * 2, 0, 0, 1000);
        CHECK_EQ(m_exec_submit(&seg), M_EXEC_QUEUED);
    }
    CHECK_EQ(m_exec_queue_count(), SEGMENT_QUEUE_LEN);
    CHECK_EQ(m_exec_queue_free(), 0);

    seg = make_seg(999, 0, 0, 1000);
    CHECK_EQ(m_exec_submit(&seg), M_EXEC_FULL);
    CHECK_EQ(m_exec_queue_count(), SEGMENT_QUEUE_LEN);
    CHECK_EQ(m_exec_queue_free(), 0);
}

static void stop_flushes_queue_and_aborts_active_segment(void)
{
    m_segment_t a = make_seg(2, 0, 0, 1000);
    m_segment_t b = make_seg(4, 0, 0, 1000);
    m_segment_t c = make_seg(6, 0, 0, 1000);

    setup();

    CHECK_EQ(m_exec_submit(&a), M_EXEC_STARTED);
    CHECK_EQ(m_exec_submit(&b), M_EXEC_QUEUED);
    CHECK_EQ(m_exec_submit(&c), M_EXEC_QUEUED);
    CHECK_EQ(settle_until_running(), 1);

    m_exec_stop();

    CHECK_EQ(m_exec_is_busy(), 0);
    CHECK_EQ(m_exec_queue_count(), 0);
    CHECK_EQ(m_exec_queue_free(), SEGMENT_QUEUE_LEN);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 0);
}

static void zero_length_segment_is_rejected_when_idle(void)
{
    m_segment_t zero = make_seg(0, 0, 0, 1000);

    setup();

    CHECK_EQ(m_exec_submit(&zero), M_EXEC_REJECTED);
    CHECK_EQ(m_exec_is_busy(), 0);
    CHECK_EQ(m_exec_queue_count(), 0);
    CHECK_EQ(m_exec_submit(0), M_EXEC_REJECTED);
}

static void noop_queued_segment_is_skipped(void)
{
    m_segment_t a = make_seg(1, 0, 0, 1000);
    m_segment_t b = make_seg(1, 0, 0, 1000); /* zero delta after a */
    m_segment_t c = make_seg(2, 0, 0, 1000);

    setup();

    CHECK_EQ(m_exec_submit(&a), M_EXEC_STARTED);
    CHECK_EQ(m_exec_submit(&b), M_EXEC_QUEUED);
    CHECK_EQ(m_exec_submit(&c), M_EXEC_QUEUED);

    CHECK_EQ(settle_until_running(), 1);
    run_steps(1);
    CHECK_EQ(axis_get_pos(AXIS_X), 1);

    /* b cannot start (zero delta) and is skipped; c starts in the same loop */
    m_exec_run();
    CHECK_EQ(m_exec_queue_count(), 0);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(settle_until_running(), 1);
    run_steps(1);
    CHECK_EQ(axis_get_pos(AXIS_X), 2);

    m_exec_run();
    CHECK_EQ(m_exec_is_busy(), 0);
    CHECK_EQ(m_exec_queue_free(), SEGMENT_QUEUE_LEN);
}

/*
 * Issue #31: lookahead across the CM4 segment queue. Collinear queued
 * segments keep full feed through the junction (no deceleration to stop).
 */
static void same_direction_lookahead_keeps_junction_speed(void)
{
    m_segment_t a = make_seg(2000, 0, 0, 128000);
    m_segment_t b = make_seg(4000, 0, 0, 128000);
    /* round(1e6 / 128000) = 8 ticks -> ARR 7 */
    const uint32_t cruise_arr = ((STEPGEN_TIMER_BASE_HZ + 64000U) / 128000U) - 1U;

    setup();

    CHECK_EQ(m_exec_submit(&a), M_EXEC_STARTED);
    CHECK_EQ(settle_until_running(), 1);
    CHECK(mock_hal.tim_arr[0] > cruise_arr); /* ramping up from rest */

    run_steps(300); /* acceleration needs ~256 steps */
    CHECK_EQ(axis_get_pos(AXIS_X), 300);
    CHECK_EQ(mock_hal.tim_arr[0], cruise_arr);

    /* B arrives while A is cruising: A's exit becomes full feed */
    CHECK_EQ(m_exec_submit(&b), M_EXEC_QUEUED);

    run_steps(1690);
    CHECK_EQ(axis_get_pos(AXIS_X), 1990);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(mock_hal.tim_arr[0], cruise_arr); /* no braking before junction */

    run_steps(10); /* last 10 steps of A */
    CHECK_EQ(axis_get_pos(AXIS_X), 2000);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(m_exec_is_busy(), 1);

    m_exec_run(); /* start queued B */
    CHECK_EQ(sg_is_busy(), 1);
    CHECK(mock_hal.tim_running[0] == 1);
    CHECK_EQ(mock_hal.tim_arr[0], cruise_arr); /* enters at junction speed */

    run_steps(5);
    CHECK_EQ(axis_get_pos(AXIS_X), 2005);
    run_steps(1995);
    CHECK_EQ(axis_get_pos(AXIS_X), 4000);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(sg_get_last_exit_speed_hz(), 0); /* last queued segment stops */
}

/* 90 degree corner: A decelerates before the corner, B starts at junction speed */
static void corner_lookahead_slows_active_segment(void)
{
    m_segment_t a = make_seg(1000, 0, 0, 128000);
    m_segment_t b = make_seg(1000, 1000, 0, 128000);
    const uint32_t cruise_arr = ((STEPGEN_TIMER_BASE_HZ + 64000U) / 128000U) - 1U;

    setup();

    CHECK_EQ(m_exec_submit(&a), M_EXEC_STARTED);
    CHECK_EQ(settle_until_running(), 1);
    run_steps(300);
    CHECK_EQ(mock_hal.tim_arr[0], cruise_arr);

    CHECK_EQ(m_exec_submit(&b), M_EXEC_QUEUED);

    run_steps(695); /* A at step 995, 5 steps before the corner */
    CHECK_EQ(axis_get_pos(AXIS_X), 995);
    CHECK(mock_hal.tim_arr[0] > cruise_arr); /* slowed down for the corner */

    run_steps(5);
    CHECK_EQ(axis_get_pos(AXIS_X), 1000);
    CHECK_EQ(sg_is_busy(), 0);

    m_exec_run(); /* B starts at junction speed (~89.5k steps/s => ARR 10) */
    CHECK_EQ(sg_is_busy(), 1);
    CHECK(mock_hal.tim_arr[0] >= 9 && mock_hal.tim_arr[0] <= 11);
    CHECK_EQ(axis_get_pos(AXIS_Y), 0);

    run_steps(30);
    CHECK(axis_get_pos(AXIS_Y) > 0);
    CHECK(axis_get_pos(AXIS_X) == 1000);
}

int main(void)
{
    RUN_TEST(starts_immediately_when_idle_and_queues_while_busy);
    RUN_TEST(queue_full_is_reported);
    RUN_TEST(stop_flushes_queue_and_aborts_active_segment);
    RUN_TEST(zero_length_segment_is_rejected_when_idle);
    RUN_TEST(noop_queued_segment_is_skipped);
    RUN_TEST(same_direction_lookahead_keeps_junction_speed);
    RUN_TEST(corner_lookahead_slows_active_segment);

    return test_summary("motion_exec");
}
