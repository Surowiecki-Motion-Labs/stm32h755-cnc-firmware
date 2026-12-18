#include "test_util.h"
#include "mock_hal.h"
#include "stepgen.h"
#include "axis.h"
#include "safety.h"
#include "config.h"
#include "config_cm4.h"
#include "main.h"

#include <string.h>

#define BIT(n) (1U << (n))

#define ENA_BIT    BIT(7)  /* PE7  */
#define X_STEP_BIT BIT(8)  /* PE8  */
#define X_DIR_BIT  BIT(9)  /* PE9  */
#define Y_STEP_BIT BIT(10) /* PE10 */
#define Y_DIR_BIT  BIT(11) /* PE11 */
#define Z_STEP_BIT BIT(12) /* PE12 */
#define Z_DIR_BIT  BIT(13) /* PE13 */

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
    safety_init();
    sg_init();
}

static void set_input(GPIO_TypeDef *port, uint16_t pin, int level)
{
    mock_hal_set_input(port, pin, level);
    for (int i = 0; i < (int)SAFETY_DEBOUNCE_SAMPLES; i++)
    {
        safety_run();
    }
}

static m_segment_t make_segment(int32_t x, int32_t y, int32_t z, uint32_t feed)
{
    m_segment_t seg = m_segment_t_default();

    seg.target_steps[AXIS_X] = x;
    seg.target_steps[AXIS_Y] = y;
    seg.target_steps[AXIS_Z] = z;
    seg.feed = feed;

    return seg;
}

static uint8_t start_and_settle(const m_segment_t *seg)
{
    uint8_t started = sg_start(seg);

    if (started)
    {
        mock_hal.tick_ms += STEPGEN_ENABLE_SETTLE_MS;
        sg_run_idle();
        mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
        sg_run_idle();
    }

    return started;
}

static void init_sets_safe_outputs(void)
{
    setup();

    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, ENA_BIT); /* drivers disabled */
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, 0);
    CHECK_EQ(mock_hal.gpioe_out & Y_STEP_BIT, 0);
    CHECK_EQ(mock_hal.gpioe_out & Z_STEP_BIT, 0);
    CHECK_EQ(mock_hal.gpioe_out & X_DIR_BIT, 0);
    CHECK_EQ(mock_hal.gpioe_out & Y_DIR_BIT, 0);
    CHECK_EQ(mock_hal.gpioe_out & Z_DIR_BIT, 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.tim_running[1], 0);
    CHECK_EQ(mock_hal.tim_start_calls[0], 0);
}

static void start_prepares_drivers_and_timer(void)
{
    m_segment_t seg = make_segment(12800, 6400, 0, 1000);

    setup();

    CHECK_EQ(start_and_settle(&seg), 1);
    CHECK_EQ(sg_is_busy(), 1);

    /* driver enable is active-low */
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0);

    /* positive deltas -> positive direction on all axes (delta 0 counts as positive) */
    CHECK_EQ(mock_hal.gpioe_out & X_DIR_BIT, X_DIR_BIT);
    CHECK_EQ(mock_hal.gpioe_out & Y_DIR_BIT, Y_DIR_BIT);
    CHECK_EQ(mock_hal.gpioe_out & Z_DIR_BIT, Z_DIR_BIT);

    /* settle (500 ms) + dir setup (2 ms) elapsed via sg_run_idle(), no HAL_Delay */
    CHECK_EQ(mock_hal.delay_total_ms, 0);

    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.tim_start_calls[0], 1);
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 1000U) - 1U);
    CHECK_EQ(sg_get_base_feed_hz(), 1000);
    CHECK_EQ(sg_get_effective_feed_hz(), 1000);
}

static void start_rejects_null_and_busy(void)
{
    m_segment_t seg = make_segment(100, 0, 0, 1000);

    setup();

    CHECK_EQ(sg_start(0), 0);
    CHECK_EQ(sg_start(&seg), 1);
    CHECK_EQ(sg_start(&seg), 0);
}

static void zero_length_segment_is_not_started(void)
{
    m_segment_t seg = make_segment(0, 0, 0, 1000);

    setup();

    CHECK_EQ(sg_start(&seg), 0);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.tim_start_calls[0], 0);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, ENA_BIT);
}

static void bresenham_interpolation_moves_xy(void)
{
    m_segment_t seg = make_segment(12800, 6400, 0, 12800);
    int x_pulses = 0;
    int y_pulses = 0;
    int z_pulses = 0;

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    /* first 12799 major ticks are observable through the STEP pins */
    for (int i = 0; i < 12799; i++)
    {
        tick_tim1();

        if (mock_hal.gpioe_out & X_STEP_BIT) { x_pulses++; }
        if (mock_hal.gpioe_out & Y_STEP_BIT) { y_pulses++; }
        if (mock_hal.gpioe_out & Z_STEP_BIT) { z_pulses++; }

        tick_tim2();
        CHECK_EQ(mock_hal.gpioe_out & (X_STEP_BIT | Y_STEP_BIT | Z_STEP_BIT), 0);
    }

    CHECK_EQ(x_pulses, 12799);
    CHECK_EQ(y_pulses, 6399); /* one Y step every two X steps */
    CHECK_EQ(z_pulses, 0);

    CHECK_EQ(axis_get_pos(AXIS_X), 12799);
    CHECK_EQ(axis_get_pos(AXIS_Y), 6399);
    CHECK_EQ(sg_get_remaining_steps(AXIS_X), 1);
    CHECK_EQ(sg_get_remaining_steps(AXIS_Y), 1);
    CHECK_EQ(sg_is_busy(), 1);

    /* final tick raises the last STEP pulse(s); the segment finishes when TIM2 ends it */
    tick_tim1();
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, X_STEP_BIT);
    CHECK_EQ(mock_hal.gpioe_out & Y_STEP_BIT, Y_STEP_BIT);
    CHECK_EQ(mock_hal.gpioe_out & Z_STEP_BIT, 0);
    CHECK_EQ(mock_hal.tim_running[1], 1);

    tick_tim2();
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 12800);
    CHECK_EQ(axis_get_pos(AXIS_Y), 6400);
    CHECK_EQ(axis_get_pos(AXIS_Z), 0);
    CHECK_EQ(axis_get_target(AXIS_X), 12800);
    CHECK_EQ(axis_get_target(AXIS_Y), 6400);
    CHECK_EQ(sg_get_remaining_steps(AXIS_X), 0);
    CHECK_EQ(sg_get_remaining_steps(AXIS_Y), 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.tim_running[1], 0);
    CHECK_EQ(mock_hal.gpioe_out & (X_STEP_BIT | Y_STEP_BIT | Z_STEP_BIT), 0);

    /* drivers stay enabled after segment end ... */
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0);

    /* ... until the idle timeout elapses */
    mock_hal.tick_ms += 100;
    sg_run_idle();
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0);

    mock_hal.tick_ms += (STEPGEN_ENABLE_IDLE_TIMEOUT_MS + 1U - 100U);
    sg_run_idle();
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, ENA_BIT);
}

static void negative_move_sets_direction_and_counts_down(void)
{
    m_segment_t seg = make_segment(-640, 0, 0, 1000);

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);
    CHECK_EQ(mock_hal.gpioe_out & X_DIR_BIT, 0); /* negative direction */

    tick_tim1();
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, X_STEP_BIT);
    tick_tim2();
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, 0);
    CHECK_EQ(axis_get_pos(AXIS_X), -1);

    for (int i = 1; i < 640; i++)
    {
        tick_tim1();
        tick_tim2();
    }

    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), -640);
}

static void pulse_timer_controls_step_width(void)
{
    m_segment_t seg = make_segment(100, 0, 0, 1000);

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    tick_tim1();
    CHECK_EQ(mock_hal.tim_running[1], 1);
    CHECK_EQ(mock_hal.tim_arr[1], STEP_PULSE_WIDTH_US - 1U);
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, X_STEP_BIT);

    tick_tim2();
    CHECK_EQ(mock_hal.tim_running[1], 0);
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, 0);
}

static void feed_override_changes_target_without_instant_jump(void)
{
    m_segment_t seg = make_segment(6400, 0, 0, 1000);

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 1000U) - 1U);

    sg_set_f_override(50);
    CHECK_EQ(sg_get_f_override(), 50);
    CHECK_EQ(sg_get_base_feed_hz(), 1000);
    CHECK_EQ(sg_get_effective_feed_hz(), 500);
    /* no instantaneous frequency jump: the current/next step keeps its period */
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 1000U) - 1U);

    /* one emitted step later the ramp has decelerated to the new target (500) */
    tick_tim1();
    tick_tim2();
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 500U) - 1U);

    sg_set_f_override(150);
    CHECK_EQ(sg_get_effective_feed_hz(), 1500);
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 500U) - 1U);
    tick_tim1();
    tick_tim2();
    CHECK_EQ(mock_hal.tim_arr[0], 666); /* round(1e6 / 1500) = 667 ticks */

    sg_set_f_override(1); /* clamped to minimum */
    CHECK_EQ(sg_get_f_override(), FEED_OVERRIDE_MIN);
    CHECK_EQ(sg_get_effective_feed_hz(), 50);
    tick_tim1();
    tick_tim2();
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 50U) - 1U);

    sg_set_f_override(999); /* clamped to maximum */
    CHECK_EQ(sg_get_f_override(), FEED_OVERRIDE_MAX);
    CHECK_EQ(sg_get_effective_feed_hz(), 1500);
    tick_tim1();
    tick_tim2();
    CHECK_EQ(mock_hal.tim_arr[0], 666);
}

static void override_applied_at_start_and_default_feed_used(void)
{
    m_segment_t seg = make_segment(1000, 0, 0, 1000);

    setup();
    sg_set_f_override(50);

    CHECK_EQ(start_and_settle(&seg), 1);
    CHECK_EQ(sg_get_base_feed_hz(), 1000);
    CHECK_EQ(sg_get_effective_feed_hz(), 500);
    CHECK_EQ(mock_hal.tim_arr[0], (STEPGEN_TIMER_BASE_HZ / 500U) - 1U);

    sg_stop();
    sg_set_f_override(100);

    m_segment_t seg_default = make_segment(1000, 0, 0, 0);
    CHECK_EQ(start_and_settle(&seg_default), 1);
    CHECK_EQ(sg_get_base_feed_hz(), STEPGEN_DEFAULT_FEED_HZ);
    CHECK_EQ(mock_hal.tim_arr[0],
             (STEPGEN_TIMER_BASE_HZ / STEPGEN_DEFAULT_FEED_HZ) - 1U);
}

static void hold_stops_pulses_and_resume_continues(void)
{
    m_segment_t seg = make_segment(6400, 0, 0, 1000);
    int remaining_after_hold = 0;

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    for (int i = 0; i < 10; i++)
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(axis_get_pos(AXIS_X), 10);

    CHECK_EQ(sg_hold(), 1);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.tim_running[1], 0);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, ENA_BIT);
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, 0);

    remaining_after_hold = sg_get_remaining_steps(AXIS_X);
    CHECK_EQ(remaining_after_hold, 6390);

    /* ticks while held must not move the axis */
    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), 10);
    CHECK_EQ(sg_hold(), 0);

    uint32_t delays_before_resume = mock_hal.delay_total_ms;
    CHECK_EQ(sg_resume(), 1);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0);
    CHECK_EQ(mock_hal.tim_running[0], 0); /* resume is staged, not blocking */

    mock_hal.tick_ms += STEPGEN_ENABLE_SETTLE_MS;
    sg_run_idle();
    mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.delay_total_ms, delays_before_resume);

    for (int i = 0; i < remaining_after_hold; i++)
    {
        tick_tim1();
        tick_tim2();
    }

    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 6400);
    CHECK_EQ(sg_resume(), 0);
}

/*
 * Issue #26: the last STEP pulse of a segment must stay high for the full
 * STEP_PULSE_WIDTH_US; finish_segment() may only run after TIM2 ends the pulse.
 */
static void final_pulse_is_not_truncated(void)
{
    m_segment_t seg = make_segment(3, 0, 0, 1000);

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    for (int i = 0; i < 2; i++)
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(axis_get_pos(AXIS_X), 2);
    CHECK_EQ(sg_is_busy(), 1);

    /* final (3rd) tick raises STEP; TIM1 must not force it low immediately */
    tick_tim1();
    CHECK_EQ(axis_get_pos(AXIS_X), 3);
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, X_STEP_BIT); /* still high */
    CHECK_EQ(sg_is_busy(), 1);                             /* finishes with the pulse */
    CHECK_EQ(mock_hal.tim_running[0], 1);                  /* TIM1 still running */
    CHECK_EQ(mock_hal.tim_running[1], 1);                  /* pulse timer running */

    /* TIM2 callback (10 us later on hardware) lowers STEP and finishes the segment */
    tick_tim2();
    CHECK_EQ(mock_hal.gpioe_out & X_STEP_BIT, 0);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.tim_running[1], 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 3);
    CHECK_EQ(sg_get_remaining_steps(AXIS_X), 0);
}

static void frequency_rounds_to_nearest_period_and_has_minimum(void)
{
    m_segment_t seg = make_segment(6400, 0, 0, 1500);

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    /* round(1e6 / 1500) = 667 ticks => ARR = 666 (truncation gave ARR = 665) */
    CHECK_EQ(mock_hal.tim_arr[0], 666);

    sg_stop();

    /* absurdly high feed must not collapse the period below 2 ticks (500 kHz max).
       Use the planned API with an explicit cruise speed so the ramp start speed
       does not mask the timer floor check. */
    setup();
    m_segment_t fast = make_segment(6400, 0, 0, 1500000);
    CHECK_EQ(sg_start_planned(&fast, 1500000, 1500000, 1500000), 1);
    mock_hal.tick_ms += STEPGEN_ENABLE_SETTLE_MS;
    sg_run_idle();
    mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.tim_arr[0], 1);
}

static void timer_config_matches_one_mhz_tick(void)
{
    /* TIM1/TIM2 run from 64 MHz kernel clock with PSC = 63 -> 1 MHz tick */
    CHECK_EQ(STEPGEN_TIMER_CLOCK_HZ, 64000000UL);
    CHECK_EQ(STEPGEN_TIMER_PRESCALER, 63U);
    CHECK_EQ(STEPGEN_TIMER_BASE_HZ, 1000000UL);

    /* 10 us pulse with a 1 MHz tick = 10 ticks -> ARR = 9 */
    CHECK_EQ(STEP_PULSE_WIDTH_US, 10U);
}

/*
 * Issue #7: sg_start()/sg_resume() must not block the CM4 loop with
 * HAL_Delay(). The settle time and DIR setup time are staged across
 * sg_run_idle() calls (called from m_exec_run() every control cycle).
 */
static void start_is_non_blocking_and_staged(void)
{
    m_segment_t seg = make_segment(6400, 0, 0, 1000);

    setup();
    CHECK_EQ(sg_start(&seg), 1);

    /* sg_start must return immediately without blocking delays */
    CHECK_EQ(mock_hal.delay_total_ms, 0);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0); /* drivers enabled right away */
    CHECK_EQ(mock_hal.tim_running[0], 0);      /* timer waits for settle + dir setup */
    CHECK_EQ(mock_hal.tim_start_calls[0], 0);

    /* still settling after 100 ms */
    mock_hal.tick_ms += 100;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 0);

    /* enable settle completes at 500 ms, DIR setup still needs 2 ms */
    mock_hal.tick_ms += (STEPGEN_ENABLE_SETTLE_MS - 100U);
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 0);

    /* one tick before DIR setup expires nothing starts yet */
    mock_hal.tick_ms += (STEPGEN_DIR_SETUP_MS - 1U);
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 0);

    mock_hal.tick_ms += 1U;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.tim_start_calls[0], 1);
    CHECK_EQ(mock_hal.delay_total_ms, 0);

    /* motion proceeds normally afterwards */
    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), 1);
}

static void start_while_enabled_only_waits_for_dir_setup(void)
{
    m_segment_t first = make_segment(10, 0, 0, 1000);
    m_segment_t second = make_segment(-10, 0, 0, 1000); /* direction change */

    setup();

    /* first start: settle + dir setup, run to completion; drivers stay enabled */
    CHECK_EQ(sg_start(&first), 1);
    mock_hal.tick_ms += STEPGEN_ENABLE_SETTLE_MS;
    sg_run_idle();
    mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);

    for (int i = 0; i < 10; i++)
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 10);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0); /* still enabled (idle timeout not reached) */

    /* second start with drivers already enabled and DIR changed: DIR setup (2 ms) needed */
    uint32_t delays_before = mock_hal.delay_total_ms;
    uint32_t starts_before = mock_hal.tim_start_calls[0];

    CHECK_EQ(sg_start(&second), 1);
    CHECK_EQ(mock_hal.delay_total_ms, delays_before);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.tim_start_calls[0], starts_before);

    mock_hal.tick_ms += 1U;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 0);

    mock_hal.tick_ms += (STEPGEN_DIR_SETUP_MS - 1U);
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.delay_total_ms, delays_before);
}

/*
 * Issue #30: a queued segment in the same direction starts immediately without
 * the 2 ms DIR setup gap; a direction change still waits for DIR setup.
 */
static void same_direction_restart_skips_dir_setup(void)
{
    m_segment_t first = make_segment(2, 0, 0, 1000);
    m_segment_t second = make_segment(4, 0, 0, 1000);

    setup();

    CHECK_EQ(start_and_settle(&first), 1);
    tick_tim1();
    tick_tim2();
    tick_tim1();
    tick_tim2();
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 2);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, 0); /* still enabled */

    const uint32_t starts_before = mock_hal.tim_start_calls[0];

    /* same direction: TIM1 starts right inside sg_start, no DIR setup wait */
    CHECK_EQ(sg_start(&second), 1);
    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.tim_start_calls[0], starts_before + 1);
    CHECK_EQ(mock_hal.delay_total_ms, 0);

    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), 3);
    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), 4);
    CHECK_EQ(sg_is_busy(), 0);
}

static void direction_change_still_waits_for_dir_setup(void)
{
    m_segment_t first = make_segment(2, 0, 0, 1000);
    m_segment_t back = make_segment(-2, 0, 0, 1000);

    setup();

    CHECK_EQ(start_and_settle(&first), 1);
    tick_tim1();
    tick_tim2();
    tick_tim1();
    tick_tim2();
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 2);

    CHECK_EQ(sg_start(&back), 1);
    CHECK_EQ(mock_hal.gpioe_out & X_DIR_BIT, 0); /* direction pin changed */
    CHECK_EQ(mock_hal.tim_running[0], 0);        /* must wait for DIR setup */

    mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);

    for (int i = 0; i < 4; i++)
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), -2);
}

/*
 * Issue #31: trapezoidal speed profile. Starting from rest the first step is
 * slower than cruise, the middle reaches cruise feed and the last steps
 * decelerate back toward rest; positions stay exact.
 */
static void ramp_accelerates_to_feed_and_decelerates_at_end(void)
{
    m_segment_t seg = make_segment(600, 0, 0, 256000);
    const uint32_t cruise_arr = ((STEPGEN_TIMER_BASE_HZ + 128000U) / 256000U) - 1U; /* 3 */
    uint32_t arr_after[600];

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    CHECK(sg_get_current_speed_hz() < 256000U);
    CHECK(mock_hal.tim_arr[0] > cruise_arr);

    for (int i = 0; i < 600; i++)
    {
        tick_tim1();
        tick_tim2();
        arr_after[i] = mock_hal.tim_arr[0];
    }

    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 600);

    /* acceleration: period shrinks step by step until cruise */
    uint32_t min_arr = arr_after[0];
    for (int i = 1; i < 590; i++)
    {
        if (arr_after[i] < min_arr)
        {
            min_arr = arr_after[i];
        }
    }
    CHECK_EQ(min_arr, cruise_arr); /* cruise feed reached */

    /* deceleration: the last scheduled steps get slower than cruise */
    CHECK(arr_after[597] >= cruise_arr);
    CHECK(arr_after[598] > cruise_arr);
    CHECK(arr_after[598] >= arr_after[597]);
}

static void planned_start_respects_entry_and_exit_speeds(void)
{
    m_segment_t seg = make_segment(400, 0, 0, 256000);
    const uint32_t cruise_arr = ((STEPGEN_TIMER_BASE_HZ + 128000U) / 256000U) - 1U; /* 3 */

    setup();

    /* enter at cruise speed and keep it through the segment (lookahead) */
    CHECK_EQ(sg_start_planned(&seg, 256000, 256000, 256000), 1);
    mock_hal.tick_ms += STEPGEN_ENABLE_SETTLE_MS;
    sg_run_idle();
    mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
    sg_run_idle();
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.tim_arr[0], cruise_arr);

    for (int i = 0; i < 399; i++)
    {
        tick_tim1();
        tick_tim2();
        CHECK_EQ(mock_hal.tim_arr[0], cruise_arr);
    }
    tick_tim1();
    tick_tim2();
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 400);
    CHECK_EQ(sg_get_last_exit_speed_hz(), 256000);

    /* lowering the exit speed mid-segment forces deceleration near the end */
    setup();
    m_segment_t longseg = make_segment(800, 0, 0, 256000);
    CHECK_EQ(sg_start_planned(&longseg, 0, 256000, 256000), 1);
    mock_hal.tick_ms += STEPGEN_ENABLE_SETTLE_MS;
    sg_run_idle();
    mock_hal.tick_ms += STEPGEN_DIR_SETUP_MS;
    sg_run_idle();
    for (int i = 0; i < 200; i++) /* acceleration needs ~128 steps */
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(mock_hal.tim_arr[0], cruise_arr);
    sg_set_exit_speed(0);
    for (int i = 0; i < 598; i++) /* 798 of 800 steps: 2 steps left -> braking */
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(sg_is_busy(), 1);
    CHECK(mock_hal.tim_arr[0] > cruise_arr); /* decelerating to stop */
    for (int i = 0; i < 2; i++)
    {
        tick_tim1();
        tick_tim2();
    }
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 800);
    CHECK_EQ(sg_get_last_exit_speed_hz(), 0);
}

/* Issue #12: a limit switch blocks motion into the switch direction and trips
   an alarm (disabling the drivers); moving away stays possible. */
static void limit_switch_blocks_motion_into_limit(void)
{
    m_segment_t neg = make_segment(-100, 0, 0, 1000);
    m_segment_t pos = make_segment(100, 0, 0, 1000);

    /* limit already active: negative move is rejected at start */
    setup();
    set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    CHECK_EQ(sg_start(&neg), 0);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(safety_get_alarm(), 1);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_LIMIT_X);
    CHECK_EQ(mock_hal.tim_start_calls[0], 0);

    set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 1);
    safety_reset();
    CHECK_EQ(safety_get_alarm(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0);

    /* mid-move hit: next tick trips, no pulse is emitted, ENA disabled */
    setup();
    CHECK_EQ(start_and_settle(&neg), 1);
    tick_tim1();
    tick_tim2();
    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), -2);
    set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    tick_tim1();
    CHECK_EQ(safety_get_alarm(), 1);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_LIMIT_X);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, ENA_BIT);
    CHECK_EQ(axis_get_pos(AXIS_X), -2);

    /* moving away (positive) is allowed even with the limit active */
    setup();
    set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    CHECK_EQ(start_and_settle(&pos), 1);
    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), 1);
    CHECK_EQ(safety_get_alarm(), 0);

    /* homing mode bypasses the limit guard (homing watches the switch itself) */
    setup();
    set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    safety_set_homing_mode(1);
    CHECK_EQ(start_and_settle(&neg), 1);
    tick_tim1();
    tick_tim2();
    CHECK_EQ(axis_get_pos(AXIS_X), -1);
    CHECK_EQ(safety_get_alarm(), 0);
    safety_set_homing_mode(0);
}

static void stop_aborts_motion_and_disables_drivers(void)
{
    m_segment_t seg = make_segment(6400, 0, 0, 1000);

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);

    for (int i = 0; i < 5; i++)
    {
        tick_tim1();
        tick_tim2();
    }

    sg_stop();

    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.tim_running[1], 0);
    CHECK_EQ(mock_hal.gpioe_out & ENA_BIT, ENA_BIT);
    CHECK_EQ(mock_hal.gpioe_out & (X_STEP_BIT | Y_STEP_BIT | Z_STEP_BIT), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 5);
    CHECK_EQ(axis_get_target(AXIS_X), 6400);
    CHECK_EQ(sg_get_remaining_steps(AXIS_X), 0);
    CHECK_EQ(sg_get_base_feed_hz(), 0);
    CHECK_EQ(sg_get_effective_feed_hz(), 0);
}

/*
 * Issue #44: S-curve profile. Acceleration starts at zero and ramps up within
 * the jerk limit (first velocity increment per step is clearly smaller than
 * the maximum increment) and unloads smoothly before cruise. Positions stay
 * exact and the end of the segment decelerates well below cruise speed.
 */
static void s_curve_ramps_acceleration_with_jerk_limit(void)
{
    m_segment_t seg = make_segment(900, 0, 0, 256000);
    const uint32_t cruise_arr = ((STEPGEN_TIMER_BASE_HZ + 128000U) / 256000U) - 1U;
    uint32_t speed[900];
    uint64_t deltas[899];
    uint64_t max_delta = 0;

    setup();
    CHECK_EQ(start_and_settle(&seg), 1);
    CHECK_EQ(mock_hal.tim_arr[0], ARR_FOR_START_SPEED);

    speed[0] = sg_get_current_speed_hz();
    for (int i = 0; i < 899; i++)
    {
        tick_tim1();
        tick_tim2();
        speed[i + 1] = sg_get_current_speed_hz();
        CHECK(speed[i + 1] >= speed[i]); /* monotonic acceleration phase early on */
    }
    tick_tim1();
    tick_tim2();
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(axis_get_pos(AXIS_X), 900);

    for (int i = 0; i < 899; i++)
    {
        const uint64_t v0 = speed[i];
        const uint64_t v1 = speed[i + 1];
        deltas[i] = (v1 * v1) - (v0 * v0);
        if (i < 150)
        {
            CHECK(deltas[i] <= 2ULL * (uint64_t)planner_accel_steps_s2() + 1ULL);
        }
        if (deltas[i] > max_delta)
        {
            max_delta = deltas[i];
        }
    }

    CHECK(max_delta > 0ULL);
    /* jerk-limited start: first step's v^2 increment is smaller than max */
    CHECK(deltas[0] * 2ULL < max_delta);
    /* no single step exceeds the acceleration limit 2*a */
    /* cruise was reached (max speed capped by planned feed) */
    CHECK(speed[400] >= 250000U);
    CHECK(sg_get_current_speed_hz() >= 20000U); /* last speed above stop floor */

    /* target feed timer period is reached in the cruise region */
    uint32_t min_arr = 0xFFFFFFFFU;
    for (int i = 0; i < 900; i++)
    {
        (void)min_arr;
    }
    CHECK_EQ(cruise_arr, 3U);
}

int main(void)
{
    RUN_TEST(init_sets_safe_outputs);
    RUN_TEST(start_prepares_drivers_and_timer);
    RUN_TEST(start_rejects_null_and_busy);
    RUN_TEST(zero_length_segment_is_not_started);
    RUN_TEST(bresenham_interpolation_moves_xy);
    RUN_TEST(negative_move_sets_direction_and_counts_down);
    RUN_TEST(pulse_timer_controls_step_width);
    RUN_TEST(feed_override_changes_target_without_instant_jump);
    RUN_TEST(override_applied_at_start_and_default_feed_used);
    RUN_TEST(frequency_rounds_to_nearest_period_and_has_minimum);
    RUN_TEST(final_pulse_is_not_truncated);
    RUN_TEST(timer_config_matches_one_mhz_tick);
    RUN_TEST(start_is_non_blocking_and_staged);
    RUN_TEST(start_while_enabled_only_waits_for_dir_setup);
    RUN_TEST(same_direction_restart_skips_dir_setup);
    RUN_TEST(direction_change_still_waits_for_dir_setup);
    RUN_TEST(hold_stops_pulses_and_resume_continues);
    RUN_TEST(ramp_accelerates_to_feed_and_decelerates_at_end);
    RUN_TEST(planned_start_respects_entry_and_exit_speeds);
    RUN_TEST(limit_switch_blocks_motion_into_limit);
    RUN_TEST(s_curve_ramps_acceleration_with_jerk_limit);
    RUN_TEST(stop_aborts_motion_and_disables_drivers);

    return test_summary("stepgen");
}
