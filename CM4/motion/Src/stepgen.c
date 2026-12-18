#include "stepgen.h"
#include "axis.h"
#include "safety.h"
#include "motion_planner.h"
#include "main.h"
#include "config.h"
#include "config_cm4.h"

_Static_assert(STEPGEN_TIMER_BASE_HZ == 1000000UL,
               "stepgen timing assumes a 1 MHz timer tick (see config_cm4.h)");

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

/*
 * Axis pulse mask:
 *
 * bit 0 -> X -> 001
 * bit 1 -> Y -> 010
 * bit 2 -> Z -> 100
 *
 * Combinations:
 *
 * X           -> 001
 * Y           -> 010
 * Z           -> 100
 * X + Y       -> 011
 * X + Z       -> 101
 * Y + Z       -> 110
 * X + Y + Z   -> 111
 */

typedef struct
{
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    GPIO_TypeDef *step_port;
    uint16_t step_pin;
} stepgen_axis_hw_t;

static const stepgen_axis_hw_t stepgen_axis_hw[AXIS_COUNT] =
{
    { X_DIR_PORT, X_DIR_PIN, X_STEP_PORT, X_STEP_PIN },
    { Y_DIR_PORT, Y_DIR_PIN, Y_STEP_PORT, Y_STEP_PIN },
    { Z_DIR_PORT, Z_DIR_PIN, Z_STEP_PORT, Z_STEP_PIN }
};

static const uint8_t stepgen_axis_positive_dir[AXIS_COUNT] =
{
    [AXIS_X] = X_DEFAULT_DIR,
    [AXIS_Y] = Y_DEFAULT_DIR,
    [AXIS_Z] = Z_DEFAULT_DIR
};

typedef enum
{
    SG_STAGE_IDLE = 0,
    SG_STAGE_ENABLE_SETTLE,
    SG_STAGE_DIR_SETUP,
    SG_STAGE_RUNNING,
    SG_STAGE_HELD
} stepgen_stage_t;

typedef struct
{
    uint8_t busy;
    uint8_t held;
    uint8_t stage;
    uint8_t finish_pending;
    uint32_t stage_started_ms;

    uint32_t feed_hz;
    uint32_t base_feed_hz;
    uint16_t feed_override_percent;

    /* S-curve ramp state (issue #44). Speeds are squared to avoid sqrt
       in the energy updates; v2_step belongs to the currently scheduled step.
       accel_cur is the signed acceleration command (steps/s^2) that is slewed
       within the jerk limit (jerk_steps_s3). */
    uint32_t accel_steps_s2;
    uint64_t jerk_steps_s3;
    int32_t accel_cur;
    uint64_t v2_cur;
    uint64_t v2_step;
    uint64_t v2_max;
    uint64_t v2_exit;
    uint32_t exit_speed_hz;

    int32_t target_steps[AXIS_COUNT];
    int32_t delta_steps[AXIS_COUNT];
    int32_t remaining_steps[AXIS_COUNT];
    uint8_t direction[AXIS_COUNT];

    axis_id_t major_axis;
    uint32_t major_steps_total;
    uint32_t major_steps_done;

    uint32_t error_accum[AXIS_COUNT];
} stepgen_state_t;

static stepgen_state_t sg;
static volatile uint8_t sg_pending_step_low_mask = 0U;
static uint8_t sg_enable_active = 0U;
static uint32_t sg_enable_last_active_ms = 0U;
static uint8_t sg_dir_levels[AXIS_COUNT]; /* last DIR pin level per axis (0 = reset, 1 = set) */
static uint32_t sg_last_exit_speed_hz = 0U;

static void stepgen_hw_set_step_low_all(void);
static void stepgen_hw_timer_start(void);
static void stepgen_hw_timer_stop(void);
static void stepgen_hw_pulse_timer_stop(void);
static void stepgen_state_clear(void);
static void stepgen_ramp_schedule_step(void);

static uint32_t stepgen_abs32(int32_t v)
{
    return (v >= 0) ? (uint32_t)v : (uint32_t)(-v);
}

static void stepgen_hw_init_outputs(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    gpio_init.Pin = AXIS_ENABLE_PIN;
    HAL_GPIO_Init(AXIS_ENABLE_PORT, &gpio_init);
    HAL_GPIO_WritePin(
        AXIS_ENABLE_PORT,
        AXIS_ENABLE_PIN,
        STEPGEN_ENABLE_INACTIVE_STATE
    );

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        HAL_GPIO_WritePin(
            stepgen_axis_hw[i].step_port,
            stepgen_axis_hw[i].step_pin,
            STEPGEN_STEP_INACTIVE_STATE
        );

        gpio_init.Pin = stepgen_axis_hw[i].step_pin;
        HAL_GPIO_Init(stepgen_axis_hw[i].step_port, &gpio_init);

        HAL_GPIO_WritePin(
            stepgen_axis_hw[i].dir_port,
            stepgen_axis_hw[i].dir_pin,
            STEPGEN_DIR_NEGATIVE_STATE
        );

        gpio_init.Pin = stepgen_axis_hw[i].dir_pin;
        HAL_GPIO_Init(stepgen_axis_hw[i].dir_port, &gpio_init);
    }
}

static void stepgen_hw_set_enable_all(uint8_t enable)
{
    HAL_GPIO_WritePin(
        AXIS_ENABLE_PORT,
        AXIS_ENABLE_PIN,
        enable ? STEPGEN_ENABLE_ACTIVE_STATE : STEPGEN_ENABLE_INACTIVE_STATE
    );
}

static void stepgen_enable_set(uint8_t enable)
{
    stepgen_hw_set_enable_all(enable);
    sg_enable_active = enable ? 1U : 0U;

    if (sg_enable_active)
    {
        sg_enable_last_active_ms = HAL_GetTick();
    }
}

/*
 * Non-blocking start sequence: enable drivers (if needed), wait for the
 * enable settle time, then wait for the DIR setup time and start TIM1.
 * Advanced from sg_run_idle() on every control cycle (m_exec_run()).
 */
static void stepgen_begin_start_sequence(uint8_t dir_changed)
{
    uint32_t now = HAL_GetTick();

    if (!sg_enable_active)
    {
        stepgen_enable_set(1U);
        sg.stage = SG_STAGE_ENABLE_SETTLE;
        sg.stage_started_ms = now;
        return;
    }

    sg_enable_last_active_ms = now;

    if (!dir_changed)
    {
        /* Issue #30: DIR pins unchanged -> start the next segment immediately
           (no 2 ms DIR setup gap between queued segments). */
        sg.stage = SG_STAGE_RUNNING;
        sg.stage_started_ms = now;
        stepgen_hw_timer_start();
        return;
    }

    sg.stage = SG_STAGE_DIR_SETUP;
    sg.stage_started_ms = now;
}

static void stepgen_process_start_sequence(void)
{
    uint32_t now;

    if (sg.stage != SG_STAGE_ENABLE_SETTLE && sg.stage != SG_STAGE_DIR_SETUP)
    {
        return;
    }

    now = HAL_GetTick();

    if (sg.stage == SG_STAGE_ENABLE_SETTLE)
    {
        if ((uint32_t)(now - sg.stage_started_ms) >= STEPGEN_ENABLE_SETTLE_MS)
        {
            sg.stage = SG_STAGE_DIR_SETUP;
            sg.stage_started_ms = now;
        }
        return;
    }

    /* SG_STAGE_DIR_SETUP */
    if ((uint32_t)(now - sg.stage_started_ms) >= STEPGEN_DIR_SETUP_MS)
    {
        sg.stage = SG_STAGE_RUNNING;
        stepgen_hw_timer_start();
    }
}

static void stepgen_finish_segment(void)
{
    stepgen_hw_timer_stop();
    stepgen_hw_pulse_timer_stop();

    sg_pending_step_low_mask = 0U;

    stepgen_hw_set_step_low_all();
    sg_enable_last_active_ms = HAL_GetTick();

    sg_last_exit_speed_hz = sg.exit_speed_hz;

    stepgen_state_clear();
}

static uint8_t stepgen_hw_set_dir(axis_id_t axis, uint8_t dir)
{
    uint8_t hw_dir;
    uint8_t changed;

    if (!axis_check(axis))
    {
        return 0U;
    }

    hw_dir = dir ? stepgen_axis_positive_dir[axis] : (uint8_t)!stepgen_axis_positive_dir[axis];

    changed = (sg_dir_levels[axis] != hw_dir) ? 1U : 0U;
    sg_dir_levels[axis] = hw_dir;

    HAL_GPIO_WritePin(
        stepgen_axis_hw[axis].dir_port,
        stepgen_axis_hw[axis].dir_pin,
        hw_dir ? STEPGEN_DIR_POSITIVE_STATE : STEPGEN_DIR_NEGATIVE_STATE
    );

    return changed;
}

static void stepgen_hw_set_step_low_all(void)
{
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        HAL_GPIO_WritePin(
            stepgen_axis_hw[i].step_port,
            stepgen_axis_hw[i].step_pin,
            STEPGEN_STEP_INACTIVE_STATE
        );
    }
}

static void stepgen_hw_step_high_mask(uint8_t mask)
{
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        if (mask & (1U << i))
        {
            HAL_GPIO_WritePin(
                stepgen_axis_hw[i].step_port,
                stepgen_axis_hw[i].step_pin,
                STEPGEN_STEP_ACTIVE_STATE
            );
        }
    }
}

static void stepgen_hw_step_low_mask(uint8_t mask)
{
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        if (mask & (1U << i))
        {
            HAL_GPIO_WritePin(
                stepgen_axis_hw[i].step_port,
                stepgen_axis_hw[i].step_pin,
                STEPGEN_STEP_INACTIVE_STATE
            );
        }
    }
}

static void stepgen_hw_set_frequency(uint32_t freq_hz)
{
    uint32_t period_ticks;

    if (freq_hz == 0U)
    {
        freq_hz = STEPGEN_DEFAULT_FEED_HZ;
    }

    /* period = ARR + 1 ticks; round to the nearest tick ... */
    period_ticks = (STEPGEN_TIMER_BASE_HZ + (freq_hz / 2U)) / freq_hz;

    /* ... and never go below 2 ticks (500 kHz max with a 1 MHz tick). */
    if (period_ticks < 2U)
    {
        period_ticks = 2U;
    }

    __HAL_TIM_SET_AUTORELOAD(&htim1, period_ticks - 1U);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
}

/*
 * S-curve ramp (issue #44): acceleration is slewed within the jerk limit and
 * the velocity profile follows a jerk-limited S-curve. Energy update per step:
 * the step emitted at v2_step lasts dt = 1 / sqrt(v2_step) seconds; during
 * that interval acceleration moves from a_old to a_new at the jerk limit, so
 * the next scheduled speed satisfies v2_next = v2_step + 2 * (a_old+a_new)/2.
 *
 * Braking starts when the conservative jerk-limited stopping distance
 *   (v^2 - ve^2)/(2a) + (v + ve)*a/(2J)   (reaches max deceleration)
 *   (v + ve)*sqrt((v - ve)/J)             (triangular decel profile)
 * reaches the remaining distance, and is released smoothly (jerk back to zero
 * acceleration) before the exit speed.
 */

/* Steps needed to decelerate from v to v_exit with the jerk limit. */
static uint64_t stepgen_ramp_stop_steps(uint32_t v, uint32_t v_exit)
{
    const uint64_t a = (uint64_t)sg.accel_steps_s2;
    const uint64_t jerk = sg.jerk_steps_s3;
    uint64_t delta;

    if (v <= v_exit || a == 0U)
    {
        return 0U;
    }

    delta = (uint64_t)(v - v_exit);

    if (jerk == 0U)
    {
        return ((uint64_t)v * (uint64_t)v -
                (uint64_t)v_exit * (uint64_t)v_exit) /
               (2ULL * a);
    }

    {
        const uint64_t k = (a * a) / jerk;

        if (delta >= k)
        {
            const uint64_t d1 =
                ((uint64_t)v * (uint64_t)v -
                 (uint64_t)v_exit * (uint64_t)v_exit) / (2ULL * a);
            const uint64_t d2 =
                (((uint64_t)v + (uint64_t)v_exit) * a) / (2ULL * jerk);
            return d1 + d2;
        }
        else
        {
            const uint64_t root =
                planner_isqrt64(delta * jerk);
            return (((uint64_t)v + (uint64_t)v_exit) * root) / jerk;
        }
    }
}

static uint8_t stepgen_ramp_braking_needed(uint32_t v,
                                           uint32_t remaining_steps)
{
    uint64_t distance = stepgen_ramp_stop_steps(v, sg.exit_speed_hz);

    if (sg.accel_cur > 0 && sg.jerk_steps_s3 != 0U)
    {
        const uint64_t unwind =
            (((uint64_t)v * (uint64_t)sg.accel_cur) + sg.jerk_steps_s3 - 1U) /
            sg.jerk_steps_s3;
        distance += unwind;
    }

    return (distance >= (uint64_t)remaining_steps) ? 1U : 0U;
}

/* Velocity gain (steps/s) while acceleration ramps from |a| to zero. */
static uint64_t stepgen_ramp_accel_gain_steps_s(uint64_t abs_accel)
{
    if (sg.jerk_steps_s3 == 0U || abs_accel == 0U)
    {
        return 0U;
    }

    return (abs_accel * abs_accel) / (2ULL * sg.jerk_steps_s3);
}

static void stepgen_ramp_schedule_step(void)
{
    uint64_t v2 = sg.v2_cur;
    uint32_t freq;

    if (v2 == 0U)
    {
        v2 = 1U;
    }

    sg.v2_step = v2;
    freq = planner_isqrt64(v2);
    if (freq == 0U)
    {
        freq = 1U;
    }

    stepgen_hw_set_frequency(freq);
}

static void stepgen_ramp_advance_after_step(void)
{
    const int64_t a_max = (int64_t)sg.accel_steps_s2;
    const uint64_t jerk = sg.jerk_steps_s3;
    uint64_t remaining_next;
    uint32_t v;
    uint64_t da_limit;
    int64_t a_old;
    int64_t a_new;
    int64_t target;
    int64_t v2_next;
    uint32_t v_max;

    if (sg.major_steps_done >= sg.major_steps_total)
    {
        return;
    }

    remaining_next = (uint64_t)(sg.major_steps_total - sg.major_steps_done);
    v = planner_isqrt64(sg.v2_step);
    if (v == 0U)
    {
        v = 1U;
    }

    if (jerk != 0U)
    {
        da_limit = jerk / (uint64_t)v;
        if (da_limit == 0U)
        {
            da_limit = 1U;
        }
    }
    else
    {
        da_limit = (uint64_t)(2 * a_max);
    }
    if (da_limit > (uint64_t)(2 * a_max))
    {
        da_limit = (uint64_t)(2 * a_max);
    }

    a_old = (int64_t)sg.accel_cur;
    v_max = planner_isqrt64(sg.v2_max);

    if (sg.v2_step > sg.v2_max)
    {
        /* feed override lowered the target: decelerate, releasing near target */
        const uint64_t gain = stepgen_ramp_accel_gain_steps_s(
            (a_old < 0) ? (uint64_t)(-a_old) : 0U);

        if (a_old < 0 && v <= v_max && (uint64_t)(v_max - v) <= gain)
        {
            target = 0;
        }
        else
        {
            target = -a_max;
        }
    }
    else if (stepgen_ramp_braking_needed(v, (uint32_t)remaining_next) != 0U)
    {
        const uint64_t gain = stepgen_ramp_accel_gain_steps_s(
            (a_old < 0) ? (uint64_t)(-a_old) : 0U);

        if (a_old < 0 && v > sg.exit_speed_hz &&
            (uint64_t)(v - sg.exit_speed_hz) <= gain)
        {
            /* jerk back to zero acceleration to arrive at the exit speed */
            target = 0;
        }
        else
        {
            target = -a_max;
        }
    }
    else if (sg.v2_step < sg.v2_max)
    {
        const uint64_t a_pos = (a_old > 0) ? (uint64_t)a_old : 0U;
        const uint64_t gain_v = stepgen_ramp_accel_gain_steps_s(a_pos);

        /* release acceleration early enough that it ramps down to zero at v_max */
        if (a_pos != 0U && ((uint64_t)v + gain_v) >= (uint64_t)v_max)
        {
            target = 0;
        }
        else
        {
            target = a_max;
        }
    }
    else
    {
        target = 0;
    }

    a_new = a_old;
    if (target > a_new)
    {
        const int64_t diff = target - a_new;
        a_new += (diff > (int64_t)da_limit) ? (int64_t)da_limit : diff;
    }
    else if (target < a_new)
    {
        const int64_t diff = a_new - target;
        a_new -= (diff > (int64_t)da_limit) ? (int64_t)da_limit : diff;
    }

    /* v2_next = v2_step + 2 * average acceleration over the step */
    v2_next = (int64_t)sg.v2_step + (a_old + a_new);

    if (a_new > 0 && v2_next > (int64_t)sg.v2_max)
    {
        v2_next = (int64_t)sg.v2_max;
        a_new = 0;
    }
    if (sg.v2_step > sg.v2_max && v2_next < (int64_t)sg.v2_max)
    {
        v2_next = (int64_t)sg.v2_max;
        if (a_new < 0)
        {
            a_new = 0;
        }
    }
    if (a_new < 0 && v2_next < (int64_t)sg.v2_exit)
    {
        v2_next = (int64_t)sg.v2_exit;
        a_new = 0;
    }
    if (v2_next < 1)
    {
        v2_next = 1;
    }

    sg.accel_cur = (int32_t)a_new;
    sg.v2_cur = (uint64_t)v2_next;
    stepgen_ramp_schedule_step();
}

static void stepgen_hw_timer_start(void)
{
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);

    HAL_TIM_Base_Start_IT(&htim1);
}

static void stepgen_hw_timer_stop(void)
{
    HAL_TIM_Base_Stop_IT(&htim1);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
}

static void stepgen_hw_pulse_timer_start(void)
{
    __HAL_TIM_SET_AUTORELOAD(&htim2, STEP_PULSE_WIDTH_US - 1U);
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

    HAL_TIM_Base_Start_IT(&htim2);
}

static void stepgen_hw_pulse_timer_stop(void)
{
    HAL_TIM_Base_Stop_IT(&htim2);
    __HAL_TIM_SET_COUNTER(&htim2, 0U);
}

static void stepgen_hw_finish_pulse(void)
{
    uint8_t mask = sg_pending_step_low_mask;

    if (mask != 0U)
    {
        stepgen_hw_step_low_mask(mask);
        sg_pending_step_low_mask = 0U;
    }

    stepgen_hw_pulse_timer_stop();

    if (sg.finish_pending)
    {
        /* last pulse of the segment ended: stop TIM1 and publish completion */
        sg.finish_pending = 0U;
        stepgen_finish_segment();
    }
}

static void stepgen_state_clear(void)
{
    sg.busy = 0U;
    sg.held = 0U;
    sg.stage = SG_STAGE_IDLE;
    sg.finish_pending = 0U;
    sg.stage_started_ms = 0U;
    sg.feed_hz = 0U;
    sg.base_feed_hz = 0U;
    sg.major_axis = AXIS_X;
    sg.major_steps_total = 0U;
    sg.major_steps_done = 0U;
    sg.accel_steps_s2 = 0U;
    sg.jerk_steps_s3 = 0U;
    sg.accel_cur = 0;
    sg.v2_cur = 0U;
    sg.v2_step = 0U;
    sg.v2_max = 0U;
    sg.v2_exit = 0U;
    sg.exit_speed_hz = 0U;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        sg.target_steps[i] = 0;
        sg.delta_steps[i] = 0;
        sg.remaining_steps[i] = 0;
        sg.direction[i] = 1U;
        sg.error_accum[i] = 0U;
    }
}

static uint8_t stepgen_all_done(void)
{
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        if (sg.remaining_steps[i] > 0)
        {
            return 0U;
        }
    }

    return 1U;
}

static axis_id_t stepgen_find_major_axis(void)
{
    axis_id_t major = AXIS_X;
    int32_t max_steps = sg.remaining_steps[AXIS_X];

    for (int i = 1; i < AXIS_COUNT; i++)
    {
        if (sg.remaining_steps[i] > max_steps)
        {
            max_steps = sg.remaining_steps[i];
            major = (axis_id_t)i;
        }
    }

    return major;
}

void sg_init(void)
{
    stepgen_state_clear();

    sg_pending_step_low_mask = 0U;

    stepgen_hw_init_outputs();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        sg_dir_levels[i] = 0U; /* DIR pins were just reset by stepgen_hw_init_outputs() */
    }

    stepgen_hw_timer_stop();
    stepgen_hw_pulse_timer_stop();

    stepgen_hw_set_step_low_all();
    stepgen_enable_set(0U);

    sg_last_exit_speed_hz = 0U;

    sg.feed_override_percent = FEED_OVERRIDE_DEFAULT;
}

static uint8_t stepgen_start_internal(const m_segment_t *segment,
                                      uint32_t entry_speed_hz,
                                      uint32_t max_speed_hz,
                                      uint32_t exit_speed_hz,
                                      uint8_t use_planner_max)
{
    uint8_t any_motion = 0U;
    uint8_t dir_changed = 0U;
    uint64_t v2;

    if (segment == 0 || sg.busy || safety_get_estop() || safety_get_alarm())
    {
        return 0U;
    }

    stepgen_state_clear();

    sg.base_feed_hz = (segment->feed != 0U) ? segment->feed : STEPGEN_DEFAULT_FEED_HZ;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        const int32_t current = axis_get_pos((axis_id_t)i);
        const int32_t target = segment->target_steps[i];
        const int32_t delta = target - current;

        sg.target_steps[i] = target;
        sg.delta_steps[i] = delta;

        if (delta >= 0)
        {
            sg.direction[i] = 1U;
            sg.remaining_steps[i] = delta;
        }
        else
        {
            sg.direction[i] = 0U;
            sg.remaining_steps[i] = -delta;
        }

        /* Issue #12: normal motion into an active limit switch is rejected and
           latches an alarm; homing mode watches the switch in homing.c. */
        if (!safety_is_homing_mode() &&
            sg.remaining_steps[i] > 0 &&
            sg.direction[i] == 0U &&
            safety_get_limit((axis_id_t)i))
        {
            safety_raise_fault((uint8_t)(SAFETY_FAULT_LIMIT_X << i));
            stepgen_state_clear();
            return 0U;
        }

        axis_set_target((axis_id_t)i, target);
        if (stepgen_hw_set_dir((axis_id_t)i, sg.direction[i]) != 0U)
        {
            dir_changed = 1U;
        }

        if (sg.remaining_steps[i] > 0)
        {
            any_motion = 1U;
        }
    }

    if (!any_motion)
    {
        return 0U;
    }

    sg.major_axis = stepgen_find_major_axis();
    sg.major_steps_total = (uint32_t)sg.remaining_steps[sg.major_axis];
    sg.major_steps_done = 0U;

    if (use_planner_max != 0U)
    {
        max_speed_hz = planner_max_speed_for_segment(segment,
                                                     sg.delta_steps,
                                                     sg.major_steps_total,
                                                     sg.feed_override_percent);
    }

    if (max_speed_hz == 0U)
    {
        max_speed_hz = 1U;
    }
    if (entry_speed_hz > max_speed_hz)
    {
        entry_speed_hz = max_speed_hz;
    }
    if (exit_speed_hz > max_speed_hz)
    {
        exit_speed_hz = max_speed_hz;
    }

    sg.feed_hz = max_speed_hz;
    sg.accel_steps_s2 = planner_accel_steps_s2();
    sg.jerk_steps_s3 = planner_jerk_steps_s3();
    sg.accel_cur = 0;
    sg.v2_max = (uint64_t)max_speed_hz * (uint64_t)max_speed_hz;
    sg.exit_speed_hz = exit_speed_hz;
    sg.v2_exit = (uint64_t)exit_speed_hz * (uint64_t)exit_speed_hz;

    if (entry_speed_hz == 0U)
    {
        /* start from rest: first step at sqrt(a) so the ramp is finite */
        v2 = (uint64_t)sg.accel_steps_s2;
    }
    else
    {
        v2 = (uint64_t)entry_speed_hz * (uint64_t)entry_speed_hz;
    }
    if (v2 > sg.v2_max)
    {
        v2 = sg.v2_max;
    }
    if (v2 == 0U)
    {
        v2 = 1U;
    }
    sg.v2_cur = v2;

    sg.busy = 1U;
    sg.held = 0U;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        sg.error_accum[i] = 0U;
    }

    sg_pending_step_low_mask = 0U;

    stepgen_hw_pulse_timer_stop();
    stepgen_hw_set_step_low_all();
    stepgen_ramp_schedule_step(); /* ARR for the first step */
    stepgen_begin_start_sequence(dir_changed);

    return 1U;
}

uint8_t sg_start(const m_segment_t *segment)
{
    return stepgen_start_internal(segment, 0U, 0U, 0U, 1U);
}

uint8_t sg_start_planned(const m_segment_t *segment,
                         uint32_t entry_speed_hz,
                         uint32_t max_speed_hz,
                         uint32_t exit_speed_hz)
{
    return stepgen_start_internal(segment, entry_speed_hz, max_speed_hz, exit_speed_hz, 0U);
}

void sg_set_exit_speed(uint32_t exit_speed_hz)
{
    if (!sg.busy)
    {
        return;
    }

    if (exit_speed_hz > sg.feed_hz)
    {
        exit_speed_hz = sg.feed_hz;
    }

    sg.exit_speed_hz = exit_speed_hz;
    sg.v2_exit = (uint64_t)exit_speed_hz * (uint64_t)exit_speed_hz;
}

uint8_t sg_hold(void)
{
    if (!sg.busy || sg.held)
    {
        return 0U;
    }

    sg.held = 1U;
    sg.stage = SG_STAGE_HELD;
    sg.stage_started_ms = HAL_GetTick();

    stepgen_hw_timer_stop();
    stepgen_hw_pulse_timer_stop();

    sg_pending_step_low_mask = 0U;

    stepgen_hw_set_step_low_all();
    stepgen_enable_set(0U);

    return 1U;
}

uint8_t sg_resume(void)
{
    if (!sg.busy || !sg.held)
    {
        return 0U;
    }

    if (safety_get_estop() || safety_get_alarm())
    {
        return 0U;
    }

    sg.held = 0U;

    sg_pending_step_low_mask = 0U;

    stepgen_ramp_schedule_step(); /* re-apply ARR for the next ramp step */
    stepgen_hw_pulse_timer_stop();
    stepgen_hw_set_step_low_all();
    stepgen_begin_start_sequence(0U); /* enable was disabled by hold -> settle path */

    return 1U;
}

void sg_time_tick(void)
{
    uint8_t pulse_mask = 0U;

    if (!sg.busy || sg.held || sg.stage != SG_STAGE_RUNNING)
    {
        return;
    }

    if (safety_get_estop() || safety_get_alarm())
    {
        stepgen_finish_segment();
        return;
    }

    if (!safety_is_homing_mode())
    {
        for (int i = 0; i < AXIS_COUNT; i++)
        {
            if (sg.remaining_steps[i] > 0 &&
                sg.direction[i] == 0U &&
                safety_get_limit((axis_id_t)i))
            {
                safety_raise_fault((uint8_t)(SAFETY_FAULT_LIMIT_X << i));
                sg_stop();
                return;
            }
        }
    }

    if (sg_pending_step_low_mask != 0U)
    {
        stepgen_hw_finish_pulse();
    }

    if (!sg.busy || sg.finish_pending)
    {
        /* segment finished in finish_pulse(), or still waiting for TIM2 to end the last pulse */
        return;
    }

    if (sg.major_steps_done >= sg.major_steps_total)
    {
        for (int i = 0; i < AXIS_COUNT; i++)
        {
            axis_set_pos((axis_id_t)i, sg.target_steps[i]);
            sg.remaining_steps[i] = 0;
        }

        sg_stop();
        return;
    }

    if (sg.remaining_steps[sg.major_axis] > 0)
    {
        pulse_mask |= (1U << sg.major_axis);
    }

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        if (i == (int)sg.major_axis)
        {
            continue;
        }

        if (sg.remaining_steps[i] <= 0)
        {
            continue;
        }

        sg.error_accum[i] += stepgen_abs32(sg.delta_steps[i]);

        if (sg.error_accum[i] >= sg.major_steps_total)
        {
            pulse_mask |= (1U << i);
            sg.error_accum[i] -= sg.major_steps_total;
        }
    }

    if (pulse_mask != 0U)
    {
        stepgen_hw_step_high_mask(pulse_mask);
        sg_pending_step_low_mask = pulse_mask;
        stepgen_hw_pulse_timer_start();
    }

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        if (!(pulse_mask & (1U << i)))
        {
            continue;
        }

        if (sg.remaining_steps[i] > 0)
        {
            int32_t current = axis_get_pos((axis_id_t)i);

            if (sg.direction[i])
            {
                current++;
            }
            else
            {
                current--;
            }

            axis_set_pos((axis_id_t)i, current);
            sg.remaining_steps[i]--;
        }

        if (sg.remaining_steps[i] == 0)
        {
            axis_set_pos((axis_id_t)i, sg.target_steps[i]);
        }
    }

    if (pulse_mask & (1U << sg.major_axis))
    {
        sg.major_steps_done++;
    }

    if (stepgen_all_done())
    {
        for (int i = 0; i < AXIS_COUNT; i++)
        {
            axis_set_pos((axis_id_t)i, sg.target_steps[i]);
            sg.remaining_steps[i] = 0;
        }

        /* Issue #26: keep TIM1/TIM2 running so TIM2 ends the last STEP pulse with
           the full STEP_PULSE_WIDTH_US width; the TIM2 callback (or the next TIM1
           tick at very high feed rates) then calls stepgen_finish_segment(). */
        sg.finish_pending = 1U;
    }
    else
    {
        stepgen_ramp_advance_after_step();
    }
}

static void stepgen_stop_internal(uint8_t disable_drivers)
{
    stepgen_hw_timer_stop();
    stepgen_hw_pulse_timer_stop();

    sg_pending_step_low_mask = 0U;

    stepgen_hw_set_step_low_all();
    if (disable_drivers != 0U)
    {
        stepgen_enable_set(0U);
    }
    else if (sg_enable_active != 0U)
    {
        sg_enable_last_active_ms = HAL_GetTick();
    }

    sg_last_exit_speed_hz = 0U;

    stepgen_state_clear();
}

void sg_stop(void)
{
    stepgen_stop_internal(1U);
}

void sg_stop_keep_enable(void)
{
    stepgen_stop_internal(0U);
}

void sg_run_idle(void)
{
    if (sg.busy)
    {
        if (!sg.held)
        {
            stepgen_process_start_sequence();
        }
        return;
    }

    if (!sg_enable_active)
    {
        return;
    }

    if ((HAL_GetTick() - sg_enable_last_active_ms) >= STEPGEN_ENABLE_IDLE_TIMEOUT_MS)
    {
        stepgen_enable_set(0U);
    }
}

uint8_t sg_is_busy(void)
{
    return sg.busy;
}

int32_t sg_get_remaining_steps(axis_id_t axis)
{
    if (!axis_check(axis))
    {
        return 0;
    }

    return sg.remaining_steps[axis];
}

void sg_set_f_override(uint16_t percent)
{
    if (percent < FEED_OVERRIDE_MIN)
    {
        percent = FEED_OVERRIDE_MIN;
    }

    if (percent > FEED_OVERRIDE_MAX)
    {
        percent = FEED_OVERRIDE_MAX;
    }

    sg.feed_override_percent = percent;

    if (sg.busy)
    {
        /* Recompute the target speed (override + per-axis limits). The ramp
           approaches the new target respecting the acceleration limit; the
           timer period is never rewritten abruptly. */
        m_segment_t seg = m_segment_t_default();
        uint32_t limited;

        seg.feed = sg.base_feed_hz;
        limited = planner_max_speed_for_segment(&seg,
                                                sg.delta_steps,
                                                sg.major_steps_total,
                                                sg.feed_override_percent);
        if (limited == 0U)
        {
            limited = 1U;
        }

        sg.feed_hz = limited;
        sg.v2_max = (uint64_t)limited * (uint64_t)limited;

        if (sg.exit_speed_hz > limited)
        {
            sg.exit_speed_hz = limited;
            sg.v2_exit = (uint64_t)limited * (uint64_t)limited;
        }
    }
}

uint16_t sg_get_f_override(void)
{
    return sg.feed_override_percent;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        sg_time_tick();
    }
    else if (htim->Instance == TIM2)
    {
        stepgen_hw_finish_pulse();
    }
}

uint32_t sg_get_base_feed_hz(void)
{
    return sg.base_feed_hz;
}

uint32_t sg_get_effective_feed_hz(void)
{
    return sg.feed_hz;
}

uint32_t sg_get_current_speed_hz(void)
{
    if (!sg.busy)
    {
        return 0U;
    }

    return planner_isqrt64((sg.v2_step != 0U) ? sg.v2_step : sg.v2_cur);
}

uint32_t sg_get_last_exit_speed_hz(void)
{
    return sg_last_exit_speed_hz;
}
