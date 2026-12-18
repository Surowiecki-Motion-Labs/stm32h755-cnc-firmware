#include "test_util.h"
#include "mock_hal.h"
#include "homing.h"
#include "stepgen.h"
#include "axis.h"
#include "safety.h"
#include "config_cm4.h"
#include "main.h"

extern void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#define ARR_FOR_FEED(feed) (((STEPGEN_TIMER_BASE_HZ + ((feed) / 2U)) / (feed)) - 1U)

static const uint32_t kFastArr = ARR_FOR_FEED(HOMING_FAST_FEED_STEPS_S);
static const uint32_t kSlowArr = ARR_FOR_FEED(HOMING_SLOW_FEED_STEPS_S);
static const uint32_t kBackoffArr = ARR_FOR_FEED(HOMING_BACKOFF_FEED_STEPS_S);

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
    homing_init();
}

static void control_cycle(void)
{
    safety_run();
    homing_run();
    sg_run_idle();
}

static void control_cycles(int count)
{
    for (int i = 0; i < count; i++)
    {
        control_cycle();
    }
}

static void settle_until_running(void)
{
    for (int i = 0; i < 2000 && !mock_hal.tim_running[0]; i++)
    {
        mock_hal.tick_ms += 1;
        control_cycle();
    }
}

static void run_steps(int count)
{
    for (int i = 0; i < count; i++)
    {
        tick_tim1();
        tick_tim2();
    }
}

static void limit_pin(axis_id_t axis, int level)
{
    switch (axis)
    {
        case AXIS_X: mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, level); break;
        case AXIS_Y: mock_hal_set_input(Y_LIMIT_GPIO_Port, Y_LIMIT_Pin, level); break;
        case AXIS_Z: mock_hal_set_input(Z_LIMIT_GPIO_Port, Z_LIMIT_Pin, level); break;
        default: break;
    }
}

static void limit_pin_debounced(axis_id_t axis, int level)
{
    limit_pin(axis, level);
    for (int i = 0; i < (int)SAFETY_DEBOUNCE_SAMPLES; i++)
    {
        safety_run();
    }
}

/*
 * Drives one axis from an active FAST_SEEK to homed through the full two-stage
 * sequence: fast seek -> coarse back-off -> slow re-seek -> final back-off.
 */
static void finish_axis_after_fast_seek_started(axis_id_t axis)
{
    const int32_t offset = axis_get_config_home_offset(axis);
    const int32_t start_pos = axis_get_pos(axis);

    CHECK_EQ(sg_is_busy(), 1);
    CHECK_EQ(mock_hal.tim_running[0], 1);
    CHECK_EQ(mock_hal.tim_arr[0], kFastArr);

    run_steps(20);
    CHECK(axis_get_pos(axis) < start_pos); /* fast seek in negative direction */

    /* fast seek hits the switch: stop, reset coordinate, coarse back-off */
    limit_pin_debounced(axis, 0);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(axis_get_pos(axis), offset);
    CHECK_EQ(safety_is_homing_mode(), 1);

    settle_until_running();
    CHECK_EQ(mock_hal.tim_arr[0], kBackoffArr);
    run_steps(10);
    CHECK(axis_get_pos(axis) > offset);
    limit_pin_debounced(axis, 1);
    run_steps((int)HOMING_BACKOFF_STEPS - 10);

    control_cycle(); /* coarse back-off complete -> starts slow re-seek */
    settle_until_running();
    CHECK_EQ(mock_hal.tim_arr[0], kSlowArr);
    CHECK_EQ(axis_get_pos(axis), offset + (int32_t)HOMING_BACKOFF_STEPS);

    run_steps(20);
    CHECK(axis_get_pos(axis) < offset + (int32_t)HOMING_BACKOFF_STEPS);

    /* slow re-seek hits the switch: final back-off from offset */
    limit_pin_debounced(axis, 0);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(axis_get_pos(axis), offset);

    settle_until_running();
    CHECK_EQ(mock_hal.tim_arr[0], kBackoffArr);
    run_steps(10);
    CHECK(axis_get_pos(axis) > offset);
    limit_pin_debounced(axis, 1);
    run_steps((int)HOMING_FINAL_BACKOFF_STEPS - 10);

    control_cycle(); /* final back-off complete: axis homed */
    CHECK_EQ(axis_get_is_homed(axis), 1);
    CHECK_EQ(axis_get_pos(axis), offset);
    CHECK_EQ(axis_get_target(axis), offset);
}

static void homing_runs_two_stage_and_keeps_busy_visible(void)
{
    setup();

    CHECK_EQ(homing_is_busy(), 0);
    homing_start_axis(AXIS_X);
    CHECK_EQ(homing_is_busy(), 1);

    control_cycle(); /* first cycle launches the fast seek move */
    CHECK_EQ(safety_is_homing_mode(), 1);
    settle_until_running();

    finish_axis_after_fast_seek_started(AXIS_X);
    CHECK_EQ(homing_is_busy(), 1); /* busy visible for one more published cycle */
    CHECK_EQ(axis_get_is_homed(AXIS_X), 1);
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 0);
    CHECK_EQ(axis_get_is_homed(AXIS_Z), 0);

    control_cycle();
    CHECK_EQ(homing_is_busy(), 0);
    CHECK_EQ(safety_is_homing_mode(), 0);
    CHECK_EQ(sg_is_busy(), 0);

    /* further cycles do nothing */
    control_cycle();
    CHECK_EQ(homing_is_busy(), 0);
}

static void active_limit_at_start_skips_fast_seek(void)
{
    setup();

    limit_pin_debounced(AXIS_X, 0);
    homing_start_axis(AXIS_X);
    control_cycle(); /* starts coarse back-off immediately, no negative seek */

    CHECK_EQ(axis_get_pos(AXIS_X), axis_get_config_home_offset(AXIS_X));
    settle_until_running();
    CHECK_EQ(mock_hal.tim_arr[0], kBackoffArr);
    run_steps(10);
    CHECK_EQ(axis_get_pos(AXIS_X), 10); /* positive back-off only */
    limit_pin_debounced(AXIS_X, 1);
    run_steps((int)HOMING_BACKOFF_STEPS - 10);

    control_cycle(); /* coarse back-off complete -> slow re-seek */
    settle_until_running();
    CHECK_EQ(mock_hal.tim_arr[0], kSlowArr);
    run_steps(20);
    CHECK_EQ(axis_get_pos(AXIS_X), (int32_t)HOMING_BACKOFF_STEPS - 20);

    limit_pin_debounced(AXIS_X, 0);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(axis_get_pos(AXIS_X), axis_get_config_home_offset(AXIS_X));

    settle_until_running();
    run_steps(10);
    limit_pin_debounced(AXIS_X, 1);
    run_steps((int)HOMING_FINAL_BACKOFF_STEPS - 10);
    control_cycle();

    CHECK_EQ(axis_get_is_homed(AXIS_X), 1);
    CHECK_EQ(axis_get_pos(AXIS_X), axis_get_config_home_offset(AXIS_X));
    CHECK_EQ(homing_is_busy(), 1);
    control_cycle();
    CHECK_EQ(homing_is_busy(), 0);
}

static void selected_axes_home_sequentially(void)
{
    setup();

    homing_start_selected(1, 0, 1);
    CHECK_EQ(homing_is_busy(), 1);

    control_cycle(); /* start X fast seek */
    settle_until_running();
    finish_axis_after_fast_seek_started(AXIS_X);
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 0);

    control_cycle(); /* start Z fast seek */
    settle_until_running();
    finish_axis_after_fast_seek_started(AXIS_Z);
    CHECK_EQ(axis_get_is_homed(AXIS_X), 1);
    CHECK_EQ(axis_get_is_homed(AXIS_Y), 0);
    CHECK_EQ(axis_get_is_homed(AXIS_Z), 1);
    CHECK_EQ(homing_is_busy(), 1);

    control_cycle(); /* completion edge 1 -> 0 */
    CHECK_EQ(homing_is_busy(), 0);
}

static void timeout_without_limit_raises_homing_fault(void)
{
    setup();

    homing_start_axis(AXIS_X);
    control_cycle();
    settle_until_running();

    run_steps((int)HOMING_MAX_TRAVEL_STEPS + 2);
    control_cycle();

    CHECK_EQ(homing_is_busy(), 0);
    CHECK_EQ(axis_get_is_homed(AXIS_X), 0);
    CHECK_EQ(safety_get_alarm(), 1);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_HOMING);
    CHECK_EQ(safety_is_homing_mode(), 0);
    CHECK_EQ(sg_is_busy(), 0);

    safety_reset();
    CHECK_EQ(safety_get_alarm(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0U);
}

static void estop_aborts_homing_and_stops_motion(void)
{
    setup();

    homing_start_axis(AXIS_X);
    control_cycle();
    settle_until_running();
    run_steps(10);
    CHECK_EQ(axis_get_pos(AXIS_X), -10);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);

    CHECK_EQ(safety_get_estop(), 1);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_ESTOP);
    CHECK_EQ(homing_is_busy(), 0);
    CHECK_EQ(safety_is_homing_mode(), 0);
    CHECK_EQ(sg_is_busy(), 0);
    CHECK_EQ(mock_hal.tim_running[0], 0);
    CHECK_EQ(mock_hal.gpioe_out & (1U << 7), (1U << 7)); /* ENA disabled (active-low) */
    CHECK_EQ(axis_get_is_homed(AXIS_X), 0);

    /* no further steps while the fault is latched */
    run_steps(5);
    CHECK_EQ(axis_get_pos(AXIS_X), -10);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();
    CHECK_EQ(safety_get_estop(), 0);
}

static void fault_blocks_new_homing_request(void)
{
    setup();

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    homing_start_all();
    CHECK_EQ(homing_is_busy(), 0);
    CHECK_EQ(axis_all_is_homed(), 0);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();

    mock_hal_set_input(X_ALARM_GPIO_Port, X_ALARM_Pin, 0);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    homing_start_all();
    CHECK_EQ(homing_is_busy(), 0);

    mock_hal_set_input(X_ALARM_GPIO_Port, X_ALARM_Pin, 1);
    control_cycles((int)SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();
}

static void idle_homing_run_is_a_noop(void)
{
    setup();

    homing_run();

    CHECK_EQ(homing_is_busy(), 0);
    CHECK_EQ(axis_all_is_homed(), 0);
}

int main(void)
{
    RUN_TEST(homing_runs_two_stage_and_keeps_busy_visible);
    RUN_TEST(active_limit_at_start_skips_fast_seek);
    RUN_TEST(selected_axes_home_sequentially);
    RUN_TEST(timeout_without_limit_raises_homing_fault);
    RUN_TEST(estop_aborts_homing_and_stops_motion);
    RUN_TEST(fault_blocks_new_homing_request);
    RUN_TEST(idle_homing_run_is_a_noop);

    return test_summary("homing");
}
