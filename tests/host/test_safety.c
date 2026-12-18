#include "test_util.h"
#include "mock_hal.h"
#include "safety.h"
#include "axis_t.h"
#include "config_cm4.h"
#include "main.h"

static void setup(void)
{
    mock_hal_reset();
    safety_init();
}

static void run_safety_samples(int samples)
{
    for (int i = 0; i < samples; i++)
    {
        safety_run();
    }
}

static void estop_debounce_and_latch(void)
{
    setup();

    CHECK_EQ(safety_get_estop(), 0);
    CHECK_EQ(safety_get_alarm(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0U);

    /* glitch shorter than debounce window is ignored */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES - 1);
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_estop(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0U);

    /* stable E-stop latches after SAFETY_DEBOUNCE_SAMPLES consecutive samples */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES - 1);
    CHECK_EQ(safety_get_estop(), 0);
    run_safety_samples(1);
    CHECK_EQ(safety_get_estop(), 1);
    CHECK_EQ(safety_get_alarm(), 0);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_ESTOP);

    /* releasing the button (debounced) does not clear the latched fault */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_estop(), 1);

    safety_reset();
    CHECK_EQ(safety_get_estop(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0U);

    /* reset while the emergency stop is still active must not clear it */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();
    CHECK_EQ(safety_get_estop(), 1);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_ESTOP);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();
    CHECK_EQ(safety_get_estop(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0U);
}

static void driver_alarm_pins_latch_alarm_with_bits(void)
{
    struct
    {
        GPIO_TypeDef *port;
        uint16_t pin;
        uint8_t bit;
    } alarms[AXIS_COUNT] = {
        { X_ALARM_GPIO_Port, X_ALARM_Pin, SAFETY_FAULT_ALARM_X },
        { Y_ALARM_GPIO_Port, Y_ALARM_Pin, SAFETY_FAULT_ALARM_Y },
        { Z_ALARM_GPIO_Port, Z_ALARM_Pin, SAFETY_FAULT_ALARM_Z }
    };

    setup();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        mock_hal_set_input(alarms[i].port, alarms[i].pin, 0);
        run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
        CHECK_EQ(safety_get_alarm(), 1);
        CHECK_EQ(safety_get_estop(), 0);
        CHECK_EQ(safety_get_fault_mask(), alarms[i].bit);

        /* reset blocked while the driver still reports an alarm */
        safety_reset();
        CHECK_EQ(safety_get_alarm(), 1);
        CHECK_EQ(safety_get_fault_mask(), alarms[i].bit);

        mock_hal_set_input(alarms[i].port, alarms[i].pin, 1);
        run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
        CHECK_EQ(safety_get_alarm(), 1);

        safety_reset();
        CHECK_EQ(safety_get_alarm(), 0);
        CHECK_EQ(safety_get_fault_mask(), 0U);
    }
}

static void limit_inputs_are_debounced_per_axis(void)
{
    setup();

    CHECK_EQ(safety_get_limit(AXIS_X), 0);
    CHECK_EQ(safety_get_limit(AXIS_Y), 0);
    CHECK_EQ(safety_get_limit(AXIS_Z), 0);

    /* glitch on X limit is filtered */
    mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES - 1);
    mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_limit(AXIS_X), 0);

    mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_limit(AXIS_X), 1);
    CHECK_EQ(safety_get_limit(AXIS_Y), 0);
    CHECK_EQ(safety_get_limit(AXIS_Z), 0);

    mock_hal_set_input(Y_LIMIT_GPIO_Port, Y_LIMIT_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_limit(AXIS_Y), 1);
    CHECK_EQ(safety_get_limit(AXIS_Z), 0);

    mock_hal_set_input(Z_LIMIT_GPIO_Port, Z_LIMIT_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_limit(AXIS_Z), 1);

    mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_limit(AXIS_X), 0);

    CHECK_EQ(safety_get_limit((axis_id_t)7), 0);
}

static void raised_faults_and_homing_mode(void)
{
    setup();

    CHECK_EQ(safety_is_homing_mode(), 0);
    safety_set_homing_mode(1);
    CHECK_EQ(safety_is_homing_mode(), 1);
    safety_set_homing_mode(0);
    CHECK_EQ(safety_is_homing_mode(), 0);

    safety_raise_fault(SAFETY_FAULT_LIMIT_Y);
    CHECK_EQ(safety_get_alarm(), 1);
    CHECK_EQ(safety_get_fault_mask(), (uint8_t)SAFETY_FAULT_LIMIT_Y);

    safety_raise_fault(SAFETY_FAULT_HOMING);
    CHECK_EQ(safety_get_fault_mask(),
             (uint8_t)(SAFETY_FAULT_LIMIT_Y | SAFETY_FAULT_HOMING));

    safety_reset();
    CHECK_EQ(safety_get_alarm(), 0);
    CHECK_EQ(safety_get_fault_mask(), 0U);

    /* an active E-stop is reported as alarm only if raised explicitly */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    CHECK_EQ(safety_get_estop(), 1);
    CHECK_EQ(safety_get_alarm(), 0);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    run_safety_samples(SAFETY_DEBOUNCE_SAMPLES);
    safety_reset();
}

int main(void)
{
    RUN_TEST(estop_debounce_and_latch);
    RUN_TEST(driver_alarm_pins_latch_alarm_with_bits);
    RUN_TEST(limit_inputs_are_debounced_per_axis);
    RUN_TEST(raised_faults_and_homing_mode);

    return test_summary("safety");
}
