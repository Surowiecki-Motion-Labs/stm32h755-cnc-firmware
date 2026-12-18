#include "test_util.h"
#include "mock_hal.h"
#include "safety.h"
#include "axis_t.h"
#include "main.h"

static void setup(void)
{
    mock_hal_reset();
    safety_init();
}

static void estop_is_latched_until_reset_and_released(void)
{
    setup();

    CHECK_EQ(safety_get_estop(), 0);
    CHECK_EQ(safety_get_alarm(), 0);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    safety_run();
    CHECK_EQ(safety_get_estop(), 1);
    CHECK_EQ(safety_get_alarm(), 0);

    /* releasing the button does not clear the latched fault */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    safety_run();
    CHECK_EQ(safety_get_estop(), 1);

    safety_reset();
    CHECK_EQ(safety_get_estop(), 0);

    /* reset while the emergency stop is still active must not clear it */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    safety_run();
    safety_reset();
    CHECK_EQ(safety_get_estop(), 1);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    safety_reset();
    CHECK_EQ(safety_get_estop(), 0);
}

static void driver_alarm_pins_latch_alarm(void)
{
    struct
    {
        GPIO_TypeDef *port;
        uint16_t pin;
    } alarms[AXIS_COUNT] = {
        { X_ALARM_GPIO_Port, X_ALARM_Pin },
        { Y_ALARM_GPIO_Port, Y_ALARM_Pin },
        { Z_ALARM_GPIO_Port, Z_ALARM_Pin }
    };

    setup();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        mock_hal_set_input(alarms[i].port, alarms[i].pin, 0);
        safety_run();
        CHECK_EQ(safety_get_alarm(), 1);
        CHECK_EQ(safety_get_estop(), 0);

        /* reset blocked while the driver still reports an alarm */
        safety_reset();
        CHECK_EQ(safety_get_alarm(), 1);

        mock_hal_set_input(alarms[i].port, alarms[i].pin, 1);
        safety_run();
        CHECK_EQ(safety_get_alarm(), 1);

        safety_reset();
        CHECK_EQ(safety_get_alarm(), 0);
    }
}

static void limit_inputs_are_read_per_axis(void)
{
    setup();

    CHECK_EQ(safety_get_limit(AXIS_X), 0);
    CHECK_EQ(safety_get_limit(AXIS_Y), 0);
    CHECK_EQ(safety_get_limit(AXIS_Z), 0);

    mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 0);
    CHECK_EQ(safety_get_limit(AXIS_X), 1);
    CHECK_EQ(safety_get_limit(AXIS_Y), 0);
    CHECK_EQ(safety_get_limit(AXIS_Z), 0);

    mock_hal_set_input(Y_LIMIT_GPIO_Port, Y_LIMIT_Pin, 0);
    CHECK_EQ(safety_get_limit(AXIS_Y), 1);
    CHECK_EQ(safety_get_limit(AXIS_Z), 0);

    mock_hal_set_input(Z_LIMIT_GPIO_Port, Z_LIMIT_Pin, 0);
    CHECK_EQ(safety_get_limit(AXIS_Z), 1);

    mock_hal_set_input(X_LIMIT_GPIO_Port, X_LIMIT_Pin, 1);
    CHECK_EQ(safety_get_limit(AXIS_X), 0);

    CHECK_EQ(safety_get_limit((axis_id_t)7), 0);
}

static void raised_alarm_and_homing_mode(void)
{
    setup();

    CHECK_EQ(safety_is_homing_mode(), 0);
    safety_set_homing_mode(1);
    CHECK_EQ(safety_is_homing_mode(), 1);
    safety_set_homing_mode(0);
    CHECK_EQ(safety_is_homing_mode(), 0);

    safety_raise_alarm();
    CHECK_EQ(safety_get_alarm(), 1);
    safety_reset();
    CHECK_EQ(safety_get_alarm(), 0);

    /* an active E-stop is reported as alarm only if raised explicitly */
    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 0);
    safety_run();
    CHECK_EQ(safety_get_estop(), 1);
    CHECK_EQ(safety_get_alarm(), 0);

    mock_hal_set_input(ESTOP_GPIO_Port, ESTOP_Pin, 1);
    safety_reset();
}

int main(void)
{
    RUN_TEST(estop_is_latched_until_reset_and_released);
    RUN_TEST(driver_alarm_pins_latch_alarm);
    RUN_TEST(limit_inputs_are_read_per_axis);
    RUN_TEST(raised_alarm_and_homing_mode);

    return test_summary("safety");
}
