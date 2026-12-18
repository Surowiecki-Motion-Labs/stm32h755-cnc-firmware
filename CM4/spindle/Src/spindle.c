#include "spindle.h"
#include "main.h"

extern TIM_HandleTypeDef htim3;

static spindle_t global_spindle;
static uint8_t spindle_hw_enabled = 0U;
static uint16_t spindle_pwm_compare = 0U;
static uint16_t spindle_pwm_permille = 0U;

static int32_t spindle_apply_override(int32_t base_rpm, uint16_t percent)
{
    int32_t effective;

    if (base_rpm <= 0)
    {
        return 0;
    }

    if (percent < SPINDLE_OVERRIDE_MIN)
    {
        percent = SPINDLE_OVERRIDE_MIN;
    }

    if (percent > SPINDLE_OVERRIDE_MAX)
    {
        percent = SPINDLE_OVERRIDE_MAX;
    }

    effective = (int32_t)(((int64_t)base_rpm * (int64_t)percent) / (int64_t)PERCENT_SCALE);

    if (effective > SPINDLE_RPM_MAX)
    {
        effective = SPINDLE_RPM_MAX;
    }

    if (effective > 0 && effective < SPINDLE_RPM_MIN)
    {
        effective = SPINDLE_RPM_MIN;
    }

    return effective;
}

static uint16_t spindle_rpm_to_compare(int32_t effective_rpm)
{
    uint64_t compare;

    if (effective_rpm <= 0)
    {
        return 0U;
    }

    compare = ((uint64_t)effective_rpm * (uint64_t)SPINDLE_PWM_PERIOD_TICKS) /
              (uint64_t)SPINDLE_RPM_MAX;

    if (compare > (uint64_t)SPINDLE_PWM_PERIOD_TICKS)
    {
        compare = (uint64_t)SPINDLE_PWM_PERIOD_TICKS;
    }

    return (uint16_t)compare;
}

/* Applies the logical spindle state to the hardware outputs. */
static void spindle_hw_update(void)
{
    if (global_spindle.on)
    {
        const uint16_t compare = spindle_rpm_to_compare(global_spindle.effective_rpm);

        spindle_pwm_compare = compare;
        spindle_pwm_permille = (uint16_t)(((uint32_t)compare * 1000U) /
                                          SPINDLE_PWM_PERIOD_TICKS);

        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)compare);

        HAL_GPIO_WritePin(
            SPINDLE_DIR_GPIO_Port,
            SPINDLE_DIR_Pin,
            global_spindle.dir_cw ? SPINDLE_DIR_CW_STATE : SPINDLE_DIR_CCW_STATE
        );
        HAL_GPIO_WritePin(
            SPINDLE_ENA_GPIO_Port,
            SPINDLE_ENA_Pin,
            SPINDLE_ENA_ACTIVE_STATE
        );

        spindle_hw_enabled = 1U;
    }
    else
    {
        spindle_pwm_compare = 0U;
        spindle_pwm_permille = 0U;

        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);

        HAL_GPIO_WritePin(
            SPINDLE_DIR_GPIO_Port,
            SPINDLE_DIR_Pin,
            global_spindle.dir_cw ? SPINDLE_DIR_CW_STATE : SPINDLE_DIR_CCW_STATE
        );
        HAL_GPIO_WritePin(
            SPINDLE_ENA_GPIO_Port,
            SPINDLE_ENA_Pin,
            SPINDLE_ENA_INACTIVE_STATE
        );

        spindle_hw_enabled = 0U;
    }
}

static void spindle_configure_outputs(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;

    gpio_init.Pin = SPINDLE_DIR_Pin;
    HAL_GPIO_Init(SPINDLE_DIR_GPIO_Port, &gpio_init);

    gpio_init.Pin = SPINDLE_ENA_Pin;
    HAL_GPIO_Init(SPINDLE_ENA_GPIO_Port, &gpio_init);
}

void spindle_init(void)
{
    global_spindle = spindle_t_default();
    spindle_hw_enabled = 0U;
    spindle_pwm_compare = 0U;
    spindle_pwm_permille = 0U;

    spindle_configure_outputs();
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    spindle_hw_update();
}

void spindle_start(int32_t rpm, uint8_t direction_cw)
{
    global_spindle.dir_cw = direction_cw ? 1U : 0U;
    global_spindle.on = 1;
    spindle_set_base_rpm(rpm);
}

void spindle_stop(void)
{
    global_spindle.on = 0;
    global_spindle.effective_rpm = 0;
    spindle_hw_update();
}

void spindle_set_base_rpm(int32_t rpm)
{
    if (rpm < 0)
    {
        rpm = 0;
    }

    if (rpm > SPINDLE_RPM_MAX)
    {
        rpm = SPINDLE_RPM_MAX;
    }

    if (rpm > 0 && rpm < SPINDLE_RPM_MIN)
    {
        rpm = SPINDLE_RPM_MIN;
    }

    global_spindle.base_rpm = rpm;

    if (global_spindle.on)
    {
        global_spindle.effective_rpm = spindle_apply_override(global_spindle.base_rpm,
                                                              global_spindle.override_percent);
    }
    else
    {
        global_spindle.effective_rpm = 0;
    }

    spindle_hw_update();
}

void spindle_set_override_percent(uint16_t percent)
{
    if (percent < SPINDLE_OVERRIDE_MIN)
    {
        percent = SPINDLE_OVERRIDE_MIN;
    }

    if (percent > SPINDLE_OVERRIDE_MAX)
    {
        percent = SPINDLE_OVERRIDE_MAX;
    }

    global_spindle.override_percent = percent;

    if (global_spindle.on)
    {
        global_spindle.effective_rpm = spindle_apply_override(global_spindle.base_rpm,
                                                              global_spindle.override_percent);
    }
    else
    {
        global_spindle.effective_rpm = 0;
    }

    spindle_hw_update();
}

uint8_t spindle_is_on(void)
{
    return global_spindle.on;
}

int32_t spindle_get_base_rpm(void)
{
    return global_spindle.base_rpm;
}

int32_t spindle_get_effective_rpm(void)
{
    return global_spindle.effective_rpm;
}

uint16_t spindle_get_override_percent(void)
{
    return global_spindle.override_percent;
}

uint8_t spindle_get_direction_cw(void)
{
    return global_spindle.dir_cw;
}

uint8_t spindle_get_hw_enabled(void)
{
    return spindle_hw_enabled;
}

uint16_t spindle_get_pwm_compare(void)
{
    return spindle_pwm_compare;
}

uint16_t spindle_get_pwm_duty_permille(void)
{
    return spindle_pwm_permille;
}
