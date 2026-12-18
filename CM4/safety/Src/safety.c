#include "safety.h"
#include "axis.h"
#include "main.h"
#include "config_cm4.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} safety_pin_t;

static const safety_pin_t safety_limit_pins[AXIS_COUNT] =
{
    [AXIS_X] = { X_LIMIT_GPIO_Port, X_LIMIT_Pin },
    [AXIS_Y] = { Y_LIMIT_GPIO_Port, Y_LIMIT_Pin },
    [AXIS_Z] = { Z_LIMIT_GPIO_Port, Z_LIMIT_Pin }
};

static const safety_pin_t safety_alarm_pins[AXIS_COUNT] =
{
    [AXIS_X] = { X_ALARM_GPIO_Port, X_ALARM_Pin },
    [AXIS_Y] = { Y_ALARM_GPIO_Port, Y_ALARM_Pin },
    [AXIS_Z] = { Z_ALARM_GPIO_Port, Z_ALARM_Pin }
};

static safety_t global_safety;
static uint8_t safety_homing_mode = 0U;

static void safety_configure_input(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef init = {0};

    init.Pin = pin;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(port, &init);
}

static uint8_t safety_pin_is_active(const safety_pin_t *pin_cfg, GPIO_PinState active_state)
{
    return ((int)HAL_GPIO_ReadPin(pin_cfg->port, pin_cfg->pin) == (int)active_state) ? 1U : 0U;
}

static uint8_t safety_estop_input_active(void)
{
    return ((int)HAL_GPIO_ReadPin(SAFETY_ESTOP_PORT, SAFETY_ESTOP_PIN) ==
            (int)SAFETY_ESTOP_ACTIVE_STATE) ? 1U : 0U;
}

static uint8_t safety_driver_alarm_input_active(void)
{
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        if (safety_pin_is_active(&safety_alarm_pins[i], SAFETY_ALARM_ACTIVE_STATE))
        {
            return 1U;
        }
    }

    return 0U;
}

void safety_init(void)
{
    global_safety = safety_t_default();
    safety_homing_mode = 0U;

    safety_configure_input(SAFETY_ESTOP_PORT, SAFETY_ESTOP_PIN);

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        safety_configure_input(safety_limit_pins[i].port, safety_limit_pins[i].pin);
        safety_configure_input(safety_alarm_pins[i].port, safety_alarm_pins[i].pin);
    }
}

void safety_run(void)
{
    if (safety_estop_input_active())
    {
        global_safety.is_estop = 1U;
    }

    if (safety_driver_alarm_input_active())
    {
        global_safety.is_alarm = 1U;
    }
}

uint8_t safety_get_alarm(void)
{
    return global_safety.is_alarm;
}

uint8_t safety_get_estop(void)
{
    return global_safety.is_estop;
}

void safety_reset(void)
{
    if (!safety_estop_input_active())
    {
        global_safety.is_estop = 0U;
    }

    if (!safety_driver_alarm_input_active())
    {
        global_safety.is_alarm = 0U;
    }
}

void safety_raise_alarm(void)
{
    global_safety.is_alarm = 1U;
}

uint8_t safety_get_limit(axis_id_t axis)
{
    if (!axis_check(axis))
    {
        return 0U;
    }

    return safety_pin_is_active(&safety_limit_pins[axis], SAFETY_LIMIT_ACTIVE_STATE);
}

void safety_set_homing_mode(uint8_t active)
{
    safety_homing_mode = active ? 1U : 0U;
}

uint8_t safety_is_homing_mode(void)
{
    return safety_homing_mode;
}
