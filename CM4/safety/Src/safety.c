#include "safety.h"
#include "axis.h"
#include "main.h"
#include "config_cm4.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} safety_pin_t;

typedef enum
{
    SAFETY_IN_ESTOP = 0,
    SAFETY_IN_ALARM_X,
    SAFETY_IN_ALARM_Y,
    SAFETY_IN_ALARM_Z,
    SAFETY_IN_LIMIT_X,
    SAFETY_IN_LIMIT_Y,
    SAFETY_IN_LIMIT_Z,
    SAFETY_IN_COUNT
} safety_input_id_t;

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
static uint8_t safety_fault_mask = 0U;

/* Debounced logical input states (0 = inactive, 1 = active) and sample counters. */
static uint8_t safety_input_stable[SAFETY_IN_COUNT];
static uint8_t safety_input_counter[SAFETY_IN_COUNT];

static void safety_configure_input(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef init = {0};

    init.Pin = pin;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(port, &init);
}

static uint8_t safety_read_active(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState active_state)
{
    return ((int)HAL_GPIO_ReadPin(port, pin) == (int)active_state) ? 1U : 0U;
}

static uint8_t safety_estop_input_active(void)
{
    return safety_read_active(SAFETY_ESTOP_PORT,
                              SAFETY_ESTOP_PIN,
                              SAFETY_ESTOP_ACTIVE_STATE);
}

static void safety_debounce_level(safety_input_id_t id, uint8_t raw_active)
{
    if (raw_active == safety_input_stable[id])
    {
        safety_input_counter[id] = 0U;
        return;
    }

    if (safety_input_counter[id] < 255U)
    {
        safety_input_counter[id]++;
    }

    if (safety_input_counter[id] >= SAFETY_DEBOUNCE_SAMPLES)
    {
        safety_input_stable[id] = raw_active;
        safety_input_counter[id] = 0U;
    }
}

static void safety_update_flags(void)
{
    global_safety.is_estop = (safety_fault_mask & SAFETY_FAULT_ESTOP) ? 1U : 0U;
    global_safety.is_alarm = (safety_fault_mask & (uint8_t)(~SAFETY_FAULT_ESTOP)) ? 1U : 0U;
}

void safety_init(void)
{
    global_safety = safety_t_default();
    safety_homing_mode = 0U;
    safety_fault_mask = 0U;

    for (int i = 0; i < SAFETY_IN_COUNT; i++)
    {
        safety_input_stable[i] = 0U;
        safety_input_counter[i] = 0U;
    }

    safety_configure_input(SAFETY_ESTOP_PORT, SAFETY_ESTOP_PIN);

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        safety_configure_input(safety_limit_pins[i].port, safety_limit_pins[i].pin);
        safety_configure_input(safety_alarm_pins[i].port, safety_alarm_pins[i].pin);
    }
}

void safety_run(void)
{
    safety_debounce_level(
        SAFETY_IN_ESTOP,
        safety_estop_input_active()
    );

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        safety_debounce_level(
            (safety_input_id_t)(SAFETY_IN_ALARM_X + i),
            safety_read_active(safety_alarm_pins[i].port,
                               safety_alarm_pins[i].pin,
                               SAFETY_ALARM_ACTIVE_STATE)
        );
        safety_debounce_level(
            (safety_input_id_t)(SAFETY_IN_LIMIT_X + i),
            safety_read_active(safety_limit_pins[i].port,
                               safety_limit_pins[i].pin,
                               SAFETY_LIMIT_ACTIVE_STATE)
        );
    }

    if (safety_input_stable[SAFETY_IN_ESTOP])
    {
        safety_fault_mask |= (uint8_t)SAFETY_FAULT_ESTOP;
    }

    if (safety_input_stable[SAFETY_IN_ALARM_X])
    {
        safety_fault_mask |= (uint8_t)SAFETY_FAULT_ALARM_X;
    }
    if (safety_input_stable[SAFETY_IN_ALARM_Y])
    {
        safety_fault_mask |= (uint8_t)SAFETY_FAULT_ALARM_Y;
    }
    if (safety_input_stable[SAFETY_IN_ALARM_Z])
    {
        safety_fault_mask |= (uint8_t)SAFETY_FAULT_ALARM_Z;
    }

    safety_update_flags();
}

uint8_t safety_get_alarm(void)
{
    return global_safety.is_alarm;
}

uint8_t safety_get_estop(void)
{
    return global_safety.is_estop;
}

uint8_t safety_get_fault_mask(void)
{
    return safety_fault_mask;
}

void safety_reset(void)
{
    if (!safety_input_stable[SAFETY_IN_ESTOP])
    {
        safety_fault_mask &= (uint8_t)~SAFETY_FAULT_ESTOP;
    }

    if (!safety_input_stable[SAFETY_IN_ALARM_X])
    {
        safety_fault_mask &= (uint8_t)~SAFETY_FAULT_ALARM_X;
    }
    if (!safety_input_stable[SAFETY_IN_ALARM_Y])
    {
        safety_fault_mask &= (uint8_t)~SAFETY_FAULT_ALARM_Y;
    }
    if (!safety_input_stable[SAFETY_IN_ALARM_Z])
    {
        safety_fault_mask &= (uint8_t)~SAFETY_FAULT_ALARM_Z;
    }

    /* limit and homing faults are event-latched: reset always clears them */
    safety_fault_mask &= (uint8_t)~(SAFETY_FAULT_LIMIT_X |
                                    SAFETY_FAULT_LIMIT_Y |
                                    SAFETY_FAULT_LIMIT_Z |
                                    SAFETY_FAULT_HOMING);

    safety_update_flags();
}

void safety_raise_fault(uint8_t fault_bit)
{
    safety_fault_mask |= fault_bit;
    safety_update_flags();
}

uint8_t safety_get_limit(axis_id_t axis)
{
    if (!axis_check(axis))
    {
        return 0U;
    }

    return safety_input_stable[SAFETY_IN_LIMIT_X + (int)axis];
}

void safety_set_homing_mode(uint8_t active)
{
    safety_homing_mode = active ? 1U : 0U;
}

uint8_t safety_is_homing_mode(void)
{
    return safety_homing_mode;
}
