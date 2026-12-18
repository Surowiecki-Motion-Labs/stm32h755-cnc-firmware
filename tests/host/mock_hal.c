#include "mock_hal.h"

#include <string.h>

GPIO_TypeDef mock_gpioa = { 0 };
GPIO_TypeDef mock_gpioe = { 1 };

TIM_TypeDef mock_tim1_instance = { 1 };
TIM_TypeDef mock_tim2_instance = { 2 };
TIM_TypeDef mock_tim3_instance = { 3 };

TIM_HandleTypeDef htim1 = { &mock_tim1_instance };
TIM_HandleTypeDef htim2 = { &mock_tim2_instance };
TIM_HandleTypeDef htim3 = { &mock_tim3_instance };

mock_hal_state_t mock_hal;

void mock_hal_reset(void)
{
    memset(&mock_hal, 0, sizeof(mock_hal));

    mock_hal.gpioe_in = 0xFFFFU; /* pull-up inputs idle high */
    mock_hal.gpioa_in = 0xFFFFU;

    htim1.Instance = &mock_tim1_instance;
    htim2.Instance = &mock_tim2_instance;
    htim3.Instance = &mock_tim3_instance;
}

void mock_hal_set_input(GPIO_TypeDef *GPIOx, uint16_t pin, int level)
{
    uint32_t *in_reg = 0;

    if (GPIOx == GPIOE)
    {
        in_reg = &mock_hal.gpioe_in;
    }
    else if (GPIOx == GPIOA)
    {
        in_reg = &mock_hal.gpioa_in;
    }
    else
    {
        return;
    }

    if (level != 0)
    {
        *in_reg |= pin;
    }
    else
    {
        *in_reg &= (uint32_t)~pin;
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    uint32_t in_reg = 0U;

    if (GPIOx == GPIOE)
    {
        in_reg = mock_hal.gpioe_in;
    }
    else if (GPIOx == GPIOA)
    {
        in_reg = mock_hal.gpioa_in;
    }

    return ((in_reg & GPIO_Pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

int mock_tim_index(TIM_HandleTypeDef *htim)
{
    if (htim != 0 && htim->Instance == &mock_tim1_instance)
    {
        return 0;
    }

    return 1;
}

TIM_HandleTypeDef *mock_tim1(void)
{
    return &htim1;
}

TIM_HandleTypeDef *mock_tim2(void)
{
    return &htim2;
}

void HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init)
{
    (void)GPIOx;
    (void)GPIO_Init;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    uint32_t *port_out = 0;

    if (GPIOx == GPIOE)
    {
        port_out = &mock_hal.gpioe_out;
    }
    else if (GPIOx == GPIOA)
    {
        port_out = &mock_hal.gpioa_out;
    }

    mock_hal.gpio_write_calls++;

    if (port_out == 0)
    {
        return;
    }

    if (PinState == GPIO_PIN_SET)
    {
        *port_out |= (uint32_t)GPIO_Pin;
    }
    else
    {
        *port_out &= ~(uint32_t)GPIO_Pin;
    }
}

void HAL_Delay(uint32_t Delay)
{
    mock_hal.delay_calls++;
    mock_hal.delay_total_ms += Delay;
    mock_hal.tick_ms += Delay;
}

uint32_t HAL_GetTick(void)
{
    return mock_hal.tick_ms;
}

void HAL_IncTick(void)
{
    mock_hal.tick_ms++;
}

HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *htim)
{
    int idx = mock_tim_index(htim);

    mock_hal.tim_running[idx] = 1;
    mock_hal.tim_start_calls[idx]++;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef *htim)
{
    int idx = mock_tim_index(htim);

    mock_hal.tim_running[idx] = 0;
    mock_hal.tim_stop_calls[idx]++;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)htim;
    (void)Channel;
    mock_hal.tim_pwm_running = 1;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t Channel)
{
    (void)htim;
    (void)Channel;
    mock_hal.tim_pwm_running = 0;
    return HAL_OK;
}

void mock_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value)
{
    (void)htim;
    (void)channel;
    mock_hal.pwm_compare = value;
}

void HAL_TIM_IRQHandler(TIM_HandleTypeDef *htim)
{
    if (mock_hal.irq_handled_count < 16)
    {
        mock_hal.irq_handled[mock_hal.irq_handled_count] = htim;
    }

    mock_hal.irq_handled_count++;
}

void mock_hal_set_autoreload(TIM_HandleTypeDef *htim, uint32_t value)
{
    mock_hal.tim_arr[mock_tim_index(htim)] = value;
}

void mock_hal_set_counter(TIM_HandleTypeDef *htim, uint32_t value)
{
    mock_hal.tim_cnt[mock_tim_index(htim)] = value;
}

void mock_hal_clear_flag(TIM_HandleTypeDef *htim, uint32_t flag)
{
    (void)htim;
    (void)flag;
}

void mock_hal_nop(void)
{
}
