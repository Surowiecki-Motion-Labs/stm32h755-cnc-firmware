#ifndef MOCK_HAL_H
#define MOCK_HAL_H

#include "stm32h7xx_hal.h"

typedef struct
{
    /* timer index: 0 = TIM1, 1 = TIM2 */
    uint32_t tim_arr[2];
    uint32_t tim_cnt[2];
    int tim_running[2];
    int tim_start_calls[2];
    int tim_stop_calls[2];

    uint32_t tick_ms;
    uint32_t delay_total_ms;
    int delay_calls;

    uint32_t gpioe_out;
    uint32_t gpioa_out;
    uint32_t gpioe_in;
    uint32_t gpioa_in;
    int gpio_write_calls;
    int tim_pwm_running;
    uint32_t pwm_compare;

    TIM_HandleTypeDef *irq_handled[16];
    int irq_handled_count;
} mock_hal_state_t;

extern mock_hal_state_t mock_hal;

void mock_hal_reset(void);

int mock_tim_index(TIM_HandleTypeDef *htim);
TIM_HandleTypeDef *mock_tim1(void);
TIM_HandleTypeDef *mock_tim2(void);

/* Drives an external input level (independent of the output latch). */
void mock_hal_set_input(GPIO_TypeDef *GPIOx, uint16_t pin, int level);

#endif /* MOCK_HAL_H */
