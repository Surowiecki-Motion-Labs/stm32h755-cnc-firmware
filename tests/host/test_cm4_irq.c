#include "test_util.h"
#include "mock_hal.h"
#include "stm32h7xx_it.h"

/*
 * Reproduces issue #1: the TIM2 vector must be wired to HAL_TIM_IRQHandler(&htim2)
 * so that HAL_TIM_PeriodElapsedCallback() releases the STEP pulse.
 * Before the fix this test fails to link (TIM2_IRQHandler is not defined anywhere).
 */
extern void TIM2_IRQHandler(void);

static void reset_irq_state(void)
{
    mock_hal_reset();
    mock_hal.irq_handled_count = 0;
    for (int i = 0; i < 16; i++)
    {
        mock_hal.irq_handled[i] = 0;
    }
}

static void tim2_irq_is_routed_to_hal(void)
{
    reset_irq_state();

    TIM2_IRQHandler();

    CHECK_EQ(mock_hal.irq_handled_count, 1);
    CHECK(mock_hal.irq_handled[0] == &htim2);
}

static void tim1_update_irq_is_routed_to_hal(void)
{
    reset_irq_state();

    TIM1_UP_IRQHandler();

    CHECK_EQ(mock_hal.irq_handled_count, 1);
    CHECK(mock_hal.irq_handled[0] == &htim1);
}

static void systick_increments_tick(void)
{
    reset_irq_state();

    uint32_t before = mock_hal.tick_ms;
    SysTick_Handler();

    CHECK_EQ(mock_hal.tick_ms, before + 1U);
}

int main(void)
{
    RUN_TEST(tim2_irq_is_routed_to_hal);
    RUN_TEST(tim1_update_irq_is_routed_to_hal);
    RUN_TEST(systick_increments_tick);

    return test_summary("cm4_irq");
}
