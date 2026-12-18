#include "test_util.h"
#include "mock_hal.h"
#include "spindle.h"
#include "main.h"
#include "config_cm4.h"

#define SPINDLE_DIR_BIT BIT_OF(SPINDLE_DIR_Pin)
#define SPINDLE_ENA_BIT BIT_OF(SPINDLE_ENA_Pin)

static uint32_t bit_of(uint16_t pin)
{
    uint32_t bit = 0U;
    while (pin > 1U)
    {
        pin >>= 1;
        bit++;
    }
    return 1U << bit;
}

/* macro avoids const initializer issues with bit_of() */
#define BIT_OF_FUNC bit_of
#undef SPINDLE_DIR_BIT
#undef SPINDLE_ENA_BIT
#define SPINDLE_DIR_BIT (1UL << 14)  /* PE14 */
#define SPINDLE_ENA_BIT (1UL << 15)  /* PE15 */

static void setup_hw(void)
{
    mock_hal_reset();
    spindle_init();
}

static void hw_defaults_are_safe_off(void)
{
    setup_hw();

    CHECK_EQ(spindle_get_hw_enabled(), 0);
    CHECK_EQ(spindle_get_pwm_compare(), 0U);
    CHECK_EQ(spindle_get_pwm_duty_permille(), 0U);
    CHECK_EQ(mock_hal.tim_pwm_running, 1); /* TIM3 PWM started in init */
    CHECK_EQ(mock_hal.pwm_compare, 0U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_ENA_BIT, 0U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_DIR_BIT, SPINDLE_DIR_BIT); /* default CW */
}

static void hw_outputs_follow_rpm_override_direction_and_stop(void)
{
    setup_hw();

    /* 12000 / 20000 -> 60% duty (compare 600 of 1000) */
    spindle_start(12000, 1);
    CHECK_EQ(spindle_get_hw_enabled(), 1);
    CHECK_EQ(spindle_get_pwm_compare(), 600U);
    CHECK_EQ(spindle_get_pwm_duty_permille(), 600U);
    CHECK_EQ(mock_hal.pwm_compare, 600U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_ENA_BIT, SPINDLE_ENA_BIT);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_DIR_BIT, SPINDLE_DIR_BIT);

    /* 50% override -> 6000 rpm -> 30% duty */
    spindle_set_override_percent(50);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);
    CHECK_EQ(spindle_get_pwm_compare(), 300U);
    CHECK_EQ(spindle_get_pwm_duty_permille(), 300U);
    CHECK_EQ(mock_hal.pwm_compare, 300U);

    /* 150% override -> 18000 rpm -> 90% duty; CCW drives DIR low */
    spindle_set_override_percent(150);
    spindle_start(12000, 0);
    CHECK_EQ(spindle_get_effective_rpm(), 18000);
    CHECK_EQ(spindle_get_pwm_compare(), 900U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_DIR_BIT, 0U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_ENA_BIT, SPINDLE_ENA_BIT);

    /* max rpm clamps duty to 100% (compare == period ticks) */
    spindle_set_base_rpm(50000);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MAX);
    CHECK_EQ(spindle_get_pwm_compare(), SPINDLE_PWM_PERIOD_TICKS);
    CHECK_EQ(spindle_get_pwm_duty_permille(), 1000U);

    /* stop: PWM zero, hardware enable off, logical dir retained */
    spindle_stop();
    CHECK_EQ(spindle_get_hw_enabled(), 0);
    CHECK_EQ(spindle_get_pwm_compare(), 0U);
    CHECK_EQ(spindle_get_pwm_duty_permille(), 0U);
    CHECK_EQ(mock_hal.pwm_compare, 0U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_ENA_BIT, 0U);
    CHECK_EQ(mock_hal.gpioe_out & SPINDLE_DIR_BIT, 0U);
    CHECK_EQ(spindle_get_direction_cw(), 0);

    /* override/base changes while stopped must keep outputs off */
    spindle_set_override_percent(100);
    spindle_set_base_rpm(10000);
    CHECK_EQ(spindle_get_hw_enabled(), 0);
    CHECK_EQ(spindle_get_pwm_compare(), 0U);
}

static void hw_min_rpm_maps_to_minimum_duty(void)
{
    setup_hw();

    /* 1000 / 20000 -> 5% duty */
    spindle_start(100, 1);
    CHECK_EQ(spindle_get_base_rpm(), SPINDLE_RPM_MIN);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MIN);
    CHECK_EQ(spindle_get_pwm_compare(), 50U);
    CHECK_EQ(spindle_get_pwm_duty_permille(), 50U);
}

static void defaults_are_off_at_100_percent(void)
{
    spindle_init();

    CHECK_EQ(spindle_is_on(), 0);
    CHECK_EQ(spindle_get_base_rpm(), 0);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
    CHECK_EQ(spindle_get_override_percent(), SPINDLE_OVERRIDE_DEFAULT);
    CHECK_EQ(spindle_get_direction_cw(), SPINDLE_DEFAULT_DIR_CW);
}

static void start_sets_rpm_and_direction(void)
{
    spindle_init();

    spindle_start(12000, 1);
    CHECK_EQ(spindle_is_on(), 1);
    CHECK_EQ(spindle_get_base_rpm(), 12000);
    CHECK_EQ(spindle_get_effective_rpm(), 12000);
    CHECK_EQ(spindle_get_direction_cw(), 1);

    spindle_start(6000, 0);
    CHECK_EQ(spindle_get_base_rpm(), 6000);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);
    CHECK_EQ(spindle_get_direction_cw(), 0);
}

static void base_rpm_is_clamped(void)
{
    spindle_init();
    spindle_start(0, 1);

    spindle_set_base_rpm(500);
    CHECK_EQ(spindle_get_base_rpm(), SPINDLE_RPM_MIN);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MIN);

    spindle_set_base_rpm(50000);
    CHECK_EQ(spindle_get_base_rpm(), SPINDLE_RPM_MAX);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MAX);

    spindle_set_base_rpm(-100);
    CHECK_EQ(spindle_get_base_rpm(), 0);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
}

static void override_scales_effective_rpm_and_is_clamped(void)
{
    spindle_init();
    spindle_start(12000, 1);

    spindle_set_override_percent(50);
    CHECK_EQ(spindle_get_override_percent(), 50);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);

    spindle_set_override_percent(150);
    CHECK_EQ(spindle_get_effective_rpm(), 18000);

    spindle_set_override_percent(10);
    CHECK_EQ(spindle_get_override_percent(), SPINDLE_OVERRIDE_MIN);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);

    spindle_set_override_percent(500);
    CHECK_EQ(spindle_get_override_percent(), SPINDLE_OVERRIDE_MAX);
    CHECK_EQ(spindle_get_effective_rpm(), 18000);
}

static void effective_rpm_respects_min_max_limits(void)
{
    spindle_init();
    spindle_start(5000, 1);

    /* 5000 * 50% = 2500 -> still above min */
    spindle_set_override_percent(50);
    CHECK_EQ(spindle_get_effective_rpm(), 2500);

    /* 20000 * 150% = 30000 -> clamped to max */
    spindle_set_base_rpm(20000);
    spindle_set_override_percent(150);
    CHECK_EQ(spindle_get_effective_rpm(), SPINDLE_RPM_MAX);
}

static void stop_zeroes_effective_rpm_only(void)
{
    spindle_init();
    spindle_start(12000, 1);
    spindle_set_override_percent(80);
    CHECK_EQ(spindle_get_effective_rpm(), 9600);

    spindle_stop();
    CHECK_EQ(spindle_is_on(), 0);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
    CHECK_EQ(spindle_get_base_rpm(), 12000);
    CHECK_EQ(spindle_get_override_percent(), 80);

    /* override changes while stopped must not spin the spindle logically */
    spindle_set_override_percent(100);
    CHECK_EQ(spindle_get_effective_rpm(), 0);
}

static void changing_override_before_start_is_remembered(void)
{
    spindle_init();

    spindle_set_override_percent(75);
    CHECK_EQ(spindle_get_override_percent(), 75);
    CHECK_EQ(spindle_get_effective_rpm(), 0);

    spindle_start(8000, 1);
    CHECK_EQ(spindle_get_effective_rpm(), 6000);
}

int main(void)
{
    RUN_TEST(hw_defaults_are_safe_off);
    RUN_TEST(hw_outputs_follow_rpm_override_direction_and_stop);
    RUN_TEST(hw_min_rpm_maps_to_minimum_duty);
    RUN_TEST(defaults_are_off_at_100_percent);
    RUN_TEST(start_sets_rpm_and_direction);
    RUN_TEST(base_rpm_is_clamped);
    RUN_TEST(override_scales_effective_rpm_and_is_clamped);
    RUN_TEST(effective_rpm_respects_min_max_limits);
    RUN_TEST(stop_zeroes_effective_rpm_only);
    RUN_TEST(changing_override_before_start_is_remembered);

    return test_summary("spindle");
}
