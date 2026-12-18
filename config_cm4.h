#ifndef CONFIG_CM4_H_
#define CONFIG_CM4_H_

#define X_HOME_OFFSET_UM      0
#define Y_HOME_OFFSET_UM      0
#define Z_HOME_OFFSET_UM      0

#define X_DEFAULT_DIR         1U
#define Y_DEFAULT_DIR         1U
#define Z_DEFAULT_DIR         1U


/*
 * Step timer tick must match the value used by stepgen_hw_set_frequency():
 * TIM1/TIM2 run from the 64 MHz timer kernel clock with PSC = 63
 * => 64 MHz / (63 + 1) = 1 MHz tick.
 */
#define STEPGEN_TIMER_CLOCK_HZ     64000000UL
#define STEPGEN_TIMER_PRESCALER    63U
#define STEPGEN_TIMER_BASE_HZ      (STEPGEN_TIMER_CLOCK_HZ / (STEPGEN_TIMER_PRESCALER + 1U))
#define STEP_PULSE_WIDTH_US        10U
#define STEPGEN_DEFAULT_FEED_HZ    200U
#define STEPGEN_ENABLE_SETTLE_MS   500U
#define STEPGEN_DIR_SETUP_MS       2U
#define STEPGEN_ENABLE_IDLE_TIMEOUT_MS  60000U

#define STEPGEN_ENABLE_ACTIVE_STATE    GPIO_PIN_RESET
#define STEPGEN_ENABLE_INACTIVE_STATE  GPIO_PIN_SET
#define STEPGEN_DIR_POSITIVE_STATE     GPIO_PIN_SET
#define STEPGEN_DIR_NEGATIVE_STATE     GPIO_PIN_RESET
#define STEPGEN_STEP_ACTIVE_STATE      GPIO_PIN_SET
#define STEPGEN_STEP_INACTIVE_STATE    GPIO_PIN_RESET

#define X_STEP_PORT    X_STEP_GPIO_Port
#define X_STEP_PIN     X_STEP_Pin
#define X_DIR_PORT     X_DIR_GPIO_Port
#define X_DIR_PIN      X_DIR_Pin

#define Y_STEP_PORT    Y_STEP_GPIO_Port
#define Y_STEP_PIN     Y_STEP_Pin
#define Y_DIR_PORT     Y_DIR_GPIO_Port
#define Y_DIR_PIN      Y_DIR_Pin

#define Z_STEP_PORT    Z_STEP_GPIO_Port
#define Z_STEP_PIN     Z_STEP_Pin
#define Z_DIR_PORT     Z_DIR_GPIO_Port
#define Z_DIR_PIN      Z_DIR_Pin

#define AXIS_ENABLE_PORT   ENA_GPIO_Port
#define AXIS_ENABLE_PIN    ENA_Pin

#define SPINDLE_RPM_MIN             1000
#define SPINDLE_RPM_MAX             20000
#define SPINDLE_DEFAULT_DIR_CW      1U

/* Motion planner (issue #31): trapezoidal ramps + junction lookahead.
 * Feed values on the wire are steps/s along the major axis (1280 steps/mm). */
#define STEPS_PER_MM                    1280U
#define PLANNER_MAX_ACCEL_MM_S2         200000UL
#define PLANNER_MAX_JERK_MM_S3          1000000000UL
#define PLANNER_JUNCTION_DEVIATION_UM   10U
#define X_MAX_FEED_STEPS_S              500000UL
#define Y_MAX_FEED_STEPS_S              500000UL
#define Z_MAX_FEED_STEPS_S              200000UL

/* Safety inputs + physical homing (issue #12). All safety inputs use internal
   pull-up and are active-low (switch/relay contact to GND); change the active
   state macros if the wiring is inverted. */
#define SAFETY_ESTOP_PORT               ESTOP_GPIO_Port
#define SAFETY_ESTOP_PIN                ESTOP_Pin
#define SAFETY_ESTOP_ACTIVE_STATE       GPIO_PIN_RESET
#define SAFETY_LIMIT_ACTIVE_STATE       GPIO_PIN_RESET
#define SAFETY_ALARM_ACTIVE_STATE       GPIO_PIN_RESET

/* Debounce: N consecutive samples must agree before an input changes state. */
#define SAFETY_DEBOUNCE_SAMPLES         3U

/* Two-stage physical homing: fast seek -> coarse back-off -> slow re-seek ->
   final back-off. Feeds are in steps/s (10 mm/s / 1.25 mm/s / 5 mm/s). */
#define HOMING_FAST_FEED_STEPS_S        12800UL
#define HOMING_SLOW_FEED_STEPS_S        1600UL
#define HOMING_BACKOFF_FEED_STEPS_S     6400UL
#define HOMING_BACKOFF_STEPS            320U    /* 0.25 mm coarse back-off */
#define HOMING_FINAL_BACKOFF_STEPS      64U     /* 0.05 mm final back-off */
#define HOMING_MAX_TRAVEL_STEPS         128000U /* 100 mm search travel limit */

/* Spindle hardware outputs (issue #13): TIM3 1 MHz tick, 1 kHz PWM on PA6
   (0..10 V converter), DIR PE14, relay/ENA PE15 active high. */
#define SPINDLE_PWM_TIMER_CLOCK_HZ      64000000UL
#define SPINDLE_PWM_PRESCALER           63U
#define SPINDLE_PWM_PERIOD_TICKS        1000U
#define SPINDLE_DIR_CW_STATE            GPIO_PIN_SET
#define SPINDLE_DIR_CCW_STATE           GPIO_PIN_RESET
#define SPINDLE_ENA_ACTIVE_STATE        GPIO_PIN_SET
#define SPINDLE_ENA_INACTIVE_STATE      GPIO_PIN_RESET

#endif /* CONFIG_CM4_H_ */
