#include "motion_planner.h"
#include "config.h"
#include "config_cm4.h"

_Static_assert((X_DRIVER_PULSES_PER_REV * 1000 / X_TRAVEL_UM_PER_REV) == STEPS_PER_MM,
               "planner STEPS_PER_MM must match X axis calibration");
_Static_assert((PLANNER_MAX_ACCEL_MM_S2 * STEPS_PER_MM) <= UINT32_MAX,
               "acceleration in steps/s^2 must fit in 32 bits");

static const uint32_t planner_axis_max_steps_s[AXIS_COUNT] =
{
    [AXIS_X] = X_MAX_FEED_STEPS_S,
    [AXIS_Y] = Y_MAX_FEED_STEPS_S,
    [AXIS_Z] = Z_MAX_FEED_STEPS_S
};

uint32_t planner_isqrt64(uint64_t value)
{
    uint64_t res = 0U;
    uint64_t bit = 1ULL << 62;

    while (bit > value)
    {
        bit >>= 2;
    }

    while (bit != 0U)
    {
        if (value >= (res + bit))
        {
            value -= (res + bit);
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }

    if (res > UINT32_MAX)
    {
        return UINT32_MAX;
    }

    return (uint32_t)res;
}

uint32_t planner_accel_steps_s2(void)
{
    return (uint32_t)(PLANNER_MAX_ACCEL_MM_S2 * STEPS_PER_MM);
}

uint64_t planner_jerk_steps_s3(void)
{
    return (uint64_t)PLANNER_MAX_JERK_MM_S3 * (uint64_t)STEPS_PER_MM;
}

static uint32_t planner_abs_i32(int32_t v)
{
    return (v >= 0) ? (uint32_t)v : (uint32_t)(-v);
}

uint32_t planner_max_speed_for_segment(const m_segment_t *segment,
                                       const int32_t delta_steps[AXIS_COUNT],
                                       uint32_t length,
                                       uint16_t override_percent)
{
    uint32_t base_feed;
    uint32_t speed;
    uint64_t scaled;

    if (segment == 0 || delta_steps == 0 || length == 0U)
    {
        return 0U;
    }

    if (override_percent < FEED_OVERRIDE_MIN)
    {
        override_percent = FEED_OVERRIDE_MIN;
    }
    if (override_percent > FEED_OVERRIDE_MAX)
    {
        override_percent = FEED_OVERRIDE_MAX;
    }

    base_feed = (segment->feed != 0U) ? segment->feed : STEPGEN_DEFAULT_FEED_HZ;
    scaled = ((uint64_t)base_feed * (uint64_t)override_percent) / PERCENT_SCALE;
    speed = (scaled == 0U) ? 1U : (uint32_t)scaled;

    /* Component frequency of axis i is speed * |delta_i| / length. */
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        const uint32_t steps = planner_abs_i32(delta_steps[i]);

        if (steps == 0U)
        {
            continue;
        }

        const uint64_t limit = ((uint64_t)planner_axis_max_steps_s[i] * (uint64_t)length) / (uint64_t)steps;

        if (limit == 0U)
        {
            return 1U;
        }

        if ((uint64_t)speed > limit)
        {
            speed = (uint32_t)limit;
        }
    }

    if (speed == 0U)
    {
        speed = 1U;
    }

    return speed;
}

uint32_t planner_junction_speed(const m_plan_segment_t *prev,
                                const m_plan_segment_t *next)
{
    int64_t n1_sq = 0;
    int64_t n2_sq = 0;
    int64_t dot_q32 = 0;
    int32_t u1[AXIS_COUNT];
    int32_t u2[AXIS_COUNT];
    uint64_t n1;
    uint64_t n2;
    int64_t cos_q16;
    int64_t s2_q16;
    uint64_t s_q16;
    uint64_t one_minus;
    uint64_t factor_q8;
    uint64_t dev_steps;
    uint64_t v2;
    uint32_t junction;
    uint32_t vmax;

    if (prev == 0 || next == 0 ||
        prev->length == 0U || next->length == 0U ||
        prev->max_speed == 0U || next->max_speed == 0U)
    {
        return 0U;
    }

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        n1_sq += (int64_t)prev->delta_steps[i] * (int64_t)prev->delta_steps[i];
        n2_sq += (int64_t)next->delta_steps[i] * (int64_t)next->delta_steps[i];
    }

    if (n1_sq <= 0 || n2_sq <= 0)
    {
        return 0U;
    }

    n1 = planner_isqrt64((uint64_t)n1_sq);
    n2 = planner_isqrt64((uint64_t)n2_sq);
    if (n1 == 0U || n2 == 0U)
    {
        return 0U;
    }

    /* Unit direction vectors in Q16. */
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        u1[i] = (int32_t)(((int64_t)prev->delta_steps[i] * 65536LL) / (int64_t)n1);
        u2[i] = (int32_t)(((int64_t)next->delta_steps[i] * 65536LL) / (int64_t)n2);
        dot_q32 += (int64_t)u1[i] * (int64_t)u2[i];
    }

    /* cos(angle) between the two path directions in Q16 */
    cos_q16 = dot_q32 / 65536LL;
    if (cos_q16 > 65536LL)
    {
        cos_q16 = 65536LL;
    }
    if (cos_q16 < -65536LL)
    {
        cos_q16 = -65536LL;
    }

    vmax = (prev->max_speed < next->max_speed) ? prev->max_speed : next->max_speed;

    /* Collinear same direction: no corner, keep min(vmax). */
    if (cos_q16 >= 65000LL)
    {
        return vmax;
    }

    /* Reversal / near reversal: must stop at the junction. */
    if (cos_q16 <= -65000LL)
    {
        return 0U;
    }

    /*
     * GRBL-style junction deviation:
     *   s = sqrt((1 + cos(phi)) / 2)   (s = 1 straight, 0 reversal)
     *   v_j = sqrt(a * deviation * s / (1 - s))
     */
    s2_q16 = (65536LL + cos_q16) / 2LL;
    s_q16 = planner_isqrt64((uint64_t)s2_q16 << 16);
    if (s_q16 >= 65536ULL)
    {
        return vmax;
    }
    if (s_q16 == 0U)
    {
        return 0U;
    }

    one_minus = 65536ULL - s_q16;
    factor_q8 = (s_q16 * 256ULL) / one_minus;

    dev_steps = (((uint64_t)PLANNER_JUNCTION_DEVIATION_UM * (uint64_t)STEPS_PER_MM) + 500ULL) / 1000ULL;

    v2 = ((uint64_t)planner_accel_steps_s2() * dev_steps * factor_q8) >> 8;
    junction = planner_isqrt64(v2);

    if (junction > vmax)
    {
        junction = vmax;
    }

    return junction;
}
