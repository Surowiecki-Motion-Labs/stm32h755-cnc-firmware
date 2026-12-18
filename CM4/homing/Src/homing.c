#include "homing.h"
#include "axis.h"
#include "safety.h"
#include "stepgen.h"
#include "config.h"
#include "config_cm4.h"

typedef enum
{
    HOMING_PHASE_IDLE = 0,
    HOMING_PHASE_FAST_SEEK,
    HOMING_PHASE_BACKOFF_FAST,
    HOMING_PHASE_SLOW_SEEK,
    HOMING_PHASE_BACKOFF_FINAL
} homing_phase_t;

static homing_t global_homing;
static uint8_t homing_phase = HOMING_PHASE_IDLE;
static uint8_t homing_active_axis = AXIS_COUNT; /* AXIS_COUNT = no active axis */

static uint8_t homing_limit_fault_bit(axis_id_t axis)
{
    return (uint8_t)(SAFETY_FAULT_LIMIT_X << (int)axis);
}

static void homing_clear_state(void)
{
    global_homing.busy = 0U;
    global_homing.completion_pending = 0U;
    for (int i = 0; i < AXIS_COUNT; i++)
    {
        global_homing.req[i] = 0U;
    }
    homing_phase = HOMING_PHASE_IDLE;
    homing_active_axis = AXIS_COUNT;
    safety_set_homing_mode(0U);
}

static uint8_t homing_start_move(axis_id_t axis, int32_t target_steps, uint32_t feed)
{
    m_segment_t segment = m_segment_t_default();

    segment.target_steps[axis] = target_steps;
    segment.feed = feed;

    return sg_start_planned(&segment, 0U, feed, 0U);
}

static void homing_fail(uint8_t fault_bit)
{
    sg_stop();
    homing_clear_state();
    safety_raise_fault(fault_bit);
}

static uint8_t homing_start_backoff(axis_id_t axis, homing_phase_t phase, uint32_t steps)
{
    const int32_t offset = axis_get_config_home_offset(axis);
    const int32_t target = offset + (int32_t)steps;

    homing_phase = phase;
    axis_set_pos(axis, offset);
    axis_set_target(axis, offset);

    return homing_start_move(axis, target, HOMING_BACKOFF_FEED_STEPS_S);
}

static void homing_begin_axis(axis_id_t axis)
{
    axis_set_is_homed(axis, 0U);

    if (safety_get_limit(axis))
    {
        /* Already resting on the switch: skip the fast seek and back off first. */
        if (!homing_start_backoff(axis, HOMING_PHASE_BACKOFF_FAST, HOMING_BACKOFF_STEPS))
        {
            homing_fail((uint8_t)SAFETY_FAULT_HOMING);
        }
        return;
    }

    const int64_t start = (int64_t)axis_get_pos(axis);
    const int64_t target = start - (int64_t)HOMING_MAX_TRAVEL_STEPS;

    homing_phase = HOMING_PHASE_FAST_SEEK;
    if (!homing_start_move(axis, (int32_t)target, HOMING_FAST_FEED_STEPS_S))
    {
        homing_fail((uint8_t)SAFETY_FAULT_HOMING);
    }
}

void homing_init(void)
{
    global_homing = homing_t_default();
    homing_phase = HOMING_PHASE_IDLE;
    homing_active_axis = AXIS_COUNT;
    safety_set_homing_mode(0U);
}

void homing_start_axis(axis_id_t axis)
{
    if (!axis_check(axis) || safety_get_estop() || safety_get_alarm())
    {
        return;
    }

    if (!global_homing.busy)
    {
        homing_phase = HOMING_PHASE_IDLE;
        homing_active_axis = AXIS_COUNT;
    }

    global_homing.busy = 1U;
    global_homing.completion_pending = 0U;
    global_homing.req[axis] = 1U;

    axis_set_is_homed(axis, 0U);
}

void homing_start_all(void)
{
    if (safety_get_estop() || safety_get_alarm())
    {
        return;
    }

    if (!global_homing.busy)
    {
        homing_phase = HOMING_PHASE_IDLE;
        homing_active_axis = AXIS_COUNT;
    }

    global_homing.busy = 1U;
    global_homing.completion_pending = 0U;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        global_homing.req[i] = 1U;
        axis_set_is_homed((axis_id_t)i, 0U);
    }
}

void homing_start_selected(uint8_t home_x, uint8_t home_y, uint8_t home_z)
{
    if (safety_get_estop() || safety_get_alarm())
    {
        return;
    }

    uint8_t selected[AXIS_COUNT] = {home_x, home_y, home_z};

    for (int axis = 0; axis < AXIS_COUNT; axis++)
    {
        if (selected[axis])
        {
            homing_start_axis((axis_id_t)axis);
        }
    }
}

void homing_abort(void)
{
    if (global_homing.busy)
    {
        sg_stop();
    }
    homing_clear_state();
}

static void homing_start_slow_seek(axis_id_t axis)
{
    const int64_t start = (int64_t)axis_get_pos(axis);
    const int64_t target = start - (int64_t)HOMING_MAX_TRAVEL_STEPS;

    homing_phase = HOMING_PHASE_SLOW_SEEK;
    if (!homing_start_move(axis, (int32_t)target, HOMING_SLOW_FEED_STEPS_S))
    {
        homing_fail((uint8_t)SAFETY_FAULT_HOMING);
    }
}

void homing_run(void)
{
    if (!global_homing.busy)
    {
        return;
    }

    if (safety_get_estop() || safety_get_alarm())
    {
        if (global_homing.busy)
        {
            sg_stop();
        }
        homing_clear_state();
        return;
    }

    safety_set_homing_mode(1U);

    if (global_homing.completion_pending)
    {
        global_homing.busy = 0U;
        global_homing.completion_pending = 0U;
        safety_set_homing_mode(0U);
        return;
    }

    if (homing_active_axis >= AXIS_COUNT)
    {
        axis_id_t next = AXIS_COUNT;

        for (int i = 0; i < AXIS_COUNT; i++)
        {
            if (global_homing.req[i])
            {
                next = (axis_id_t)i;
                break;
            }
        }

        if (next >= AXIS_COUNT)
        {
            global_homing.completion_pending = 1U;
            return;
        }

        homing_active_axis = (uint8_t)next;
        homing_begin_axis(next);
        return;
    }

    const axis_id_t axis = (axis_id_t)homing_active_axis;

    switch (homing_phase)
    {
        case HOMING_PHASE_FAST_SEEK:
            if (safety_get_limit(axis))
            {
                sg_stop_keep_enable();
                if (!homing_start_backoff(axis, HOMING_PHASE_BACKOFF_FAST, HOMING_BACKOFF_STEPS))
                {
                    homing_fail((uint8_t)SAFETY_FAULT_HOMING);
                }
            }
            else if (!sg_is_busy())
            {
                homing_fail((uint8_t)SAFETY_FAULT_HOMING);
            }
            break;

        case HOMING_PHASE_BACKOFF_FAST:
            if (!sg_is_busy())
            {
                if (safety_get_limit(axis))
                {
                    homing_fail(homing_limit_fault_bit(axis));
                    return;
                }
                homing_start_slow_seek(axis);
            }
            break;

        case HOMING_PHASE_SLOW_SEEK:
            if (safety_get_limit(axis))
            {
                sg_stop_keep_enable();
                if (!homing_start_backoff(axis, HOMING_PHASE_BACKOFF_FINAL, HOMING_FINAL_BACKOFF_STEPS))
                {
                    homing_fail((uint8_t)SAFETY_FAULT_HOMING);
                }
            }
            else if (!sg_is_busy())
            {
                homing_fail((uint8_t)SAFETY_FAULT_HOMING);
            }
            break;

        case HOMING_PHASE_BACKOFF_FINAL:
            if (!sg_is_busy())
            {
                if (safety_get_limit(axis))
                {
                    homing_fail(homing_limit_fault_bit(axis));
                    return;
                }

                const int32_t offset = axis_get_config_home_offset(axis);
                axis_set_pos(axis, offset);
                axis_set_target(axis, offset);
                axis_set_is_homed(axis, 1U);

                global_homing.req[axis] = 0U;
                homing_active_axis = AXIS_COUNT;
                homing_phase = HOMING_PHASE_IDLE;

                uint8_t any_req = 0U;
                for (int j = 0; j < AXIS_COUNT; j++)
                {
                    if (global_homing.req[j])
                    {
                        any_req = 1U;
                        break;
                    }
                }

                if (!any_req)
                {
                    global_homing.completion_pending = 1U;
                }
            }
            break;

        case HOMING_PHASE_IDLE:
        default:
            break;
    }
}

uint8_t homing_is_busy(void)
{
    return global_homing.busy;
}
