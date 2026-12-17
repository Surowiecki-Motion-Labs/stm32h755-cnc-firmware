#include "motion_exec.h"
#include "motion_planner.h"
#include "stepgen.h"
#include "safety.h"
#include "axis.h"
#include "config.h"

static m_plan_segment_t m_active;
static uint8_t m_active_valid = 0U;

/* pending segments waiting for the active one to finish */
static m_plan_segment_t m_queue[SEGMENT_QUEUE_LEN];
static uint8_t m_queue_head = 0U;
static uint8_t m_queue_tail = 0U;
static uint8_t m_queue_count = 0U;

/* target of the last queued/active segment: base for chained deltas */
static int32_t m_last_target[AXIS_COUNT];

static void m_exec_queue_clear(void)
{
    m_queue_head = 0U;
    m_queue_tail = 0U;
    m_queue_count = 0U;
}

static m_plan_segment_t *m_exec_queue_at(uint8_t offset)
{
    return &m_queue[(uint8_t)((m_queue_head + offset) % SEGMENT_QUEUE_LEN)];
}

static void m_exec_compute_delta(const m_segment_t *segment,
                                 const int32_t base[AXIS_COUNT],
                                 int32_t delta[AXIS_COUNT],
                                 uint32_t *length)
{
    uint32_t max_steps = 0U;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        const int64_t diff = (int64_t)segment->target_steps[i] - (int64_t)base[i];
        const int32_t d = (int32_t)diff;
        const uint32_t abs_d = (d >= 0) ? (uint32_t)d : (uint32_t)(-d);

        delta[i] = d;
        if (abs_d > max_steps)
        {
            max_steps = abs_d;
        }
    }

    *length = max_steps;
}

static void m_exec_plan_init(m_plan_segment_t *plan,
                             const m_segment_t *segment,
                             const int32_t base[AXIS_COUNT],
                             uint16_t override_percent)
{
    plan->seg = *segment;
    m_exec_compute_delta(segment, base, plan->delta_steps, &plan->length);
    plan->max_speed = planner_max_speed_for_segment(segment,
                                                    plan->delta_steps,
                                                    plan->length,
                                                    override_percent);
    plan->entry_speed = 0U;
    plan->exit_speed = 0U;
}

/*
 * Lookahead replanning (issue #31): backward pass over queued segments
 * computes their exit junction speeds and the maximum entry speed each
 * segment can accept while still decelerating to its exit. The active
 * segment's exit target is updated from the first queued segment and the
 * resulting entry cap; stepgen adjusts its braking envelope accordingly.
 */
static void m_exec_replan(void)
{
    const uint16_t override_percent = sg_get_f_override();
    const uint32_t accel = planner_accel_steps_s2();
    uint32_t next_entry_cap = 0U;
    uint32_t first_queue_entry_cap = UINT32_MAX;
    uint32_t active_exit = 0U;

    if (m_active_valid)
    {
        m_active.max_speed = planner_max_speed_for_segment(&m_active.seg,
                                                           m_active.delta_steps,
                                                           m_active.length,
                                                           override_percent);
    }

    for (uint8_t i = 0U; i < m_queue_count; i++)
    {
        m_plan_segment_t *p = m_exec_queue_at(i);

        p->max_speed = planner_max_speed_for_segment(&p->seg,
                                                     p->delta_steps,
                                                     p->length,
                                                     override_percent);
        p->entry_speed = 0U;
        p->exit_speed = 0U;
    }

    if (m_queue_count > 0U)
    {
        for (int i = (int)m_queue_count - 1; i >= 0; i--)
        {
            m_plan_segment_t *p = m_exec_queue_at((uint8_t)i);
            uint32_t exit_v;
            uint32_t cap;

            if (i == (int)m_queue_count - 1)
            {
                exit_v = 0U; /* last known segment must be able to stop */
            }
            else
            {
                m_plan_segment_t *next = m_exec_queue_at((uint8_t)(i + 1));

                exit_v = planner_junction_speed(p, next);
                if (exit_v > next_entry_cap)
                {
                    exit_v = next_entry_cap;
                }
            }

            if (exit_v > p->max_speed)
            {
                exit_v = p->max_speed;
            }
            p->exit_speed = exit_v;

            if (p->length == 0U)
            {
                cap = 0U;
            }
            else
            {
                const uint64_t v2 = (uint64_t)exit_v * (uint64_t)exit_v +
                                    2ULL * (uint64_t)accel * (uint64_t)p->length;

                cap = planner_isqrt64(v2);
                if (cap > p->max_speed)
                {
                    cap = p->max_speed;
                }
            }

            next_entry_cap = cap;
        }

        first_queue_entry_cap = next_entry_cap; /* entry cap of queue[0] */
    }

    if (m_active_valid)
    {
        if (m_queue_count > 0U)
        {
            m_plan_segment_t *first = m_exec_queue_at(0U);

            active_exit = planner_junction_speed(&m_active, first);
            if (active_exit > first_queue_entry_cap)
            {
                active_exit = first_queue_entry_cap;
            }
        }

        if (active_exit > m_active.max_speed)
        {
            active_exit = m_active.max_speed;
        }

        m_active.exit_speed = active_exit;
        sg_set_exit_speed(active_exit);
    }

    for (uint8_t i = 0U; i < m_queue_count; i++)
    {
        m_plan_segment_t *p = m_exec_queue_at(i);

        if (i == 0U)
        {
            p->entry_speed = m_active_valid ? active_exit : 0U;
        }
        else
        {
            p->entry_speed = m_exec_queue_at((uint8_t)(i - 1U))->exit_speed;
        }
    }
}

void m_exec_init(void)
{
    m_active_valid = 0U;
    m_exec_queue_clear();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        m_last_target[i] = 0;
    }

    sg_init();
}

m_exec_result_t m_exec_submit(const m_segment_t *segment)
{
    if (segment == 0)
    {
        return M_EXEC_REJECTED;
    }

    if (safety_get_estop() || safety_get_alarm())
    {
        return M_EXEC_REJECTED;
    }

    /* Idle (or the active segment has just finished): start immediately. */
    if (!sg_is_busy() && m_queue_count == 0U)
    {
        int32_t base[AXIS_COUNT];
        m_plan_segment_t plan;

        m_active_valid = 0U;

        for (int i = 0; i < AXIS_COUNT; i++)
        {
            base[i] = axis_get_pos((axis_id_t)i);
        }

        m_exec_plan_init(&plan, segment, base, sg_get_f_override());
        if (plan.length == 0U)
        {
            return M_EXEC_REJECTED;
        }

        if (!sg_start_planned(&plan.seg, 0U, plan.max_speed, 0U))
        {
            return M_EXEC_REJECTED;
        }

        m_active = plan;
        m_active_valid = 1U;

        for (int i = 0; i < AXIS_COUNT; i++)
        {
            m_last_target[i] = segment->target_steps[i];
        }

        return M_EXEC_STARTED;
    }

    if (m_queue_count >= SEGMENT_QUEUE_LEN)
    {
        return M_EXEC_FULL;
    }

    {
        m_plan_segment_t plan;

        m_exec_plan_init(&plan, segment, m_last_target, sg_get_f_override());

        m_queue[m_queue_tail] = plan;
        m_queue_tail = (uint8_t)((m_queue_tail + 1U) % SEGMENT_QUEUE_LEN);
        m_queue_count++;

        for (int i = 0; i < AXIS_COUNT; i++)
        {
            m_last_target[i] = segment->target_steps[i];
        }

        m_exec_replan();
    }

    return M_EXEC_QUEUED;
}

uint8_t m_exec_start(const m_segment_t *segment)
{
    const m_exec_result_t result = m_exec_submit(segment);
    return (result == M_EXEC_STARTED || result == M_EXEC_QUEUED) ? 1U : 0U;
}

void m_exec_stop(void)
{
    m_active_valid = 0U;
    m_exec_queue_clear();
    sg_stop();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        m_last_target[i] = axis_get_pos((axis_id_t)i);
    }
}

uint8_t m_exec_hold(void)
{
    return sg_hold();
}

uint8_t m_exec_resume(void)
{
    return sg_resume();
}

void m_exec_run(void)
{
    uint8_t started = 0U;

    sg_run_idle();

    if (m_active_valid && !sg_is_busy())
    {
        m_active_valid = 0U;
    }

    /* start queued segments back-to-back; zero-delta segments are skipped */
    while (!sg_is_busy() && m_queue_count > 0U)
    {
        m_plan_segment_t next;

        if (safety_get_estop() || safety_get_alarm())
        {
            m_exec_queue_clear();
            m_active_valid = 0U;
            break;
        }

        next = m_queue[m_queue_head];
        m_queue_head = (uint8_t)((m_queue_head + 1U) % SEGMENT_QUEUE_LEN);
        m_queue_count--;

        if (next.length == 0U)
        {
            continue;
        }

        if (sg_start_planned(&next.seg,
                             next.entry_speed,
                             next.max_speed,
                             next.exit_speed))
        {
            m_active = next;
            m_active_valid = 1U;
            started = 1U;
            break;
        }
    }

    if (started != 0U)
    {
        m_exec_replan();
    }
}

uint8_t m_exec_is_busy(void)
{
    return (sg_is_busy() || m_queue_count > 0U) ? 1U : 0U;
}

uint8_t m_exec_queue_count(void)
{
    return m_queue_count;
}

uint8_t m_exec_queue_free(void)
{
    return (uint8_t)(SEGMENT_QUEUE_LEN - m_queue_count);
}

void m_exec_set_f_override(uint16_t percent)
{
    sg_set_f_override(percent);
    m_exec_replan();
}
