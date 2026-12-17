#include "motion_exec.h"
#include "stepgen.h"
#include "safety.h"
#include "config.h"

static m_segment_t m_current_segment;
static uint8_t m_segment_valid = 0U;

/* pending segments waiting for the active one to finish */
static m_segment_t m_queue[SEGMENT_QUEUE_LEN];
static uint8_t m_queue_head = 0U;
static uint8_t m_queue_tail = 0U;
static uint8_t m_queue_count = 0U;

static void m_exec_queue_clear(void)
{
    m_queue_head = 0U;
    m_queue_tail = 0U;
    m_queue_count = 0U;
}

void m_exec_init(void)
{
    m_segment_valid = 0U;
    m_exec_queue_clear();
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

    if (!sg_is_busy() && m_queue_count == 0U)
    {
        m_current_segment = *segment;
        if (sg_start(&m_current_segment))
        {
            m_segment_valid = 1U;
            return M_EXEC_STARTED;
        }
        return M_EXEC_REJECTED;
    }

    if (m_queue_count >= SEGMENT_QUEUE_LEN)
    {
        return M_EXEC_FULL;
    }

    m_queue[m_queue_tail] = *segment;
    m_queue_tail = (uint8_t)((m_queue_tail + 1U) % SEGMENT_QUEUE_LEN);
    m_queue_count++;

    return M_EXEC_QUEUED;
}

uint8_t m_exec_start(const m_segment_t *segment)
{
    const m_exec_result_t result = m_exec_submit(segment);
    return (result == M_EXEC_STARTED || result == M_EXEC_QUEUED) ? 1U : 0U;
}

void m_exec_stop(void)
{
    m_segment_valid = 0U;
    m_exec_queue_clear();
    sg_stop();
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
    sg_run_idle();

    if (m_segment_valid && !sg_is_busy())
    {
        m_segment_valid = 0U;
    }

    /* start queued segments back-to-back; zero-delta segments are skipped */
    while (!sg_is_busy() && m_queue_count > 0U)
    {
        m_segment_t next = m_queue[m_queue_head];

        m_queue_head = (uint8_t)((m_queue_head + 1U) % SEGMENT_QUEUE_LEN);
        m_queue_count--;

        if (safety_get_estop() || safety_get_alarm())
        {
            m_exec_queue_clear();
            break;
        }

        m_current_segment = next;
        if (sg_start(&m_current_segment))
        {
            m_segment_valid = 1U;
            break;
        }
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
