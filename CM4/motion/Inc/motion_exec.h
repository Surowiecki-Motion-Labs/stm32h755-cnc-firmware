#ifndef MOTION_EXEC_H
#define MOTION_EXEC_H

#include <stdint.h>
#include "motion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    M_EXEC_REJECTED = 0, /* null/zero-length segment or safety block */
    M_EXEC_STARTED,      /* accepted and started immediately (was idle) */
    M_EXEC_QUEUED,       /* accepted and queued behind the active segment */
    M_EXEC_FULL          /* segment queue full: caller should retry later */
} m_exec_result_t;

void m_exec_init(void);
void m_exec_run(void);

/* Pipelined submission (issue #29): starts immediately or queues behind active motion. */
m_exec_result_t m_exec_submit(const m_segment_t *seg);

/* Legacy helper: 1 when the segment was accepted (started or queued), 0 otherwise. */
uint8_t m_exec_start(const m_segment_t *seg);

void m_exec_stop(void);

uint8_t m_exec_hold(void);
uint8_t m_exec_resume(void);

uint8_t m_exec_is_busy(void);
uint8_t m_exec_queue_count(void);
uint8_t m_exec_queue_free(void);

/* Feed override through the planner: updates active speed smoothly and
   re-plans queued segment limits/junction speeds (issue #31). */
void m_exec_set_f_override(uint16_t percent);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_EXEC_H */
