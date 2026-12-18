#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <stdint.h>
#include "axis_t.h"
#include "motion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Motion planner helpers (issue #31):
 *  - segment speed limits (feed override + per-axis maximum step rate),
 *  - junction (corner) speed from the angle between consecutive segments,
 *  - trapezoidal ramp parameters shared with stepgen (steps/s^2).
 */
typedef struct
{
    m_segment_t seg;
    int32_t delta_steps[AXIS_COUNT];
    uint32_t length;      /* major axis length in steps (0 = no-op) */
    uint32_t max_speed;   /* planned cruise speed, steps/s */
    uint32_t entry_speed; /* junction speed at segment start, steps/s */
    uint32_t exit_speed;  /* junction speed at segment end, steps/s */
} m_plan_segment_t;

uint32_t planner_isqrt64(uint64_t value);
uint32_t planner_accel_steps_s2(void);
/* Jerk limit in steps/s^3 (PLANNER_MAX_JERK_MM_S3 converted to steps). */
uint64_t planner_jerk_steps_s3(void);

/* Feed override + per-axis limits applied to a segment's requested feed. */
uint32_t planner_max_speed_for_segment(const m_segment_t *segment,
                                       const int32_t delta_steps[AXIS_COUNT],
                                       uint32_t length,
                                       uint16_t override_percent);

/* Maximum speed allowed at the junction between prev and next (steps/s). */
uint32_t planner_junction_speed(const m_plan_segment_t *prev,
                                const m_plan_segment_t *next);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_PLANNER_H */
