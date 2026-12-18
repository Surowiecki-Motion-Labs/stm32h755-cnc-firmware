#ifndef GCODE_ARC_H
#define GCODE_ARC_H

#include <stdint.h>
#include "motion_types.h"
#include "axis_t.h"
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    m_segment_t segments[ARC_MAX_SEGMENTS];
    uint16_t count;
} gcode_arc_plan_t;

typedef enum
{
    ARC_OK = 0,
    ARC_ERR_NULL,
    ARC_ERR_PARAMS,
    ARC_ERR_RADIUS
} gcode_arc_result_t;

/*
 * Plans a G2 (clockwise) / G3 (counter-clockwise) arc in the XY plane as a
 * sequence of linear segments. Coordinates are absolute machine steps; the
 * center is (start_x + i_steps, start_y + j_steps). Each chord target is
 * rounded to whole steps, the last segment ends exactly at (end_x, end_y)
 * and its feed is scaled by major_steps / chord_length so the tangential
 * speed matches the requested feed (steps/s in the XY plane).
 */
gcode_arc_result_t gcode_arc_plan(int32_t start_x,
                                  int32_t start_y,
                                  int32_t end_x,
                                  int32_t end_y,
                                  int32_t i_steps,
                                  int32_t j_steps,
                                  uint8_t clockwise,
                                  uint32_t feed_steps_s,
                                  int32_t z_steps,
                                  gcode_arc_plan_t *out_plan);

#ifdef __cplusplus
}
#endif

#endif /* GCODE_ARC_H */
