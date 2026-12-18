#include "gcode_arc.h"

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int32_t arc_round_steps(double value)
{
    return (value >= 0.0) ? (int32_t)(value + 0.5) : (int32_t)(value - 0.5);
}

static int32_t arc_abs_i32(int32_t value)
{
    return (value >= 0) ? value : -value;
}

gcode_arc_result_t gcode_arc_plan(int32_t start_x,
                                  int32_t start_y,
                                  int32_t end_x,
                                  int32_t end_y,
                                  int32_t i_steps,
                                  int32_t j_steps,
                                  uint8_t clockwise,
                                  uint32_t feed_steps_s,
                                  int32_t z_steps,
                                  gcode_arc_plan_t *out_plan)
{
    double cx;
    double cy;
    double sx;
    double sy;
    double ex;
    double ey;
    double dx0;
    double dy0;
    double dx1;
    double dy1;
    double r_start;
    double r_end;
    double a0;
    double a1;
    double delta;
    const double sign = clockwise ? -1.0 : 1.0;
    const uint8_t full_circle = (end_x == start_x && end_y == start_y) ? 1U : 0U;
    const double tolerance = (double)ARC_CHORD_TOLERANCE_STEPS;
    double ratio;
    double theta_step;
    int segments;
    int32_t prev_x;
    int32_t prev_y;

    if (out_plan == 0)
    {
        return ARC_ERR_NULL;
    }

    out_plan->count = 0U;

    if (feed_steps_s == 0U)
    {
        return ARC_ERR_PARAMS;
    }

    cx = (double)start_x + (double)i_steps;
    cy = (double)start_y + (double)j_steps;
    sx = (double)start_x;
    sy = (double)start_y;
    ex = (double)end_x;
    ey = (double)end_y;

    dx0 = sx - cx;
    dy0 = sy - cy;
    dx1 = ex - cx;
    dy1 = ey - cy;

    r_start = sqrt(dx0 * dx0 + dy0 * dy0);
    r_end = sqrt(dx1 * dx1 + dy1 * dy1);

    if (r_start < 1.0 || r_end < 1.0)
    {
        return ARC_ERR_PARAMS;
    }

    {
        const double radius_tolerance = (r_start * 0.02 > 2.0) ? (r_start * 0.02) : 2.0;
        if (fabs(r_start - r_end) > radius_tolerance)
        {
            return ARC_ERR_RADIUS;
        }
    }

    a0 = atan2(dy0, dx0);
    a1 = atan2(dy1, dx1);

    if (full_circle != 0U)
    {
        delta = 2.0 * M_PI;
    }
    else
    {
        delta = clockwise ? (a0 - a1) : (a1 - a0);

        while (delta <= 1.0e-9)
        {
            delta += 2.0 * M_PI;
        }
        if (delta > 2.0 * M_PI)
        {
            delta = 2.0 * M_PI;
        }
    }

    ratio = tolerance / r_start;
    if (ratio > 0.5)
    {
        ratio = 0.5;
    }
    theta_step = 2.0 * sqrt(2.0 * ratio - ratio * ratio);
    if (theta_step < 1.0e-4)
    {
        theta_step = 1.0e-4;
    }

    segments = (int)ceil(delta / theta_step);
    if (segments < 1)
    {
        segments = 1;
    }
    if (segments > (int)ARC_MAX_SEGMENTS)
    {
        segments = (int)ARC_MAX_SEGMENTS;
    }

    prev_x = start_x;
    prev_y = start_y;

    for (int k = 1; k <= segments; k++)
    {
        int32_t px;
        int32_t py;
        int32_t chord_x;
        int32_t chord_y;
        int32_t major;
        double chord_len;
        double scaled_feed;
        uint32_t seg_feed;

        if (k == segments)
        {
            px = end_x;
            py = end_y;
        }
        else
        {
            const double angle = a0 + sign * delta * ((double)k / (double)segments);
            px = arc_round_steps(cx + r_start * cos(angle));
            py = arc_round_steps(cy + r_start * sin(angle));
        }

        chord_x = px - prev_x;
        chord_y = py - prev_y;
        const int32_t abs_x = arc_abs_i32(chord_x);
        const int32_t abs_y = arc_abs_i32(chord_y);
        major = (abs_x > abs_y) ? abs_x : abs_y;

        if (major == 0)
        {
            continue;
        }

        chord_len = sqrt((double)chord_x * (double)chord_x +
                         (double)chord_y * (double)chord_y);
        scaled_feed = ((double)feed_steps_s * (double)major / chord_len) + 0.5;
        seg_feed = (scaled_feed >= 1.0) ? (uint32_t)scaled_feed : 1U;

        if (out_plan->count >= ARC_MAX_SEGMENTS)
        {
            break;
        }

        m_segment_t *seg = &out_plan->segments[out_plan->count];
        seg->target_steps[AXIS_X] = px;
        seg->target_steps[AXIS_Y] = py;
        seg->target_steps[AXIS_Z] = z_steps;
        seg->feed = seg_feed;
        out_plan->count++;

        prev_x = px;
        prev_y = py;
    }

    if (out_plan->count == 0U)
    {
        return ARC_ERR_PARAMS;
    }

    return ARC_OK;
}
