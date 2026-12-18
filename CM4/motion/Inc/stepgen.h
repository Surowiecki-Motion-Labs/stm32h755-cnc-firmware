#ifndef STEPGEN_H
#define STEPGEN_H

#include <stdint.h>
#include "axis_t.h"
#include "motion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void sg_init(void);

uint8_t sg_start( const m_segment_t  *segment);

/* Planned start (issue #31): entry/exit junction speeds and cruise max speed. */
uint8_t sg_start_planned(const m_segment_t *segment,
                         uint32_t entry_speed_hz,
                         uint32_t max_speed_hz,
                         uint32_t exit_speed_hz);

/* Update the exit speed target of the active segment (lookahead replanning). */
void sg_set_exit_speed(uint32_t exit_speed_hz);

void sg_stop(void);

/* Stops the active segment but keeps the drivers enabled (used by homing to
   stop on the limit switch and immediately back off). */
void sg_stop_keep_enable(void);

uint8_t sg_hold(void);
uint8_t sg_resume(void);

void sg_time_tick(void);
/*
 * Periodic control-cycle handler (called from m_exec_run()):
 * advances the non-blocking start sequence while busy and disables the
 * drivers after the idle timeout when no motion is pending.
 */
void sg_run_idle(void);

uint8_t  sg_is_busy(void);

int32_t  sg_get_remaining_steps(axis_id_t  axis);
void sg_set_f_override(uint16_t percent);
uint16_t sg_get_f_override(void);
uint32_t sg_get_base_feed_hz(void);
uint32_t sg_get_effective_feed_hz ( void);

/* Current ramp speed (steps/s) and the boundary exit speed of the last segment. */
uint32_t sg_get_current_speed_hz(void);
uint32_t sg_get_last_exit_speed_hz(void);

#ifdef __cplusplus
}
#endif

#endif /* STEPGEN_H */
