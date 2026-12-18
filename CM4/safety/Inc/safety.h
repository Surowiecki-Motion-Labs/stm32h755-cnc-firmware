#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>
#include "axis_t.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t is_estop;
    uint8_t is_alarm;
} safety_t;

/* Fault source bitmask reported in RTSTATUS FLT=<mask>. */
typedef enum
{
    SAFETY_FAULT_NONE = 0U,
    SAFETY_FAULT_ESTOP = 1U << 0,
    SAFETY_FAULT_ALARM_X = 1U << 1,
    SAFETY_FAULT_ALARM_Y = 1U << 2,
    SAFETY_FAULT_ALARM_Z = 1U << 3,
    SAFETY_FAULT_LIMIT_X = 1U << 4,
    SAFETY_FAULT_LIMIT_Y = 1U << 5,
    SAFETY_FAULT_LIMIT_Z = 1U << 6,
    SAFETY_FAULT_HOMING = 1U << 7
} safety_fault_bit_t;

static inline safety_t safety_t_constructor(uint8_t input_is_estop, uint8_t input_is_alarm)
{
    safety_t output_safety;
    output_safety.is_estop = input_is_estop;
    output_safety.is_alarm = input_is_alarm;
    return output_safety;
}

static inline safety_t safety_t_default(void)
{
    return safety_t_constructor(0, 0);
}


void safety_init(void);
void safety_run(void);

/* Latched fault flags: set by safety_run()/safety_raise_alarm(), cleared by
   safety_reset() only when the physical inputs are inactive again. */
uint8_t safety_get_alarm(void);
uint8_t safety_get_estop(void);
uint8_t safety_get_fault_mask(void);
void safety_reset(void);
void safety_raise_fault(uint8_t fault_bit);

/* Physical limit/home switch state per axis (active-low logical value). */
uint8_t safety_get_limit(axis_id_t axis);

/* While homing is active the limit switches are handled by the homing state
   machine, so stepgen's normal-motion limit guard is bypassed. */
void safety_set_homing_mode(uint8_t active);
uint8_t safety_is_homing_mode(void);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_H */
