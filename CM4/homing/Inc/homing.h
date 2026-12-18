#ifndef HOMING_H
#define HOMING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "axis_t.h"

typedef struct
{
    uint8_t busy;
    uint8_t req[AXIS_COUNT];
    uint8_t completion_pending;
} homing_t;

static inline homing_t homing_t_constructor(uint8_t input_busy,
                                            const uint8_t input_req[AXIS_COUNT],
                                            uint8_t input_completion_pending)
{
    homing_t output_homing;
    output_homing.busy = input_busy;
    output_homing.completion_pending = input_completion_pending;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        output_homing.req[i] = input_req[i];
    }

    return output_homing;
}


static inline homing_t homing_t_default(void)
{
    uint8_t zero_req[AXIS_COUNT] = {0};
    return homing_t_constructor(0, zero_req, 0);
}


void homing_init(void);
void homing_run(void);

void homing_start_all(void);
void homing_start_axis(axis_id_t axis);
void homing_start_selected(uint8_t home_x, uint8_t home_y, uint8_t home_z);

/* Aborts an active homing sequence (STOP / safety fault) and stops motion. */
void homing_abort(void);

uint8_t homing_is_busy(void);

#ifdef __cplusplus
}
#endif

#endif /* HOMING_H */
