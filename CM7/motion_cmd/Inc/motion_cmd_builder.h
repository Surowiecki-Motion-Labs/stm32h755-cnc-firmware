#ifndef MOTION_CMD_BUILDER_H
#define MOTION_CMD_BUILDER_H

#include <stdint.h>
// include gcode_arc type for motion_cmd_build_arc declaration
#include "gcode_arc.h"
#include "gcode_types.h"
#include "machine_state.h"
#include "ipc_shared.h"


typedef enum {
    CMD_NO_IPC = 0,
     CMD_WITH_IPC,
    CMD_BUILD_ERR
}cmd_build_result_t;


typedef enum {
    CMD_B_ERR_NONE = 0,
    CMD_B_ERR_NULL,
    CMD_B_ERR_UNSUPP,
    CMD_B_ERR_NO_FEED,
    CMD_B_ERR_NO_SP,
    CMD_B_ERR_GEOMETRY
} cmd_build_error_t;

cmd_build_result_t motion_cmd_build(const  g_cmd_t *gcmd,
                                    m_state_t *state,
                                    ipc_command_t *out_cmd,
                                     cmd_build_error_t *out_error);

/* G2 (CW) / G3 (CCW) arc in the XY plane with I/J offsets (issue #43). */
cmd_build_result_t motion_cmd_build_arc(const g_cmd_t *gcmd,
                                        m_state_t *state,
                                        gcode_arc_plan_t *out_plan,
                                        cmd_build_error_t *out_error);

#endif /* MOTION_CMD_BUILDER_H */
