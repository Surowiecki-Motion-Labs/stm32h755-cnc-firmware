#ifndef APP_CM7_CORE_H
#define APP_CM7_CORE_H

#include <stdint.h>
#include "machine_state.h"
#include "gcode_parser.h"
#include "gcode_arc.h"
#include "ipc_shared.h"

typedef enum
{
    APP_RES_OK = 0,
    APP_RES_PARSE_ERR,
    APP_RES_BUILD_ERR,
    APP_RES_IPC_ERR,
    APP_RES_STATE_ERR,
    APP_RES_FULL_ERR
} app_res_t;

typedef enum
{
    APP_ERR_NONE = 0,
    APP_ERR_PARSE,
    APP_ERR_NO_FEED,
    APP_ERR_NO_SP,
    APP_ERR_UNSUPP,
    APP_ERR_NULL,
    APP_ERR_IPC,
    APP_ERR_BUILD,
    APP_ERR_STATE,
    APP_ERR_FULL
} app_err_t;

typedef struct
{
    app_res_t res;
    app_err_t err;
    uint8_t wait;
} app_proc_res_t;

typedef enum
{
    APP_PM_IDLE = 0,
    APP_PM_RUNNING,
    APP_PM_PAUSED,
    APP_PM_ERROR
} app_pm_state_t;

/* IPC handshake phases while a buffered program waits for CM4. */
typedef enum
{
    APP_WAIT_NONE = 0,
    APP_WAIT_ACK,       /* waiting for CM4 ack/nack of the issued command */
    APP_WAIT_RETRY,     /* IPC_ACK_BUSY: retry the same line when CM4 has capacity */
    APP_WAIT_BUSY_ON,   /* accepted HOME/last motion line: wait for busy == 1 */
    APP_WAIT_BUSY_OFF   /* busy was observed: wait for completion (busy == 0) */
} app_wait_phase_t;

typedef enum
{
    APP_CTRL_NONE = 0,
    APP_CTRL_HOLD,
    APP_CTRL_RESUME,
    APP_CTRL_STOP
} app_pending_ctrl_t;

typedef struct
{
    m_state_t cm7_state;
    m_state_t add_state;
    g_cmd_t parsed_cmd;
    ipc_command_t ipc_cmd;

    /* Deferred CM7 -> CM4 commands (never overwrite an in-flight IPC command). */
    app_pending_ctrl_t pending_ctrl;
    uint8_t pending_feed_override_valid;
    uint16_t pending_feed_override;
    uint8_t pending_spindle_override_valid;
    uint16_t pending_spindle_override;

    app_wait_phase_t wait_phase;
    uint32_t wait_cmd_id;
    uint8_t wait_is_motion;
    uint8_t wait_needs_busy;
    uint8_t wait_is_last_line;
    uint8_t wait_needs_idle;
    uint8_t wait_is_arc;

    uint32_t last_cmd_id;
    uint8_t last_cmd_is_motion;
    uint8_t last_cmd_needs_busy;
    uint8_t last_cmd_needs_idle;
    uint8_t last_cmd_is_last_line;
    uint8_t last_cmd_is_arc;
    m_state_t last_cmd_state_before; /* modal state before the tentative build */
    m_state_t wait_state_before;     /* copy used if CM4 answers IPC_ACK_BUSY */

    uint8_t program_end_pending;

    /* G2/G3 arc expansion (issue #43): plan kept while segments are dispatched. */
    gcode_arc_plan_t arc_plan;
    gcode_arc_plan_t arc_scratch;
    uint16_t arc_next_segment;
    uint8_t arc_active;
    uint8_t arc_context; /* 1 = program line, 2 = manual GC */
} app_t;

static inline app_t app_t_default(void)
{
    app_t output_app = {0};
    return output_app;
}

void app_init(void);
void app_run(void);

app_proc_res_t app_process_line(const char *line);
app_proc_res_t app_add_line(const char *line);
app_proc_res_t app_clear_program(void);
app_proc_res_t app_run_program(void);
app_proc_res_t app_pause_program(void);
app_proc_res_t app_resume_program(void);
app_proc_res_t app_stop_program(void);
app_proc_res_t app_set_feed_override(uint16_t percent);
app_proc_res_t app_set_spindle_override(uint16_t percent);

app_pm_state_t app_get_program_state(void);
uint16_t app_get_program_count(void);
uint32_t app_get_program_index(void);
uint16_t app_get_program_free(void);

#endif /* APP_CM7_CORE_H */
