#include "axis.h"
#include "safety.h"
#include "homing.h"
#include "motion_exec.h"
#include "ipc_cm4.h"
#include "stepgen.h"
#include "spindle.h"
#include "app.h"
#include "rt_status.h"
#include "config.h"

static void app_handle_ipc_command(void)
{
    ipc_command_t com;
    uint32_t cmd_id = 0;
    uint8_t result = IPC_ACK_OK;

    if (!ipc_cm4_pop_command(&com, &cmd_id))
    {
        return;
    }

    switch (com.type)
    {
        case IPC_CMD_START_SEGMENT:
        {
            if (homing_is_busy())
            {
                result = IPC_ACK_BUSY; /* wait for homing to finish */
                break;
            }

            const m_exec_result_t exec_res = m_exec_submit(&com.segment);

            if (exec_res == M_EXEC_FULL)
            {
                result = IPC_ACK_BUSY; /* queue full: CM7 retries the same line */
            }
            else if (exec_res == M_EXEC_REJECTED)
            {
                result = IPC_ACK_REJECTED;
            }
            else
            {
                result = IPC_ACK_OK;
            }
            break;
        }

        case IPC_CMD_STOP:
            m_exec_stop();
            homing_abort();
            spindle_stop();
            safety_reset();
            break;

        case IPC_CMD_HOLD:
            m_exec_hold();
            break;

        case IPC_CMD_RESUME:
            if (safety_get_estop() || safety_get_alarm())
            {
                result = IPC_ACK_REJECTED;
                break;
            }
            m_exec_resume();
            break;

        case IPC_CMD_HOME:
            /* ordering-sensitive: only start homing when all queued motion is drained */
            if (m_exec_is_busy() || homing_is_busy())
            {
                result = IPC_ACK_BUSY;
                break;
            }

            if (com.home.home_x ||
                com.home.home_y ||
                com.home.home_z)
            {
                homing_start_selected(
                    com.home.home_x,
                    com.home.home_y,
                    com.home.home_z
                );
            }
            else
            {
                homing_start_all();
            }
            result = homing_is_busy() ? IPC_ACK_OK : IPC_ACK_REJECTED;
            break;

        case IPC_CMD_SPINDLE_SET:
            if (safety_get_estop() || safety_get_alarm())
            {
                result = IPC_ACK_REJECTED;
                break;
            }
            /* ordering-sensitive w.r.t. queued motion (e.g. M3 after a move) */
            if (m_exec_is_busy())
            {
                result = IPC_ACK_BUSY;
                break;
            }
            spindle_start(com.spindle.rpm, com.spindle.direction_cw);
            break;

        case IPC_CMD_SPINDLE_STOP:
            if (m_exec_is_busy() && !safety_get_estop() && !safety_get_alarm())
            {
                result = IPC_ACK_BUSY;
                break;
            }
            spindle_stop();
            break;

        case IPC_CMD_SET_FEED_OVERRIDE:
            m_exec_set_f_override(com.feed_override.percent);
            break;

        case IPC_CMD_SET_SPINDLE_OVERRIDE:
            spindle_set_override_percent(com.spindle_override.percent);
            break;

        case IPC_CMD_NONE:
        default:
            break;
    }

    ipc_cm4_ack_command(cmd_id, result);
}

void app_init(void)
{
    axis_init();
    rt_status_init();
    safety_init();
    homing_init();
    m_exec_init();
    spindle_init();
    ipc_cm4_init();
}

void app_run(void)
{
    const rt_status_t *cur;
    rt_status_t st;

    safety_run();

    if (safety_get_estop() || safety_get_alarm())
    {
        /* fault state: stop all motion/queue/homing/spindle and disable drivers */
        m_exec_stop();
        homing_abort();
        spindle_stop();
    }

    ipc_cm4_poll();
    app_handle_ipc_command();

    homing_run();
    m_exec_run();

    rt_status_set_alarm(safety_get_alarm());
    rt_status_set_estop(safety_get_estop());
    rt_status_set_busy(homing_is_busy() || m_exec_is_busy());

    rt_status_update();

    cur = rt_status_get();
    st = *cur;

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        st.position_um[i]  = axis_steps_to_um((axis_id_t)i, st.position_steps[i]);
        st.target_um[i]    = axis_steps_to_um((axis_id_t)i, st.target_steps[i]);
        st.remaining_um[i] = axis_steps_to_um((axis_id_t)i, st.remaining_steps[i]);
    }

    ipc_cm4_push_status(&st);
}
