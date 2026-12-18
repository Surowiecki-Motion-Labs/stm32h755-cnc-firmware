#include "ipc_cm4.h"
#include "ipc_mailbox.h"

void ipc_cm4_init(void)
{
}

void ipc_cm4_poll(void)
{
}

uint8_t ipc_cm4_pop_command(ipc_command_t *com, uint32_t *out_cmd_id)
{
    ipc_command_t copy;
    uint32_t id;

    if (com == 0)
        return 0;

    if (!g_ipc_mailbox.cmd_pending)
        return 0;

    copy = g_ipc_mailbox.com;
    id = g_ipc_mailbox.cmd_id;
    IPC_MEM_BARRIER();

    /* release the mailbox before handing the copy to the caller */
    g_ipc_mailbox.com.type = IPC_CMD_NONE;
    g_ipc_mailbox.cmd_pending = 0;

    *com = copy;

    if (out_cmd_id != 0)
    {
        *out_cmd_id = id;
    }

    return 1;
}

void ipc_cm4_ack_command(uint32_t cmd_id, uint8_t result)
{
    g_ipc_mailbox.ack_result = (uint32_t)result;
    IPC_MEM_BARRIER();
    g_ipc_mailbox.ack_id = cmd_id;
}

void ipc_cm4_push_status(const rt_status_t *status)
{
    uint32_t seq;

    if (status == 0)
        return;

    /* seqlock: odd sequence marks an update in progress for CM7 readers */
    seq = g_ipc_mailbox.status_seq;
    g_ipc_mailbox.status_seq = seq + 1U;
    IPC_MEM_BARRIER();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        g_ipc_mailbox.status.position_steps[i] = status->position_steps[i];
        g_ipc_mailbox.status.target_steps[i] = status->target_steps[i];
        g_ipc_mailbox.status.remaining_steps[i] = status->remaining_steps[i];

        g_ipc_mailbox.status.position_um[i] = status->position_um[i];
        g_ipc_mailbox.status.target_um[i] = status->target_um[i];
        g_ipc_mailbox.status.remaining_um[i] = status->remaining_um[i];

        g_ipc_mailbox.status.homed[i] = status->homed[i];
    }

    g_ipc_mailbox.status.base_feed = status->base_feed;
    g_ipc_mailbox.status.effective_feed = status->effective_feed;
    g_ipc_mailbox.status.feed_override_percent = status->feed_override_percent;

    g_ipc_mailbox.status.spindle_on = status->spindle_on;
    g_ipc_mailbox.status.spindle_base_rpm = status->spindle_base_rpm;
    g_ipc_mailbox.status.spindle_effective_rpm = status->spindle_effective_rpm;
    g_ipc_mailbox.status.spindle_override_percent = status->spindle_override_percent;
    g_ipc_mailbox.status.spindle_dir_cw = status->spindle_dir_cw;
    g_ipc_mailbox.status.spindle_pwm_permille = status->spindle_pwm_permille;
    g_ipc_mailbox.status.spindle_ena = status->spindle_ena;

    g_ipc_mailbox.status.all_homed = status->all_homed;
    g_ipc_mailbox.status.busy = status->busy;
    g_ipc_mailbox.status.alarm = status->alarm;
    g_ipc_mailbox.status.estop = status->estop;
    g_ipc_mailbox.status.fault_mask = status->fault_mask;
    g_ipc_mailbox.status.seg_queue_count = status->seg_queue_count;
    g_ipc_mailbox.status.seg_queue_free = status->seg_queue_free;

    IPC_MEM_BARRIER();
    g_ipc_mailbox.status_seq = seq + 2U; /* even: snapshot is stable again */
}
