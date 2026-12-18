#include "ipc_cm7.h"
#include "ipc_mailbox.h"
#include "logger.h"

static uint32_t next_cmd_id = 0U;
static uint32_t last_cmd_id = 0U;

void ipc_cm7_init(void)
{
    next_cmd_id = 0U;
    last_cmd_id = 0U;

    g_ipc_mailbox.cmd_pending = 0;
    g_ipc_mailbox.cmd_id = 0;
    g_ipc_mailbox.ack_id = 0;
    g_ipc_mailbox.ack_result = IPC_ACK_OK;
    g_ipc_mailbox.status_seq = 0;

    g_ipc_mailbox.com = ipc_command_t_default();

    for (int i = 0; i < AXIS_COUNT; i++)
    {
        g_ipc_mailbox.status.position_steps[i] = 0;
        g_ipc_mailbox.status.target_steps[i] = 0;
        g_ipc_mailbox.status.remaining_steps[i] = 0;

        g_ipc_mailbox.status.position_um[i] = 0;
        g_ipc_mailbox.status.target_um[i] = 0;
        g_ipc_mailbox.status.remaining_um[i] = 0;

        g_ipc_mailbox.status.homed[i] = 0;
    }

    g_ipc_mailbox.status.base_feed = 0;
    g_ipc_mailbox.status.effective_feed = 0;
    g_ipc_mailbox.status.feed_override_percent = FEED_OVERRIDE_DEFAULT;

    g_ipc_mailbox.status.spindle_on = 0;
    g_ipc_mailbox.status.spindle_base_rpm = 0;
    g_ipc_mailbox.status.spindle_effective_rpm = 0;
    g_ipc_mailbox.status.spindle_override_percent = SPINDLE_OVERRIDE_DEFAULT;
    g_ipc_mailbox.status.spindle_dir_cw = 1;

    g_ipc_mailbox.status.all_homed = 0;
    g_ipc_mailbox.status.busy = 0;
    g_ipc_mailbox.status.alarm = 0;
    g_ipc_mailbox.status.estop = 0;
    g_ipc_mailbox.status.seg_queue_count = 0;
    g_ipc_mailbox.status.seg_queue_free = 0;
}

uint8_t ipc_cm7_send_command(const ipc_command_t *com)
{
    uint32_t id;

    if (com == 0)
    {
        logger_printf("[CM7][ipc_cm7_send_command] null command\r\n");
        return 0;
    }

    if (g_ipc_mailbox.cmd_pending)
    {
        logger_printf("[CM7][ipc_cm7_send_command] mailbox busy\r\n");
        return 0;
    }

    id = next_cmd_id + 1U;
    if (id == 0U)
    {
        id = 1U;
    }
    next_cmd_id = id;
    last_cmd_id = id;

    g_ipc_mailbox.com = *com;
    g_ipc_mailbox.cmd_id = id;
    IPC_MEM_BARRIER();
    g_ipc_mailbox.cmd_pending = 1;

    logger_printf("[CM7][ipc_cm7_send_command] type=%u id=%lu pending=1\r\n",
                  (unsigned)com->type,
                  (unsigned long)id);

    return 1;
}

uint32_t ipc_cm7_get_last_cmd_id(void)
{
    return last_cmd_id;
}

uint8_t ipc_cm7_poll_ack(uint32_t cmd_id, uint8_t *accepted)
{
    if (cmd_id == 0U)
    {
        return 0U;
    }

    if (g_ipc_mailbox.ack_id != cmd_id)
    {
        return 0U;
    }

    if (accepted != 0)
    {
        *accepted = (uint8_t)g_ipc_mailbox.ack_result;
    }

    return 1U;
}

uint8_t ipc_cm7_read_status(rt_status_t *out)
{
    uint32_t seq_before;
    uint32_t seq_after;

    if (out == 0)
    {
        return 0U;
    }

    for (int attempt = 0; attempt < 4; attempt++)
    {
        seq_before = g_ipc_mailbox.status_seq;
        IPC_MEM_BARRIER();

        if ((seq_before & 1U) != 0U)
        {
            continue; /* CM4 is updating the status right now */
        }

        *out = *(const rt_status_t *)&g_ipc_mailbox.status;

        IPC_MEM_BARRIER();
        seq_after = g_ipc_mailbox.status_seq;

        if (seq_before == seq_after)
        {
            return 1U;
        }
    }

    return 0U;
}
