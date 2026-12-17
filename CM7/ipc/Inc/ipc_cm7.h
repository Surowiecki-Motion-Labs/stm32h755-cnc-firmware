#ifndef IPC_CM7_H
#define IPC_CM7_H

#include <stdint.h>
#include "ipc_shared.h"
#include "ipc_mailbox.h"
#include "../../../CM4/rt_status/Inc/rt_status.h"

#ifdef __cplusplus
extern "C" {
#endif

void ipc_cm7_init(void);

uint8_t ipc_cm7_send_command(const ipc_command_t *command);

/* Sequence id of the last command accepted by ipc_cm7_send_command(). */
uint32_t ipc_cm7_get_last_cmd_id(void);

/* Returns 1 when CM4 acknowledged cmd_id; *accepted gets IPC_ACK_OK / IPC_ACK_REJECTED. */
uint8_t ipc_cm7_poll_ack(uint32_t cmd_id, uint8_t *accepted);

/*
 * Consistent snapshot of the RT status published by CM4 (seqlock).
 * Returns 1 and fills *out on success, 0 when the status is mid-update.
 */
uint8_t ipc_cm7_read_status(rt_status_t *out);

#ifdef __cplusplus
}
#endif

#endif /* IPC_CM7_H */
