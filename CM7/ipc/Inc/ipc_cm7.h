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

const rt_status_t* ipc_cm7_get_status(void);

#ifdef __cplusplus
}
#endif

#endif /* IPC_CM7_H */
