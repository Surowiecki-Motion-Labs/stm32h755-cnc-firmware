#ifndef IPC_CM4_H
#define IPC_CM4_H

#include <stdint.h>
#include "ipc_shared.h"

#include "../../rt_status/Inc/rt_status.h"

#ifdef __cplusplus
extern "C" {
#endif

void ipc_cm4_init(void);
void ipc_cm4_poll(void);

void ipc_cm4_push_status(const rt_status_t *stat);

/* Pops the pending command; *out_cmd_id receives its sequence id. */
uint8_t ipc_cm4_pop_command(ipc_command_t *com, uint32_t *out_cmd_id);

/* Acknowledges command cmd_id; accepted = 0 -> IPC_ACK_REJECTED. */
void ipc_cm4_ack_command(uint32_t cmd_id, uint8_t accepted);

#ifdef __cplusplus
}
#endif

#endif /* IPC_CM4_H */
