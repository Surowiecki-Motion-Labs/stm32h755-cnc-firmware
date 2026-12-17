#ifndef IPC_MAILBOX_H
#define IPC_MAILBOX_H

#include <stdint.h>
#include "ipc_shared.h"
#include "config.h"

#include "../../rt_status/Inc/rt_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    volatile uint32_t cmd_pending;
    volatile uint32_t cmd_id;      /* sequence number set by CM7 before cmd_pending = 1 */
    volatile uint32_t ack_id;      /* cmd_id acknowledged by CM4 */
    volatile uint32_t ack_result;  /* ipc_ack_result_t */
    volatile uint32_t status_seq;  /* seqlock: even = stable, odd = update in progress */
    ipc_command_t com;

    rt_status_t status;

} ipc_mailbox_t;

#if defined(IPC_MAILBOX_HOST_TEST)
#define IPC_MEM_BARRIER() ((void)0)
#else
#include "stm32h7xx.h"
#define IPC_MEM_BARRIER() __DMB()
#endif

#if defined(IPC_MAILBOX_HOST_TEST)
extern ipc_mailbox_t g_ipc_mailbox_host;
#define g_ipc_mailbox g_ipc_mailbox_host
#elif defined(CORE_CM7)
#define IPC_MAILBOX_ADDR   IPC_MAILBOX_ADDR_CM7

#elif defined(CORE_CM4)
#define IPC_MAILBOX_ADDR   IPC_MAILBOX_ADDR_CM4

#else
#error "IPC_mailbox : nieznany rdzen CORE_CM7 albo CORE_CM4."
#endif

#ifndef IPC_MAILBOX_HOST_TEST
#define g_ipc_mailbox (*(volatile ipc_mailbox_t *)IPC_MAILBOX_ADDR)
#endif

#ifdef __cplusplus
}
#endif

#endif /* IPC_MAILBOX_H */
