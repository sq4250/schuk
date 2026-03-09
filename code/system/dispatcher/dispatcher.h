#ifndef _SYSTEM_DISPATCHER_DISPATCHER_H_
#define _SYSTEM_DISPATCHER_DISPATCHER_H_

#include "rte.h"

void dispatcher_apply_pid(const rte_pid_tune_t *pid);
void dispatcher_apply_sys_cmd(const rte_sys_cmd_t *cmd);
void dispatcher_poll_rte(void);

#endif // _SYSTEM_DISPATCHER_DISPATCHER_H_
