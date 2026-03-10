#ifndef _SYSTEM_DISPATCHER_DISPATCHER_H_
#define _SYSTEM_DISPATCHER_DISPATCHER_H_

#include "rte.h"
#include "stdbool.h"

bool dispatcher_set_pid(const rte_pid_tune_t *pid);
bool dispatcher_set_sys_cmd(const rte_sys_cmd_t *cmd);

#endif // _SYSTEM_DISPATCHER_DISPATCHER_H_
