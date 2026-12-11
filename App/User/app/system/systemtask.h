/************************************************************************************
* @file     : systemtask.h
* @brief    : System supervision.
* @details  : Owns system-wide state and the periodic heartbeat log, and registers
*             the system console commands (sysdebug.*).
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#ifndef SYSTEMTASK_H
#define SYSTEMTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SYSTEMTASK_PERIOD_MS            10U
/* Interval of the "alive" log line, in ms */
#define SYSTEMTASK_HEARTBEAT_PERIOD_MS  1000U

#define SYSTEMTASK_OK                   1

int8_t systemTaskInit(void);
void systemTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* SYSTEMTASK_H */
/**************************End of file********************************/
