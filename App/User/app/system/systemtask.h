/************************************************************************************
* @file     : systemtask.h
* @brief    : System supervision.
* @details  : Owns system-wide state and registers the system console commands
*             (sysdebug.*).
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SYSTEMTASK_H
#define SYSTEMTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SYSTEMTASK_PERIOD_MS            10U
#define SYSTEMTASK_SW1_DEBOUNCE_MS      20U

#define SYSTEMTASK_OK                   1

int8_t systemTaskInit(void);
void systemTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* SYSTEMTASK_H */
/**************************End of file********************************/
