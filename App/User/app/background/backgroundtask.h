/************************************************************************************
* @file     : backgroundtask.h
* @brief    : Lowest-priority housekeeping work.
* @details  : Polls the debug console and runs other work with no timing needs.
*             Registered last, so it runs after every other due task in a pass.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef BACKGROUNDTASK_H
#define BACKGROUNDTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BACKGROUNDTASK_PERIOD_MS        10U

#define BACKGROUNDTASK_OK               1

int8_t backgroundTaskInit(void);
void backgroundTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* BACKGROUNDTASK_H */
/**************************End of file********************************/
