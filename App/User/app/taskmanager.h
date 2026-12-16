/************************************************************************************
* @file     : taskmanager.h
* @brief    : Bare-metal cooperative periodic task manager.
* @details  : Tasks are registered with a period in ms and run from the main loop.
*             No preemption: each task must return quickly and never block.
*             Each task records its run count and longest execution time.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef TASKMANAGER_H
#define TASKMANAGER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TASKMANAGER_MAX_TASKS           8U

#define TASKMANAGER_OK                  1
#define TASKMANAGER_ERR_PARAM           (-1)
#define TASKMANAGER_ERR_FULL            (-2)

typedef void (*pfTaskManagerEntry)(void);

typedef struct {
    const char *name;
    pfTaskManagerEntry entry;
    uint32_t periodMs;
    uint32_t lastRunMs;
    uint32_t runCount;
    uint32_t maxCycles;
} stTaskManagerTask;

int8_t taskManagerRegister(const char *name, pfTaskManagerEntry entry, uint32_t periodMs);
void taskManagerRun(void);
void taskManagerShowStats(void);
void taskManagerResetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* TASKMANAGER_H */
/**************************End of file********************************/
