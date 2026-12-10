/************************************************************************************
* @file     : taskmanager.c
* @brief    : Bare-metal cooperative periodic task manager.
* @details  : Holds a fixed-size task table and runs every due task once per call
*             of taskManagerRun(). Main-loop context only, not ISR safe.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#include "taskmanager.h"

#include <stddef.h>

#include "bsptick.h"

static stTaskManagerTask gTaskManagerTasks[TASKMANAGER_MAX_TASKS];
static uint8_t gTaskManagerCount = 0U;

/**
* @brief  : Register a periodic task.
* @param  : entry    Task function, must not block.
* @param  : periodMs Run period in ms, must be greater than 0.
* @return : TASKMANAGER_OK on success, negative error code on failure.
* @note   : Main-loop context only.
**/
int8_t taskManagerRegister(pfTaskManagerEntry entry, uint32_t periodMs) {
    if ((entry == NULL) || (periodMs == 0U)) {
        return TASKMANAGER_ERR_PARAM;
    }
    if (gTaskManagerCount >= TASKMANAGER_MAX_TASKS) {
        return TASKMANAGER_ERR_FULL;
    }

    gTaskManagerTasks[gTaskManagerCount].entry = entry;
    gTaskManagerTasks[gTaskManagerCount].periodMs = periodMs;
    gTaskManagerTasks[gTaskManagerCount].lastRunMs = bspTickGetMs();
    gTaskManagerCount++;
    return TASKMANAGER_OK;
}

/**
* @brief  : Run every task whose period has elapsed, once.
* @param  : None
* @return : None
* @note   : Call from the main loop forever. Main-loop context only.
**/
void taskManagerRun(void) {
    uint8_t lIndex;

    for (lIndex = 0U; lIndex < gTaskManagerCount; lIndex++) {
        stTaskManagerTask *lTask = &gTaskManagerTasks[lIndex];
        uint32_t lNow = bspTickGetMs();

        if ((uint32_t)(lNow - lTask->lastRunMs) >= lTask->periodMs) {
            lTask->lastRunMs = lNow;
            lTask->entry();
        }
    }
}

/**************************End of file********************************/
