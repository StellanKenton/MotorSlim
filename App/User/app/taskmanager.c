/************************************************************************************
* @file     : taskmanager.c
* @brief    : Bare-metal cooperative periodic task manager.
* @details  : Holds a fixed-size task table and runs every due task once per call
*             of taskManagerRun(). Each run is timed with the DWT cycle counter.
*             Main-loop context only, not ISR safe.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "taskmanager.h"

#include <stddef.h>

#include "bsptick.h"
#include "log.h"

static const char *const gTaskManagerTag = "task";
static stTaskManagerTask gTaskManagerTasks[TASKMANAGER_MAX_TASKS];
static uint8_t gTaskManagerCount = 0U;

/**
* @brief  : Register a periodic task.
* @param  : name     Short task name for statistics, must stay valid.
* @param  : entry    Task function, must not block.
* @param  : periodMs Run period in ms, must be greater than 0.
* @return : TASKMANAGER_OK on success, negative error code on failure.
* @note   : Main-loop context only.
**/
int8_t taskManagerRegister(const char *name, pfTaskManagerEntry entry, uint32_t periodMs) {
    if ((name == NULL) || (entry == NULL) || (periodMs == 0U)) {
        return TASKMANAGER_ERR_PARAM;
    }
    if (gTaskManagerCount >= TASKMANAGER_MAX_TASKS) {
        return TASKMANAGER_ERR_FULL;
    }

    gTaskManagerTasks[gTaskManagerCount].name = name;
    gTaskManagerTasks[gTaskManagerCount].entry = entry;
    gTaskManagerTasks[gTaskManagerCount].periodMs = periodMs;
    gTaskManagerTasks[gTaskManagerCount].lastRunMs = bspTickGetMs();
    gTaskManagerTasks[gTaskManagerCount].runCount = 0U;
    gTaskManagerTasks[gTaskManagerCount].maxCycles = 0U;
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
            uint32_t lStartCycles;
            uint32_t lCycles;

            lTask->lastRunMs = lNow;
            lStartCycles = bspTickGetCycles();
            lTask->entry();
            lCycles = (uint32_t)(bspTickGetCycles() - lStartCycles);
            if (lCycles > lTask->maxCycles) {
                lTask->maxCycles = lCycles;
            }
            lTask->runCount++;
        }
    }
}

/**
* @brief  : Log period, run count and longest execution time of every task.
* @param  : None
* @return : None
* @note   : Main-loop context only.
**/
void taskManagerShowStats(void) {
    uint8_t lIndex;

    LOG_I(gTaskManagerTag, "%-10s %6s %10s %8s", "name", "period", "runs", "max");
    for (lIndex = 0U; lIndex < gTaskManagerCount; lIndex++) {
        const stTaskManagerTask *lTask = &gTaskManagerTasks[lIndex];

        LOG_I(gTaskManagerTag, "%-10s %4lums %10lu %6luus", lTask->name, lTask->periodMs,
              lTask->runCount, bspTickCyclesToUs(lTask->maxCycles));
    }
}

/**
* @brief  : Clear run counts and longest execution times.
* @param  : None
* @return : None
* @note   : Main-loop context only.
**/
void taskManagerResetStats(void) {
    uint8_t lIndex;

    for (lIndex = 0U; lIndex < gTaskManagerCount; lIndex++) {
        gTaskManagerTasks[lIndex].runCount = 0U;
        gTaskManagerTasks[lIndex].maxCycles = 0U;
    }
}

/**************************End of file********************************/
