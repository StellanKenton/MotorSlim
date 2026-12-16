/************************************************************************************
* @file     : backgroundtask.c
* @brief    : Lowest-priority housekeeping work.
* @details  : Polls the debug console and runs other work with no timing needs.
*             Console commands run inside this task, so a slow command shows up
*             as this task's execution time in the "task" statistics.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "backgroundtask.h"

#include "console.h"

/**
* @brief  : Prepare the background task before it is registered.
* @param  : None
* @return : BACKGROUNDTASK_OK.
* @note   : Main-loop context, once at boot.
**/
int8_t backgroundTaskInit(void) {
    return BACKGROUNDTASK_OK;
}

/**
* @brief  : Background task body, runs every BACKGROUNDTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only; must return quickly and never block.
**/
void backgroundTaskRun(void) {
#if CONSOLE_ENABLE
    consoleProcess();
#endif
}

/**************************End of file********************************/
