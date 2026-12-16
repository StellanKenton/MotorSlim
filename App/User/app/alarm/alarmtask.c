/************************************************************************************
* @file     : alarmtask.c
* @brief    : Fault and warning management.
* @details  : Collects fault reports from safety and the other tasks, debounces and
*             latches them, decides the reaction (warn, stop the motor) and keeps the
*             active alarm list for comm and the console.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "alarmtask.h"

/**
* @brief  : Prepare the alarm task before it is registered.
* @param  : None
* @return : ALARMTASK_OK on success, negative error code on failure.
* @note   : Main-loop context, once at boot.
**/
int8_t alarmTaskInit(void) {
    return ALARMTASK_OK;
}

/**
* @brief  : alarm task body, runs every ALARMTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only; must return quickly and never block.
**/
void alarmTaskRun(void) {
    /* Not implemented yet: alarm table, latch and clear rules. */
}

/**************************End of file********************************/
