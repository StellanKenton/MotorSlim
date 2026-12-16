/************************************************************************************
* @file     : safetytask.c
* @brief    : Software protection checks.
* @details  : Checks slow quantities (bus voltage, temperature, sensor plausibility) and
*             reports faults to the alarm task. Fast overcurrent cut-off must be done in
*             hardware (TIM1 break input), not here.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "safetytask.h"

/**
* @brief  : Prepare the safety task before it is registered.
* @param  : None
* @return : SAFETYTASK_OK on success, negative error code on failure.
* @note   : Main-loop context, once at boot.
**/
int8_t safetyTaskInit(void) {
    return SAFETYTASK_OK;
}

/**
* @brief  : safety task body, runs every SAFETYTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only; must return quickly and never block.
**/
void safetyTaskRun(void) {
    /* Not implemented yet: bus voltage, temperature and sensor checks. */
}

/**************************End of file********************************/
