/************************************************************************************
* @file     : safetytask.h
* @brief    : Software protection checks.
* @details  : Checks slow quantities (bus voltage, temperature, sensor plausibility) and
*             reports faults to the alarm task. Fast overcurrent cut-off must be done in
*             hardware (TIM1 break input), not here.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SAFETYTASK_H
#define SAFETYTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SAFETYTASK_PERIOD_MS    5U

#define SAFETYTASK_OK           1

int8_t safetyTaskInit(void);
void safetyTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* SAFETYTASK_H */
/**************************End of file********************************/
