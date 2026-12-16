/************************************************************************************
* @file     : alarmtask.h
* @brief    : Fault and warning management.
* @details  : Collects fault reports from safety and the other tasks, debounces and
*             latches them, decides the reaction (warn, stop the motor) and keeps the
*             active alarm list for comm and the console.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef ALARMTASK_H
#define ALARMTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ALARMTASK_PERIOD_MS     10U

#define ALARMTASK_OK            1

int8_t alarmTaskInit(void);
void alarmTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* ALARMTASK_H */
/**************************End of file********************************/
