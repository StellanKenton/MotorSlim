/************************************************************************************
* @file     : commtask.h
* @brief    : Upper-computer link.
* @details  : Receives and parses frames from USART3, runs the requested actions and
*             sends replies and periodic telemetry.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef COMMTASK_H
#define COMMTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define COMMTASK_PERIOD_MS      2U

#define COMMTASK_OK             1

int8_t commTaskInit(void);
void commTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMTASK_H */
/**************************End of file********************************/
