/************************************************************************************
* @file     : commtask.c
* @brief    : Upper-computer link.
* @details  : Drives the host scope data path (focDebugRun: 1 kHz stream and
*             capture upload over RTT). Later: receives and parses frames from
*             USART3, runs the requested actions and sends replies and telemetry.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "commtask.h"

#include "bsptick.h"
#include "focdebug.h"
#include "motorctrl.h"

/**
* @brief  : Prepare the comm task before it is registered.
* @param  : None
* @return : COMMTASK_OK on success, negative error code on failure.
* @note   : Main-loop context, once at boot.
**/
int8_t commTaskInit(void) {
    return COMMTASK_OK;
}

/**
* @brief  : comm task body, runs every COMMTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only; must return quickly and never block.
**/
void commTaskRun(void) {
    /* Host scope: 1 kHz stream and capture upload over RTT */
    focDebugRun(bspTickGetMs());
    motorCtrlServiceCapture();
    /* Not implemented yet: USART3 driver, frame parser, telemetry. */
}

/**************************End of file********************************/
