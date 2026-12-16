/************************************************************************************
* @file     : portlog.c
* @brief    : Log port for the app: SEGGER RTT output and SysTick timestamps.
* @details  : RTT channel 0 runs in non-blocking skip mode: when the host is not
*             reading and the buffer is full, the whole line is dropped instead of
*             stalling the firmware or emitting half a line.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "portlog.h"

#include <stddef.h>

#include "SEGGER_RTT.h"

#include "bsptick.h"

/**
* @brief  : Initialize RTT and set the output channel mode.
* @param  : None
* @return : PORTLOG_OK on success, PORTLOG_ERR_INIT on failure.
**/
int8_t portLogInit(void) {
    SEGGER_RTT_Init();
    if (SEGGER_RTT_ConfigUpBuffer(PORTLOG_RTT_CHANNEL, NULL, NULL, 0U, SEGGER_RTT_MODE_NO_BLOCK_SKIP) < 0) {
        return PORTLOG_ERR_INIT;
    }
    return PORTLOG_OK;
}

/**
* @brief  : Write one formatted line to RTT.
* @param  : data Line bytes.
* @param  : len  Line length in byte.
* @return : PORTLOG_OK when written, PORTLOG_ERR_FULL when dropped.
**/
int8_t portLogWrite(const char *data, uint32_t len) {
    if ((data == NULL) || (len == 0U)) {
        return PORTLOG_ERR_PARAM;
    }
    if (SEGGER_RTT_Write(PORTLOG_RTT_CHANNEL, data, len) != len) {
        return PORTLOG_ERR_FULL;
    }
    return PORTLOG_OK;
}

/**
* @brief  : Timestamp source for log lines.
* @param  : None
* @return : Milliseconds since boot.
**/
uint32_t portLogGetTickMs(void) {
    return bspTickGetMs();
}

/**************************End of file********************************/
