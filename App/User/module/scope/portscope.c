/************************************************************************************
* @file     : portscope.c
* @brief    : Scope port for the app: SEGGER RTT up-buffer 1.
* @details  : Non-blocking skip mode: when the host is not reading and the buffer
*             is full, the whole frame is dropped, never half a frame.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "portscope.h"

#include <stddef.h>

#include "SEGGER_RTT.h"

static uint8_t gPortScopeRttBuffer[PORTSCOPE_RTT_BUFFER_SIZE];

/**
* @brief  : Register RTT up-buffer 1 for scope frames.
* @param  : None
* @return : PORTSCOPE_OK on success, PORTSCOPE_ERR_INIT on failure.
* @note   : Main-loop context, once at boot, after logInit().
**/
int8_t portScopeInit(void) {
    if (SEGGER_RTT_ConfigUpBuffer(PORTSCOPE_RTT_CHANNEL, PORTSCOPE_RTT_NAME, gPortScopeRttBuffer,
                                  PORTSCOPE_RTT_BUFFER_SIZE, SEGGER_RTT_MODE_NO_BLOCK_SKIP) < 0) {
        return PORTSCOPE_ERR_INIT;
    }
    return PORTSCOPE_OK;
}

/**
* @brief  : Write one whole frame to RTT.
* @param  : data Frame bytes.
* @param  : len  Frame length in byte.
* @return : PORTSCOPE_OK when written, PORTSCOPE_ERR_FULL when dropped.
* @note   : Task or ISR context; RTT locks with BASEPRI internally.
**/
int8_t portScopeWrite(const uint8_t *data, uint32_t len) {
    if ((data == NULL) || (len == 0U)) {
        return PORTSCOPE_ERR_PARAM;
    }
    if (SEGGER_RTT_Write(PORTSCOPE_RTT_CHANNEL, data, len) != len) {
        return PORTSCOPE_ERR_FULL;
    }
    return PORTSCOPE_OK;
}

/**
* @brief  : Bytes that can be written right now without dropping.
* @param  : None
* @return : Free space of the RTT up buffer.
* @note   : Same context as portScopeWrite(); the host only ever adds space.
**/
uint32_t portScopeGetFree(void) {
    return SEGGER_RTT_GetAvailWriteSpace(PORTSCOPE_RTT_CHANNEL);
}

/**************************End of file********************************/
