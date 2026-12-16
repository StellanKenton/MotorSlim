/************************************************************************************
* @file     : portconsole.c
* @brief    : Console port for the app: SEGGER RTT input and SysTick time base.
* @details  : RTT is initialized by logInit() (portlog.c); this port only reads
*             down-buffer 0 and inspects up-buffer 0. Every call is non-blocking.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "portconsole.h"

#include <stddef.h>

#include "SEGGER_RTT.h"

#include "bsptick.h"

/**
* @brief  : Read pending console input bytes.
* @param  : buffer Destination.
* @param  : size   Destination size in byte.
* @return : Number of bytes read, 0 when nothing is pending.
* @note   : Main-loop context only.
**/
uint32_t portConsoleRead(uint8_t *buffer, uint32_t size) {
    if ((buffer == NULL) || (size == 0U)) {
        return 0U;
    }
    return SEGGER_RTT_Read(PORTCONSOLE_RTT_CHANNEL, buffer, size);
}

/**
* @brief  : Write raw bytes back to the console channel (echo only, not for logs).
* @param  : data Bytes to write.
* @param  : len  Length in byte.
* @return : Number of bytes written; the RTT skip mode writes all or nothing.
* @note   : Main-loop context only.
**/
uint32_t portConsoleWrite(const uint8_t *data, uint32_t len) {
    if ((data == NULL) || (len == 0U)) {
        return 0U;
    }
    return SEGGER_RTT_Write(PORTCONSOLE_RTT_CHANNEL, data, len);
}

/**
* @brief  : Bytes written to the console channel that the host has not read yet.
* @param  : None
* @return : Backlog in byte.
* @note   : Main-loop context only.
**/
uint32_t portConsolePending(void) {
    return SEGGER_RTT_GetBytesInBuffer(PORTCONSOLE_RTT_CHANNEL);
}

/**
* @brief  : Time base for consoleDrain() timeouts.
* @param  : None
* @return : Milliseconds since boot.
**/
uint32_t portConsoleGetTickMs(void) {
    return bspTickGetMs();
}

/**************************End of file********************************/
