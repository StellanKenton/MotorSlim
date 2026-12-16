/************************************************************************************
* @file     : portscope.h
* @brief    : Scope port for the app: SEGGER RTT up-buffer 1.
* @details  : The only file the scope core calls into; a USART3 port would
*             replace portscope.c without touching scope.c.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef PORTSCOPE_H
#define PORTSCOPE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RTT up-buffer 1; buffer 0 stays with the log and console */
#define PORTSCOPE_RTT_CHANNEL           1U
#define PORTSCOPE_RTT_NAME              "Scope"
/* Host-side buffer depth: 4 KB holds about 0.1 s of 8-channel frames at 1 kHz */
#define PORTSCOPE_RTT_BUFFER_SIZE       4096U

#define PORTSCOPE_OK                    1
#define PORTSCOPE_ERR_INIT              (-10)
#define PORTSCOPE_ERR_PARAM             (-11)
#define PORTSCOPE_ERR_FULL              (-12)

int8_t portScopeInit(void);
int8_t portScopeWrite(const uint8_t *data, uint32_t len);
uint32_t portScopeGetFree(void);

#ifdef __cplusplus
}
#endif

#endif /* PORTSCOPE_H */
/**************************End of file********************************/
