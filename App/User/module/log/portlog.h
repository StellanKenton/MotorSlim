/************************************************************************************
* @file     : portlog.h
* @brief    : Log port for the app: SEGGER RTT output and SysTick timestamps.
* @details  : The only file the log core calls into; adapt here, not in log.c.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef PORTLOG_H
#define PORTLOG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RTT up-buffer 0 = "Terminal", the channel J-Link tools show by default */
#define PORTLOG_RTT_CHANNEL             0U

#define PORTLOG_OK                      1
#define PORTLOG_ERR_INIT                (-10)
#define PORTLOG_ERR_PARAM               (-11)
#define PORTLOG_ERR_FULL                (-12)

int8_t portLogInit(void);
int8_t portLogWrite(const char *data, uint32_t len);
uint32_t portLogGetTickMs(void);

#ifdef __cplusplus
}
#endif

#endif /* PORTLOG_H */
/**************************End of file********************************/
