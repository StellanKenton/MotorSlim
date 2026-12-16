/************************************************************************************
* @file     : portconsole.h
* @brief    : Console port for the app: SEGGER RTT input and console configuration.
* @details  : The only file the console core calls into; adapt here, not in console.c.
*             Input comes from RTT down-buffer 0, echo and backlog use RTT up-buffer 0
*             (the same channel the log writes to).
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef PORTCONSOLE_H
#define PORTCONSOLE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Set to 0 to drop the console: no commands are registered and nothing polls the input */
#ifndef CONSOLE_ENABLE
#define CONSOLE_ENABLE                  1
#endif
/* Set to 1 when a human types on a terminal without local echo */
#ifndef CONSOLE_ECHO_ENABLE
#define CONSOLE_ECHO_ENABLE             0
#endif
/* One command line in byte; equals LOG_LINE_MAX, longer lines could not be logged whole anyway */
#ifndef CONSOLE_COMMAND_MAX_LENGTH
#define CONSOLE_COMMAND_MAX_LENGTH      128U
#endif

/* RTT buffer 0 = "Terminal", the channel J-Link tools read from and send to by default */
#define PORTCONSOLE_RTT_CHANNEL         0U

uint32_t portConsoleRead(uint8_t *buffer, uint32_t size);
uint32_t portConsoleWrite(const uint8_t *data, uint32_t len);
uint32_t portConsolePending(void);
uint32_t portConsoleGetTickMs(void);

#ifdef __cplusplus
}
#endif

#endif /* PORTCONSOLE_H */
/**************************End of file********************************/
