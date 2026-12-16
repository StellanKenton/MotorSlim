/************************************************************************************
* @file     : console.h
* @brief    : Console command interface (core).
* @details  : Command registration, line input processing and output draining.
*             Core taken from VentMcm (module/log/console.*); only the link access
*             goes through portconsole.* instead of the multi-link log port.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdbool.h>
#include <stdint.h>

#include "portconsole.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CONSOLE_COMMAND_MAX_LENGTH
#define CONSOLE_COMMAND_MAX_LENGTH      256U
#endif
/* Bytes read per port call, on the caller stack */
#ifndef CONSOLE_READ_CHUNK_SIZE
#define CONSOLE_READ_CHUNK_SIZE         32U
#endif
#ifndef CONSOLE_REGISTERED_COMMAND_MAX
#define CONSOLE_REGISTERED_COMMAND_MAX  32U
#endif

#define CONSOLE_STATUS_OK                   1
#define CONSOLE_STATUS_INVALID_ARGUMENT     (-1)
#define CONSOLE_STATUS_ERROR                (-2)
#define CONSOLE_STATUS_DUPLICATE            (-3)
#define CONSOLE_STATUS_FULL                 (-4)
#define CONSOLE_STATUS_NO_LINK              (-5)
#define CONSOLE_STATUS_TIMEOUT              (-6)

/* Handlers return CONSOLE_STATUS_OK or a negative status. */
typedef int8_t (*pfConsoleCommandHandler)(const char *arguments);

/* Command descriptors must remain valid for the entire console lifetime. */
typedef struct stConsoleCommand {
    const char *name;
    const char *description;
    pfConsoleCommandHandler handler;
} stConsoleCommand;

void consoleProcess(void);
int8_t consoleRegisterCommand(const stConsoleCommand *command);
void consoleShowHelp(void);
int8_t consoleDrain(uint32_t maxPending, uint32_t timeoutMs);

#ifdef __cplusplus
}
#endif

#endif /* CONSOLE_H */
/**************************End of file********************************/
