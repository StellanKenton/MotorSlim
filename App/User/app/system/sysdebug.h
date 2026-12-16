/************************************************************************************
* @file     : sysdebug.h
* @brief    : System debug console commands.
* @details  : Registers the help, reboot, time and task console commands.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SYSDEBUG_H
#define SYSDEBUG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Upper bound for sending the last console lines before a commanded reset, in ms */
#define SYSDEBUG_REBOOT_DRAIN_TIMEOUT_MS    100U

int8_t sysdebugConsoleRegister(void);

#ifdef __cplusplus
}
#endif

#endif /* SYSDEBUG_H */
/**************************End of file********************************/
