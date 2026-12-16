/************************************************************************************
* @file     : sysdebug.c
* @brief    : System debug console commands.
* @details  : help, reboot, time and task (statistics, "task reset" clears them).
*             Handlers run in the background task, main-loop context.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "sysdebug.h"

#include <string.h>

#include "stm32g4xx.h"

#include "bsptick.h"
#include "console.h"
#include "log.h"
#include "taskmanager.h"

static const char *const gSysdebugTag = "sysdebug";

/**
* @brief  : "help": list every registered command.
* @param  : arguments Ignored.
* @return : CONSOLE_STATUS_OK.
**/
static int8_t sysdebugConsoleHelp(const char *arguments) {
    (void)arguments;
    consoleShowHelp();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "reboot": reset the MCU after the host has read the pending output.
* @param  : arguments Ignored.
* @return : Does not return.
**/
static int8_t sysdebugConsoleReboot(const char *arguments) {
    (void)arguments;
    LOG_I(gSysdebugTag, "rebooting mcu");
    /* The reset re-initializes the RTT buffers, so let the host read the last lines first */
    (void)consoleDrain(0U, SYSDEBUG_REBOOT_DRAIN_TIMEOUT_MS);
    NVIC_SystemReset();
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "time": show the uptime and core clock.
* @param  : arguments Ignored.
* @return : CONSOLE_STATUS_OK.
**/
static int8_t sysdebugConsoleTime(const char *arguments) {
    (void)arguments;
    LOG_I(gSysdebugTag, "uptime %lu ms, sysclk %lu Hz", bspTickGetMs(), SystemCoreClock);
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "task [reset]": show task statistics, or clear them.
* @param  : arguments Empty or "reset".
* @return : CONSOLE_STATUS_OK, CONSOLE_STATUS_INVALID_ARGUMENT for anything else.
**/
static int8_t sysdebugConsoleTask(const char *arguments) {
    if (arguments[0] == '\0') {
        taskManagerShowStats();
        return CONSOLE_STATUS_OK;
    }
    if (strcmp(arguments, "reset") == 0) {
        taskManagerResetStats();
        LOG_I(gSysdebugTag, "task statistics cleared");
        return CONSOLE_STATUS_OK;
    }
    return CONSOLE_STATUS_INVALID_ARGUMENT;
}

static const stConsoleCommand gSysdebugConsoleCommands[] = {
    {"help", "Show all registered commands", sysdebugConsoleHelp},
    {"reboot", "Restart the MCU", sysdebugConsoleReboot},
    {"time", "Show uptime and core clock", sysdebugConsoleTime},
    {"task", "Show task period, runs and max execution time; 'task reset' clears", sysdebugConsoleTask},
};

/**
* @brief  : Register the system commands.
* @param  : None
* @return : CONSOLE_STATUS_OK, or the first console error status.
* @note   : Main-loop context, once at boot.
**/
int8_t sysdebugConsoleRegister(void) {
    uint32_t lIndex;
    int8_t lStatus;

    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gSysdebugConsoleCommands) / sizeof(gSysdebugConsoleCommands[0])); lIndex++) {
        lStatus = consoleRegisterCommand(&gSysdebugConsoleCommands[lIndex]);
        if (lStatus != CONSOLE_STATUS_OK) {
            return lStatus;
        }
    }
    return CONSOLE_STATUS_OK;
}

/**************************End of file********************************/
