/************************************************************************************
* @file     : systemtask.c
* @brief    : System supervision.
* @details  : Registers the system, foc and motor console commands and starts the
*             focdebug test signal and the PWM (outputs off). No heartbeat log:
*             "time" on the console shows the uptime. System state
*             (init / idle / run / fault), watchdog and the BOOT0 option-byte check
*             are not implemented yet.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "systemtask.h"

#include "console.h"
#include "focdebug.h"
#include "log.h"
#include "motordebug.h"
#include "sysdebug.h"

static const char *const gSystemTaskTag = "system";

/**
* @brief  : Register the system, foc and motor console commands, start the foc
*             test signal and the PWM (outputs off).
* @param  : None
* @return : SYSTEMTASK_OK on success, the system console status on failure.
* @note   : Main-loop context, once at boot. A foc or motor debug failure is
*             logged and does not stop the system task.
**/
int8_t systemTaskInit(void) {
    int8_t lRet;

#if CONSOLE_ENABLE
    lRet = sysdebugConsoleRegister();
    if (lRet != CONSOLE_STATUS_OK) {
        return lRet;
    }
#endif
    lRet = focDebugInit();
    if (lRet != FOCDEBUG_OK) {
        LOG_E(gSystemTaskTag, "foc debug init failed (%d)", lRet);
    }
    lRet = motorDebugInit();
    if (lRet != MOTORDEBUG_OK) {
        LOG_E(gSystemTaskTag, "motor debug init failed (%d), PWM not started", lRet);
    }
    return SYSTEMTASK_OK;
}

/**
* @brief  : System task body, runs every SYSTEMTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only; must return quickly and never block.
**/
void systemTaskRun(void) {
    /* Nothing periodic yet: system state, watchdog and the option-byte check come later */
}

/**************************End of file********************************/
