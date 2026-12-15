/************************************************************************************
* @file     : systemtask.c
* @brief    : System supervision.
* @details  : Logs a heartbeat every SYSTEMTASK_HEARTBEAT_PERIOD_MS and drives the
*             focdebug scope variable. System state
*             (init / idle / run / fault), watchdog and the BOOT0 option-byte check
*             are not implemented yet.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#include "systemtask.h"

#include "bsptick.h"
#include "console.h"
#include "focdebug.h"
#include "log.h"
#include "motordebug.h"
#include "sysdebug.h"

static const char *const gSystemTaskTag = "system";
static uint32_t gSystemTaskLastBeatMs = 0U;

/**
* @brief  : Register the system, foc and motor console commands, start the foc
*             test signal, the PWM (outputs off) and the heartbeat timer.
* @param  : None
* @return : SYSTEMTASK_OK on success, the system console status on failure.
* @note   : Main-loop context, once at boot. A foc or motor debug failure is
*             logged and does not stop the system task.
**/
int8_t systemTaskInit(void) {
    int8_t lRet;

    gSystemTaskLastBeatMs = bspTickGetMs();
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
    uint32_t lNow = bspTickGetMs();

    if ((uint32_t)(lNow - gSystemTaskLastBeatMs) >= SYSTEMTASK_HEARTBEAT_PERIOD_MS) {
        gSystemTaskLastBeatMs = lNow;
        LOG_I(gSystemTaskTag, "alive, uptime %lu ms", lNow);
    }
}

/**************************End of file********************************/
