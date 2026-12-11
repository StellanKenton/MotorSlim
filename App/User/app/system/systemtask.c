/************************************************************************************
* @file     : systemtask.c
* @brief    : System supervision.
* @details  : Logs a heartbeat every SYSTEMTASK_HEARTBEAT_PERIOD_MS. System state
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
#include "log.h"
#include "sysdebug.h"

static const char *const gSystemTaskTag = "system";
static uint32_t gSystemTaskLastBeatMs = 0U;

/**
* @brief  : Register the system console commands and start the heartbeat timer.
* @param  : None
* @return : SYSTEMTASK_OK on success, the console status on failure.
* @note   : Main-loop context, once at boot.
**/
int8_t systemTaskInit(void) {
    gSystemTaskLastBeatMs = bspTickGetMs();
#if CONSOLE_ENABLE
    return sysdebugConsoleRegister();
#else
    return SYSTEMTASK_OK;
#endif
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
