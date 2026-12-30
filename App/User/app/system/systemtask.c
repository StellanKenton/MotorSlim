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

#include "bspbutton.h"
#include "bsptick.h"
#include "console.h"
#include "focdebug.h"
#include "log.h"
#include "motorctrl.h"
#include "motorreport.h"
#include "motorrequest.h"
#include "motordebug.h"
#include "sysdebug.h"

static const char *const gSystemTaskTag = "system";
static bool gSystemMotorReady;
static bool gSystemSw1Raw;
static bool gSystemSw1Stable;
static uint32_t gSystemSw1ChangedMs;

/**
* @brief  : Debounce both edges and request one clear per stable press.
* @param  : None
* @return : None
* @note   : Main loop. A held key at boot needs a release before the first press.
**/
static void systemTaskPollSw1(void) {
    const bool lPressed = bspButtonSw1Pressed();
    const uint32_t lNow = bspTickGetMs();

    if (lPressed != gSystemSw1Raw) {
        gSystemSw1Raw = lPressed;
        gSystemSw1ChangedMs = lNow;
    } else if ((lPressed != gSystemSw1Stable) &&
               ((uint32_t)(lNow - gSystemSw1ChangedMs) >= SYSTEMTASK_SW1_DEBOUNCE_MS)) {
        gSystemSw1Stable = lPressed;
        if (lPressed) {
            (void)motorRequestClear();  /* Ignore presses outside FAULT. */
        }
    }
}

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
    } else {
        motorCtrlInit();
        bspButtonInit();
        gSystemSw1Raw = bspButtonSw1Pressed();
        gSystemSw1Stable = gSystemSw1Raw;
        gSystemMotorReady = true;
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
    if (gSystemMotorReady) {
        motorCtrlRun();
        motorReportRun();
        systemTaskPollSw1();
    }
}

/**************************End of file********************************/
