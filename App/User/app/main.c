/************************************************************************************
* @file     : main.c
* @brief    : App entry point.
* @details  : Boot order: SysTick on HSI -> log (RTT) -> 170 MHz clock -> SysTick
*             re-armed -> main loop. The main loop is the only infinite loop.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#include "main.h"

#include <stdint.h>

#include "stm32g4xx.h"

#include "bspclock.h"
#include "bsptick.h"
#include "log.h"
#include "taskmanager.h"

static const char *const gMainTag = "main";

/**
* @brief  : Periodic proof of life on the log channel.
* @param  : None
* @return : None
**/
static void mainHeartbeatTask(void) {
    LOG_I(gMainTag, "alive, uptime %lu ms", bspTickGetMs());
}

/**
* @brief  : Bring up the system and run the main loop.
* @param  : None
* @return : Never returns.
**/
int main(void) {
    int8_t lTickRet;
    int8_t lClockRet;
    int8_t lRet;

    /* Timeouts in bspClockInit() need the tick, so start it on the reset clock first */
    lTickRet = bspTickInit(SystemCoreClock);
    /* Nothing can report a log failure; keep running without output */
    (void)logInit();

    lClockRet = bspClockInit();
    lRet = bspTickInit(SystemCoreClock);
    if (lRet != BSPTICK_OK) {
        lTickRet = lRet;
    }

    LOG_I(gMainTag, "MotorSlim app start, sysclk %lu Hz", SystemCoreClock);
    if (lClockRet != BSPCLOCK_OK) {
        LOG_E(gMainTag, "clock init failed (%d), running on HSI", lClockRet);
    }
    if (lTickRet != BSPTICK_OK) {
        LOG_E(gMainTag, "tick init failed (%d)", lTickRet);
    }

    lRet = taskManagerRegister(mainHeartbeatTask, MAIN_HEARTBEAT_PERIOD_MS);
    if (lRet != TASKMANAGER_OK) {
        LOG_E(gMainTag, "heartbeat register failed (%d)", lRet);
    }

    while (1) {
        taskManagerRun();
    }
}

/**************************End of file********************************/
