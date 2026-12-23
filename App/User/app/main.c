/************************************************************************************
* @file     : main.c
* @brief    : App entry point.
* @details  : Boot order: CCM code copy -> SysTick on HSI -> log (RTT) -> 170 MHz
*             clock -> SysTick re-armed -> scope (RTT channel 1) -> task init and registration ->
*             main loop. The main loop is the only infinite loop. Tasks run in
*             table order within one pass.
* @author   : Stellan
* @date     : 2026-12-10
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "main.h"

#include <stdint.h>

#include "stm32g4xx.h"

#include "alarmtask.h"
#include "backgroundtask.h"
#include "bspccm.h"
#include "bspclock.h"
#include "bsptick.h"
#include "commtask.h"
#include "log.h"
#include "safetytask.h"
#include "scope.h"
#include "sensortask.h"
#include "systemtask.h"
#include "taskmanager.h"

static const char *const gMainTag = "main";

/* Order = run order when several tasks are due in the same pass: time-critical first */
static const stMainTask gMainTasks[] = {
    {"sensor", sensorTaskInit, sensorTaskRun, SENSORTASK_PERIOD_MS},
    {"safety", safetyTaskInit, safetyTaskRun, SAFETYTASK_PERIOD_MS},
    {"comm", commTaskInit, commTaskRun, COMMTASK_PERIOD_MS},
    {"alarm", alarmTaskInit, alarmTaskRun, ALARMTASK_PERIOD_MS},
    {"system", systemTaskInit, systemTaskRun, SYSTEMTASK_PERIOD_MS},
    {"background", backgroundTaskInit, backgroundTaskRun, BACKGROUNDTASK_PERIOD_MS},
};

/**
* @brief  : Initialize every task in gMainTasks and register the ones that succeed.
* @param  : None
* @return : None
* @note   : Main-loop context, once at boot. Failures are logged, not fatal.
**/
static void mainStartTasks(void) {
    uint32_t lIndex;
    int8_t lRet;

    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gMainTasks) / sizeof(gMainTasks[0])); lIndex++) {
        const stMainTask *lTask = &gMainTasks[lIndex];

        lRet = lTask->init();
        if (lRet != MAIN_TASK_INIT_OK) {
            LOG_E(gMainTag, "%s init failed (%d), task not started", lTask->name, lRet);
            continue;
        }
        lRet = taskManagerRegister(lTask->name, lTask->entry, lTask->periodMs);
        if (lRet != TASKMANAGER_OK) {
            LOG_E(gMainTag, "%s register failed (%d)", lTask->name, lRet);
        }
    }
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

    bspCcmInit();   /* First: some bspTick functions already run from CCM */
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
    lRet = scopeInit();
    if (lRet != SCOPE_OK) {
        LOG_E(gMainTag, "scope init failed (%d), no host scope data", lRet);
    }

    mainStartTasks();

    while (1) {
        taskManagerRun();
    }
}

/**************************End of file********************************/
