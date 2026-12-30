/************************************************************************************
* @file     : sensortask.c
* @brief    : Sensor acquisition.
* @details  : Reads the AS5600 every 1 ms and derives mechanical position and speed. Phase
*             currents for the 20 kHz current loop are sampled in the ADC interrupt, not here.
*             Slow analog channels (temperature) are still to come.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "sensortask.h"

#include <stddef.h>

#include "stm32g4xx.h"

#include "as5600.h"
#include "log.h"
#include "motorangle.h"
#include "rotorspeed.h"
#include "sensordebug.h"

static const char *const gSensorTaskTag = "sensor";

/* Main loop only */
static stRotorSpeed gSensorTaskSpeed;
static stSensorMotion gSensorTaskMotion;
static uint32_t gSensorTaskSequence = 0U;
static bool gSensorTaskOnline = false;

/**
* @brief  : Prepare the sensor task before it is registered.
* @param  : None
* @return : SENSORTASK_OK.
* @note   : Main-loop context, once at boot. A missing sensor is not an error: the
*           task keeps trying to connect. Without its command the task still runs.
**/
int8_t sensorTaskInit(void) {
    const int8_t lRet = sensorDebugInit();

    if (lRet != SENSORDEBUG_OK) {
        LOG_E(gSensorTaskTag, "sensor command registration failed (%d)", lRet);
    }
    rotorSpeedInit(&gSensorTaskSpeed, SystemCoreClock);
    return SENSORTASK_OK;
}

/**
* @brief  : Log when the sensor appears or disappears.
* @param  : None
* @return : None
**/
static void sensorTaskReportLink(void) {
    stAs5600Stats lStats;

    as5600GetStats(&lStats);
    if (lStats.online == gSensorTaskOnline) {
        return;
    }
    gSensorTaskOnline = lStats.online;
    if (lStats.online) {
        LOG_I(gSensorTaskTag, "as5600 online");
    } else {
        LOG_W(gSensorTaskTag, "as5600 offline (%d)", lStats.lastError);
    }
}

/**
* @brief  : sensor task body, runs every SENSORTASK_PERIOD_MS.
* @param  : None
* @return : None
* @note   : Main-loop context only. Uses the read started one period earlier, then
*           starts the next. Blocks about 0.5 ms only when the sensor connects.
**/
void sensorTaskRun(void) {
    stAs5600Sample lSample;

    if (as5600GetSample(&lSample) != AS5600_OK) {
        if (gSensorTaskMotion.valid) {
            gSensorTaskMotion.valid = false;
            gSensorTaskMotion.rpm = 0.0f;
            rotorSpeedReset(&gSensorTaskSpeed);
        }
    } else if (lSample.sequence != gSensorTaskSequence) {
        gSensorTaskSequence = lSample.sequence;
        rotorSpeedUpdate(&gSensorTaskSpeed, lSample.raw, lSample.cycles);
        gSensorTaskMotion.raw = lSample.raw;
        gSensorTaskMotion.cycles = lSample.cycles;
        gSensorTaskMotion.position = rotorSpeedGetPosition(&gSensorTaskSpeed);
        gSensorTaskMotion.rpm = gSensorTaskSpeed.rpm;
        gSensorTaskMotion.valid = true;
    } else {
        /* No new sample this period: keep the last motion */
    }

    motorAngleUpdateSpeed();
    as5600Run();
    sensorTaskReportLink();
    sensorDebugRun();
}

/**
* @brief  : Copy the latest angle, position and speed.
* @param  : motion Result.
* @return : None
* @note   : Main loop. An interrupt must not call this: it could see a half-updated
*           copy. Use as5600GetSample() there.
**/
void sensorGetMotion(stSensorMotion *motion) {
    if (motion == NULL) {
        return;
    }
    *motion = gSensorTaskMotion;
}

/**************************End of file********************************/
