/************************************************************************************
* @file     : sensordebug.c
* @brief    : "sensor" console command: AS5600 link, magnet, angle and speed.
* @details  : "sensor" prints one report, "sensor watch" toggles a 10 Hz line.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "sensordebug.h"

#include <stdbool.h>
#include <string.h>

#include "as5600.h"
#include "bsptick.h"
#include "console.h"
#include "log.h"
#include "sensortask.h"

#if CONSOLE_ENABLE
static const char *const gSensorDebugTag = "sensor";
static bool gSensorDebugWatch = false;
static uint32_t gSensorDebugWatchMs = 0U;

/**
* @brief  : Print one line with angle, position and speed.
* @param  : motion Motion to print, valid.
* @return : None
**/
static void sensorDebugPrintMotion(const stSensorMotion *motion) {
    const uint32_t lMilliDeg = ((uint32_t)motion->raw * (SENSORDEBUG_MDEG_PER_REV / 32U)) / (AS5600_COUNTS_PER_REV / 32U);

    LOG_I(gSensorDebugTag, "raw %u, %lu mdeg, position %ld, speed %ld x0.1 rpm",
          (unsigned int)motion->raw, (unsigned long)lMilliDeg, (long)motion->position,
          (long)(motion->rpm * SENSORDEBUG_DECI));
}

/**
* @brief  : "sensor [watch]": show link, magnet and motion, or toggle the watch.
* @param  : arguments Empty or "watch".
* @return : Console status.
**/
static int8_t sensorDebugConsole(const char *arguments) {
    stAs5600Stats lStats;
    stAs5600Diag lDiag;
    stSensorMotion lMotion;
    int8_t lRet;

    if (strcmp(arguments, "watch") == 0) {
        gSensorDebugWatch = !gSensorDebugWatch;
        LOG_I(gSensorDebugTag, "watch %s", gSensorDebugWatch ? "on" : "off");
        return CONSOLE_STATUS_OK;
    }
    if (arguments[0] != '\0') {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }
    as5600GetStats(&lStats);
    LOG_I(gSensorDebugTag, "as5600 %s, good %lu, failed %lu, connects %lu, last error %d",
          lStats.online ? "online" : "offline", (unsigned long)lStats.goodReads,
          (unsigned long)lStats.failedReads, (unsigned long)lStats.connects, lStats.lastError);
    if (!lStats.online) {
        return CONSOLE_STATUS_ERROR;
    }
    lRet = as5600ReadDiag(&lDiag);
    if (lRet != AS5600_OK) {
        LOG_W(gSensorDebugTag, "diagnostic read failed (%d)", lRet);
        return CONSOLE_STATUS_ERROR;
    }
    LOG_I(gSensorDebugTag, "magnet %s%s%s, AGC %u, magnitude %u, CONF 0x%04x",
          ((lDiag.status & AS5600_STATUS_MD) != 0U) ? "detected" : "missing",
          ((lDiag.status & AS5600_STATUS_ML) != 0U) ? ", too weak" : "",
          ((lDiag.status & AS5600_STATUS_MH) != 0U) ? ", too strong" : "",
          (unsigned int)lDiag.agc, (unsigned int)lDiag.magnitude, (unsigned int)lDiag.conf);
    sensorGetMotion(&lMotion);
    if (lMotion.valid) {
        sensorDebugPrintMotion(&lMotion);
    }
    return CONSOLE_STATUS_OK;
}

static const stConsoleCommand gSensorDebugConsoleCommand = {
    "sensor", "Show the AS5600 state, angle and speed; 'sensor watch' toggles a 10 Hz print", sensorDebugConsole
};
#endif

/**
* @brief  : Register "sensor".
* @param  : None
* @return : SENSORDEBUG_OK or the console error code.
* @note   : Main-loop context, once at boot.
**/
int8_t sensorDebugInit(void) {
#if CONSOLE_ENABLE
    const int8_t lRet = consoleRegisterCommand(&gSensorDebugConsoleCommand);

    if (lRet != CONSOLE_STATUS_OK) {
        return lRet;
    }
#endif
    return SENSORDEBUG_OK;
}

/**
* @brief  : Print the watch line when it is due.
* @param  : None
* @return : None
* @note   : Main-loop context, every sensor task period.
**/
void sensorDebugRun(void) {
#if CONSOLE_ENABLE
    stSensorMotion lMotion;

    if (!gSensorDebugWatch || ((uint32_t)(bspTickGetMs() - gSensorDebugWatchMs) < SENSORDEBUG_WATCH_MS)) {
        return;
    }
    gSensorDebugWatchMs = bspTickGetMs();
    sensorGetMotion(&lMotion);
    if (lMotion.valid) {
        sensorDebugPrintMotion(&lMotion);
    }
#endif
}

/**************************End of file********************************/
