/************************************************************************************
* @file     : sensordebug.h
* @brief    : "sensor" console command: AS5600 link, magnet, angle and speed.
* @details  : "sensor" prints one report, "sensor watch" toggles a 10 Hz line.
* @author   : Stellan
* @date     : 2026-12-19
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SENSORDEBUG_H
#define SENSORDEBUG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENSORDEBUG_OK                  1

#define SENSORDEBUG_WATCH_MS            100U
#define SENSORDEBUG_MDEG_PER_REV        360000U
#define SENSORDEBUG_DECI                10.0f   /* LOG has no %f: print tenths of rpm */

/* Main loop only */
int8_t sensorDebugInit(void);
void sensorDebugRun(void);

#ifdef __cplusplus
}
#endif

#endif /* SENSORDEBUG_H */
/**************************End of file********************************/
