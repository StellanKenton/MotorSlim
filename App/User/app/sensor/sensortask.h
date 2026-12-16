/************************************************************************************
* @file     : sensortask.h
* @brief    : Sensor acquisition.
* @details  : Reads the AS5600 position sensor and the slow analog channels (bus
*             voltage, temperature), filters them and publishes the values to the
*             other tasks. Phase currents for the 20 kHz current loop are sampled in
*             the ADC interrupt, not here.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SENSORTASK_H
#define SENSORTASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENSORTASK_PERIOD_MS     1U

#define SENSORTASK_OK            1

int8_t sensorTaskInit(void);
void sensorTaskRun(void);

#ifdef __cplusplus
}
#endif

#endif /* SENSORTASK_H */
/**************************End of file********************************/
