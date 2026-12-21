/************************************************************************************
* @file     : sensortask.h
* @brief    : Sensor acquisition.
* @details  : Reads the AS5600 every 1 ms and derives mechanical position and speed. Phase
*             currents for the 20 kHz current loop are sampled in the ADC interrupt, not here.
*             Slow analog channels (temperature) are still to come.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef SENSORTASK_H
#define SENSORTASK_H

#include <stdbool.h>
#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

#define SENSORTASK_PERIOD_MS     1U

#define SENSORTASK_OK            1

typedef struct {
    bool valid;             /* False while the sensor is offline */
    uint16_t raw;           /* 0 to 4095 */
    uint32_t cycles;        /* DWT count of the sample */
    int32_t position;       /* Multi-turn, counts of 1/4096 revolution */
    float rpm;              /* Mechanical */
} stSensorMotion;

int8_t sensorTaskInit(void);
void sensorTaskRun(void);
void sensorGetMotion(stSensorMotion *motion);

#ifdef __cplusplus
}
#endif

#endif /* SENSORTASK_H */
/**************************End of file********************************/
