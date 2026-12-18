/************************************************************************************
* @file     : motorstats.h
* @brief    : Mean and noise of the four ADC channels over one batch.
* @details  : JEOS adds one raw sample per PWM period while a batch is open; the
*             main loop turns a completed batch into mean and std (S1 steps 4, 5).
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORSTATS_H
#define MOTORSTATS_H

#include <stdbool.h>
#include <stdint.h>

#include "motorctrl.h"

#define MOTORSTATS_SAMPLE_COUNT       1024U     /* 51.2 ms at 20 kHz */
#define MOTORSTATS_CHANNEL_COUNT      4U        /* U, V, W, VBUS */
#define MOTORSTATS_CH_VBUS            3U
#define MOTORSTATS_PHASE_COUNT        3U
#define MOTORSTATS_LOG_SCALE          1000U     /* Log mean and std with 3 decimals */

/* Running sums of one channel, raw ADC counts */
typedef struct {
    uint32_t sum;           /* Max 1024 x 4095 */
    uint64_t sumSquares;    /* Max 1024 x 4095^2 = 1.7e10 */
} stMotorStatsSums;

/* One completed batch, raw ADC counts */
typedef struct {
    float mean[MOTORSTATS_CHANNEL_COUNT];
    float std[MOTORSTATS_CHANNEL_COUNT];
} stMotorStatsResult;

#ifdef __cplusplus
extern "C" {
#endif

/* JEOS only. */
void motorStatsStart(void);
void motorStatsStop(void);
void motorStatsAdd(const stBspAdcRaw *raw);
/* Main loop only. */
bool motorStatsIsCollecting(void);
bool motorStatsGetResult(stMotorStatsResult *result);
void motorStatsLog(const stMotorStatsResult *result, float voltsPerCount);

#ifdef __cplusplus
}
#endif

#endif /* MOTORSTATS_H */
/**************************End of file********************************/
