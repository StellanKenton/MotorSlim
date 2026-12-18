/************************************************************************************
* @file     : motorstats.c
* @brief    : Mean and noise of the four ADC channels over one batch.
* @details  : Handover rule: JEOS writes the sums only while gMotorStatsDone is
*             false and sets it after the last sample. The main loop reads only
*             a batch that is done and complete (an aborted batch is done early).
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorstats.h"

#include <math.h>
#include <stddef.h>

#include "log.h"
#include "stm32g4xx.h"

static const char *const gMotorStatsTag = "motorstats";
static volatile stMotorStatsSums gMotorStatsSums[MOTORSTATS_CHANNEL_COUNT];
static volatile uint32_t gMotorStatsCount = 0U;
static volatile bool gMotorStatsDone = true;    /* Frozen until JEOS opens a batch */

/**
* @brief  : Open a new batch.
* @param  : None
* @return : None
* @note   : JEOS only. Zero everything before reopening the sums.
**/
void motorStatsStart(void) {
    uint32_t lChannel;

    gMotorStatsCount = 0U;
    for (lChannel = 0U; lChannel < MOTORSTATS_CHANNEL_COUNT; lChannel++) {
        gMotorStatsSums[lChannel].sum = 0U;
        gMotorStatsSums[lChannel].sumSquares = 0U;
    }
    gMotorStatsDone = false;
}

/**
* @brief  : Close the batch early; the main loop sees it as incomplete.
* @param  : None
* @return : None
* @note   : JEOS only.
**/
void motorStatsStop(void) {
    gMotorStatsDone = true;
}

/**
* @brief  : Add one sample of U/V/W/VBUS while a batch is open.
* @param  : raw Raw results of this PWM period.
* @return : None
* @note   : JEOS only, in CALIB. A completed batch ignores further samples.
*           sample^2 <= 4095^2 fits uint32; the squared sum needs uint64.
**/
void motorStatsAdd(const stBspAdcRaw *raw) {
    if ((raw == NULL) || gMotorStatsDone) {
        return;
    }
    const uint32_t lSamples[MOTORSTATS_CHANNEL_COUNT] = {raw->u, raw->v, raw->w, raw->vbus};
    uint32_t lChannel;

    for (lChannel = 0U; lChannel < MOTORSTATS_CHANNEL_COUNT; lChannel++) {
        const uint32_t lSample = lSamples[lChannel];

        gMotorStatsSums[lChannel].sum += lSample;
        gMotorStatsSums[lChannel].sumSquares += lSample * lSample;
    }
    gMotorStatsCount++;
    if (gMotorStatsCount == MOTORSTATS_SAMPLE_COUNT) {
        gMotorStatsDone = true;
    }
}

/**
* @brief  : Tell whether JEOS is still writing the sums.
* @param  : None
* @return : True while a batch is open.
**/
bool motorStatsIsCollecting(void) {
    return !gMotorStatsDone;
}

/**
* @brief  : Compute mean and std of a completed batch.
* @param  : result Filled only on success.
* @return : True if a full batch was available.
* @note   : Main loop only. The 64-bit sums are copied with IRQs masked (coderule
*           6.3), although the done flag already keeps JEOS from writing them.
*           Variance is computed in integers as
*           (N x sum(x^2) - sum(x)^2) / N^2, which is exact and never negative; the
*           float form E[x^2] - mean^2 can be off by about 1 LSB^2 (both terms ~ 4.2e6,
*           float step 0.5), as large as the variance itself (a few LSB^2).
**/
bool motorStatsGetResult(stMotorStatsResult *result) {
    stMotorStatsSums lSnapshot[MOTORSTATS_CHANNEL_COUNT];
    uint32_t lPrimask;
    uint32_t lChannel;

    if ((result == NULL) || !gMotorStatsDone || (gMotorStatsCount != MOTORSTATS_SAMPLE_COUNT)) {
        return false;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    for (lChannel = 0U; lChannel < MOTORSTATS_CHANNEL_COUNT; lChannel++) {
        lSnapshot[lChannel] = gMotorStatsSums[lChannel];
    }
    __set_PRIMASK(lPrimask);
    for (lChannel = 0U; lChannel < MOTORSTATS_CHANNEL_COUNT; lChannel++) {
        const stMotorStatsSums lSums = lSnapshot[lChannel];
        const uint64_t lSum = lSums.sum;
        const uint64_t lVarianceNumerator =     /* N^2 x variance, max 1024 x 1.7e10 = 1.8e13 */
            MOTORSTATS_SAMPLE_COUNT * lSums.sumSquares - lSum * lSum;

        result->mean[lChannel] = (float)lSum / (float)MOTORSTATS_SAMPLE_COUNT;
        result->std[lChannel] = sqrtf((float)lVarianceNumerator) / (float)MOTORSTATS_SAMPLE_COUNT;
    }
    return true;
}

/**
* @brief  : Convert a count value to fixed point with three decimals.
* @param  : value Counts.
* @return : value x 1000, rounded.
**/
static unsigned long motorStatsScale(float value) {
    return (unsigned long)(value * MOTORSTATS_LOG_SCALE + 0.5f);
}

/**
* @brief  : Print offset and noise of U/V/W, and VBUS in counts and volts.
* @param  : result A completed batch.
* @param  : voltsPerCount VBUS scale, about 20.8 mV at VDDA = 3.27 V.
* @return : None
* @note   : Main loop only. Fixed point, because LOG_* has no %f.
**/
void motorStatsLog(const stMotorStatsResult *result, float voltsPerCount) {
    if (result == NULL) {
        return;
    }
    static const char lPhaseNames[MOTORSTATS_PHASE_COUNT] = {'U', 'V', 'W'};
    const unsigned long lVbusMean = motorStatsScale(result->mean[MOTORSTATS_CH_VBUS]);
    const unsigned long lVbusStd = motorStatsScale(result->std[MOTORSTATS_CH_VBUS]);
    /* Scaled counts are counts x 1000, so x (V per count) gives mV */
    const unsigned long lMeanMv = (unsigned long)((float)lVbusMean * voltsPerCount + 0.5f);
    const unsigned long lStdMv = (unsigned long)((float)lVbusStd * voltsPerCount + 0.5f);
    uint32_t lPhase;

    for (lPhase = 0U; lPhase < MOTORSTATS_PHASE_COUNT; lPhase++) {
        const unsigned long lMean = motorStatsScale(result->mean[lPhase]);
        const unsigned long lStd = motorStatsScale(result->std[lPhase]);

        LOG_I(gMotorStatsTag, "adc %c: offset=%lu.%03lu std=%lu.%03lu counts", lPhaseNames[lPhase],
              lMean / MOTORSTATS_LOG_SCALE, lMean % MOTORSTATS_LOG_SCALE,
              lStd / MOTORSTATS_LOG_SCALE, lStd % MOTORSTATS_LOG_SCALE);
    }
    LOG_I(gMotorStatsTag, "adc VBUS: mean=%lu.%03lu std=%lu.%03lu counts -> %lu.%03lu V, std %lu mV",
          lVbusMean / MOTORSTATS_LOG_SCALE, lVbusMean % MOTORSTATS_LOG_SCALE,
          lVbusStd / MOTORSTATS_LOG_SCALE, lVbusStd % MOTORSTATS_LOG_SCALE,
          lMeanMv / MOTORCTRL_MV_PER_V, lMeanMv % MOTORCTRL_MV_PER_V, lStdMv);
}

/**************************End of file********************************/
