/************************************************************************************
* @file     : motorctrl.c
* @brief    : Motor control core.
* @details  : Registers the ADC JEOS handler (20 kHz, priority 0). The handler keeps
*             the latest raw sample of U, V, W and VBUS, and during S1 step 4 sums
*             U/V/W over MOTORCTRL_STATS_SAMPLE_COUNT periods. The main loop
*             turns the sums into the offset (mean) and noise (std) and logs them.
*             Handover rule: the ISR writes the sums only while gMotorCtrlStatsDone
*             is false. The main loop reads or resets them only while it is true.
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorctrl.h"

#include <math.h>
#include <stdbool.h>
#include "stm32g4xx.h"

#include "log.h"

#define MOTORCTRL_STATS_LOG_SCALE     1000U     /* Log mean and std with 3 decimals */

/* Running sums of one phase, raw ADC counts */
typedef struct {
    uint32_t sum;           /* Sum of samples, max 1024 x 4095 */
    uint64_t sumSquares;    /* Sum of squared samples, max 1024 x 4095^2 = 1.7e10 */
} stMotorCtrlPhaseStats;

static volatile stBspAdcRaw gMotorCtrlRaw = {0U, 0U, 0U, 0U};    /* Latest sample, written by the ISR */

/* Offset and noise statistics of U/V/W (S1 step 4) */
static volatile stMotorCtrlPhaseStats gMotorCtrlPhaseStats[MOTORCTRL_PHASE_COUNT];   /* Sums, ISR writes until done */
static volatile uint32_t gMotorCtrlStatsCount = 0U; /* ISR increments, main loop resets while done */
static volatile bool gMotorCtrlStatsDone = true;    /* Frozen until the main loop starts a batch */

static const char *const gMotorCtrlTag = "motorctrl";
static bool gMotorCtrlStatsProcessed = false;       /* Main loop only: this batch has been processed */
static bool gMotorCtrlStatsValid = false;           /* Main loop only: at least one batch has completed */
static unsigned long gMotorCtrlMeanScaled[MOTORCTRL_PHASE_COUNT];
static unsigned long gMotorCtrlStdScaled[MOTORCTRL_PHASE_COUNT];

/**
* @brief  : Add one sample of U/V/W to the sums; set the done flag at the last one.
* @param  : raw: raw results of this PWM period
* @return : None
* @note   : ISR context. Ranges: sum <= 1024 x 4095 (fits uint32), sample^2 <= 4095^2
*           (fits uint32), sumSquares <= 1024 x 4095^2 = 1.7e10 (needs uint64).
**/
static void motorCtrlAccumulateAdcStats(stBspAdcRaw raw) {
    const uint32_t lSamples[MOTORCTRL_PHASE_COUNT] = {raw.u, raw.v, raw.w};
    uint32_t lPhase;

    for (lPhase = 0U; lPhase < MOTORCTRL_PHASE_COUNT; lPhase++) {
        uint32_t lSample = lSamples[lPhase];

        gMotorCtrlPhaseStats[lPhase].sum += lSample;
        gMotorCtrlPhaseStats[lPhase].sumSquares += lSample * lSample;
    }
    gMotorCtrlStatsCount++;
    if (gMotorCtrlStatsCount == MOTORCTRL_STATS_SAMPLE_COUNT) {
        gMotorCtrlStatsDone = true;
    }
}

/**
* @brief  : ADC JEOS handler: read U/V/W/VBUS, keep the latest sample, feed the statistics.
* @param  : None
* @return : None
* @note   : Called from ADC1_2_IRQHandler (priority 0) once per PWM period, after the
*           JEOS flag is cleared. PC6 is low while it runs (width = handler time on the scope).
*           No logging and no blocking here.
**/
static void motorCtrlAdcHandler(void) {
    stBspAdcRaw lRaw;
    bspAdcDebugPinLow();
    bspAdcReadRaw(&lRaw);
    gMotorCtrlRaw = lRaw;
    if (!gMotorCtrlStatsDone) {
        motorCtrlAccumulateAdcStats(lRaw);
    }
    bspAdcDebugPinHigh();
}

/**
* @brief  : Register the sampling handler with the ADC driver.
* @param  : None
* @return : None
* @note   : Call before "motor adc on" (bspAdcStart refuses to start without a handler).
**/
void motorCtrlInit(void) {
    bspAdcSetHandler(motorCtrlAdcHandler);
}

/**
* @brief  : Return a copy of the latest raw sample.
* @param  : None
* @return : Latest U/V/W/VBUS raw values (all 0 before the first conversion)
* @note   : Main-loop use. The struct is 8 bytes, so the copy is done with interrupts
*           masked; otherwise the ISR could update it halfway and mix two periods.
*           PRIMASK is saved and restored, so it is also safe if called with IRQs off.
**/
stBspAdcRaw motorCtrlGetRaw(void) {
    stBspAdcRaw lRaw;
    uint32_t lPrimask = __get_PRIMASK();

    __disable_irq();
    lRaw = gMotorCtrlRaw;
    __set_PRIMASK(lPrimask);
    return lRaw;
}

/**
* @brief  : Update the saved results when a complete batch is available.
* @param  : None
* @return : True if new results were saved.
* @note   : Main-loop context. Variance is computed in integers as
*           (N x sum(x^2) - sum(x)^2) / N^2, which is exact and never negative; the
*           float form E[x^2] - mean^2 can be off by about 1 LSB^2 (both terms ~ 4.2e6,
*           float step 0.5), as large as the variance itself (a few LSB^2).
*           Values are logged as fixed point with 3 decimals.
**/
static bool motorCtrlUpdateAdcStats(void) {
    uint32_t lPhase;

    if (!gMotorCtrlStatsDone || gMotorCtrlStatsProcessed ||
        (gMotorCtrlStatsCount != MOTORCTRL_STATS_SAMPLE_COUNT)) {
        return false;
    }
    /* The ISR has stopped writing. Process only full batches. */
    for (lPhase = 0U; lPhase < MOTORCTRL_PHASE_COUNT; lPhase++) {
        stMotorCtrlPhaseStats lStats = gMotorCtrlPhaseStats[lPhase];
        uint64_t lSum = lStats.sum;
        uint64_t lVarianceNumerator =   /* N^2 x variance, max 1024 x 1.7e10 = 1.8e13 */
            MOTORCTRL_STATS_SAMPLE_COUNT * lStats.sumSquares - lSum * lSum;
        float lMean = (float)lSum / (float)MOTORCTRL_STATS_SAMPLE_COUNT;
        float lStd = sqrtf((float)lVarianceNumerator) / (float)MOTORCTRL_STATS_SAMPLE_COUNT;
        gMotorCtrlMeanScaled[lPhase] = (unsigned long)(lMean * MOTORCTRL_STATS_LOG_SCALE + 0.5f);
        gMotorCtrlStdScaled[lPhase] = (unsigned long)(lStd * MOTORCTRL_STATS_LOG_SCALE + 0.5f);
    }
    gMotorCtrlStatsProcessed = true;
    gMotorCtrlStatsValid = true;
    return true;
}

/**
* @brief  : Print the latest completed offset and noise results.
* @param  : None
* @return : None
**/
static void motorCtrlLogAdcStats(void) {
    static const char lPhaseNames[MOTORCTRL_PHASE_COUNT] = {'U', 'V', 'W'};
    uint32_t lPhase;

    for (lPhase = 0U; lPhase < MOTORCTRL_PHASE_COUNT; lPhase++) {
        unsigned long lMeanScaled = gMotorCtrlMeanScaled[lPhase];
        unsigned long lStdScaled = gMotorCtrlStdScaled[lPhase];

        LOG_I(gMotorCtrlTag, "adc %c: offset=%lu.%03lu std=%lu.%03lu counts",
              lPhaseNames[lPhase], lMeanScaled / MOTORCTRL_STATS_LOG_SCALE,
              lMeanScaled % MOTORCTRL_STATS_LOG_SCALE, lStdScaled / MOTORCTRL_STATS_LOG_SCALE,
              lStdScaled % MOTORCTRL_STATS_LOG_SCALE);
    }
}

/**
* @brief  : Restart the offset measurement with PWM outputs disabled.
* @param  : None
* @return : None
* @note   : Main-loop context. The caller checks MOE before starting.
**/
void motorCtrlStartAdcStats(void) {
    uint32_t lPhase;

    gMotorCtrlStatsDone = true;
    (void)motorCtrlUpdateAdcStats();
    for (lPhase = 0U; lPhase < MOTORCTRL_PHASE_COUNT; lPhase++) {
        gMotorCtrlPhaseStats[lPhase].sum = 0U;
        gMotorCtrlPhaseStats[lPhase].sumSquares = 0U;
    }
    gMotorCtrlStatsCount = 0U;
    gMotorCtrlStatsProcessed = false;
    
    gMotorCtrlStatsDone = false;
}

/**
* @brief  : Freeze the batch before enabling PWM outputs or stopping ADC.
* @param  : None
* @return : None
* @note   : Main-loop context. Incomplete batches are ignored.
**/
void motorCtrlCancelAdcStats(void) {
    gMotorCtrlStatsDone = true;
}

/**
* @brief  : Log a newly completed batch once from the main loop.
* @param  : None
* @return : None
**/
void motorCtrlReportAdcStats(void) {
    if (motorCtrlUpdateAdcStats()) {
        motorCtrlLogAdcStats();
    }
}

/**
* @brief  : Show the current measurement state and latest completed results.
* @param  : None
* @return : None
* @note   : Main-loop context.
**/
void motorCtrlPrintAdcStats(void) {
    if (!gMotorCtrlStatsDone) {
        LOG_I(gMotorCtrlTag, "adc offset: collecting%s",
              gMotorCtrlStatsValid ? " (showing previous result)" : "");
    } else {
        (void)motorCtrlUpdateAdcStats();
        if (!gMotorCtrlStatsValid) {
            LOG_I(gMotorCtrlTag, "adc offset: no completed measurement");
        }
    }
    if (gMotorCtrlStatsValid) {
        motorCtrlLogAdcStats();
    }
}

/**************************End of file********************************/
