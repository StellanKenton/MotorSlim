/************************************************************************************
* @file     : motorctrl.c
* @brief    : Motor control core.
* @details  : Registers the ADC JEOS handler (20 kHz, priority 0). The handler keeps
*             the latest raw sample of U, V, W and VBUS, and on request sums all four
*             over MOTORCTRL_STATS_SAMPLE_COUNT periods (S1 steps 4 and 5). The main
*             loop turns the sums into mean and std and logs them; VBUS also in volts.
*             Handover rule: the ISR writes the sums only while gMotorCtrlStatsDone
*             is false. The main loop reads or resets them only while it is true.
*             Timing (S1 step 6): the handler records its own duration (DWT cycles)
*             and how long after the TIM1 peak it started (TIM1->CNT); "motor" prints
*             and restarts these statistics.
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorctrl.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "stm32g4xx.h"

#include "bsppwm.h"
#include "bsptick.h"
#include "focdebug.h"
#include "log.h"
#include "scope.h"

/* Main loop publishes a complete calibration with IRQs masked. The ISR owns
   the sample, except that a new calibration invalidates the previous currents. */
static volatile float gMotorCtrlAmpsPerCount;   /* Set once before arming the ADC */
static volatile stFocMathAbc gMotorCtrlOffset;  /* U/V/W means in raw counts */
static volatile bool gMotorCtrlOffsetValid = false;
static volatile stMotorCtrlSample gMotorCtrlSample;

/* Only JEOS or the TIM6 test loop may own the scope. The main loop arms
   first, then posts one request. JEOS consumes it on the first ready beat. */
static const float gMotorCtrlScales[MOTORCTRL_SCOPE_CHANNELS] = {
    MOTORCTRL_SCALE_A, MOTORCTRL_SCALE_A, MOTORCTRL_SCALE_A,
    MOTORCTRL_SCALE_V, MOTORCTRL_SCALE_RAD, MOTORCTRL_SCALE_V
};
static volatile float gMotorCtrlVoltsPerCount;  /* VBUS, set before sampling */
static volatile bool gMotorCtrlCaptureRequest = false;
static volatile uint32_t gMotorCtrlStreamCount = 0U;  /* Main loop may discard a partial window */
static float gMotorCtrlStreamSum[MOTORCTRL_SCOPE_CHANNELS];  /* JEOS only */

/* Mean and noise statistics of U/V/W (S1 step 4) and VBUS (S1 step 5) */
static volatile stMotorCtrlAdcStats gMotorCtrlAdcStats[MOTORCTRL_STATS_CHANNEL_COUNT];   /* Sums, ISR writes until done */
static volatile uint32_t gMotorCtrlStatsCount = 0U; /* ISR increments, main loop resets while done */
static volatile bool gMotorCtrlStatsDone = true;    /* Frozen until the main loop starts a batch */

static const char *const gMotorCtrlTag = "motorctrl";
static bool gMotorCtrlStatsProcessed = false;       /* Main loop only: this batch has been processed */
static unsigned long gMotorCtrlMeanScaled[MOTORCTRL_STATS_CHANNEL_COUNT];   /* counts x 1000 */
static unsigned long gMotorCtrlStdScaled[MOTORCTRL_STATS_CHANNEL_COUNT];    /* counts x 1000 */

/* Handler timing (S1 step 6). ISR writes; the main loop snapshots and resets with IRQs masked. */
static volatile uint32_t gMotorCtrlIsrRuns = 0U;        /* Handler runs since the last snapshot */
static volatile uint64_t gMotorCtrlIsrCycSum = 0U;      /* Sum of durations, core cycles */
static volatile uint32_t gMotorCtrlIsrCycMax = 0U;      /* Longest duration, core cycles */
static volatile uint32_t gMotorCtrlEntryMin = UINT32_MAX;   /* Earliest start after the peak, TIM1 counts */
static volatile uint32_t gMotorCtrlEntryMax = 0U;       /* Latest start after the peak, TIM1 counts */
static volatile uint32_t gMotorCtrlEntryLate = 0U;      /* Starts with TIM1 counting up: more than half a period late */

/**
* @brief  : Add one sample of U/V/W/VBUS to the sums; set the done flag at the last one.
* @param  : raw: raw results of this PWM period
* @return : None
* @note   : ISR context. Ranges: sum <= 1024 x 4095 (fits uint32), sample^2 <= 4095^2
*           (fits uint32), sumSquares <= 1024 x 4095^2 = 1.7e10 (needs uint64).
**/
static void motorCtrlAccumulateAdcStats(stBspAdcRaw raw) {
    const uint32_t lSamples[MOTORCTRL_STATS_CHANNEL_COUNT] = {raw.u, raw.v, raw.w, raw.vbus};
    uint32_t lChannel;

    for (lChannel = 0U; lChannel < MOTORCTRL_STATS_CHANNEL_COUNT; lChannel++) {
        uint32_t lSample = lSamples[lChannel];

        gMotorCtrlAdcStats[lChannel].sum += lSample;
        gMotorCtrlAdcStats[lChannel].sumSquares += lSample * lSample;
    }
    gMotorCtrlStatsCount++;
    if (gMotorCtrlStatsCount == MOTORCTRL_STATS_SAMPLE_COUNT) {
        gMotorCtrlStatsDone = true;
    }
}

/**
* @brief  : Record the duration of this handler run and where in the PWM period it started.
* @param  : start    DWT cycle count read first in the handler
* @param  : tim1Cnt  TIM1->CNT read at handler start
* @param  : tim1Down Non-zero if TIM1 was counting down at handler start
* @return : None
* @note   : ISR context, called last. The trigger is the counter peak (CNT = ARR); after it
*           TIM1 counts down, so ARR - CNT is the time since the peak in TIM1 counts. TIM1
*           and the core both run at 170 MHz, so one count is one core cycle (5.9 ns).
*           Counting up at entry means the start came after the valley: counted as late.
**/
static void motorCtrlRecordTiming(uint32_t start, uint32_t tim1Cnt, uint32_t tim1Down) {
    uint32_t lCycles = (uint32_t)(bspTickGetCycles() - start);

    gMotorCtrlIsrRuns++;
    gMotorCtrlIsrCycSum += lCycles;
    if (lCycles > gMotorCtrlIsrCycMax) {
        gMotorCtrlIsrCycMax = lCycles;
    }
    if (tim1Down != 0U) {
        uint32_t lEntry = BSPPWM_ARR - tim1Cnt;

        if (lEntry < gMotorCtrlEntryMin) {
            gMotorCtrlEntryMin = lEntry;
        }
        if (lEntry > gMotorCtrlEntryMax) {
            gMotorCtrlEntryMax = lEntry;
        }
    } else {
        gMotorCtrlEntryLate++;
    }
}

/**
* @brief  : Capture this JEOS sample and queue one stream frame per full window.
* @param  : vbus Raw bus voltage from the same sequence as the phase currents.
* @return : None
* @note   : ISR only. Before the first offset, the phase currents are zero.
**/
static void motorCtrlScopeSample(uint16_t vbus) {
    float lValues[MOTORCTRL_SCOPE_CHANNELS];
    uint32_t lChannel;
    uint32_t lCount = gMotorCtrlStreamCount;

    lValues[MOTORCTRL_CH_IA] = gMotorCtrlSample.current.a;
    lValues[MOTORCTRL_CH_IB] = gMotorCtrlSample.current.b;
    lValues[MOTORCTRL_CH_IC] = gMotorCtrlSample.current.c;
    lValues[MOTORCTRL_CH_VBUS] = (float)vbus * gMotorCtrlVoltsPerCount;
    /* Fixed test duties have no electrical angle or d-axis command yet. */
    lValues[MOTORCTRL_CH_THETA] = 0.0f;
    lValues[MOTORCTRL_CH_UD] = 0.0f;

    if (gMotorCtrlCaptureRequest && (scopeCaptureIsReady() != 0U)) {
        (void)scopeCaptureTrigger();
        gMotorCtrlCaptureRequest = false;
    }
    scopeCaptureSample(lValues);

    /* Overwrite old sums on restart or recalibration. Keep the latest angle
       across a 2*pi wrap, even when the other channels are averaged. */
    if (lCount == 0U) {
        memcpy(gMotorCtrlStreamSum, lValues, sizeof(lValues));
    } else {
        gMotorCtrlStreamSum[MOTORCTRL_CH_IA] += lValues[MOTORCTRL_CH_IA];
        gMotorCtrlStreamSum[MOTORCTRL_CH_IB] += lValues[MOTORCTRL_CH_IB];
        gMotorCtrlStreamSum[MOTORCTRL_CH_IC] += lValues[MOTORCTRL_CH_IC];
        gMotorCtrlStreamSum[MOTORCTRL_CH_VBUS] += lValues[MOTORCTRL_CH_VBUS];
        gMotorCtrlStreamSum[MOTORCTRL_CH_UD] += lValues[MOTORCTRL_CH_UD];
    }
    lCount++;
    if (lCount == MOTORCTRL_STREAM_DECIMATION) {
        for (lChannel = 0U; lChannel < MOTORCTRL_SCOPE_CHANNELS; lChannel++) {
            if (lChannel != MOTORCTRL_CH_THETA) {
                lValues[lChannel] = gMotorCtrlStreamSum[lChannel] * (1.0f / MOTORCTRL_STREAM_DECIMATION);
            }
        }
        (void)scopeQueuePush(lValues);   /* The scope counts queue overflows. */
        lCount = 0U;
    }
    gMotorCtrlStreamCount = lCount;
}

/**
* @brief  : Sample the ADC, convert calibrated phase currents and write the test duties.
* @param  : None
* @return : None
* @note   : Called from ADC1_2_IRQHandler (priority 0) once per PWM period, after the
*           JEOS flag is cleared. PC6 is low while it runs (width = handler time on the scope).
*           The DWT duration covers the same span plus the two timing reads, so it should
*           be a little longer than the PC6 width. No logging and no blocking here.
**/
static void motorCtrlAdcHandler(void) {
    uint32_t lStart = bspTickGetCycles();          /* First: start of the timed span */
    uint32_t lTim1Cnt = TIM1->CNT;                 /* Distance from the peak, see motorCtrlRecordTiming */
    uint32_t lTim1Down = TIM1->CR1 & TIM_CR1_DIR;  /* DIR = 1 while counting down */
    stBspAdcRaw lRaw;

    bspAdcDebugPinLow();
    bspAdcReadRaw(&lRaw);
    gMotorCtrlSample.raw = lRaw;
    if (!gMotorCtrlStatsDone) {
        motorCtrlAccumulateAdcStats(lRaw);
    }
    if (gMotorCtrlOffsetValid) {
        const float lK = gMotorCtrlAmpsPerCount;

        gMotorCtrlSample.current.a = ((float)lRaw.u - gMotorCtrlOffset.a) * lK;
        gMotorCtrlSample.current.b = ((float)lRaw.v - gMotorCtrlOffset.b) * lK;
        gMotorCtrlSample.current.c = ((float)lRaw.w - gMotorCtrlOffset.c) * lK;
        gMotorCtrlSample.currentValid = true;
    }
    /* JEOS owns CCR1-3 while sampling, even before the first calibration. MOE stays unchanged. */
    bspPwmSetDuty(MOTORCTRL_TEST_DUTY_U, MOTORCTRL_TEST_DUTY_V, MOTORCTRL_TEST_DUTY_W);
    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        motorCtrlScopeSample(lRaw.vbus);
    }
    bspAdcDebugPinHigh();
    motorCtrlRecordTiming(lStart, lTim1Cnt, lTim1Down);   /* Last: ends the timed span */
}

/**
* @brief  : Set up the ADC conversions, scope and JEOS handler before sampling.
* @param  : None
* @return : None
* @note   : Main loop, after bspAdcInit() succeeds and before arming the ADC.
**/
void motorCtrlInit(void) {
    const float lVddaV = (float)bspAdcGetVddaMv() / MOTORCTRL_MV_PER_V;

    gMotorCtrlAmpsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE / (MOTORCTRL_SHUNT_OHM * MOTORCTRL_CURRENT_GAIN);
    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        const uint32_t lPeriodUs = MOTORCTRL_HZ_PER_MHZ / BSPPWM_PERIOD_HZ;
        int8_t lRet;

        gMotorCtrlVoltsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE * MOTORCTRL_VBUS_DIVIDER;
        lRet = scopeConfig(MOTORCTRL_SCOPE_NAMES, MOTORCTRL_SCOPE_CHANNELS, lPeriodUs * MOTORCTRL_STREAM_DECIMATION);
        if (lRet == SCOPE_OK) {
            lRet = scopeCaptureConfig(MOTORCTRL_SCOPE_NAMES, MOTORCTRL_SCOPE_CHANNELS, lPeriodUs, gMotorCtrlScales);
        }
        if (lRet != SCOPE_OK) {
            LOG_E(gMotorCtrlTag, "scope config failed (%d)", lRet);
        }
    }
    bspAdcSetHandler(motorCtrlAdcHandler);
}

/**
* @brief  : Arm one capture and let JEOS trigger it after the pre-trigger history.
* @param  : None
* @return : SCOPE_OK or a scope error. A busy capture keeps its pending request.
* @note   : Main loop only. Never start the ADC or change PWM for a capture.
**/
int8_t motorCtrlRequestCapture(void) {
    int8_t lRet;

    if ((FOCDEBUG_FAST_LOOP_ENABLE != 0U) || (bspAdcIsRunning() == 0U)) {
        return SCOPE_ERR_NOT_READY;
    }
    lRet = scopeCaptureArm(MOTORCTRL_CAPTURE_PRE);
    if (lRet == SCOPE_OK) {
        gMotorCtrlCaptureRequest = true;
    }
    return lRet;
}

/**
* @brief  : Discard a partial stream window and cancel an unfinished capture.
* @param  : None
* @return : None
* @note   : Main loop after bspAdcStop(). Completed captures still upload.
**/
void motorCtrlResetScope(void) {
    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        gMotorCtrlStreamCount = 0U;
        gMotorCtrlCaptureRequest = false;
        scopeCaptureCancel();
    }
}

/**
* @brief  : Snapshot raw counts and phase currents from the same PWM period.
* @param  : None
* @return : Latest sample. Currents are in A only when currentValid is true.
* @note   : Main loop. Mask JEOS for the multi-field copy.
**/
stMotorCtrlSample motorCtrlGetSample(void) {
    stMotorCtrlSample lSample;
    uint32_t lPrimask = __get_PRIMASK();

    __disable_irq();
    lSample = gMotorCtrlSample;
    __set_PRIMASK(lPrimask);
    return lSample;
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
    float lMeans[MOTORCTRL_STATS_CHANNEL_COUNT];
    uint32_t lPrimask;
    uint32_t lChannel;

    if (!gMotorCtrlStatsDone || gMotorCtrlStatsProcessed ||
        (gMotorCtrlStatsCount != MOTORCTRL_STATS_SAMPLE_COUNT)) {
        return false;
    }
    /* The ISR has stopped writing. Process only full batches. */
    for (lChannel = 0U; lChannel < MOTORCTRL_STATS_CHANNEL_COUNT; lChannel++) {
        stMotorCtrlAdcStats lStats = gMotorCtrlAdcStats[lChannel];
        uint64_t lSum = lStats.sum;
        uint64_t lVarianceNumerator =   /* N^2 x variance, max 1024 x 1.7e10 = 1.8e13 */
            MOTORCTRL_STATS_SAMPLE_COUNT * lStats.sumSquares - lSum * lSum;
        float lMean = (float)lSum / (float)MOTORCTRL_STATS_SAMPLE_COUNT;
        float lStd = sqrtf((float)lVarianceNumerator) / (float)MOTORCTRL_STATS_SAMPLE_COUNT;
        lMeans[lChannel] = lMean;
        gMotorCtrlMeanScaled[lChannel] = (unsigned long)(lMean * MOTORCTRL_STATS_LOG_SCALE + 0.5f);
        gMotorCtrlStdScaled[lChannel] = (unsigned long)(lStd * MOTORCTRL_STATS_LOG_SCALE + 0.5f);
    }
    /* Keep the previous calibration until all three unrounded means are ready.
       Mask JEOS on every replacement, including when the old offset is valid. */
    lPrimask = __get_PRIMASK();
    __disable_irq();
    gMotorCtrlOffset.a = lMeans[0];
    gMotorCtrlOffset.b = lMeans[1];
    gMotorCtrlOffset.c = lMeans[2];
    gMotorCtrlSample.currentValid = false;
    gMotorCtrlStreamCount = 0U;   /* Never mix two offsets in a frame. */
    gMotorCtrlOffsetValid = true;   /* Publish last */
    __set_PRIMASK(lPrimask);
    gMotorCtrlStatsProcessed = true;
    return true;
}

/**
* @brief  : Print the latest VBUS mean and std, in counts and in volts.
* @param  : None
* @return : None
* @note   : Main-loop context. 1 count = VDDA / 4096 x 26, about 20.8 mV at VDDA = 3.27 V.
**/
static void motorCtrlLogVbusStats(void) {
    const float lVddaV = (float)bspAdcGetVddaMv() / MOTORCTRL_MV_PER_V;
    const float lMvPerScaledCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE * MOTORCTRL_VBUS_DIVIDER;
    unsigned long lMeanScaled = gMotorCtrlMeanScaled[MOTORCTRL_STATS_VBUS];
    unsigned long lStdScaled = gMotorCtrlStdScaled[MOTORCTRL_STATS_VBUS];
    /* Scaled counts are counts x 1000, so x (V per count) gives mV */
    unsigned long lMeanMv = (unsigned long)((float)lMeanScaled * lMvPerScaledCount + 0.5f);
    unsigned long lStdMv = (unsigned long)((float)lStdScaled * lMvPerScaledCount + 0.5f);

    LOG_I(gMotorCtrlTag, "adc VBUS: mean=%lu.%03lu std=%lu.%03lu counts -> %lu.%03lu V, std %lu mV",
          lMeanScaled / MOTORCTRL_STATS_LOG_SCALE, lMeanScaled % MOTORCTRL_STATS_LOG_SCALE,
          lStdScaled / MOTORCTRL_STATS_LOG_SCALE, lStdScaled % MOTORCTRL_STATS_LOG_SCALE,
          lMeanMv / 1000UL, lMeanMv % 1000UL, lStdMv);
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
    motorCtrlLogVbusStats();
}

/**
* @brief  : Restart the offset measurement with PWM outputs disabled.
* @param  : None
* @return : None
* @note   : Main-loop context. The caller checks MOE before starting.
**/
void motorCtrlStartAdcStats(void) {
    uint32_t lChannel;

    gMotorCtrlStatsDone = true;
    (void)motorCtrlUpdateAdcStats();
    for (lChannel = 0U; lChannel < MOTORCTRL_STATS_CHANNEL_COUNT; lChannel++) {
        gMotorCtrlAdcStats[lChannel].sum = 0U;
        gMotorCtrlAdcStats[lChannel].sumSquares = 0U;
    }
    gMotorCtrlStatsCount = 0U;
    gMotorCtrlStatsProcessed = false;
    gMotorCtrlStatsDone = false;   /* Last: hands the zeroed sums back to the ISR */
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
        LOG_I(gMotorCtrlTag, "adc offset: collecting%s",gMotorCtrlOffsetValid ? " (showing previous result)" : "");
    } else {
        (void)motorCtrlUpdateAdcStats();
        if (!gMotorCtrlOffsetValid) {
            LOG_I(gMotorCtrlTag, "adc offset: no completed measurement");
        }
    }
    if (gMotorCtrlOffsetValid) {
        motorCtrlLogAdcStats();
    }
}

/**
* @brief  : Convert a cycle count to microseconds with two decimals.
* @param  : cycles  Number of clock cycles.
* @param  : clockHz Clock that counted them.
* @param  : whole   Whole microseconds.
* @param  : frac    Hundredths of a microsecond.
* @return : None
**/
static void motorCtrlCyclesToUs(uint32_t cycles, uint32_t clockHz, unsigned long *whole,
                                unsigned long *frac) {
    uint32_t lCyclesPerUs = clockHz / MOTORCTRL_HZ_PER_MHZ;
    uint64_t lHundredths = (lCyclesPerUs != 0U) ?
                           (((uint64_t)cycles * MOTORCTRL_US_FRAC_SCALE) / lCyclesPerUs) : 0U;

    *whole = (unsigned long)(lHundredths / MOTORCTRL_US_FRAC_SCALE);
    *frac = (unsigned long)(lHundredths % MOTORCTRL_US_FRAC_SCALE);
}

/**
* @brief  : Print the handler timing since the last call, then restart it.
* @param  : None
* @return : None
* @note   : Main-loop context. The snapshot and reset are done with IRQs masked so that
*           no run is counted twice or lost between them.
**/
void motorCtrlPrintTiming(void) {
    uint32_t lPrimask = __get_PRIMASK();
    uint32_t lRuns;
    uint64_t lSum;
    uint32_t lMax;
    uint32_t lEntryMin;
    uint32_t lEntryMax;
    uint32_t lLate;
    unsigned long lAvgUs;
    unsigned long lAvgFrac;
    unsigned long lMaxUs;
    unsigned long lMaxFrac;
    unsigned long lEntryMinUs;
    unsigned long lEntryMinFrac;
    unsigned long lEntryMaxUs;
    unsigned long lEntryMaxFrac;

    __disable_irq();
    lRuns = gMotorCtrlIsrRuns;
    lSum = gMotorCtrlIsrCycSum;
    lMax = gMotorCtrlIsrCycMax;
    lEntryMin = gMotorCtrlEntryMin;
    lEntryMax = gMotorCtrlEntryMax;
    lLate = gMotorCtrlEntryLate;
    gMotorCtrlIsrRuns = 0U;
    gMotorCtrlIsrCycSum = 0U;
    gMotorCtrlIsrCycMax = 0U;
    gMotorCtrlEntryMin = UINT32_MAX;
    gMotorCtrlEntryMax = 0U;
    gMotorCtrlEntryLate = 0U;
    __set_PRIMASK(lPrimask);

    if (lRuns == 0U) {
        LOG_I(gMotorCtrlTag, "isr timing: no runs since the last report");
        return;
    }
    motorCtrlCyclesToUs((uint32_t)(lSum / lRuns), SystemCoreClock, &lAvgUs, &lAvgFrac);
    motorCtrlCyclesToUs(lMax, SystemCoreClock, &lMaxUs, &lMaxFrac);
    LOG_I(gMotorCtrlTag, "isr time avg %lu.%02lu us max %lu.%02lu us over %lu runs",
          lAvgUs, lAvgFrac, lMaxUs, lMaxFrac, (unsigned long)lRuns);
    if (lEntryMin <= lEntryMax) {
        motorCtrlCyclesToUs(lEntryMin, BSPPWM_TIMER_CLOCK_HZ, &lEntryMinUs, &lEntryMinFrac);
        motorCtrlCyclesToUs(lEntryMax, BSPPWM_TIMER_CLOCK_HZ, &lEntryMaxUs, &lEntryMaxFrac);
        LOG_I(gMotorCtrlTag, "isr start after peak min %lu.%02lu us max %lu.%02lu us, late %lu",
              lEntryMinUs, lEntryMinFrac, lEntryMaxUs, lEntryMaxFrac, (unsigned long)lLate);
    } else {
        LOG_I(gMotorCtrlTag, "isr start after peak: none while counting down, late %lu",
              (unsigned long)lLate);
    }
}

/**************************End of file********************************/
