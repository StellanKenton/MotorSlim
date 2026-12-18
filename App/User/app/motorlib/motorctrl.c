/************************************************************************************
* @file     : motorctrl.c
* @brief    : Motor control core.
* @details  : Registers the ADC JEOS handler (20 kHz, priority 0). The handler keeps
*             the latest raw sample of U, V, W and VBUS, and on request sums all four
*             over MOTORCTRL_STATS_SAMPLE_COUNT periods (S1 steps 4 and 5). The main
*             loop turns the sums into mean and std and logs them; VBUS also in volts.
*             Handover rule: the ISR writes the sums only while gMotorCtrlStatsDone
*             is false. The main loop reads only completed batches.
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

/* Single writer: only JEOS changes state or fault data. The main loop posts
   one request; JEOS consumes it once, including on a rejection or trip. */
static volatile eMotorCtrlState gMotorCtrlState = eMOTORCTRL_IDLE;
static volatile eMotorCtrlRequest gMotorCtrlRequest = eMOTORCTRL_REQUEST_NONE;
static eMotorCtrlState gMotorCtrlAfterCalib;
static uint32_t gMotorCtrlChargeTicks;

/* Main marks each new sampling session before arming the ADC. JEOS alone
   owns the consecutive-sample counters, including their reset. */
static volatile uint32_t gMotorCtrlSamplingSeq;
static uint32_t gMotorCtrlSeenSamplingSeq;
static uint32_t gMotorCtrlUvTicks;
static uint32_t gMotorCtrlOvTicks;

/* JEOS publishes each result before incrementing its sequence. Only the
   main loop advances the corresponding seen sequence. */
static volatile stMotorCtrlFault gMotorCtrlLastFault;
static volatile uint32_t gMotorCtrlTripSeq;
static volatile uint32_t gMotorCtrlClearBlocked;
static volatile uint32_t gMotorCtrlClearSeq;
static uint32_t gMotorCtrlSeenTripSeq;
static uint32_t gMotorCtrlSeenClearSeq;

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
static bool gMotorCtrlScopeReady;  /* Main loop only */
static volatile bool gMotorCtrlCaptureRequest = false;
static volatile uint32_t gMotorCtrlStreamCount = 0U;  /* Main loop may discard a partial window */
static float gMotorCtrlStreamSum[MOTORCTRL_SCOPE_CHANNELS];  /* JEOS only */

/* Mean and noise statistics of U/V/W (S1 step 4) and VBUS (S1 step 5) */
static volatile stMotorCtrlAdcStats gMotorCtrlAdcStats[MOTORCTRL_STATS_CHANNEL_COUNT];   /* Sums, ISR writes until done */
static volatile uint32_t gMotorCtrlStatsCount = 0U; /* JEOS resets at CALIB entry */
static volatile bool gMotorCtrlStatsDone = true;    /* Frozen until JEOS starts a batch */

static const char *const gMotorCtrlTag = "motorctrl";
static volatile bool gMotorCtrlStatsProcessed;      /* Main loop publishes after writing all offsets */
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
* @param  : None
* @return : None
* @note   : ISR only. Before the first offset, the phase currents are zero.
**/
static void motorCtrlScopeSample(void) {
    float lValues[MOTORCTRL_SCOPE_CHANNELS];
    uint32_t lChannel;
    uint32_t lCount = gMotorCtrlStreamCount;

    lValues[MOTORCTRL_CH_IA] = gMotorCtrlSample.current.a;
    lValues[MOTORCTRL_CH_IB] = gMotorCtrlSample.current.b;
    lValues[MOTORCTRL_CH_IC] = gMotorCtrlSample.current.c;
    lValues[MOTORCTRL_CH_VBUS] = gMotorCtrlSample.vbus;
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
* @brief  : Check instantaneous limits, also used for clearing without debounce.
* @param  : None
* @return : All violations on this JEOS sample.
**/
static uint32_t motorCtrlLimits(void) {
    uint32_t lMask = 0U;

    if (gMotorCtrlSample.currentValid) {
        if (fabsf(gMotorCtrlSample.current.a) > MOTORCTRL_OC_A) {
            lMask |= MOTORCTRL_FAULT_OC_U;
        }
        if (fabsf(gMotorCtrlSample.current.b) > MOTORCTRL_OC_A) {
            lMask |= MOTORCTRL_FAULT_OC_V;
        }
        if (fabsf(gMotorCtrlSample.current.c) > MOTORCTRL_OC_A) {
            lMask |= MOTORCTRL_FAULT_OC_W;
        }
    }
    if (gMotorCtrlSample.vbus < MOTORCTRL_UV_V) {
        lMask |= MOTORCTRL_FAULT_UV;
    } else if (gMotorCtrlSample.vbus > MOTORCTRL_OV_V) {
        lMask |= MOTORCTRL_FAULT_OV;
    }
    return lMask;
}

/**
* @brief  : Discard both voltage streaks at a sampling boundary or trip.
* @param  : None
* @return : None
* @note   : JEOS only.
**/
static void motorCtrlResetProtection(void) {
    gMotorCtrlUvTicks = 0U;
    gMotorCtrlOvTicks = 0U;
}

/**
* @brief  : Qualify only consecutive violations of one limit.
* @param  : ticks Streak length for this limit.
* @param  : violated True when the current sample exceeds the limit.
* @return : True on reaching the voltage debounce interval.
**/
static bool motorCtrlDebounce(uint32_t *ticks, bool violated) {
    *ticks = violated ? *ticks + 1U : 0U;
    return *ticks >= MOTORCTRL_VBUS_TICKS;
}

/**
* @brief  : Qualify voltage faults and pass all phase faults through immediately.
* @param  : limits Instantaneous violations from motorCtrlLimits().
* @return : All trip bits for this beat. No state changes or output writes here.
* @note   : JEOS only. Count the first sample of a new session as beat one.
**/
static uint32_t motorCtrlCheckProtection(uint32_t limits) {
    uint32_t lTrip = limits & MOTORCTRL_FAULT_OC_MASK;

    if (gMotorCtrlSeenSamplingSeq != gMotorCtrlSamplingSeq) {
        motorCtrlResetProtection();
        gMotorCtrlSeenSamplingSeq = gMotorCtrlSamplingSeq;
    }
    if (motorCtrlDebounce(&gMotorCtrlUvTicks, (limits & MOTORCTRL_FAULT_UV) != 0U)) {
        lTrip |= MOTORCTRL_FAULT_UV;
    }
    if (motorCtrlDebounce(&gMotorCtrlOvTicks, (limits & MOTORCTRL_FAULT_OV) != 0U)) {
        lTrip |= MOTORCTRL_FAULT_OV;
    }
    return lTrip;
}

/**
* @brief  : Shut down before recording the first trip. Never overwrite it in FAULT.
* @param  : mask All qualified violations on this beat.
* @return : None
* @note   : JEOS only. The common scope path stores this beat after the trigger.
**/
static void motorCtrlTrip(uint32_t mask) {
    bspPwmOutputDisable();
    gMotorCtrlState = eMOTORCTRL_FAULT;
    motorCtrlResetProtection();
    gMotorCtrlStatsDone = true;
    gMotorCtrlLastFault.mask = mask;
    gMotorCtrlLastFault.sample = gMotorCtrlSample;
    gMotorCtrlLastFault.captureResult = (FOCDEBUG_FAST_LOOP_ENABLE == 0U) ?
                                       scopeCaptureTriggerNow() : SCOPE_ERR_NOT_READY;
    gMotorCtrlCaptureRequest = false;
    gMotorCtrlTripSeq++;
}

/**
* @brief  : Start a new batch with MOE off and preload zero well before CHARGE.
* @param  : nextState IDLE for offset only, CHARGE for startup.
* @return : None
* @note   : JEOS only. Keep the previous offset active until the new one is published.
**/
static void motorCtrlBeginCalib(eMotorCtrlState nextState) {
    bspPwmOutputDisable();
    bspPwmSetDuty(0.0f, 0.0f, 0.0f);
    gMotorCtrlAfterCalib = nextState;
    gMotorCtrlStatsCount = 0U;
    for (uint32_t lChannel = 0U; lChannel < MOTORCTRL_STATS_CHANNEL_COUNT; lChannel++) {
        gMotorCtrlAdcStats[lChannel].sum = 0U;
        gMotorCtrlAdcStats[lChannel].sumSquares = 0U;
    }
    gMotorCtrlStatsProcessed = false;
    gMotorCtrlStatsDone = false;
    gMotorCtrlState = eMOTORCTRL_CALIB;
}

/**
* @brief  : Abort calibration or drive on a STOP request.
* @param  : None
* @return : None
**/
static void motorCtrlStop(void) {
    bspPwmOutputDisable();
    gMotorCtrlStatsDone = true;
    gMotorCtrlState = eMOTORCTRL_IDLE;
}

/**
* @brief  : Advance the state machine using one sample and at most one request.
* @param  : None
* @return : None
* @note   : JEOS only. A trip consumes any pending request and skips all CCR writes.
**/
static void motorCtrlStep(void) {
    const eMotorCtrlRequest lRequest = gMotorCtrlRequest;
    const uint32_t lLimits = motorCtrlLimits();
    const uint32_t lTrip = (gMotorCtrlState == eMOTORCTRL_FAULT) ? 0U : motorCtrlCheckProtection(lLimits);

    gMotorCtrlRequest = eMOTORCTRL_REQUEST_NONE;
    if (lTrip != 0U) {
        motorCtrlTrip(lTrip);
        return;
    }

    switch (gMotorCtrlState) {
    case eMOTORCTRL_IDLE:
        if (lRequest == eMOTORCTRL_REQUEST_START) {
            motorCtrlBeginCalib(eMOTORCTRL_CHARGE);
        } else if (lRequest == eMOTORCTRL_REQUEST_OFFSET) {
            motorCtrlBeginCalib(eMOTORCTRL_IDLE);
        }
        break;
    case eMOTORCTRL_CALIB:
        if (lRequest == eMOTORCTRL_REQUEST_STOP) {
            motorCtrlStop();
            break;
        }
        if ((gMotorCtrlAfterCalib != eMOTORCTRL_IDLE) && (gMotorCtrlAfterCalib != eMOTORCTRL_CHARGE)) {
            motorCtrlTrip(MOTORCTRL_FAULT_STATE);
            return;
        }
        /* Require a sample with the new offsets and an in-range bus before enabling MOE. */
        if (gMotorCtrlStatsProcessed && gMotorCtrlSample.currentValid &&
            ((gMotorCtrlAfterCalib == eMOTORCTRL_IDLE) || (lLimits == 0U))) {
            gMotorCtrlState = gMotorCtrlAfterCalib;
            if (gMotorCtrlState == eMOTORCTRL_CHARGE) {
                gMotorCtrlChargeTicks = MOTORCTRL_CHARGE_TICKS;
                bspPwmOutputEnable();
            }
        }
        break;
    case eMOTORCTRL_CHARGE:
        if (lRequest == eMOTORCTRL_REQUEST_STOP) {
            motorCtrlStop();
            break;
        }
        /* The entry beat starts interval 1. Switch duties 200 periods later. */
        gMotorCtrlChargeTicks--;
        if (gMotorCtrlChargeTicks == 0U) {
            gMotorCtrlState = eMOTORCTRL_RUN;
        }
        break;
    case eMOTORCTRL_RUN:
        if (lRequest == eMOTORCTRL_REQUEST_STOP) {
            motorCtrlStop();
        }
        break;
    case eMOTORCTRL_FAULT:
        if (lRequest == eMOTORCTRL_REQUEST_CLEAR) {
            /* Use this beat's instantaneous limits, even for a single bad bus sample. */
            gMotorCtrlClearBlocked = lLimits;
            if (lLimits == 0U) {
                gMotorCtrlState = eMOTORCTRL_IDLE;
            }
            gMotorCtrlClearSeq++;
        }
        break;
    default:
        motorCtrlTrip(MOTORCTRL_FAULT_STATE);
        return;
    }
    if (gMotorCtrlState == eMOTORCTRL_RUN) {
        bspPwmSetDuty(MOTORCTRL_TEST_DUTY_U, MOTORCTRL_TEST_DUTY_V, MOTORCTRL_TEST_DUTY_W);
    }
}

/**
* @brief  : Convert one ADC sample, protect the drive and service the scope.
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
    gMotorCtrlSample.vbus = (float)lRaw.vbus * gMotorCtrlVoltsPerCount;
    if (gMotorCtrlOffsetValid) {
        const float lK = gMotorCtrlAmpsPerCount;

        gMotorCtrlSample.current.a = ((float)lRaw.u - gMotorCtrlOffset.a) * lK;
        gMotorCtrlSample.current.b = ((float)lRaw.v - gMotorCtrlOffset.b) * lK;
        gMotorCtrlSample.current.c = ((float)lRaw.w - gMotorCtrlOffset.c) * lK;
        gMotorCtrlSample.currentValid = true;
    }
    motorCtrlStep();
    if (!gMotorCtrlStatsDone) {
        motorCtrlAccumulateAdcStats(lRaw);
    }
    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        motorCtrlScopeSample();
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

    gMotorCtrlVoltsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE * MOTORCTRL_VBUS_DIVIDER;
    gMotorCtrlAmpsPerCount = lVddaV / MOTORCTRL_ADC_FULL_SCALE / (MOTORCTRL_SHUNT_OHM * MOTORCTRL_CURRENT_GAIN);
    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        const uint32_t lPeriodUs = MOTORCTRL_HZ_PER_MHZ / BSPPWM_PERIOD_HZ;
        int8_t lRet;

        lRet = scopeConfig(MOTORCTRL_SCOPE_NAMES, MOTORCTRL_SCOPE_CHANNELS, lPeriodUs * MOTORCTRL_STREAM_DECIMATION);
        if (lRet == SCOPE_OK) {
            lRet = scopeCaptureConfig(MOTORCTRL_SCOPE_NAMES, MOTORCTRL_SCOPE_CHANNELS, lPeriodUs, gMotorCtrlScales);
        }
        if (lRet != SCOPE_OK) {
            LOG_E(gMotorCtrlTag, "scope config failed (%d)", lRet);
        } else {
            gMotorCtrlScopeReady = true;
        }
    }
    bspAdcSetHandler(motorCtrlAdcHandler);
}

/**
* @brief  : Keep rolling history for the next manual or fault trigger.
* @param  : None
* @return : None
* @note   : Main loop before ADC start and after an upload releases the buffer.
**/
static void motorCtrlArmScope(void) {
    if (gMotorCtrlScopeReady && (scopeCaptureGetState() == eSCOPE_CAPTURE_IDLE)) {
        int8_t lRet = scopeCaptureArm(MOTORCTRL_CAPTURE_PRE);

        if (lRet != SCOPE_OK) {
            gMotorCtrlScopeReady = false;
            LOG_W(gMotorCtrlTag, "capture unavailable (%d)", lRet);
        }
    }
}

/**
* @brief  : Restart rolling history immediately after the uploader releases it.
* @param  : None
* @return : None
* @note   : Main loop, comm task after scopeRun(). Leave the buffer idle at ADC stop.
**/
void motorCtrlServiceCapture(void) {
    if (gMotorCtrlScopeReady && (bspAdcIsRunning() != 0U)) {
        motorCtrlArmScope();
    }
}

/**
* @brief  : Arm JEOS and translate the ADC driver result at the module boundary.
* @param  : None
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_ADC_START.
* @note   : Main only, with ADC stopped. The first IRQ can precede the return.
**/
static int8_t motorCtrlStartAdc(void) {
    int8_t lAdcResult;

    gMotorCtrlSamplingSeq++;
    lAdcResult = bspAdcStart();
    if (lAdcResult != BSPADC_OK) {
        LOG_E(gMotorCtrlTag, "bspAdcStart failed (BSPADC %d)", lAdcResult);
        return MOTORCTRL_ERR_ADC_START;
    }
    return MOTORCTRL_OK;
}

/**
* @brief  : Start sampling with fresh voltage streaks and rolling history.
* @param  : None
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_ADC_START.
**/
int8_t motorCtrlStartSampling(void) {
    if (bspAdcIsRunning() != 0U) {
        return MOTORCTRL_OK;
    }
    motorCtrlArmScope();
    return motorCtrlStartAdc();
}

/**
* @brief  : Keep JEOS running through startup, drive and fault recovery.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE if sampling is required,
*           or MOTORCTRL_ERR_ADC_START if recovery sampling cannot resume.
**/
int8_t motorCtrlStopSampling(void) {
    if ((gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE) || (gMotorCtrlState != eMOTORCTRL_IDLE)) {
        return MOTORCTRL_ERR_STATE;
    }
    /* bspAdcStop() polls the hardware stop bit without a timeout. Do not
       hold PRIMASK across that wait. A final JEOS can trip after the IDLE
       check, so recheck before canceling capture and resume ADC for recovery. */
    bspAdcStop();
    if (gMotorCtrlState == eMOTORCTRL_FAULT) {
        const int8_t lRet = motorCtrlStartAdc();

        return (lRet == MOTORCTRL_OK) ? MOTORCTRL_ERR_STATE : lRet;
    }
    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        gMotorCtrlStreamCount = 0U;
        gMotorCtrlCaptureRequest = false;
        scopeCaptureCancel();
    }
    return MOTORCTRL_OK;
}

/**
* @brief  : Post an offset-only or full startup request from IDLE.
* @param  : runAfterCalib True to proceed to CHARGE and RUN.
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE or MOTORCTRL_ERR_ADC_START.
**/
int8_t motorCtrlRequestStart(bool runAfterCalib) {
    int8_t lRet = motorCtrlStartSampling();
    uint32_t lPrimask;

    if (lRet != MOTORCTRL_OK) {
        return lRet;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if ((gMotorCtrlState == eMOTORCTRL_IDLE) && (gMotorCtrlRequest == eMOTORCTRL_REQUEST_NONE)) {
        gMotorCtrlRequest = runAfterCalib ? eMOTORCTRL_REQUEST_START : eMOTORCTRL_REQUEST_OFFSET;
    } else {
        lRet = MOTORCTRL_ERR_STATE;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
}

/**
* @brief  : Cancel a pending startup or stop on the next beat.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_ADC_OFF or MOTORCTRL_ERR_FAULT.
* @note   : Main loop only. Test and post together so STOP cannot replace CLEAR.
**/
int8_t motorCtrlRequestStop(void) {
    const uint32_t lPrimask = __get_PRIMASK();
    int8_t lRet = MOTORCTRL_OK;

    __disable_irq();
    if (gMotorCtrlState == eMOTORCTRL_FAULT) {
        lRet = MOTORCTRL_ERR_FAULT;
    } else if (bspAdcIsRunning() == 0U) {
        lRet = MOTORCTRL_ERR_ADC_OFF;
    } else {
        gMotorCtrlRequest = eMOTORCTRL_REQUEST_STOP;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
}

/**
* @brief  : Let JEOS trigger a manual capture once the full history is available.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_ADC_OFF or MOTORCTRL_ERR_CAPTURE_*.
**/
int8_t motorCtrlRequestCapture(void) {
    uint32_t lPrimask;
    int8_t lRet = MOTORCTRL_ERR_CAPTURE_BUSY;

    if (bspAdcIsRunning() == 0U) {
        return MOTORCTRL_ERR_ADC_OFF;
    }
    motorCtrlArmScope();
    if (!gMotorCtrlScopeReady) {
        return MOTORCTRL_ERR_CAPTURE_OFF;
    }
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if (!gMotorCtrlCaptureRequest && (scopeCaptureGetState() == eSCOPE_CAPTURE_ARMED)) {
        gMotorCtrlCaptureRequest = true;
        lRet = MOTORCTRL_OK;
    }
    __set_PRIMASK(lPrimask);
    return lRet;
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
    float lStd[MOTORCTRL_STATS_CHANNEL_COUNT];
    uint32_t lPrimask;
    uint32_t lChannel;

    if ((gMotorCtrlState != eMOTORCTRL_CALIB) || !gMotorCtrlStatsDone || gMotorCtrlStatsProcessed ||
        (gMotorCtrlStatsCount != MOTORCTRL_STATS_SAMPLE_COUNT)) {
        return false;
    }
    /* The ISR has stopped writing. Process only full batches. */
    for (lChannel = 0U; lChannel < MOTORCTRL_STATS_CHANNEL_COUNT; lChannel++) {
        stMotorCtrlAdcStats lStats = gMotorCtrlAdcStats[lChannel];
        uint64_t lSum = lStats.sum;
        uint64_t lVarianceNumerator =   /* N^2 x variance, max 1024 x 1.7e10 = 1.8e13 */
            MOTORCTRL_STATS_SAMPLE_COUNT * lStats.sumSquares - lSum * lSum;
        lMeans[lChannel] = (float)lSum / (float)MOTORCTRL_STATS_SAMPLE_COUNT;
        lStd[lChannel] = sqrtf((float)lVarianceNumerator) / (float)MOTORCTRL_STATS_SAMPLE_COUNT;
    }
    /* Keep the previous calibration until all three unrounded means are ready.
       Mask JEOS on every replacement, including when the old offset is valid. */
    lPrimask = __get_PRIMASK();
    __disable_irq();
    if (gMotorCtrlState != eMOTORCTRL_CALIB) {
        __set_PRIMASK(lPrimask);
        return false;
    }
    gMotorCtrlOffset.a = lMeans[0];
    gMotorCtrlOffset.b = lMeans[1];
    gMotorCtrlOffset.c = lMeans[2];
    gMotorCtrlSample.currentValid = false;
    gMotorCtrlStreamCount = 0U;   /* Never mix two offsets in a frame. */
    gMotorCtrlOffsetValid = true;
    gMotorCtrlStatsProcessed = true;   /* Publish last */
    __set_PRIMASK(lPrimask);
    for (lChannel = 0U; lChannel < MOTORCTRL_STATS_CHANNEL_COUNT; lChannel++) {
        gMotorCtrlMeanScaled[lChannel] = (unsigned long)(lMeans[lChannel] * MOTORCTRL_STATS_LOG_SCALE + 0.5f);
        gMotorCtrlStdScaled[lChannel] = (unsigned long)(lStd[lChannel] * MOTORCTRL_STATS_LOG_SCALE + 0.5f);
    }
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
          lMeanMv / MOTORCTRL_MV_PER_V, lMeanMv % MOTORCTRL_MV_PER_V, lStdMv);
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
* @brief  : Log a newly completed batch once from the main loop.
* @param  : None
* @return : None
**/
static void motorCtrlReportAdcStats(void) {
    if (motorCtrlUpdateAdcStats()) {
        motorCtrlLogAdcStats();
    }
}

/**
* @brief  : Print live state and the last trip even after a successful clear.
* @param  : None
* @return : None
* @note   : Main loop only. Snapshot the whole record before logging.
**/
void motorCtrlPrintState(void) {
    static const char *const lNames[] = {"IDLE", "CALIB", "CHARGE", "RUN", "FAULT"};
    uint32_t lPrimask = __get_PRIMASK();
    stMotorCtrlFault lFault;
    eMotorCtrlState lState;
    uint32_t lMask;

    __disable_irq();
    lState = gMotorCtrlState;
    lFault = gMotorCtrlLastFault;
    __set_PRIMASK(lPrimask);
    lMask = (lState == eMOTORCTRL_FAULT) ? lFault.mask : 0U;
    if ((uint32_t)lState >= (sizeof(lNames) / sizeof(lNames[0]))) {
        LOG_E(gMotorCtrlTag, "invalid motor state %lu", (unsigned long)lState);
    } else {
        LOG_I(gMotorCtrlTag, "state=%s fault=0x%02lX", lNames[lState], (unsigned long)lMask);
    }
    if (lFault.mask != 0U) {
        LOG_I(gMotorCtrlTag, "last trip=0x%02lX VBUS=%lu mV capture=%s (%d)",
              (unsigned long)lFault.mask, (unsigned long)(lFault.sample.vbus * MOTORCTRL_MV_PER_V),
              (lFault.captureResult == SCOPE_OK) ? "triggered" : "rejected", lFault.captureResult);
        if (lFault.sample.currentValid) {
            LOG_I(gMotorCtrlTag, "trip U=%ld V=%ld W=%ld mA",
                  (long)(lFault.sample.current.a * MOTORCTRL_MA_PER_A),
                  (long)(lFault.sample.current.b * MOTORCTRL_MA_PER_A),
                  (long)(lFault.sample.current.c * MOTORCTRL_MA_PER_A));
        } else {
            LOG_I(gMotorCtrlTag, "trip before offset: raw U=%u V=%u W=%u",
                  (unsigned int)lFault.sample.raw.u, (unsigned int)lFault.sample.raw.v,
                  (unsigned int)lFault.sample.raw.w);
        }
    }
}

/**
* @brief  : Describe all instantaneous limits that blocked a clear.
* @param  : mask JEOS decision for this request, zero on success.
* @return : None
* @note   : Use fixed point because the log formatter has no float conversions.
**/
static void motorCtrlLogClear(uint32_t mask) {
    if (mask == 0U) {
        LOG_I(gMotorCtrlTag, "fault cleared to IDLE");
        return;
    }
    if ((mask & MOTORCTRL_FAULT_OC_MASK) != 0U) {
        LOG_W(gMotorCtrlTag, "clear rejected:%s%s%s overcurrent > %lu mA",
              ((mask & MOTORCTRL_FAULT_OC_U) != 0U) ? " U" : "",
              ((mask & MOTORCTRL_FAULT_OC_V) != 0U) ? " V" : "",
              ((mask & MOTORCTRL_FAULT_OC_W) != 0U) ? " W" : "",
              (unsigned long)(MOTORCTRL_OC_A * MOTORCTRL_MA_PER_A + 0.5f));
    }
    if ((mask & (MOTORCTRL_FAULT_UV | MOTORCTRL_FAULT_OV)) != 0U) {
        const bool lLow = (mask & MOTORCTRL_FAULT_UV) != 0U;
        const float lLimit = lLow ? MOTORCTRL_UV_V : MOTORCTRL_OV_V;
        const unsigned long lMv = (unsigned long)(lLimit * MOTORCTRL_MV_PER_V + 0.5f);

        LOG_W(gMotorCtrlTag, "clear rejected: VBUS %c %lu.%03lu V", lLow ? '<' : '>',
              lMv / MOTORCTRL_MV_PER_V, lMv % MOTORCTRL_MV_PER_V);
    }
}

/**
* @brief  : Consume completed JEOS events without writing the producer's counters.
* @param  : None
* @return : None
* @note   : Main only. Snapshot the reply with its sequence, then log unmasked.
*           A successful clear may already have been followed by a new trip.
**/
static void motorCtrlReportEvents(void) {
    const uint32_t lPrimask = __get_PRIMASK();
    uint32_t lClearSeq;
    uint32_t lBlocked;
    uint32_t lTripSeq;

    __disable_irq();
    lClearSeq = gMotorCtrlClearSeq;
    lBlocked = gMotorCtrlClearBlocked;
    lTripSeq = gMotorCtrlTripSeq;
    __set_PRIMASK(lPrimask);

    if (lClearSeq != gMotorCtrlSeenClearSeq) {
        gMotorCtrlSeenClearSeq = lClearSeq;
        motorCtrlLogClear(lBlocked);
    }
    if (lTripSeq != gMotorCtrlSeenTripSeq) {
        gMotorCtrlSeenTripSeq = lTripSeq;
        motorCtrlPrintState();
    }
}

/**
* @brief  : Request one recovery check. No request carries over into a future trip.
* @param  : None
* @return : MOTORCTRL_OK if posted, MOTORCTRL_ERR_CLEAR or MOTORCTRL_ERR_ADC_OFF otherwise.
* @note   : Main is the only requester. With no pending request FAULT cannot
*           change until we post CLEAR. Drain the previous result first so two
*           requests between periodic polls cannot overwrite an unread reply.
**/
int8_t motorCtrlRequestClear(void) {
    if ((gMotorCtrlRequest != eMOTORCTRL_REQUEST_NONE) || (gMotorCtrlState != eMOTORCTRL_FAULT)) {
        return MOTORCTRL_ERR_CLEAR;
    }
    /* A failed ADC restart leaves no JEOS to consume this request. */
    if (bspAdcIsRunning() == 0U) {
        return MOTORCTRL_ERR_ADC_OFF;
    }
    motorCtrlReportEvents();
    gMotorCtrlRequest = eMOTORCTRL_REQUEST_CLEAR;
    return MOTORCTRL_OK;
}

/**
* @brief  : Service calibration and deferred JEOS notifications.
* @param  : None
* @return : None
* @note   : Main loop only.
**/
void motorCtrlRun(void) {
    motorCtrlReportAdcStats();
    motorCtrlReportEvents();
}

/**
* @brief  : Show the current measurement state and latest completed results.
* @param  : None
* @return : None
* @note   : Main-loop context.
**/
void motorCtrlPrintAdcStats(void) {
    if (!gMotorCtrlStatsDone) {
        LOG_I(gMotorCtrlTag, "adc offset: collecting%s", gMotorCtrlOffsetValid ? " (showing previous result)" : "");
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
