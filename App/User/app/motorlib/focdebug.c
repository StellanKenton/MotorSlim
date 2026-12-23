/************************************************************************************
* @file     : focdebug.c
* @brief    : focmath console commands and the host data-path test signal.
* @details  : See focdebug.h. focDebugFastTick() runs in the TIM6 interrupt
*             (priority 1) and never touches RTT; the console handlers and
*             focDebugRun() run in the main loop.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "focdebug.h"

#include <math.h>
#include <string.h>

#include "stm32g4xx.h"

#include "bspadc.h"
#include "bspcordic.h"
#include "bspfasttick.h"
#include "bsptick.h"
#include "console.h"
#include "focmath.h"
#include "log.h"
#include "scope.h"

static const char *const gFocDebugTag = "foc";

stFocDebugScope gFocDebugScope = {0U, 0.0f, 0.5f, 0.5f, 0.5f};

static const float gFocDebugCaptureScales[FOCDEBUG_SCOPE_CHANNELS] = {
    FOCDEBUG_SCALE_U, FOCDEBUG_SCALE_I, FOCDEBUG_SCALE_THETA,
    FOCDEBUG_SCALE_DUTY, FOCDEBUG_SCALE_DUTY, FOCDEBUG_SCALE_DUTY,
};

/* Set in the main loop, read by the fast loop */
static volatile uint8_t gFocDebugStreamOn = 1U;
static volatile uint8_t gFocDebugStepRequest = 0U;
static uint8_t gFocDebugFloodOn = 0U;
static uint32_t gFocDebugFloodFrames = 0U;
static uint32_t gFocDebugFloodStartMs = 0U;
static uint32_t gFocDebugLastUploads = 0U;

/* Fast-loop state: fast loop only, after focDebugInit() */
static float gFocDebugThetaStep = 0.0f;     /* rad per fast period */
static float gFocDebugRlAlpha = 0.0f;       /* exact (ZOH) discretisation of the RL pole */
static float gFocDebugU = 0.0f;             /* applied step voltage (V) */
static float gFocDebugI = 0.0f;             /* RL current (A) */
static float gFocDebugSum[FOCDEBUG_SCOPE_CHANNELS];
static uint32_t gFocDebugSumCount = 0U;
/* Fast-loop timing, read by "foc scope" */
static volatile uint32_t gFocDebugFastCycMax = 0U;
static volatile uint32_t gFocDebugFastCycSum = 0U;
static volatile uint32_t gFocDebugFastRuns = 0U;

/* Volatile so that the compiler can neither fold the bench input nor drop its result */
static volatile float gFocDebugBenchStep = FOCDEBUG_TWO_PI / (float)FOCDEBUG_BENCH_RUNS;
static volatile float gFocDebugBenchSink = 0.0f;

/* Fixed cases for "foc vec"; foclearn sim/check_board.py recomputes them from the printed bits */
static const stFocDebugVector gFocDebugVectors[] = {
    {0.0f, 0.0f, 6.0f, 12.0f},          /* uq = 6 V, the plot_svpwm.py case */
    {0.5f, 0.0f, 1.0f, 12.0f},          /* uq = 1 V, the chain.py case */
    {1.0471976f, 0.0f, 6.0f, 12.0f},    /* 60 deg, sector boundary */
    {2.0f, -1.5f, 4.0f, 12.0f},         /* ud and uq both non-zero */
    {3.5f, 2.0f, -3.0f, 16.8f},         /* negative uq, 4S bus */
    {5.0f, 0.0f, 6.5f, 12.0f},          /* uq = 6.5 V, SPWM would overflow */
    {6.0f, 0.0f, 7.5f, 12.0f},          /* over vdc / sqrt(3): duties clamp */
    {-1.0f, 0.0f, 0.0f, 12.0f},         /* zero vector, negative angle */
    {10.0f, 1.0f, 5.0f, 12.0f},         /* angle above 2pi */
};

/**
* @brief  : Raw IEEE-754 bits of a float.
* @param  : value Float to convert.
* @return : Bit pattern.
* @note   : Printed as hex so that the host sees the exact value.
**/
static uint32_t focDebugFloatBits(float value) {
    uint32_t lBits;

    memcpy(&lBits, &value, sizeof(lBits));
    return lBits;
}

/**
* @brief  : Bench case: nothing, measures the cost of reading the cycle counter.
* @param  : theta Unused.
* @return : Elapsed cycles.
**/
static uint32_t focDebugBenchEmpty(float theta) {
    uint32_t lStart;

    (void)theta;
    lStart = bspTickGetCycles();
    return (uint32_t)(bspTickGetCycles() - lStart);
}

/**
* @brief  : Bench case: one sinf and one cosf.
* @param  : theta Angle (rad).
* @return : Elapsed cycles.
**/
static uint32_t focDebugBenchSinCos(float theta) {
    uint32_t lStart;
    uint32_t lEnd;
    float lSin;
    float lCos;

    lStart = bspTickGetCycles();
    lSin = sinf(theta);
    lCos = cosf(theta);
    lEnd = bspTickGetCycles();
    gFocDebugBenchSink = lSin + lCos;
    return (uint32_t)(lEnd - lStart);
}

/**
* @brief  : Bench case: focMathInvPark followed by focMathSvpwm.
* @param  : theta Electrical angle (rad).
* @return : Elapsed cycles.
**/
static uint32_t focDebugBenchInvParkSvpwm(float theta) {
    stFocMathAlphaBeta lAlphaBeta;
    stFocMathAbc lDuty;
    uint32_t lStart;
    uint32_t lEnd;

    lStart = bspTickGetCycles();
    (void)focMathInvPark(FOCDEBUG_SCOPE_UD_V, FOCDEBUG_SCOPE_UQ_V, theta, &lAlphaBeta);
    (void)focMathSvpwm(lAlphaBeta.alpha, lAlphaBeta.beta, FOCDEBUG_SCOPE_VDC_V, &lDuty);
    lEnd = bspTickGetCycles();
    gFocDebugBenchSink = lDuty.a;
    return (uint32_t)(lEnd - lStart);
}

/**
* @brief  : Run one bench case FOCDEBUG_BENCH_RUNS times over one electrical turn.
* @param  : bench Case to run.
* @param  : avg   Average cycles.
* @return : Minimum cycles.
**/
static uint32_t focDebugBenchRun(pfFocDebugBench bench, uint32_t *avg) {
    uint32_t lRun;
    uint32_t lCycles;
    uint32_t lMin = UINT32_MAX;
    uint32_t lSum = 0U;

    for (lRun = 0U; lRun < FOCDEBUG_BENCH_RUNS; lRun++) {
        lCycles = bench((float)lRun * gFocDebugBenchStep);
        lSum += lCycles;
        if (lCycles < lMin) {
            lMin = lCycles;
        }
    }
    *avg = lSum / FOCDEBUG_BENCH_RUNS;
    return lMin;
}

/**
* @brief  : Print one bench result with the counter-read overhead removed.
* @param  : name     Case name.
* @param  : minCyc   Minimum cycles.
* @param  : avgCyc   Average cycles.
* @param  : overhead Cycles of an empty measurement.
* @return : None
**/
static void focDebugBenchPrint(const char *name, uint32_t minCyc, uint32_t avgCyc, uint32_t overhead) {
    uint32_t lCyclesPerUs = SystemCoreClock / FOCDEBUG_HZ_PER_MHZ;
    uint32_t lMin = (minCyc > overhead) ? (minCyc - overhead) : 0U;
    uint32_t lAvg = (avgCyc > overhead) ? (avgCyc - overhead) : 0U;
    uint32_t lMinUs = (lMin * FOCDEBUG_US_FRAC_SCALE) / lCyclesPerUs;
    uint32_t lAvgUs = (lAvg * FOCDEBUG_US_FRAC_SCALE) / lCyclesPerUs;

    LOG_I(gFocDebugTag, "%-14s min %4lu cyc %2lu.%02lu us, avg %4lu cyc %2lu.%02lu us", name,
          lMin, lMinUs / FOCDEBUG_US_FRAC_SCALE, lMinUs % FOCDEBUG_US_FRAC_SCALE,
          lAvg, lAvgUs / FOCDEBUG_US_FRAC_SCALE, lAvgUs % FOCDEBUG_US_FRAC_SCALE);
}

/**
* @brief  : "foc bench": time sinf + cosf and invPark + svpwm.
* @param  : None
* @return : CONSOLE_STATUS_OK, CONSOLE_STATUS_ERROR if the core clock is below 1 MHz.
**/
static int8_t focDebugBench(void) {
    uint32_t lOverhead;
    uint32_t lMin;
    uint32_t lAvg;

    if (SystemCoreClock < FOCDEBUG_HZ_PER_MHZ) {
        return CONSOLE_STATUS_ERROR;
    }
    lOverhead = focDebugBenchRun(focDebugBenchEmpty, &lAvg);
    LOG_I(gFocDebugTag, "bench: %lu runs over 0..2pi, sysclk %lu Hz, counter read %lu cyc removed",
          (uint32_t)FOCDEBUG_BENCH_RUNS, SystemCoreClock, lOverhead);

    lMin = focDebugBenchRun(focDebugBenchSinCos, &lAvg);
    focDebugBenchPrint("sinf+cosf", lMin, lAvg, lOverhead);
    lMin = focDebugBenchRun(focDebugBenchInvParkSvpwm, &lAvg);
    focDebugBenchPrint("invPark+svpwm", lMin, lAvg, lOverhead);
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Bench case: sine and cosine from the CORDIC.
* @param  : theta Angle (rad).
* @return : Elapsed cycles.
**/
static uint32_t focDebugBenchCordic(float theta) {
    uint32_t lStart;
    uint32_t lEnd;
    float lSin;
    float lCos;

    lStart = bspTickGetCycles();
    bspCordicSinCos(theta, &lSin, &lCos);
    lEnd = bspTickGetCycles();
    gFocDebugBenchSink = lSin + lCos;
    return (uint32_t)(lEnd - lStart);
}

/**
* @brief  : "foc cordic": largest difference from sinf / cosf over two turns, and the time.
* @param  : None
* @return : CONSOLE_STATUS_OK, or CONSOLE_STATUS_ERROR while the ADC is running.
* @note   : The control interrupt owns the CORDIC, so this needs "motor adc off".
**/
static int8_t focDebugCordic(void) {
    float lMaxSin = 0.0f;
    float lMaxCos = 0.0f;
    uint32_t lIndex;
    uint32_t lOverhead;
    uint32_t lMin;
    uint32_t lAvg;

    if (bspAdcIsRunning() != 0U) {
        LOG_E(gFocDebugTag, "cordic is in use by the control interrupt, stop it with motor adc off");
        return CONSOLE_STATUS_ERROR;
    }
    for (lIndex = 0U; lIndex <= FOCDEBUG_CORDIC_POINTS; lIndex++) {
        const float lTheta = ((float)lIndex * (2.0f / (float)FOCDEBUG_CORDIC_POINTS) - 1.0f) * FOCDEBUG_TWO_PI;
        float lSin;
        float lCos;

        bspCordicSinCos(lTheta, &lSin, &lCos);
        lMaxSin = fmaxf(lMaxSin, fabsf(lSin - sinf(lTheta)));
        lMaxCos = fmaxf(lMaxCos, fabsf(lCos - cosf(lTheta)));
    }
    LOG_I(gFocDebugTag, "cordic: %lu angles in -2pi..2pi, max error sin %lu cos %lu x1e-9",
          (uint32_t)FOCDEBUG_CORDIC_POINTS + 1U, (uint32_t)(lMaxSin * FOCDEBUG_NANO), (uint32_t)(lMaxCos * FOCDEBUG_NANO));
    lOverhead = focDebugBenchRun(focDebugBenchEmpty, &lAvg);
    lMin = focDebugBenchRun(focDebugBenchCordic, &lAvg);
    focDebugBenchPrint("cordic sin+cos", lMin, lAvg, lOverhead);
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "foc vec": run the fixed vectors through invPark + svpwm.
* @param  : None
* @return : CONSOLE_STATUS_OK, or CONSOLE_STATUS_ERROR if focmath rejects a vector.
* @note   : Two lines per vector, all floats as raw hex bits:
*             "v<i> in <theta> <ud> <uq> <vdc>" and "v<i> out <da> <db> <dc> (<ppm>)".
**/
static int8_t focDebugVec(void) {
    uint32_t lIndex;
    stFocMathAlphaBeta lAlphaBeta;
    stFocMathAbc lDuty;

    LOG_I(gFocDebugTag, "vec: %lu vectors, invPark + svpwm", (uint32_t)(sizeof(gFocDebugVectors) / sizeof(gFocDebugVectors[0])));
    for (lIndex = 0U; lIndex < (uint32_t)(sizeof(gFocDebugVectors) / sizeof(gFocDebugVectors[0])); lIndex++) {
        const stFocDebugVector *lVec = &gFocDebugVectors[lIndex];

        if ((focMathInvPark(lVec->ud, lVec->uq, lVec->theta, &lAlphaBeta) != FOCMATH_OK) ||
            (focMathSvpwm(lAlphaBeta.alpha, lAlphaBeta.beta, lVec->vdc, &lDuty) != FOCMATH_OK)) {
            LOG_E(gFocDebugTag, "v%lu rejected by focmath", lIndex);
            return CONSOLE_STATUS_ERROR;
        }
        /* Keep the RTT up buffer from overflowing: it drops whole lines when full */
        (void)consoleDrain(FOCDEBUG_DRAIN_PENDING_BYTE, FOCDEBUG_DRAIN_TIMEOUT_MS);
        LOG_I(gFocDebugTag, "v%lu in %08lx %08lx %08lx %08lx", lIndex, focDebugFloatBits(lVec->theta),
              focDebugFloatBits(lVec->ud), focDebugFloatBits(lVec->uq), focDebugFloatBits(lVec->vdc));
        LOG_I(gFocDebugTag, "v%lu out %08lx %08lx %08lx (%lu %lu %lu ppm)", lIndex,
              focDebugFloatBits(lDuty.a), focDebugFloatBits(lDuty.b), focDebugFloatBits(lDuty.c),
              (uint32_t)(lDuty.a * FOCDEBUG_PPM_SCALE + 0.5f), (uint32_t)(lDuty.b * FOCDEBUG_PPM_SCALE + 0.5f),
              (uint32_t)(lDuty.c * FOCDEBUG_PPM_SCALE + 0.5f));
    }
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : Fast loop body, once per TIM6 period (50 us).
* @param  : None
* @return : None
* @note   : TIM6 interrupt, priority 1. The order follows a real current loop:
*             measure i, apply the new u, then let the plant evolve.
**/
static void focDebugFastTick(void) {
    uint32_t lStart = bspTickGetCycles();
    stFocMathAlphaBeta lAlphaBeta;
    stFocMathAbc lDuty;
    float lValues[FOCDEBUG_SCOPE_CHANNELS];
    float lTheta;
    uint32_t lChannel;
    uint32_t lCycles;

    lTheta = gFocDebugScope.theta + gFocDebugThetaStep;
    if (lTheta >= FOCDEBUG_TWO_PI) {
        lTheta -= FOCDEBUG_TWO_PI;
    }
    (void)focMathInvPark(FOCDEBUG_SCOPE_UD_V, FOCDEBUG_SCOPE_UQ_V, lTheta, &lAlphaBeta);
    (void)focMathSvpwm(lAlphaBeta.alpha, lAlphaBeta.beta, FOCDEBUG_SCOPE_VDC_V, &lDuty);
    gFocDebugScope.theta = lTheta;
    gFocDebugScope.da = lDuty.a;
    gFocDebugScope.db = lDuty.b;
    gFocDebugScope.dc = lDuty.c;
    gFocDebugScope.count++;

    lValues[FOCDEBUG_CH_I] = gFocDebugI;
    if ((gFocDebugStepRequest != 0U) && (scopeCaptureIsReady() != 0U)) {
        gFocDebugU = (gFocDebugU > 0.0f) ? 0.0f : FOCDEBUG_STEP_V;
        (void)scopeCaptureTrigger();
        gFocDebugStepRequest = 0U;
    }
    lValues[FOCDEBUG_CH_U] = gFocDebugU;
    lValues[FOCDEBUG_CH_THETA] = lTheta;
    lValues[FOCDEBUG_CH_DA] = lDuty.a;
    lValues[FOCDEBUG_CH_DB] = lDuty.b;
    lValues[FOCDEBUG_CH_DC] = lDuty.c;
    gFocDebugI += gFocDebugRlAlpha * ((gFocDebugU / FOCDEBUG_RL_R_OHM) - gFocDebugI);

    scopeCaptureSample(lValues);

    for (lChannel = 0U; lChannel < FOCDEBUG_SCOPE_CHANNELS; lChannel++) {
        gFocDebugSum[lChannel] += lValues[lChannel];
    }
    gFocDebugSumCount++;
    if (gFocDebugSumCount >= FOCDEBUG_STREAM_DECIMATION) {
        for (lChannel = 0U; lChannel < FOCDEBUG_SCOPE_CHANNELS; lChannel++) {
            lValues[lChannel] = gFocDebugSum[lChannel] / (float)FOCDEBUG_STREAM_DECIMATION;
            gFocDebugSum[lChannel] = 0.0f;
        }
        /* An angle cannot be averaged across its 2pi wrap: send the latest one */
        lValues[FOCDEBUG_CH_THETA] = lTheta;
        gFocDebugSumCount = 0U;
        if (gFocDebugStreamOn != 0U) {
            (void)scopeQueuePush(lValues);
        }
    }

    lCycles = (uint32_t)(bspTickGetCycles() - lStart);
    gFocDebugFastCycSum += lCycles;
    gFocDebugFastRuns++;
    if (lCycles > gFocDebugFastCycMax) {
        gFocDebugFastCycMax = lCycles;
    }
}

/**
* @brief  : Print a cycle count as microseconds with two decimals.
* @param  : cycles Core cycles.
* @param  : whole  Whole microseconds.
* @param  : frac   Hundredths of a microsecond.
* @return : None
**/
static void focDebugCyclesToUs(uint32_t cycles, uint32_t *whole, uint32_t *frac) {
    uint32_t lCyclesPerUs = SystemCoreClock / FOCDEBUG_HZ_PER_MHZ;
    uint32_t lHundredths = (lCyclesPerUs != 0U) ? ((cycles * FOCDEBUG_US_FRAC_SCALE) / lCyclesPerUs) : 0U;

    *whole = lHundredths / FOCDEBUG_US_FRAC_SCALE;
    *frac = lHundredths % FOCDEBUG_US_FRAC_SCALE;
}

/**
* @brief  : "foc scope": stream state, link counters and fast-loop load.
* @param  : None
* @return : CONSOLE_STATUS_OK
**/
static int8_t focDebugScopeStatus(void) {
    uint32_t lRuns;
    uint32_t lSum;
    uint32_t lMax;
    uint32_t lAvgUs;
    uint32_t lAvgFrac;
    uint32_t lMaxUs;
    uint32_t lMaxFrac;

    /* Snapshot and restart the fast-loop statistics together */
    __disable_irq();
    lRuns = gFocDebugFastRuns;
    lSum = gFocDebugFastCycSum;
    lMax = gFocDebugFastCycMax;
    gFocDebugFastRuns = 0U;
    gFocDebugFastCycSum = 0U;
    gFocDebugFastCycMax = 0U;
    __enable_irq();

    focDebugCyclesToUs((lRuns != 0U) ? (lSum / lRuns) : 0U, &lAvgUs, &lAvgFrac);
    focDebugCyclesToUs(lMax, &lMaxUs, &lMaxFrac);
    if (FOCDEBUG_FAST_LOOP_ENABLE != 0U) {
        LOG_I(gFocDebugTag, "scope %s, %lu Hz fast loop avg %lu.%02lu us max %lu.%02lu us over %lu runs",
              (gFocDebugStreamOn != 0U) ? "on" : "off", (uint32_t)FOCDEBUG_FAST_RATE_HZ,
              lAvgUs, lAvgFrac, lMaxUs, lMaxFrac, lRuns);
    } else {
        LOG_I(gFocDebugTag, "scope: fast loop off, the current loop owns the stream and capture");
    }
    LOG_I(gFocDebugTag, "frames dropped %lu, queue overflow %lu, link free %lu byte",
          scopeGetDropCount(), scopeGetQueueOverflowCount(), scopeGetFreeBytes());
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "foc step": arm a capture and toggle the RL voltage once it is filled.
* @param  : None
* @return : CONSOLE_STATUS_OK, or CONSOLE_STATUS_ERROR if a capture is still running.
**/
static int8_t focDebugStep(void) {
    stScopeCaptureInfo lInfo;
    uint16_t lPre;
    int8_t lRet;

    scopeCaptureGetInfo(&lInfo);
    lPre = (uint16_t)(((uint32_t)lInfo.samples * FOCDEBUG_CAPTURE_PRE_PERCENT) / FOCDEBUG_PERCENT);
    lRet = scopeCaptureArm(lPre);
    if (lRet != SCOPE_OK) {
        LOG_W(gFocDebugTag, "step refused: capture busy or not ready (%d)", lRet);
        return CONSOLE_STATUS_ERROR;
    }
    gFocDebugStepRequest = 1U;
    LOG_I(gFocDebugTag, "step: capture %u armed, %u samples, step at %u, u -> %s V",
          lInfo.id + 1U, lInfo.samples, lPre, (gFocDebugU > 0.0f) ? "0" : "1");
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "foc cap": capture counters.
* @param  : None
* @return : CONSOLE_STATUS_OK
**/
static int8_t focDebugCapStatus(void) {
    stScopeCaptureInfo lInfo;

    scopeCaptureGetInfo(&lInfo);
    LOG_I(gFocDebugTag, "cap: state %d, id %u, %u samples, uploads %lu, aborts %lu, last %lu ms %lu byte",
          (int)scopeCaptureGetState(), lInfo.id, lInfo.samples,
          lInfo.uploads, lInfo.aborts, lInfo.lastUploadMs, lInfo.lastUploadBytes);
    return CONSOLE_STATUS_OK;
}

/**
* @brief  : "foc bench | cordic | vec | scope [on|off] | flood on|off | step | cap".
* @param  : arguments Sub-command.
* @return : Sub-command status, CONSOLE_STATUS_INVALID_ARGUMENT for anything else.
**/
static int8_t focDebugConsoleFoc(const char *arguments) {
    if (strcmp(arguments, "bench") == 0) {
        return focDebugBench();
    }
    if (strcmp(arguments, "cordic") == 0) {
        return focDebugCordic();
    }
    if (strcmp(arguments, "vec") == 0) {
        return focDebugVec();
    }
    if (strcmp(arguments, "cap") == 0) {
        return focDebugCapStatus();
    }
    if ((FOCDEBUG_FAST_LOOP_ENABLE == 0U) &&
        ((strcmp(arguments, "step") == 0) || (strncmp(arguments, "flood", strlen("flood")) == 0) ||
         (strcmp(arguments, "scope on") == 0) || (strcmp(arguments, "scope off") == 0))) {
        LOG_W(gFocDebugTag, "fast loop off (FOCDEBUG_FAST_LOOP_ENABLE = 0): the current loop owns the scope");
        return CONSOLE_STATUS_ERROR;
    }
    if (strcmp(arguments, "step") == 0) {
        return focDebugStep();
    }
    if ((strcmp(arguments, "flood on") == 0) || (strcmp(arguments, "flood off") == 0)) {
        if (gFocDebugFloodOn != 0U) {
            LOG_I(gFocDebugTag, "flood: %lu frames of %lu byte in %lu ms", gFocDebugFloodFrames,
                  (uint32_t)(SCOPE_HEADER_BYTES + SCOPE_SEQ_BYTES + (FOCDEBUG_SCOPE_CHANNELS * SCOPE_VALUE_BYTES) +
                             SCOPE_CRC_BYTES),
                  (uint32_t)(bspTickGetMs() - gFocDebugFloodStartMs));
        }
        gFocDebugFloodOn = (strcmp(arguments, "flood on") == 0) ? 1U : 0U;
        gFocDebugStreamOn = (gFocDebugFloodOn != 0U) ? 0U : 1U;
        gFocDebugFloodFrames = 0U;
        gFocDebugFloodStartMs = bspTickGetMs();
        LOG_I(gFocDebugTag, "flood %s, stream %s", (gFocDebugFloodOn != 0U) ? "on" : "off",
              (gFocDebugStreamOn != 0U) ? "on" : "off");
        return CONSOLE_STATUS_OK;
    }
    if (strcmp(arguments, "scope on") == 0) {
        gFocDebugStreamOn = 1U;
    } else if (strcmp(arguments, "scope off") == 0) {
        gFocDebugStreamOn = 0U;
    } else if (strcmp(arguments, "scope") != 0) {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }
    return focDebugScopeStatus();
}

static const stConsoleCommand gFocDebugConsoleCommand = {
    "foc", "FOC debug: bench | cordic | vec | scope [on|off] | flood on|off | step | cap", focDebugConsoleFoc
};

/**
* @brief  : Register the "foc" console command.
* @param  : None
* @return : FOCDEBUG_OK, or the console status on failure.
**/
static int8_t focDebugRegister(void) {
#if CONSOLE_ENABLE
    return consoleRegisterCommand(&gFocDebugConsoleCommand);
#else
    return FOCDEBUG_OK;
#endif
}

/**
* @brief  : Register "foc"; with the fast loop enabled, also configure the scope and start TIM6.
* @param  : None
* @return : FOCDEBUG_OK, or the scope / timer / console status on failure.
* @note   : Main-loop context, once at boot, after scopeInit().
**/
int8_t focDebugInit(void) {
    float lPeriodS;
    uint32_t lPeriodUs;
    int8_t lRet;

    if (FOCDEBUG_FAST_LOOP_ENABLE == 0U) {
        /* TIM6 off, scope not configured here: the current loop owns it */
        gFocDebugStreamOn = 0U;
        return focDebugRegister();
    }
    lRet = bspFastTickInit(FOCDEBUG_FAST_RATE_HZ, focDebugFastTick);
    if (lRet != BSPFASTTICK_OK) {
        return lRet;
    }
    lPeriodUs = bspFastTickGetPeriodNs() / FOCDEBUG_NS_PER_US;
    lPeriodS = (float)bspFastTickGetPeriodNs() / FOCDEBUG_NS_PER_S;
    gFocDebugThetaStep = FOCDEBUG_TWO_PI * FOCDEBUG_SCOPE_FREQ_HZ * lPeriodS;
    gFocDebugRlAlpha = 1.0f - expf(-(lPeriodS * FOCDEBUG_RL_R_OHM) / FOCDEBUG_RL_L_H);

    lRet = scopeConfig(FOCDEBUG_SCOPE_NAMES, (uint8_t)FOCDEBUG_SCOPE_CHANNELS, lPeriodUs * FOCDEBUG_STREAM_DECIMATION);
    if (lRet != SCOPE_OK) {
        return lRet;
    }
    lRet = scopeCaptureConfig(FOCDEBUG_SCOPE_NAMES, (uint8_t)FOCDEBUG_SCOPE_CHANNELS, lPeriodUs, gFocDebugCaptureScales);
    if (lRet != SCOPE_OK) {
        return lRet;
    }
    bspFastTickStart();
    return focDebugRegister();
}

/**
* @brief  : Send queued samples, upload captures, fill the link in flood mode.
* @param  : nowMs Current time (ms).
* @return : None
* @note   : Main-loop context, every few ms (comm task). Runs the scope whoever
*           produces the samples; flood is only possible with the fast loop enabled.
**/
void focDebugRun(uint32_t nowMs) {
    stScopeCaptureInfo lInfo;
    float lValues[FOCDEBUG_SCOPE_CHANNELS] = {0.0f};
    uint32_t lFrameBytes = SCOPE_HEADER_BYTES + SCOPE_SEQ_BYTES + (FOCDEBUG_SCOPE_CHANNELS * SCOPE_VALUE_BYTES) +
                           SCOPE_CRC_BYTES;

    scopeRun(nowMs);

    if (gFocDebugFloodOn != 0U) {
        lValues[FOCDEBUG_CH_U] = (float)(nowMs - gFocDebugFloodStartMs);
        /* Room for two frames: scopeSend() may put a META in front of the DATA */
        while (scopeGetFreeBytes() >= (FOCDEBUG_FLOOD_FRAMES_FREE * lFrameBytes)) {
            if (scopeSend(lValues, (uint8_t)FOCDEBUG_SCOPE_CHANNELS) != SCOPE_OK) {
                break;
            }
            gFocDebugFloodFrames++;
        }
    }

    scopeCaptureGetInfo(&lInfo);
    if (lInfo.uploads != gFocDebugLastUploads) {
        gFocDebugLastUploads = lInfo.uploads;
        LOG_I(gFocDebugTag, "cap %u uploaded: %lu ms, %lu byte", lInfo.id, lInfo.lastUploadMs, lInfo.lastUploadBytes);
    }
}

/**************************End of file********************************/
