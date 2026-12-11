/************************************************************************************
* @file     : focdebug.c
* @brief    : focmath console commands and Ozone scope variable.
* @details  : See focdebug.h. The scope generator runs from the system task; the
*             console handlers run in the background task. Main-loop context only.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#include "focdebug.h"

#include <math.h>
#include <string.h>

#include "stm32g4xx.h"

#include "bsptick.h"
#include "console.h"
#include "focmath.h"
#include "log.h"
#include "scope.h"

static const char *const gFocDebugTag = "foc";

stFocDebugScope gFocDebugScope = {0U, 0.0f, 0.5f, 0.5f, 0.5f};
static uint8_t gFocDebugScopeOn = 1U;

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
* @brief  : "foc bench | vec | scope [on|off]".
* @param  : arguments Sub-command.
* @return : Sub-command status, CONSOLE_STATUS_INVALID_ARGUMENT for anything else.
**/
static int8_t focDebugConsoleFoc(const char *arguments) {
    if (strcmp(arguments, "bench") == 0) {
        return focDebugBench();
    }
    if (strcmp(arguments, "vec") == 0) {
        return focDebugVec();
    }
    if (strcmp(arguments, "scope on") == 0) {
        gFocDebugScopeOn = 1U;
    } else if (strcmp(arguments, "scope off") == 0) {
        gFocDebugScopeOn = 0U;
    } else if (strcmp(arguments, "scope") != 0) {
        return CONSOLE_STATUS_INVALID_ARGUMENT;
    }
    LOG_I(gFocDebugTag, "scope %s, count %lu, host frames dropped %lu", (gFocDebugScopeOn != 0U) ? "on" : "off",
          gFocDebugScope.count, scopeGetDropCount());
    return CONSOLE_STATUS_OK;
}

static const stConsoleCommand gFocDebugConsoleCommand = {
    "foc", "FOC math: 'foc bench' timing, 'foc vec' test vectors, 'foc scope [on|off]'", focDebugConsoleFoc
};

/**
* @brief  : Set up the host scope channels and register the foc console command.
* @param  : scopePeriodMs Period of focDebugScopeRun() calls (ms).
* @return : FOCDEBUG_OK, or the scope / console status on failure.
* @note   : Main-loop context, once at boot, after scopeInit().
**/
int8_t focDebugInit(uint32_t scopePeriodMs) {
    int8_t lRet = scopeConfig(FOCDEBUG_SCOPE_NAMES, (uint8_t)FOCDEBUG_SCOPE_CHANNELS, scopePeriodMs * FOCDEBUG_US_PER_MS);

    if (lRet != SCOPE_OK) {
        return lRet;
    }
#if CONSOLE_ENABLE
    return consoleRegisterCommand(&gFocDebugConsoleCommand);
#else
    return FOCDEBUG_OK;
#endif
}

/**
* @brief  : Advance the scope voltage vector, recompute its duties and stream them.
* @param  : periodMs Time since the previous call (ms).
* @return : None
* @note   : Main-loop context. Does nothing while the scope is off.
**/
void focDebugScopeRun(uint32_t periodMs) {
    stFocMathAlphaBeta lAlphaBeta;
    stFocMathAbc lDuty;
    float lValues[FOCDEBUG_SCOPE_CHANNELS];
    float lTheta;

    if (gFocDebugScopeOn == 0U) {
        return;
    }
    lTheta = gFocDebugScope.theta + (FOCDEBUG_TWO_PI * FOCDEBUG_SCOPE_FREQ_HZ * (float)periodMs) / FOCDEBUG_MS_PER_S;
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

    lValues[0] = lTheta;
    lValues[1] = lDuty.a;
    lValues[2] = lDuty.b;
    lValues[3] = lDuty.c;
    /* A dropped frame is counted by the scope module and shows up as a seq gap on the host */
    (void)scopeSend(lValues, (uint8_t)FOCDEBUG_SCOPE_CHANNELS);
}

/**************************End of file********************************/
