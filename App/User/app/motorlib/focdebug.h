/************************************************************************************
* @file     : focdebug.h
* @brief    : focmath console commands and Ozone scope variable.
* @details  : "foc bench" times sinf + cosf and invPark + svpwm with the DWT cycle
*             counter; "foc vec" runs a fixed vector table and prints inputs and
*             duties as raw float bits for comparison with foclearn sim/focmath.py;
*             "foc scope [on|off]" turns the gFocDebugScope saddle-wave generator
*             on or off; every update is also streamed to the host scope as
*             channels theta, da, db, dc. Main-loop context only.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 ResMed. All rights reserved.
***********************************************************************************/
#ifndef FOCDEBUG_H
#define FOCDEBUG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOCDEBUG_OK                     1

/* Repetitions per bench case; the minimum is reported to filter out interrupts */
#define FOCDEBUG_BENCH_RUNS             100U
#define FOCDEBUG_HZ_PER_MHZ             1000000U
#define FOCDEBUG_US_FRAC_SCALE          100U    /* Report us with two decimals */

/* Duty printed in parts per million next to the raw bits */
#define FOCDEBUG_PPM_SCALE              1000000.0f

/* "foc vec" output: wait until the RTT up buffer has room before each vector */
#define FOCDEBUG_DRAIN_PENDING_BYTE     256U
#define FOCDEBUG_DRAIN_TIMEOUT_MS       50U

/* Scope: open-loop voltage vector rotating at FOCDEBUG_SCOPE_FREQ_HZ electrical */
#define FOCDEBUG_SCOPE_FREQ_HZ          1.0f
#define FOCDEBUG_SCOPE_UD_V             0.0f
#define FOCDEBUG_SCOPE_UQ_V             6.0f
#define FOCDEBUG_SCOPE_VDC_V            12.0f
#define FOCDEBUG_TWO_PI                 6.28318531f
#define FOCDEBUG_MS_PER_S               1000.0f
#define FOCDEBUG_US_PER_MS              1000U

/* Host scope channels, in the order focDebugScopeRun() sends them */
#define FOCDEBUG_SCOPE_NAMES            "theta,da,db,dc"
#define FOCDEBUG_SCOPE_CHANNELS         4U

/* Fixed input of one "foc vec" case */
typedef struct {
    float theta;    /* Electrical angle (rad) */
    float ud;       /* d-axis voltage (V) */
    float uq;       /* q-axis voltage (V) */
    float vdc;      /* DC bus voltage (V) */
} stFocDebugVector;

/* One bench case: run the measured code once at angle theta, return elapsed cycles */
typedef uint32_t (*pfFocDebugBench)(float theta);

/* Live values for the Ozone Data Sampling window */
typedef struct {
    uint32_t count;     /* Updates since boot */
    float theta;        /* Electrical angle (rad), 0..2pi */
    float da;           /* Phase A duty, 0..1 */
    float db;           /* Phase B duty, 0..1 */
    float dc;           /* Phase C duty, 0..1 */
} stFocDebugScope;

/* Global so that Ozone can find it by name */
extern stFocDebugScope gFocDebugScope;

int8_t focDebugInit(uint32_t scopePeriodMs);
void focDebugScopeRun(uint32_t periodMs);

#ifdef __cplusplus
}
#endif

#endif /* FOCDEBUG_H */
/**************************End of file********************************/
