/************************************************************************************
* @file     : focdebug.h
* @brief    : focmath console commands and the host data-path test signal.
* @details  : "foc bench" times sinf + cosf and invPark + svpwm with the DWT cycle
*             counter; "foc vec" runs a fixed vector table and prints inputs and
*             duties as raw float bits for comparison with foclearn sim/focmath.py.
*             A 20 kHz fast loop (TIM6, standing in for the current loop) turns a
*             50 Hz open-loop voltage vector and an RL model of one motor phase;
*             it streams 1 kHz averages ("foc scope on|off") and fills the 20 kHz
*             capture that "foc step" triggers with a voltage step on the RL
*             model. "foc flood on|off" fills the scope link to measure its
*             throughput. Console and upload run in the main loop.
*             The fast loop owns the scope only with FOCDEBUG_FAST_LOOP_ENABLE = 1.
*             By default (0) TIM6 stays off and the scope is left to the current
*             loop (motorctrl, S1 step 7); "bench", "vec", "cap" and "scope" (link
*             counters) still work, "step", "flood" and "scope on|off" are refused.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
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
/* "foc cordic": angles from -2 pi to 2 pi, error printed in 1e-9 */
#define FOCDEBUG_CORDIC_POINTS          4096U
#define FOCDEBUG_NANO                   1.0e9f
#define FOCDEBUG_HZ_PER_MHZ             1000000U
#define FOCDEBUG_US_FRAC_SCALE          100U    /* Report us with two decimals */

/* Duty printed in parts per million next to the raw bits */
#define FOCDEBUG_PPM_SCALE              1000000.0f

/* "foc vec" output: wait until the RTT up buffer has room before each vector */
#define FOCDEBUG_DRAIN_PENDING_BYTE     256U
#define FOCDEBUG_DRAIN_TIMEOUT_MS       50U

/* 1: TIM6 fast loop runs and owns the scope stream and capture (test signal).
   0: TIM6 stays off; the current-loop interrupt owns the scope. The scope allows
   one producer for the stream and one for the capture, so only one of the two. */
#define FOCDEBUG_FAST_LOOP_ENABLE       0U

/* Fast loop: TIM6 at FOCDEBUG_FAST_RATE_HZ stands in for the current-loop interrupt */
#define FOCDEBUG_FAST_RATE_HZ           20000U
#define FOCDEBUG_STREAM_DECIMATION      20U     /* stream = fast loop / 20 = 1 kHz, averaged */
#define FOCDEBUG_SCOPE_FREQ_HZ          50.0f   /* Electrical frequency of the test vector */
#define FOCDEBUG_SCOPE_UD_V             0.0f
#define FOCDEBUG_SCOPE_UQ_V             6.0f
#define FOCDEBUG_SCOPE_VDC_V            12.0f
#define FOCDEBUG_TWO_PI                 6.28318531f
#define FOCDEBUG_NS_PER_US              1000U
#define FOCDEBUG_NS_PER_S               1.0e9f

/* RL model of one 2804 phase (Shared/Docum/hardware.md section 8), driven by "foc step" */
#define FOCDEBUG_RL_R_OHM               2.55f
#define FOCDEBUG_RL_L_H                 0.0009f
#define FOCDEBUG_STEP_V                 1.0f    /* "foc step" toggles u between 0 V and this */
#define FOCDEBUG_CAPTURE_PRE_PERCENT    20U     /* Part of a capture before the step */
#define FOCDEBUG_PERCENT                100U
#define FOCDEBUG_FLOOD_FRAMES_FREE      2U      /* "foc flood" writes only while two frames fit */

/* Host scope channels, the same for the stream and the capture */
#define FOCDEBUG_SCOPE_NAMES            "u,i,theta,da,db,dc"
#define FOCDEBUG_SCOPE_CHANNELS         6U
#define FOCDEBUG_CH_U                   0U
#define FOCDEBUG_CH_I                   1U
#define FOCDEBUG_CH_THETA               2U
#define FOCDEBUG_CH_DA                  3U
#define FOCDEBUG_CH_DB                  4U
#define FOCDEBUG_CH_DC                  5U
/* Capture int16 steps: 1 mV, 0.1 mA, 0.2 mrad, 1/20000 duty */
#define FOCDEBUG_SCALE_U                0.001f
#define FOCDEBUG_SCALE_I                0.0001f
#define FOCDEBUG_SCALE_THETA            0.0002f
#define FOCDEBUG_SCALE_DUTY             0.00005f

/* Fixed input of one "foc vec" case */
typedef struct {
    float theta;    /* Electrical angle (rad) */
    float ud;       /* d-axis voltage (V) */
    float uq;       /* q-axis voltage (V) */
    float vdc;      /* DC bus voltage (V) */
} stFocDebugVector;

/* One bench case: run the measured code once at angle theta, return elapsed cycles */
typedef uint32_t (*pfFocDebugBench)(float theta);

/* Live values for the Ozone Data Sampling window, updated by the fast loop */
typedef struct {
    uint32_t count;     /* Updates since boot */
    float theta;        /* Electrical angle (rad), 0..2pi */
    float da;           /* Phase A duty, 0..1 */
    float db;           /* Phase B duty, 0..1 */
    float dc;           /* Phase C duty, 0..1 */
} stFocDebugScope;

/* Global so that Ozone can find it by name */
extern stFocDebugScope gFocDebugScope;

int8_t focDebugInit(void);
void focDebugRun(uint32_t nowMs);

#ifdef __cplusplus
}
#endif

#endif /* FOCDEBUG_H */
/**************************End of file********************************/
