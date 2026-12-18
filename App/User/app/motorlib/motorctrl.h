/************************************************************************************
* @file     : motorctrl.h
* @brief    : Motor control core.
* @details  : Phase current sampling handler and the control loop that runs in
*             the ADC JEOS interrupt (S1 step 3 onwards).
* @author   : Stellan
* @date     : 2026-12-16
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORCTRL_H
#define MOTORCTRL_H

#include <stdbool.h>

#include "bspadc.h"
#include "focmath.h"

#define MOTORCTRL_PHASE_COUNT         3U        /* U, V, W */
#define MOTORCTRL_STATS_SAMPLE_COUNT  1024U     /* Samples for offset and noise, 51.2 ms at 20 kHz */

#define MOTORCTRL_STATS_LOG_SCALE     1000U     /* Log mean and std with 3 decimals */
#define MOTORCTRL_STATS_CHANNEL_COUNT (MOTORCTRL_PHASE_COUNT + 1U)   /* U, V, W, VBUS */
#define MOTORCTRL_STATS_VBUS         MOTORCTRL_PHASE_COUNT          /* Index of VBUS in the statistics */
/* vbus = adc x VDDA / 4096 x 26 (R45 75k / R46 3k, Shared/Docum/hardware.md 4.2);
   VDDA is measured from VREFINT by bspAdcInit() */
#define MOTORCTRL_ADC_FULL_SCALE     4096.0f
#define MOTORCTRL_MV_PER_V           1000UL
#define MOTORCTRL_MA_PER_A           1000UL
#define MOTORCTRL_SHUNT_OHM          0.005f
#define MOTORCTRL_CURRENT_GAIN       7.333f
#define MOTORCTRL_VBUS_DIVIDER       26.0f
#define MOTORCTRL_HZ_PER_MHZ         1000000U
#define MOTORCTRL_US_FRAC_SCALE      100U       /* Print times in us with 2 decimals */

/* JEOS scope channels in wire order. */
#define MOTORCTRL_SCOPE_NAMES         "ia,ib,ic,vbus,theta,ud"
#define MOTORCTRL_SCOPE_CHANNELS      6U
#define MOTORCTRL_CH_IA               0U
#define MOTORCTRL_CH_IB               1U
#define MOTORCTRL_CH_IC               2U
#define MOTORCTRL_CH_VBUS             3U
#define MOTORCTRL_CH_THETA            4U
#define MOTORCTRL_CH_UD               5U
#define MOTORCTRL_SCALE_A             0.001f    /* A/count */
#define MOTORCTRL_SCALE_V             0.001f    /* V/count */
#define MOTORCTRL_SCALE_RAD           0.0002f   /* rad/count */
#define MOTORCTRL_STREAM_DECIMATION   20U       /* JEOS samples per 1 ms frame */
#define MOTORCTRL_CAPTURE_PRE         204U      /* 10.2 ms before the trigger */

#define MOTORCTRL_OK                  1
#define MOTORCTRL_ERR_STATE           (-10)     /* Not IDLE or another request pending */
#define MOTORCTRL_ERR_ADC_START       (-11)
#define MOTORCTRL_ERR_ADC_OFF         (-12)
#define MOTORCTRL_ERR_FAULT           (-13)     /* STOP cannot acknowledge a latched fault */
#define MOTORCTRL_ERR_CAPTURE_BUSY    (-14)
#define MOTORCTRL_ERR_CAPTURE_OFF     (-15)
#define MOTORCTRL_ERR_CLEAR           (-16)     /* Not in FAULT or another request pending */
#define MOTORCTRL_OC_A                1.8f
#define MOTORCTRL_UV_V                11.5f
#define MOTORCTRL_OV_V                17.0f
#define MOTORCTRL_VBUS_TICKS          20U       /* 1 ms continuously outside one limit */
#define MOTORCTRL_CHARGE_TICKS        200U      /* 10 ms with all low sides on */

#define MOTORCTRL_FAULT_OC_U          (1U << 0U)
#define MOTORCTRL_FAULT_OC_V          (1U << 1U)
#define MOTORCTRL_FAULT_OC_W          (1U << 2U)
#define MOTORCTRL_FAULT_UV            (1U << 3U)
#define MOTORCTRL_FAULT_OV            (1U << 4U)
#define MOTORCTRL_FAULT_STATE         (1U << 5U)    /* Invalid control state */
#define MOTORCTRL_FAULT_OC_MASK       (MOTORCTRL_FAULT_OC_U | MOTORCTRL_FAULT_OC_V | MOTORCTRL_FAULT_OC_W)

typedef enum {
    eMOTORCTRL_IDLE = 0,
    eMOTORCTRL_CALIB,
    eMOTORCTRL_CHARGE,
    eMOTORCTRL_RUN,
    eMOTORCTRL_FAULT
} eMotorCtrlState;

typedef enum {
    eMOTORCTRL_REQUEST_NONE = 0,
    eMOTORCTRL_REQUEST_OFFSET,
    eMOTORCTRL_REQUEST_START,
    eMOTORCTRL_REQUEST_STOP,
    eMOTORCTRL_REQUEST_CLEAR
} eMotorCtrlRequest;

/* Running sums of one channel, raw ADC counts */
typedef struct {
    uint32_t sum;           /* Sum of samples, max 1024 x 4095 */
    uint64_t sumSquares;    /* Sum of squared samples, max 1024 x 4095^2 = 1.7e10 */
} stMotorCtrlAdcStats;

/* Fixed S1 timing pattern in RUN. */
#define MOTORCTRL_TEST_DUTY_U         0.50f
#define MOTORCTRL_TEST_DUTY_V         0.25f
#define MOTORCTRL_TEST_DUTY_W         0.75f

typedef struct {
    stBspAdcRaw raw;
    stFocMathAbc current;   /* Phase U/V/W in A */
    float vbus;             /* Bus voltage in V */
    bool currentValid;      /* First JEOS after offset publication has run */
} stMotorCtrlSample;

typedef struct {
    uint32_t mask;
    stMotorCtrlSample sample;
    int8_t captureResult;
} stMotorCtrlFault;

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only. Initialize after a successful bspAdcInit(), before sampling. */
void motorCtrlInit(void);
stMotorCtrlSample motorCtrlGetSample(void);
/* Main loop only. All commands return MOTORCTRL_OK or MOTORCTRL_ERR_*.
   JEOS owns state changes, MOE and CCR while sampling. */
int8_t motorCtrlStartSampling(void);
int8_t motorCtrlStopSampling(void);
int8_t motorCtrlRequestStart(bool runAfterCalib);
int8_t motorCtrlRequestStop(void);
int8_t motorCtrlRequestClear(void);
int8_t motorCtrlRequestCapture(void);
void motorCtrlServiceCapture(void);     /* Comm task, after the upload service */
void motorCtrlRun(void);                /* Periodic service, including deferred logs */
void motorCtrlPrintState(void);
void motorCtrlPrintAdcStats(void);
void motorCtrlPrintTiming(void);        /* Handler timing since the last call (S1 step 6) */

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTRL_H */
/**************************End of file********************************/
