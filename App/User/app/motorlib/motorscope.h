/************************************************************************************
* @file     : motorscope.h
* @brief    : Scope stream and capture fed from the ADC JEOS handler.
* @details  : 1 kHz stream (20-beat averages) and the always-armed 20 kHz capture
*             of ia, ib, theta, theta_e, id, iq, ud, uq. Inactive while the focdebug
*             fast loop owns the scope (FOCDEBUG_FAST_LOOP_ENABLE = 1).
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORSCOPE_H
#define MOTORSCOPE_H

#include <stdint.h>

#include "motorctrl.h"

#define MOTORSCOPE_OK                 1
#define MOTORSCOPE_ERR_BUSY           (-14)     /* Request pending, capturing or uploading */
#define MOTORSCOPE_ERR_OFF            (-15)     /* Scope not configured or arm failed */

/* Channels in wire order. */
#define MOTORSCOPE_NAMES              "ia,ib,theta,theta_e,id,iq,ud,uq"
#define MOTORSCOPE_CHANNELS           8U        /* Capture: 768 samples = 38.4 ms */
#define MOTORSCOPE_CH_IA              0U
#define MOTORSCOPE_CH_IB              1U
#define MOTORSCOPE_CH_THETA           2U        /* Command angle */
#define MOTORSCOPE_CH_THETA_E         3U        /* Sensor angle, 0 while invalid */
#define MOTORSCOPE_CH_ID              4U        /* Frame: see motorCtrlMeasureDq() */
#define MOTORSCOPE_CH_IQ              5U
#define MOTORSCOPE_CH_UD              6U        /* Command voltage, in the frame of theta */
#define MOTORSCOPE_CH_UQ              7U
#define MOTORSCOPE_SCALE_A            0.001f    /* A/count */
#define MOTORSCOPE_SCALE_V            0.001f    /* V/count */
#define MOTORSCOPE_SCALE_RAD          0.0002f   /* rad/count */
#define MOTORSCOPE_STREAM_DECIMATION  20U       /* JEOS samples per 1 ms frame */
#define MOTORSCOPE_CAPTURE_PRE        204U      /* 10.2 ms before the trigger */
#define MOTORSCOPE_HZ_PER_MHZ         1000000U

#ifdef __cplusplus
extern "C" {
#endif

/* Main loop only. */
void motorScopeInit(void);
void motorScopeArm(void);
void motorScopeCancel(void);            /* ADC stopped */
void motorScopeRestartStream(void);     /* IRQs masked */
int8_t motorScopeRequestCapture(void);
/* JEOS only. */
void motorScopeSample(const stMotorCtrlSample *sample);
int8_t motorScopeTriggerNow(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORSCOPE_H */
/**************************End of file********************************/
