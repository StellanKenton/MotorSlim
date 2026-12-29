/************************************************************************************
* @file     : motorscope.h
* @brief    : Scope stream and capture fed from the ADC JEOS handler.
* @details  : 1 kHz stream (20-beat averages) and the always-armed 20 kHz capture
*             of ia, ib, theta, theta_e, id, iq, ud, uq. The stream can carry the raw
*             AS5600 angle and its age instead of ia and ib. Inactive while the focdebug
*             fast loop owns the scope (FOCDEBUG_FAST_LOOP_ENABLE = 1).
* @author   : Stellan
* @date     : 2026-12-18
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef MOTORSCOPE_H
#define MOTORSCOPE_H

#include <stdbool.h>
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
/* Raw-angle stream: the frame is taken at JEOS entry of its last beat, so the angle was
   read at (frame number x 1 ms - age_us). The capture keeps ia, ib and theta. */
#define MOTORSCOPE_RAW_NAMES          "raw,age_us,vbus,theta_e,id,iq,ud,uq"
#define MOTORSCOPE_CH_RAW             MOTORSCOPE_CH_IA      /* RAW ANGLE, 0 to 4095 */
#define MOTORSCOPE_CH_AGE             MOTORSCOPE_CH_IB      /* From the start of the read to JEOS entry */
#define MOTORSCOPE_CH_VBUS            MOTORSCOPE_CH_THETA   /* Mean bus voltage in V */
#define MOTORSCOPE_RAW_OFFLINE        (-1.0f)               /* No sample; the age is then 0 */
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
int8_t motorScopeSetRawAngle(bool enable);      /* ADC stopped */
/* JEOS only. */
void motorScopeSample(const stMotorCtrlSample *sample, uint32_t now);
int8_t motorScopeTriggerNow(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTORSCOPE_H */
/**************************End of file********************************/
