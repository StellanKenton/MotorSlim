/************************************************************************************
* @file     : focspeed.h
* @brief    : Speed ramp and speed controller of the FOC speed loop.
* @details  : Ported from foclearn sim/speed_loop.py, one call per new angle (1 ms).
*             All speeds are mechanical and in rad/s, positive when a positive iq
*             accelerates the rotor; the caller converts rpm and the encoder
*             direction. Pure computation, no logging, no global state and no chip
*             header, so the same file is also built on the PC for SIL. An instance
*             has a single owner: once the loop runs, only one context may touch it.
* @author   : Stellan
* @date     : 2026-12-29
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef FOCSPEED_H
#define FOCSPEED_H

#include <stdint.h>

#include "focpi.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOCSPEED_OK                     1
#define FOCSPEED_ERR_NULL               (-1)    /* NULL pointer */
#define FOCSPEED_ERR_PARAM              (-2)    /* NaN or infinite speed, limit below 0 or NaN */

/* The target may jump, the command walks there. The owner sets maxStep. */
typedef struct {
    float value;        /* Present command (rad/s) */
    float maxStep;      /* Largest change in one call (rad/s): acceleration times period */
} stFocRamp;

/* The owner sets maxStep, the gains and iqMax, then calls focSpeedStart(). */
typedef struct {
    stFocRamp ramp;
    stFocPi pi;         /* kp in A/(rad/s), kiTs in A/(rad/s) per call, integral in A */
    float accelGain;    /* J / (Kt * period): A per rad/s the command moves in one call */
    float iqMax;        /* Limit of the iq reference (A) */
} stFocSpeed;

int8_t focRampStart(stFocRamp *ramp, float value);
int8_t focRampStep(stFocRamp *ramp, float target, float *out);
int8_t focSpeedStart(stFocSpeed *speed, float meas);
int8_t focSpeedStep(stFocSpeed *speed, float target, float meas, float *iqRef);

#ifdef __cplusplus
}
#endif

#endif /* FOCSPEED_H */
/**************************End of file********************************/
