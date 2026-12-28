/************************************************************************************
* @file     : focpi.h
* @brief    : Current PI for the FOC current loop, single axis and d/q pair.
* @details  : One instance per axis (d and q), one call per 50 us control beat.
*             focPiStep() is ported from foclearn sim/current_pi.py; focPiDqStep()
*             runs both axes under one voltage limit. Pure computation, no logging,
*             no global state and no chip header, so the same file is also built on
*             the PC for SIL. An instance has a single owner: once the loop runs,
*             only the control interrupt may touch it.
* @author   : Stellan
* @date     : 2026-12-28
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef FOCPI_H
#define FOCPI_H

#include <stdint.h>

#include "focmath.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOCPI_OK                        1
#define FOCPI_ERR_NULL                  (-1)    /* NULL pointer */
#define FOCPI_ERR_PARAM                 (-2)    /* limit below 0 or NaN */

/* One current axis. The owner sets kp and kiTs, then calls focPiReset(). */
typedef struct {
    float kp;           /* Proportional gain (V/A) */
    float kiTs;         /* Integral gain times the control period (V/A per beat) */
    float integral;     /* Integrator (V) */
} stFocPi;

/* Both current axes. Set the gains of each axis, then call focPiDqReset(). */
typedef struct {
    stFocPi d;
    stFocPi q;
} stFocPiDq;

int8_t focPiReset(stFocPi *pi);
int8_t focPiStep(stFocPi *pi, float ref, float meas, float feedForward, float limit, float *out);
int8_t focPiDqReset(stFocPiDq *pi);
int8_t focPiDqStep(stFocPiDq *pi, const stFocMathDq *ref, const stFocMathDq *meas, const stFocMathDq *feedForward, float limit, stFocMathDq *out);
int8_t focPiDqFeedForward(float omegaE, const stFocMathDq *current, float ls, float flux, stFocMathDq *out);

#ifdef __cplusplus
}
#endif

#endif /* FOCPI_H */
/**************************End of file********************************/
