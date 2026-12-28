/************************************************************************************
* @file     : focpi.h
* @brief    : Single-axis current PI for the FOC current loop.
* @details  : One instance per axis (d and q), one call per 50 us control beat.
*             Ported from foclearn sim/current_pi.py. Pure computation, no logging,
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

int8_t focPiReset(stFocPi *pi);
int8_t focPiStep(stFocPi *pi, float ref, float meas, float feedForward, float limit, float *out);

#ifdef __cplusplus
}
#endif

#endif /* FOCPI_H */
/**************************End of file********************************/
