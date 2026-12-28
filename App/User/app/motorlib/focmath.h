/************************************************************************************
* @file     : focmath.h
* @brief    : FOC coordinate transforms and SVPWM.
* @details  : Amplitude-invariant Clarke / inverse Clarke, Park / inverse Park and
*             min-max zero-sequence injection SVPWM. Ported from foclearn
*             sim/focmath.py. Pure computation, no logging, no global state:
*             every API may be called from task or ISR context.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#ifndef FOCMATH_H
#define FOCMATH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOCMATH_OK                      1
#define FOCMATH_ERR_NULL                (-1)    /* NULL output pointer */
#define FOCMATH_ERR_PARAM               (-2)    /* vdc not greater than 0 */

#define FOCMATH_INV_SQRT3               0.577350269f    /* 1 / sqrt(3) */
#define FOCMATH_SQRT3_OVER_2            0.866025404f    /* sqrt(3) / 2 */
#define FOCMATH_ONE_THIRD               0.333333333f    /* 1 / 3 */
#define FOCMATH_TWO_PI                  6.283185307f    /* One turn (rad) */

/* Three-phase quantity: current (A), voltage (V) or duty (0..1) */
typedef struct {
    float a;
    float b;
    float c;
} stFocMathAbc;

/* Stationary alpha-beta frame quantity */
typedef struct {
    float alpha;
    float beta;
} stFocMathAlphaBeta;

/* Rotating dq frame quantity */
typedef struct {
    float d;
    float q;
} stFocMathDq;

int8_t focMathClarke(float ia, float ib, stFocMathAlphaBeta *out);
int8_t focMathClarke3(float ia, float ib, float ic, stFocMathAlphaBeta *out);
int8_t focMathInvClarke(float alpha, float beta, stFocMathAbc *out);
int8_t focMathPark(float alpha, float beta, float theta, stFocMathDq *out);
int8_t focMathParkSinCos(float alpha, float beta, float sine, float cosine, stFocMathDq *out);
int8_t focMathInvPark(float d, float q, float theta, stFocMathAlphaBeta *out);
int8_t focMathInvParkSinCos(float d, float q, float sine, float cosine, stFocMathAlphaBeta *out);
int8_t focMathLeadAngle(float theta, float omegaE, float leadTime, float *out);
int8_t focMathSvpwm(float alpha, float beta, float vdc, stFocMathAbc *duty);

#ifdef __cplusplus
}
#endif

#endif /* FOCMATH_H */
/**************************End of file********************************/
