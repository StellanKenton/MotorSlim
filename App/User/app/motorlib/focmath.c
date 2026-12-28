/************************************************************************************
* @file     : focmath.c
* @brief    : FOC coordinate transforms and SVPWM.
* @details  : See focmath.h. Single precision only; sinf / cosf come from libm.
* @author   : Stellan
* @date     : 2026-12-11
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "focmath.h"

#include <math.h>
#include <stddef.h>

/**
* @brief  : Amplitude-invariant inverse Clarke, no argument check.
* @param  : alpha Alpha component.
* @param  : beta  Beta component.
* @param  : out   Three-phase result, not NULL.
* @return : None
* @note   : Shared by focMathInvClarke() and focMathSvpwm().
**/
static void focMathInvClarkeCalc(float alpha, float beta, stFocMathAbc *out) {
    out->a = alpha;
    out->b = -0.5f * alpha + FOCMATH_SQRT3_OVER_2 * beta;
    out->c = -0.5f * alpha - FOCMATH_SQRT3_OVER_2 * beta;
}

/**
* @brief  : Limit a duty to [0, 1].
* @param  : duty Unlimited duty.
* @return : Limited duty.
* @note   : None
**/
static float focMathClampDuty(float duty) {
    if (duty < 0.0f) {
        return 0.0f;
    }
    if (duty > 1.0f) {
        return 1.0f;
    }
    return duty;
}

/**
* @brief  : Amplitude-invariant Clarke transform, two-phase form.
* @param  : ia  Phase A current (A).
* @param  : ib  Phase B current (A).
* @param  : out alpha = ia, beta = (ia + 2 * ib) / sqrt(3).
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : Assumes balanced phases, ia + ib + ic = 0. Task or ISR context.
**/
int8_t focMathClarke(float ia, float ib, stFocMathAlphaBeta *out) {
    if (out == NULL) {
        return FOCMATH_ERR_NULL;
    }

    out->alpha = ia;
    out->beta = (ia + 2.0f * ib) * FOCMATH_INV_SQRT3;
    return FOCMATH_OK;
}

/**
* @brief  : Amplitude-invariant Clarke transform, three-phase form.
* @param  : ia  Phase A current (A).
* @param  : ib  Phase B current (A).
* @param  : ic  Phase C current (A).
* @param  : out alpha = (2 * ia - ib - ic) / 3, beta = (ib - ic) / sqrt(3).
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : An offset common to the three phases cancels, and the noise is lower
*             than in the two-phase form. Task or ISR context.
**/
int8_t focMathClarke3(float ia, float ib, float ic, stFocMathAlphaBeta *out) {
    if (out == NULL) {
        return FOCMATH_ERR_NULL;
    }

    out->alpha = (2.0f * ia - ib - ic) * FOCMATH_ONE_THIRD;
    out->beta = (ib - ic) * FOCMATH_INV_SQRT3;
    return FOCMATH_OK;
}

/**
* @brief  : Amplitude-invariant inverse Clarke transform.
* @param  : alpha Alpha component.
* @param  : beta  Beta component.
* @param  : out   a = alpha, b / c = -alpha / 2 +/- sqrt(3) / 2 * beta.
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : Task or ISR context.
**/
int8_t focMathInvClarke(float alpha, float beta, stFocMathAbc *out) {
    if (out == NULL) {
        return FOCMATH_ERR_NULL;
    }

    focMathInvClarkeCalc(alpha, beta, out);
    return FOCMATH_OK;
}

/**
* @brief  : Park transform.
* @param  : alpha Alpha component.
* @param  : beta  Beta component.
* @param  : theta Electrical angle (rad).
* @param  : out   d = alpha * cos + beta * sin, q = -alpha * sin + beta * cos.
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : Task or ISR context.
**/
int8_t focMathPark(float alpha, float beta, float theta, stFocMathDq *out) {
    return focMathParkSinCos(alpha, beta, sinf(theta), cosf(theta), out);
}

/**
* @brief  : Park transform with a known sine and cosine.
* @param  : alpha  Alpha component.
* @param  : beta   Beta component.
* @param  : sine   sin of the electrical angle.
* @param  : cosine cos of the electrical angle.
* @param  : out    d = alpha * cos + beta * sin, q = -alpha * sin + beta * cos.
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : Task or ISR context. The control interrupt takes both from the CORDIC.
**/
int8_t focMathParkSinCos(float alpha, float beta, float sine, float cosine, stFocMathDq *out) {
    if (out == NULL) {
        return FOCMATH_ERR_NULL;
    }
    out->d = alpha * cosine + beta * sine;
    out->q = -alpha * sine + beta * cosine;
    return FOCMATH_OK;
}

/**
* @brief  : Inverse Park transform.
* @param  : d     d-axis component.
* @param  : q     q-axis component.
* @param  : theta Electrical angle (rad).
* @param  : out   alpha = d * cos - q * sin, beta = d * sin + q * cos.
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : Task or ISR context.
**/
int8_t focMathInvPark(float d, float q, float theta, stFocMathAlphaBeta *out) {
    return focMathInvParkSinCos(d, q, sinf(theta), cosf(theta), out);
}

/**
* @brief  : Inverse Park transform with a known sine and cosine.
* @param  : d      d-axis component.
* @param  : q      q-axis component.
* @param  : sine   sin of the electrical angle.
* @param  : cosine cos of the electrical angle.
* @param  : out    alpha = d * cos - q * sin, beta = d * sin + q * cos.
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL on failure.
* @note   : Task or ISR context. The control interrupt takes both from the CORDIC.
**/
int8_t focMathInvParkSinCos(float d, float q, float sine, float cosine, stFocMathAlphaBeta *out) {
    if (out == NULL) {
        return FOCMATH_ERR_NULL;
    }
    out->alpha = d * cosine - q * sine;
    out->beta = d * sine + q * cosine;
    return FOCMATH_OK;
}

/**
* @brief  : Angle the rotor reaches a short time after the measured one.
* @param  : theta    Measured electrical angle in rad, in [0, 2 pi).
* @param  : omegaE   Electrical speed in rad/s, negative in reverse.
* @param  : leadTime Time to look ahead in s; the rotor turns less than one turn in it.
* @param  : out      Angle in rad, in [0, 2 pi).
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL when out is NULL.
* @note   : For the voltage only: the currents belong to the measured angle.
*           Task or ISR context.
**/
int8_t focMathLeadAngle(float theta, float omegaE, float leadTime, float *out) {
    float lAngle;

    if (out == NULL) {
        return FOCMATH_ERR_NULL;
    }

    lAngle = theta + omegaE * leadTime;
    if (lAngle < 0.0f) {
        lAngle += FOCMATH_TWO_PI;
    }
    if (lAngle >= FOCMATH_TWO_PI) {
        lAngle -= FOCMATH_TWO_PI;
    }

    *out = lAngle;
    return FOCMATH_OK;
}

/**
* @brief  : SVPWM by min-max zero-sequence injection.
* @param  : alpha Alpha voltage (V).
* @param  : beta  Beta voltage (V).
* @param  : vdc   DC bus voltage (V), > 0.
* @param  : duty  Phase duties, each limited to [0, 1].
* @return : FOCMATH_OK on success, FOCMATH_ERR_NULL or FOCMATH_ERR_PARAM on failure.
* @note   : u0 = -(max + min) / 2 of the phase voltages. Inside the linear range
*             |u| <= vdc / sqrt(3) this equals seven-segment SVPWM. Task or ISR context.
**/
int8_t focMathSvpwm(float alpha, float beta, float vdc, stFocMathAbc *duty) {
    stFocMathAbc lU;
    float lMax;
    float lMin;
    float lU0;
    float lInvVdc;

    if (duty == NULL) {
        return FOCMATH_ERR_NULL;
    }
    /* Written as !(vdc > 0) so that NaN is rejected as well */
    if (!(vdc > 0.0f)) {
        return FOCMATH_ERR_PARAM;
    }

    focMathInvClarkeCalc(alpha, beta, &lU);

    lMax = (lU.a > lU.b) ? lU.a : lU.b;
    lMax = (lU.c > lMax) ? lU.c : lMax;
    lMin = (lU.a < lU.b) ? lU.a : lU.b;
    lMin = (lU.c < lMin) ? lU.c : lMin;
    lU0 = -0.5f * (lMax + lMin);

    lInvVdc = 1.0f / vdc;
    duty->a = focMathClampDuty((lU.a + lU0) * lInvVdc + 0.5f);
    duty->b = focMathClampDuty((lU.b + lU0) * lInvVdc + 0.5f);
    duty->c = focMathClampDuty((lU.c + lU0) * lInvVdc + 0.5f);
    return FOCMATH_OK;
}
/**************************End of file********************************/
