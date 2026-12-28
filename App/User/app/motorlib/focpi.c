/************************************************************************************
* @file     : focpi.c
* @brief    : Current PI for the FOC current loop, single axis and d/q pair.
* @details  : See focpi.h. Single precision only.
* @author   : Stellan
* @date     : 2026-12-28
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "focpi.h"

#include <math.h>
#include <stddef.h>

/**
* @brief  : Clear the integrator, keep the gains.
* @param  : pi PI instance.
* @return : FOCPI_OK on success, FOCPI_ERR_NULL on failure.
* @note   : Task or ISR context. Call before the loop closes.
**/
int8_t focPiReset(stFocPi *pi) {
    if (pi == NULL) {
        return FOCPI_ERR_NULL;
    }
    pi->integral = 0.0f;
    return FOCPI_OK;
}

/**
* @brief  : Run one control beat of one current axis.
* @param  : pi          PI instance.
* @param  : ref         Current reference (A).
* @param  : meas        Measured current (A).
* @param  : feedForward Feedforward voltage (V), part of the limited total.
* @param  : limit       Voltage limit (V), >= 0. 0 is valid: the other axis used it all.
* @param  : out         Output voltage (V), within -limit to +limit.
* @return : FOCPI_OK on success, FOCPI_ERR_NULL or FOCPI_ERR_PARAM on failure.
* @note   : Output first, then the integrator update, as in current_pi.py. On failure
*             the integrator and *out stay unchanged. Task or ISR context.
**/
int8_t focPiStep(stFocPi *pi, float ref, float meas, float feedForward, float limit, float *out) {
    float lError;
    float lVoltage;
    float lOutput;
    float lDelta;

    if ((pi == NULL) || (out == NULL)) {
        return FOCPI_ERR_NULL;
    }
    /* Written as !(limit >= 0) so that NaN is rejected as well */
    if (!(limit >= 0.0f)) {
        return FOCPI_ERR_PARAM;
    }

    lError = ref - meas;
    lVoltage = pi->kp * lError + pi->integral + feedForward;
    if (lVoltage > limit) {
        lOutput = limit;
    } else if (lVoltage < -limit) {
        lOutput = -limit;
    } else {
        lOutput = lVoltage;
    }

    

    lDelta = pi->kiTs * lError;
    if (((lVoltage - lOutput) * lDelta) <= 0.0f) {
        pi->integral += lDelta;
    }

    *out = lOutput;
    return FOCPI_OK;

}

/**
* @brief  : Clear both integrators, keep the gains.
* @param  : pi PI pair.
* @return : FOCPI_OK on success, FOCPI_ERR_NULL on failure.
* @note   : Task or ISR context. Call before the loop closes.
**/
int8_t focPiDqReset(stFocPiDq *pi) {
    if (pi == NULL) {
        return FOCPI_ERR_NULL;
    }
    pi->d.integral = 0.0f;
    pi->q.integral = 0.0f;
    return FOCPI_OK;
}

/**
* @brief  : Run one control beat of both axes under one voltage vector limit.
* @param  : pi          PI pair.
* @param  : ref         Current references (A).
* @param  : meas        Measured currents (A), same frame as ref.
* @param  : feedForward Feedforward voltages (V), part of the limited vector.
* @param  : limit       Limit of the voltage vector length (V), >= 0.
* @param  : out         Output voltages (V), vector length within limit.
* @return : FOCPI_OK on success, FOCPI_ERR_NULL or FOCPI_ERR_PARAM on failure.
* @note   : The d axis has priority, the q axis gets what is left. On failure both
*             integrators and *out stay unchanged. Task or ISR context.
**/
int8_t focPiDqStep(stFocPiDq *pi, const stFocMathDq *ref, const stFocMathDq *meas, const stFocMathDq *feedForward, float limit, stFocMathDq *out) {
    stFocMathDq lOut;
    float lQMaxSq;
    float lQLimit;
    int8_t lRet;

    if ((pi == NULL) || (ref == NULL) || (meas == NULL) || (feedForward == NULL) || (out == NULL)) {
        return FOCPI_ERR_NULL;
    }

    lRet = focPiStep(&pi->d, ref->d, meas->d, feedForward->d, limit, &lOut.d);
    if (lRet != FOCPI_OK) {
        return lRet;
    }

    lQMaxSq = limit * limit - lOut.d * lOut.d;
    lQLimit = (lQMaxSq > 0.0f) ? sqrtf(lQMaxSq) : 0.0f;

    lRet = focPiStep(&pi->q, ref->q, meas->q, feedForward->q, lQLimit, &lOut.q);
    if (lRet != FOCPI_OK) {
        return lRet;
    }

    *out = lOut;
    return FOCPI_OK;
}

/**
* @brief  : Voltages that cancel the speed terms of the dq equations.
* @param  : omegaE  Electrical speed (rad/s), signed.
* @param  : current Currents of both axes (A).
* @param  : ls      Phase inductance (H), the same for both axes.
* @param  : flux    Magnet flux linkage (Wb).
* @param  : out     Feedforward voltages (V) for focPiDqStep().
* @return : FOCPI_OK on success, FOCPI_ERR_NULL on failure.
* @note   : On failure *out stays unchanged. Task or ISR context.
**/
int8_t focPiDqFeedForward(float omegaE, const stFocMathDq *current, float ls, float flux, stFocMathDq *out) {
    float lUd;
    float lUq;

    if ((current == NULL) || (out == NULL)) {
        return FOCPI_ERR_NULL;
    }

    lUd = -omegaE * ls * current->q;
    lUq = omegaE * (ls * current->d + flux);
    out->d = lUd;
    out->q = lUq;
    return FOCPI_OK;
}
/**************************End of file********************************/
