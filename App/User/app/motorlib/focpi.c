/************************************************************************************
* @file     : focpi.c
* @brief    : Single-axis current PI for the FOC current loop.
* @details  : See focpi.h. Single precision only.
* @author   : Stellan
* @date     : 2026-12-28
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "focpi.h"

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
/**************************End of file********************************/
