/************************************************************************************
* @file     : focspeed.c
* @brief    : Speed ramp and speed controller of the FOC speed loop.
* @details  : See focspeed.h. Single precision only.
* @author   : Stellan
* @date     : 2026-12-29
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "focspeed.h"

#include <math.h>
#include <stddef.h>

/**
* @brief  : Let the command start from a given speed, keep maxStep.
* @param  : ramp  Ramp instance.
* @param  : value First command (rad/s).
* @return : FOCSPEED_OK on success, FOCSPEED_ERR_NULL or FOCSPEED_ERR_PARAM on failure.
* @note   : A NaN or infinite value is rejected and changes nothing. Task or ISR context.
**/
int8_t focRampStart(stFocRamp *ramp, float value) {
    if (ramp == NULL) {
        return FOCSPEED_ERR_NULL;
    }
    if (!isfinite(value)) {
        return FOCSPEED_ERR_PARAM;
    }
    ramp->value = value;
    return FOCSPEED_OK;
}

/**
* @brief  : Move the command one step towards the target.
* @param  : ramp   Ramp instance.
* @param  : target Wanted speed (rad/s), may jump from call to call.
* @param  : out    New command (rad/s), also kept in ramp->value.
* @return : FOCSPEED_OK on success, FOCSPEED_ERR_NULL or FOCSPEED_ERR_PARAM on failure.
* @note   : Moves by maxStep at most and ends exactly on the target. maxStep 0 is valid
*           and holds the command. A NaN or infinite target and a maxStep below 0 or NaN
*           are rejected; then ramp->value and *out stay unchanged. Task or ISR context.
**/
int8_t focRampStep(stFocRamp *ramp, float target, float *out) {
    float lDelta;

    if ((ramp == NULL) || (out == NULL)) {
        return FOCSPEED_ERR_NULL;
    }
    if (!isfinite(target) || !isfinite(ramp->value) || !(ramp->maxStep >= 0.0f)) {
        return FOCSPEED_ERR_PARAM;
    }

    lDelta = target - ramp->value;
    if (lDelta > ramp->maxStep) {
        ramp->value += ramp->maxStep;
    } else if (lDelta < -ramp->maxStep) {
        ramp->value -= ramp->maxStep;
    } else {
        ramp->value = target;
    }
    *out = ramp->value;
    return FOCSPEED_OK;
}

/**
* @brief  : Prepare the speed loop, also while the rotor is turning.
* @param  : speed Speed controller.
* @param  : meas  Measured speed at this moment (rad/s).
* @return : FOCSPEED_OK on success, FOCSPEED_ERR_NULL or FOCSPEED_ERR_PARAM on failure.
* @note   : Call once before the first focSpeedStep(). On failure nothing changes.
*           Task or ISR context.
**/
int8_t focSpeedStart(stFocSpeed *speed, float meas) {
    int8_t lStatus;

    if (speed == NULL) {
        return FOCSPEED_ERR_NULL;
    }
    lStatus = focRampStart(&speed->ramp, meas);
    if (lStatus != FOCSPEED_OK) {
        return lStatus;
    }
    return focPiReset(&speed->pi);
}

/**
* @brief  : Run the speed loop once: ramp, acceleration feedforward, PI.
* @param  : speed  Speed controller.
* @param  : target Wanted speed (rad/s), may jump from call to call.
* @param  : meas   Measured speed (rad/s).
* @param  : iqRef  Current reference (A), within -iqMax to +iqMax.
* @return : FOCSPEED_OK on success, FOCSPEED_ERR_NULL or FOCSPEED_ERR_PARAM on failure.
* @note   : On failure (NaN or infinite speed, iqMax or maxStep below 0 or NaN) nothing
*           changes: neither the ramp nor the integrator nor *iqRef. Task or ISR context.
**/
int8_t focSpeedStep(stFocSpeed *speed, float target, float meas, float *iqRef) {
    stFocRamp lRamp;
    stFocPi lPi;
    float lCommand;
    float lFeedForward;
    float lIq;
    int8_t lStatus;

    if ((speed == NULL) || (iqRef == NULL)) {
        return FOCSPEED_ERR_NULL;
    }
    if (!isfinite(meas) || !(speed->iqMax >= 0.0f) || !isfinite(speed->accelGain)) {
        return FOCSPEED_ERR_PARAM;
    }

    /* Keep the next state local until both steps succeed. */
    lRamp = speed->ramp;
    lStatus = focRampStep(&lRamp, target, &lCommand);
    if (lStatus != FOCSPEED_OK) {
        return lStatus;
    }
    lFeedForward = (lCommand - speed->ramp.value) * speed->accelGain;
    if (!isfinite(lFeedForward)) {
        return FOCSPEED_ERR_PARAM;
    }

    lPi = speed->pi;
    lStatus = focPiStep(&lPi, lCommand, meas, lFeedForward, speed->iqMax, &lIq);
    if (lStatus != FOCPI_OK) {
        return lStatus;
    }
    if (!isfinite(lIq) || !isfinite(lPi.integral)) {
        return FOCSPEED_ERR_PARAM;
    }

    speed->ramp.value = lCommand;
    speed->pi.integral = lPi.integral;
    *iqRef = lIq;
    return FOCSPEED_OK;
}
/**************************End of file********************************/
