/************************************************************************************
* @file     : focpos.c
* @brief    : Trapezoid planner and position controller of the FOC position loop.
* @details  : See focpos.h. Single precision only.
* @author   : Stellan
* @date     : 2026-12-29
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "focpos.h"

#include <math.h>
#include <stddef.h>

/**
* @brief  : Let the plan start from a given angle and speed, keep the limits.
* @param  : planner  Planner instance.
* @param  : position First planned angle (rad).
* @param  : velocity First planned speed (rad/s).
* @return : FOCPOS_OK on success, FOCPOS_ERR_NULL or FOCPOS_ERR_PARAM on failure.
* @note   : A NaN or infinite value is rejected and changes nothing. Task or ISR context.
**/
int8_t focPlannerStart(stFocPlanner *planner, float position, float velocity) {
    if (planner == NULL) {
        return FOCPOS_ERR_NULL;
    }
    if (!isfinite(position) || !isfinite(velocity)) {
        return FOCPOS_ERR_PARAM;
    }
    planner->position = position;
    planner->velocity = velocity;
    return FOCPOS_OK;
}

/**
* @brief  : Move the plan one step towards the target.
* @param  : planner Planner instance, holds the result in position and velocity.
* @param  : target  Wanted angle (rad), may jump from call to call.
* @return : FOCPOS_OK on success, FOCPOS_ERR_NULL or FOCPOS_ERR_PARAM on failure.
* @note   : The speed stays within maxSpeed and changes by maxStep at most. The plan
*           ends exactly on the target with speed 0. A NaN or infinite target and a
*           maxSpeed, maxStep or period that is not above 0 are rejected; then
*           position and velocity stay unchanged. Task or ISR context.
**/
int8_t focPlannerStep(stFocPlanner *planner, float target) {
    float lDistance;
    float lUnit;
    float lUnits;
    float lSteps;
    float lBrakeSpeed;
    float lDesired;
    float lChange;
    float lVelocity;
    float lPosition;
    float lFinalStep;

    if (planner == NULL) {
        return FOCPOS_ERR_NULL;
    }
    if (!isfinite(target) || !isfinite(planner->position) || !isfinite(planner->velocity) ||
        !isfinite(planner->maxSpeed) || (planner->maxSpeed <= 0.0f) ||
        !isfinite(planner->maxStep) || (planner->maxStep <= 0.0f) ||
        !isfinite(planner->period) || (planner->period <= 0.0f)) {
        return FOCPOS_ERR_PARAM;
    }

    lDistance = target - planner->position;
    lUnit = planner->maxStep * planner->period;
    if (!isfinite(lUnit) || (lUnit <= 0.0f)) {
        return FOCPOS_ERR_PARAM;
    }

    /* Include this beat in braking distance: n full steps cover n*(n+1)/2 units. */
    lUnits = fabsf(lDistance) / lUnit;
    lSteps = floorf(sqrtf(2.0f * lUnits + 0.25f) - 0.5f);
    lBrakeSpeed = planner->maxStep * (0.5f * lSteps + lUnits / (lSteps + 1.0f));
    if (!isfinite(lBrakeSpeed)) {
        return FOCPOS_ERR_PARAM;
    }
    lDesired = copysignf(fminf(lBrakeSpeed, planner->maxSpeed), lDistance);
    lChange = lDesired - planner->velocity;
    lVelocity = (fabsf(lChange) <= planner->maxStep) ? lDesired
                 : planner->velocity + copysignf(planner->maxStep, lChange);

    /* A nearby target can still be unreachable this beat after a target change. */
    lFinalStep = fminf(planner->maxStep, planner->maxSpeed) * planner->period;
    if ((fabsf(lDistance) <= lFinalStep) && (lVelocity == lDesired)) {
        lPosition = target;
    } else {
        lPosition = planner->position + lVelocity * planner->period;
    }
    if (!isfinite(lPosition)) {
        return FOCPOS_ERR_PARAM;
    }
    planner->position = lPosition;
    planner->velocity = lVelocity;
    return FOCPOS_OK;
}

/**
* @brief  : Prepare the position loop, also while the rotor is turning.
* @param  : pos       Position controller.
* @param  : measPos   Measured angle at this moment (rad).
* @param  : measSpeed Measured speed at this moment (rad/s).
* @return : FOCPOS_OK on success, FOCPOS_ERR_NULL or FOCPOS_ERR_PARAM on failure.
* @note   : Call once before the first focPosStep(). On failure nothing changes:
*           neither the plan nor the speed loop. Task or ISR context.
**/
int8_t focPosStart(stFocPos *pos, float measPos, float measSpeed) {
    stFocPos lNext;
    int8_t lStatus;

    if (pos == NULL) {
        return FOCPOS_ERR_NULL;
    }
    lNext = *pos;
    lStatus = focPlannerStart(&lNext.planner, measPos, measSpeed);
    if (lStatus != FOCPOS_OK) {
        return lStatus;
    }
    lStatus = focSpeedStart(&lNext.speed, measSpeed);
    if (lStatus != FOCSPEED_OK) {
        return lStatus;
    }
    *pos = lNext;
    return FOCPOS_OK;
}

/**
* @brief  : Run the position loop once: plan, position gain, speed loop.
* @param  : pos       Position controller.
* @param  : target    Wanted angle (rad), may jump from call to call.
* @param  : measPos   Measured angle (rad), counted over several turns.
* @param  : measSpeed Measured speed (rad/s).
* @param  : iqRef     Current reference (A), within -iqMax to +iqMax.
* @return : FOCPOS_OK on success, FOCPOS_ERR_NULL or FOCPOS_ERR_PARAM on failure.
* @note   : The speed command stays within maxCommand, so a rotor that was held back does
*           not run away when it is let go. On failure (NaN or infinite input, kPos below
*           0 or NaN, maxCommand not above 0 or infinite, a parameter the planner or the
*           speed loop rejects) nothing changes: neither the plan nor the speed loop nor
*           *iqRef. Task or ISR context.
**/
int8_t focPosStep(stFocPos *pos, float target, float measPos, float measSpeed, float *iqRef) {
    stFocPos lNext;
    float lCommand;
    float lIq;
    int8_t lStatus;

    if ((pos == NULL) || (iqRef == NULL)) {
        return FOCPOS_ERR_NULL;
    }
    if (!isfinite(measPos) || !isfinite(measSpeed) || !isfinite(pos->kPos) || (pos->kPos < 0.0f) ||
        !isfinite(pos->maxCommand) || (pos->maxCommand <= 0.0f)) {
        return FOCPOS_ERR_PARAM;
    }

    lNext = *pos;
    lStatus = focPlannerStep(&lNext.planner, target);
    if (lStatus != FOCPOS_OK) {
        return lStatus;
    }
    lCommand = lNext.planner.velocity + pos->kPos * (lNext.planner.position - measPos);
    if (lCommand > pos->maxCommand) {
        lCommand = pos->maxCommand;
    } else if (lCommand < -pos->maxCommand) {
        lCommand = -pos->maxCommand;
    }
    lStatus = focSpeedStep(&lNext.speed, lCommand, measSpeed, &lIq);
    if (lStatus != FOCSPEED_OK) {
        return lStatus;
    }
    *pos = lNext;
    *iqRef = lIq;
    return FOCPOS_OK;
}
/**************************End of file********************************/
