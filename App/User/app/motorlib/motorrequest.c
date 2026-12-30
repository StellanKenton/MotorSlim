/************************************************************************************
* @file     : motorrequest.c
* @brief    : The motor commands: check, convert units, hand over to JEOS.
* @details  : See motorrequest.h. All checks come before the ADC is armed. The voltage and
*             current of a run are bounded here; motorprotect.* guards what really flows.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorrequest.h"

#include "motorangle.h"
#include "motorfoc.h"
#include "motorreport.h"
#include "motorscope.h"
#include "motorservo.h"

/**
* @brief  : Range check with both ends allowed.
* @param  : value Number to check.
* @param  : min Lower end.
* @param  : max Upper end.
* @return : True inside.
**/
static inline bool motorRequestInRange(int32_t value, int32_t min, int32_t max) {
    return (value >= min) && (value <= max);
}

/**
* @brief  : Measure the current offsets, outputs off.
* @param  : None
* @return : Result of motorCtrlPostStart().
**/
int8_t motorRequestOffset(void) {
    const stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_OFFSET};

    return motorCtrlPostStart(&lArgs);
}

/**
* @brief  : Turn all low sides on and keep zero voltage until STOP.
* @param  : None
* @return : Result of motorCtrlPostStart().
**/
int8_t motorRequestZero(void) {
    const stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_ZERO};

    return motorCtrlPostStart(&lArgs);
}

/**
* @brief  : Check the electrical zero.
* @param  : None
* @return : MOTORCTRL_ERR_ENCODER or the result of motorCtrlPostStart().
* @note   : JEOS rechecks the sensor before enabling the bridge.
**/
int8_t motorRequestAlign(void) {
    const stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_ALIGN};

    return motorAngleIsFresh() ? motorCtrlPostStart(&lArgs) : MOTORCTRL_ERR_ENCODER;
}

/**
* @brief  : Hold one voltage vector for MOTORCTRL_HOLD_SECONDS.
* @param  : thetaRad Electrical angle of the voltage vector in rad.
* @param  : udMilliVolt Voltage in mV, 1 to MOTORCTRL_HOLD_UD_MAX_MV.
* @return : MOTORCTRL_ERR_VOLTAGE or the result of motorCtrlPostStart().
**/
int8_t motorRequestHold(float thetaRad, int32_t udMilliVolt) {
    const stMotorCtrlArgs lArgs = {
        .mode = eMOTORCTRL_MODE_HOLD,
        .theta = thetaRad,
        .ud = (float)udMilliVolt / (float)MOTORCTRL_MV_PER_V,
    };

    if (!motorRequestInRange(udMilliVolt, 1L, MOTORCTRL_HOLD_UD_MAX_MV)) {
        return MOTORCTRL_ERR_VOLTAGE;
    }
    return motorCtrlPostStart(&lArgs);
}

/**
* @brief  : Rising d-axis voltage step at theta = 0, MOTORCTRL_STEP_TICKS at each voltage.
* @param  : fromMilliVolt First voltage in mV, above 0.
* @param  : toMilliVolt Second voltage in mV, above the first, up to MOTORCTRL_HOLD_UD_MAX_MV.
* @return : MOTORCTRL_ERR_VOLTAGE or the result of motorCtrlPostStart().
* @note   : Align the rotor with a hold at 0 degrees first.
**/
int8_t motorRequestVoltageStep(int32_t fromMilliVolt, int32_t toMilliVolt) {
    const stMotorCtrlArgs lArgs = {
        .mode = eMOTORCTRL_MODE_VOLTAGE_STEP,
        .ud = (float)fromMilliVolt / (float)MOTORCTRL_MV_PER_V,
        .udStep = (float)toMilliVolt / (float)MOTORCTRL_MV_PER_V,
    };

    if ((fromMilliVolt <= 0L) || (toMilliVolt <= fromMilliVolt) || (toMilliVolt > MOTORCTRL_HOLD_UD_MAX_MV)) {
        return MOTORCTRL_ERR_VOLTAGE;
    }
    return motorCtrlPostStart(&lArgs);
}

/**
* @brief  : V/F: open-loop rotation from standstill until STOP.
* @param  : targetMilliHz Signed electrical frequency in mHz, negative for reverse.
* @param  : milliVoltPerHz V/F slope, 0 to MOTORCTRL_SPIN_MV_PER_HZ_MAX; 0 keeps the voltage fixed.
* @return : MOTORCTRL_ERR_FREQUENCY, MOTORCTRL_ERR_VOLTAGE or the result of motorCtrlPostStart().
* @note   : Rejects zero and aliased frequencies, and a target whose voltage would pass
*           MOTORCTRL_HOLD_UD_MAX_MV.
**/
int8_t motorRequestSpin(int32_t targetMilliHz, int32_t milliVoltPerHz) {
    const int32_t lLimit = (int32_t)(BSPPWM_PERIOD_HZ * MOTORCTRL_MILLIHZ_PER_HZ / 2U) - 1L;   /* Below half the beat rate */
    const int64_t lMagnitude = (targetMilliHz < 0) ? -(int64_t)targetMilliHz : (int64_t)targetMilliHz;
    const int64_t lRiseMax = (int64_t)(MOTORCTRL_HOLD_UD_MAX_MV - MOTORCTRL_OPEN_LOOP_UD_MV) * (int64_t)MOTORCTRL_MILLIHZ_PER_HZ;   /* mV x 1000 */
    stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_SPIN};

    if ((targetMilliHz == 0) || !motorRequestInRange(targetMilliHz, -lLimit, lLimit)) {
        return MOTORCTRL_ERR_FREQUENCY;
    }
    if (!motorRequestInRange(milliVoltPerHz, 0L, MOTORCTRL_SPIN_MV_PER_HZ_MAX) ||
        ((lMagnitude * milliVoltPerHz) > lRiseMax)) {
        return MOTORCTRL_ERR_VOLTAGE;
    }
    lArgs.spinStep = targetMilliHz * MOTORCTRL_SPIN_STEP_PER_MILLIHZ;
    lArgs.spinSlope = (float)milliVoltPerHz / ((float)MOTORCTRL_MV_PER_V * (float)BSPPWM_PERIOD_HZ);
    return motorCtrlPostStart(&lArgs);
}

/**
* @brief  : Turn the bandwidth into gains and post a mode with a current loop.
* @param  : args Arguments of the run; the references and both gains are filled in here.
* @param  : fromMilliAmp First reference in mA, already checked.
* @param  : toMilliAmp Second reference in mA, already checked.
* @param  : bandwidthHz Current loop bandwidth, MOTORCTRL_CURRENT_BW_MIN_HZ to _MAX_HZ.
* @return : MOTORCTRL_ERR_BANDWIDTH or the result of motorCtrlPostStart().
**/
static int8_t motorRequestPostCurrent(stMotorCtrlArgs *args, int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz) {
    const float lOmegaC = MOTORCTRL_TWO_PI * (float)bandwidthHz;

    if (!motorRequestInRange(bandwidthHz, MOTORCTRL_CURRENT_BW_MIN_HZ, MOTORCTRL_CURRENT_BW_MAX_HZ)) {
        return MOTORCTRL_ERR_BANDWIDTH;
    }
    args->current.fromA = (float)fromMilliAmp / (float)MOTORCTRL_MA_PER_A;
    args->current.toA = (float)toMilliAmp / (float)MOTORCTRL_MA_PER_A;
    args->current.kp = MOTORCTRL_MOTOR_LS_H * lOmegaC;
    args->current.kiTs = MOTORCTRL_MOTOR_RS_OHM * lOmegaC / (float)BSPPWM_PERIOD_HZ;
    return motorCtrlPostStart(args);
}

/**
* @brief  : Closed-loop d-axis current step at theta = 0, MOTORCTRL_STEP_TICKS at each current.
* @param  : fromMilliAmp First reference in mA, 1 to MOTORCTRL_CURRENT_MAX_MA.
* @param  : toMilliAmp Second reference in mA, same range, above or below the first.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @return : MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_BANDWIDTH or the result of motorCtrlPostStart().
* @note   : A positive id holds the rotor at 0 degrees; a negative one would turn it around.
*           Align the rotor with a hold at 0 degrees first.
**/
int8_t motorRequestCurrentStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz) {
    stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_CURRENT_STEP, .current.limitV = MOTORCTRL_CURRENT_LIMIT_V};

    if (!motorRequestInRange(fromMilliAmp, 1L, MOTORCTRL_CURRENT_MAX_MA) ||
        !motorRequestInRange(toMilliAmp, 1L, MOTORCTRL_CURRENT_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    return motorRequestPostCurrent(&lArgs, fromMilliAmp, toMilliAmp, bandwidthHz);
}

/**
* @brief  : Anti-windup test: an id step down from a reference the voltage cannot reach.
* @param  : antiWindup False to let the d integrator run on while the voltage is limited.
* @return : Result of motorCtrlPostStart().
* @note   : The same as motorRequestCurrentStep() with the fixed MOTORCTRL_AW_TEST_* values.
*           The voltage limit keeps the current below 215 mA in both cases. The setting ends
*           with the run: every other request has anti-windup.
**/
int8_t motorRequestAntiWindupTest(bool antiWindup) {
    stMotorCtrlArgs lArgs = {
        .mode = eMOTORCTRL_MODE_CURRENT_STEP,
        .current = {.limitV = MOTORCTRL_AW_TEST_LIMIT_V, .noAntiWindup = !antiWindup},
    };

    return motorRequestPostCurrent(&lArgs, MOTORCTRL_AW_TEST_FROM_MA, MOTORCTRL_AW_TEST_TO_MA, MOTORCTRL_CURRENT_BW_HZ);
}

/**
* @brief  : Closed-loop q-axis current step at the rotor angle, with id = 0.
* @param  : fromMilliAmp First reference in mA, within +-MOTORCTRL_IQ_MAX_MA.
* @param  : toMilliAmp Second reference in mA, same range. The sign sets the torque direction.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @return : MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_ENCODER, MOTORCTRL_ERR_BANDWIDTH or the
*           result of motorCtrlPostStart().
* @note   : This makes torque, so hold the rotor: released at 300 mA it reaches the overspeed
*           trip in about 50 ms. JEOS checks the angle again on every beat.
**/
int8_t motorRequestIqStep(int32_t fromMilliAmp, int32_t toMilliAmp, int32_t bandwidthHz) {
    stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_IQ_STEP, .current.limitV = MOTORCTRL_CURRENT_LIMIT_V};

    if (!motorRequestInRange(fromMilliAmp, -MOTORCTRL_IQ_MAX_MA, MOTORCTRL_IQ_MAX_MA) ||
        !motorRequestInRange(toMilliAmp, -MOTORCTRL_IQ_MAX_MA, MOTORCTRL_IQ_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorAngleIsFresh()) {
        return MOTORCTRL_ERR_ENCODER;
    }
    return motorRequestPostCurrent(&lArgs, fromMilliAmp, toMilliAmp, bandwidthHz);
}

/**
* @brief  : Constant iq at the rotor angle with id = 0.
* @param  : milliAmp Current in mA, within +-MOTORCTRL_TORQUE_MAX_MA. The sign sets the
*           torque direction; 0 lets the rotor turn freely with the loop closed.
* @param  : bandwidthHz Current loop bandwidth in Hz, sets both gains.
* @return : MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_ENCODER, MOTORCTRL_ERR_BANDWIDTH or the
*           result of motorCtrlPostStart().
* @note   : Ends with STOP, any trip or after MOTORCTRL_TORQUE_SECONDS.
**/
int8_t motorRequestTorque(int32_t milliAmp, int32_t bandwidthHz) {
    stMotorCtrlArgs lArgs = {.mode = eMOTORCTRL_MODE_TORQUE, .current.limitV = MOTORCTRL_CURRENT_LIMIT_V};

    if (!motorRequestInRange(milliAmp, -MOTORCTRL_TORQUE_MAX_MA, MOTORCTRL_TORQUE_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorAngleIsFresh()) {
        return MOTORCTRL_ERR_ENCODER;
    }
    return motorRequestPostCurrent(&lArgs, milliAmp, milliAmp, bandwidthHz);
}

/**
* @brief  : I/F rotation: constant current at a commanded angle, until STOP or a trip.
* @param  : targetMilliHz Signed electrical frequency in mHz, within +-MOTORCTRL_IF_MAX_HZ, not 0.
* @param  : milliAmp Current in mA, MOTORCTRL_IF_CURRENT_MIN_MA to _MAX_MA.
* @return : MOTORCTRL_ERR_FREQUENCY, MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_ENCODER or the
*           result of motorCtrlPostStart().
* @note   : The control needs no sensor; the angle only tells whether the rotor follows, so
*           a run without it is refused.
**/
int8_t motorRequestCurrentSpin(int32_t targetMilliHz, int32_t milliAmp) {
    const int32_t lLimit = MOTORCTRL_IF_MAX_HZ * (int32_t)MOTORCTRL_MILLIHZ_PER_HZ;
    stMotorCtrlArgs lArgs = {
        .mode = eMOTORCTRL_MODE_CURRENT_SPIN,
        .theta = MOTORCTRL_QUARTER_TURN,
        .current.limitV = MOTORCTRL_CURRENT_LIMIT_V,
    };

    if ((targetMilliHz == 0) || !motorRequestInRange(targetMilliHz, -lLimit, lLimit)) {
        return MOTORCTRL_ERR_FREQUENCY;
    }
    if (!motorRequestInRange(milliAmp, MOTORCTRL_IF_CURRENT_MIN_MA, MOTORCTRL_IF_CURRENT_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorAngleIsFresh()) {
        return MOTORCTRL_ERR_ENCODER;
    }
    lArgs.spinStep = targetMilliHz * MOTORCTRL_SPIN_STEP_PER_MILLIHZ;
    return motorRequestPostCurrent(&lArgs, milliAmp, milliAmp, MOTORCTRL_CURRENT_BW_HZ);
}

/**
* @brief  : Start SPEED or POSITION, or give the running one a new target.
* @param  : mode eMOTORCTRL_MODE_SPEED or eMOTORCTRL_MODE_POSITION.
* @param  : target rad/s or rad, already checked.
* @param  : bandwidthHz Speed loop bandwidth of a new run, already checked.
* @param  : retarget True to accept a new target for a loop that already runs in this mode.
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_STATE, MOTORCTRL_ERR_ENCODER or the result of
*           motorCtrlPostStart().
* @note   : A running loop keeps its bandwidth.
**/
static int8_t motorRequestPostServo(eMotorCtrlMode mode, float target, int32_t bandwidthHz, bool retarget) {
    const float lOmegaC = MOTORCTRL_TWO_PI * (float)bandwidthHz;
    const float lKp = MOTORCTRL_MOTOR_J_KGM2 * lOmegaC / MOTORCTRL_MOTOR_KT;
    stMotorCtrlArgs lArgs = {
        .mode = mode,
        .current.limitV = MOTORCTRL_CURRENT_LIMIT_V,
        .servo = {.kp = lKp, .kiTs = lKp * (lOmegaC / MOTORCTRL_SPEED_KI_DIVIDER) * MOTORCTRL_SPEED_PERIOD_S},
    };

    if (retarget && motorCtrlIsActive(mode)) {
        motorServoSetTarget(target);
        return MOTORCTRL_OK;
    }
    if (!motorCtrlIsIdle()) {
        return MOTORCTRL_ERR_STATE;
    }
    if (!motorAngleIsFresh()) {
        return MOTORCTRL_ERR_ENCODER;
    }
    motorServoSetTarget(target);
    return motorRequestPostCurrent(&lArgs, 0L, 0L, MOTORCTRL_CURRENT_BW_HZ);
}

/**
* @brief  : Start the speed loop, or change the target of a running one.
* @param  : rpm Target speed in mechanical rpm, within +-MOTORCTRL_SPEED_MAX_RPM. Positive turns
*           the way a positive iq does; 0 regulates to standstill.
* @param  : bandwidthHz Speed loop bandwidth, MOTORCTRL_SPEED_BW_MIN_HZ to _MAX_HZ, or 0 for
*           MOTORCTRL_SPEED_BW_HZ. A running loop accepts only 0.
* @return : MOTORCTRL_ERR_SPEED, MOTORCTRL_ERR_BANDWIDTH or the result of motorRequestPostServo().
**/
int8_t motorRequestSpeed(int32_t rpm, int32_t bandwidthHz) {
    const bool lDefault = (bandwidthHz == 0);

    if (!motorRequestInRange(rpm, -MOTORCTRL_SPEED_MAX_RPM, MOTORCTRL_SPEED_MAX_RPM)) {
        return MOTORCTRL_ERR_SPEED;
    }
    if (!lDefault && !motorRequestInRange(bandwidthHz, MOTORCTRL_SPEED_BW_MIN_HZ, MOTORCTRL_SPEED_BW_MAX_HZ)) {
        return MOTORCTRL_ERR_BANDWIDTH;
    }
    return motorRequestPostServo(eMOTORCTRL_MODE_SPEED, (float)rpm * MOTORCTRL_RAD_S_PER_RPM,
                                 lDefault ? MOTORCTRL_SPEED_BW_HZ : bandwidthHz, lDefault);
}

/**
* @brief  : Start the position loop, or change the target of a running one.
* @param  : degrees Target angle in whole mechanical degrees, within +-MOTORCTRL_POS_MAX_DEG,
*           from the angle where RUN started. Positive the way a positive iq turns the rotor.
* @return : MOTORCTRL_ERR_POSITION or the result of motorRequestPostServo().
* @note   : A running loop keeps its angle 0, a new start sets it again. The iq limit of
*           motorRequestSpeedLimit() applies, its ramp does not.
**/
int8_t motorRequestPosition(int32_t degrees) {
    if (!motorRequestInRange(degrees, -MOTORCTRL_POS_MAX_DEG, MOTORCTRL_POS_MAX_DEG)) {
        return MOTORCTRL_ERR_POSITION;
    }
    return motorRequestPostServo(eMOTORCTRL_MODE_POSITION, (float)degrees * (MOTORCTRL_TWO_PI / MOTORCTRL_DEG_PER_TURN),
                                 MOTORCTRL_POS_SPEED_BW_HZ, true);
}

/**
* @brief  : Set the iq limit and the ramp of the next speed loop. The position loop takes only the limit.
* @param  : milliAmp Limit of the iq reference, MOTORCTRL_SPEED_IQ_MIN_MA to _MAX_MA.
* @param  : rampRpmPerS Ramp of the speed command for both directions,
*           MOTORCTRL_SPEED_RAMP_MIN_RPM_S to _MAX_RPM_S.
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_CURRENT, MOTORCTRL_ERR_RAMP or MOTORCTRL_ERR_STATE.
* @note   : Kept until the next call or a reset.
**/
int8_t motorRequestSpeedLimit(int32_t milliAmp, int32_t rampRpmPerS) {
    const stMotorServoLimit lLimit = {.milliAmp = milliAmp, .rampRpmPerS = rampRpmPerS};

    if (!motorRequestInRange(milliAmp, MOTORCTRL_SPEED_IQ_MIN_MA, MOTORCTRL_SPEED_IQ_MAX_MA)) {
        return MOTORCTRL_ERR_CURRENT;
    }
    if (!motorRequestInRange(rampRpmPerS, MOTORCTRL_SPEED_RAMP_MIN_RPM_S, MOTORCTRL_SPEED_RAMP_MAX_RPM_S)) {
        return MOTORCTRL_ERR_RAMP;
    }
    if (!motorCtrlIsIdle()) {
        return MOTORCTRL_ERR_STATE;
    }
    motorServoSetLimit(&lLimit);
    return MOTORCTRL_OK;
}

/**
* @brief  : Turn the feedforward of the current loop on or off, on after boot.
* @param  : enable True to add it to the PI outputs.
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_STATE.
* @note   : JEOS leaves IDLE only on a request from this loop, so no masking is needed.
**/
int8_t motorRequestFeedForward(bool enable) {
    if (!motorCtrlIsIdle()) {
        return MOTORCTRL_ERR_STATE;
    }
    motorFocSetFeedForward(enable);
    return MOTORCTRL_OK;
}

/**
* @brief  : Turn the angle lead of the current-loop voltage on or off, on after boot.
* @param  : enable True to write the voltage at the angle the rotor will have reached.
* @return : MOTORCTRL_OK or MOTORCTRL_ERR_STATE.
**/
int8_t motorRequestAngleLead(bool enable) {
    if (!motorCtrlIsIdle()) {
        return MOTORCTRL_ERR_STATE;
    }
    motorFocSetAngleLead(enable);
    return MOTORCTRL_OK;
}

/**
* @brief  : Put the raw AS5600 angle, its age and VBUS in the 1 kHz stream instead of ia, ib and theta.
* @param  : enable True for the raw angle, false for the phase currents.
* @return : MOTORCTRL_OK, a motorCtrlStopSampling() or motorCtrlStartSampling() error, or MOTORSCOPE_ERR_OFF.
* @note   : In IDLE. The channel names change, so a running ADC is stopped around the switch
*           and started again.
**/
int8_t motorRequestRawStream(bool enable) {
    const bool lRunning = (bspAdcIsRunning() != 0U);
    int8_t lResult = lRunning ? motorCtrlStopSampling() : MOTORCTRL_OK;

    if (lResult != MOTORCTRL_OK) {
        return lResult;
    }
    lResult = motorScopeSetRawAngle(enable);
    if (lRunning) {
        const int8_t lStart = motorCtrlStartSampling();

        if (lStart != MOTORCTRL_OK) {
            return lStart;
        }
    }
    return (lResult == MOTORSCOPE_OK) ? MOTORCTRL_OK : lResult;
}

/**
* @brief  : Ask JEOS to clear the latched fault. No request carries over into a future trip.
* @param  : None
* @return : Result of motorCtrlPostClear().
* @note   : Logs the pending replies first, so two requests between polls cannot overwrite
*           an unread one.
**/
int8_t motorRequestClear(void) {
    motorReportRun();
    return motorCtrlPostClear();
}

/**
* @brief  : Request a manual capture.
* @param  : None
* @return : MOTORCTRL_OK, MOTORCTRL_ERR_ADC_OFF or MOTORSCOPE_ERR_*.
**/
int8_t motorRequestCapture(void) {
    int8_t lResult;

    if (bspAdcIsRunning() == 0U) {
        return MOTORCTRL_ERR_ADC_OFF;
    }
    lResult = motorScopeRequestCapture();
    return (lResult == MOTORSCOPE_OK) ? MOTORCTRL_OK : lResult;
}

/**************************End of file********************************/
