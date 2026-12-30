/************************************************************************************
* @file     : motorfoc.c
* @brief    : Between the current samples and the duties: one FOC beat.
* @details  : See motorfoc.h. Nothing here changes the state: a failed calculation is
*             returned and motorctrl.c trips.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorfoc.h"

#include "stm32g4xx.h"

#include "bspcordic.h"
#include "bsppwm.h"
#include "motortiming.h"

static stMotorFoc gMotorFoc;                            /* JEOS only */
static volatile bool gMotorFocFeedForwardOn = true;     /* Main writes in IDLE, JEOS reads */
static volatile bool gMotorFocAngleLeadOn = true;       /* Same access rule */

/**
* @brief  : Turn the feedforward of the current loop on or off, on after boot.
* @param  : enable True to add it to the PI outputs.
* @return : None
* @note   : Main loop, in IDLE: the integrator already carries the back-EMF, so switching
*           while the rotor turns would add it twice for a moment.
**/
void motorFocSetFeedForward(bool enable) {
    gMotorFocFeedForwardOn = enable;
}

/**
* @brief  : Turn the angle lead of the current-loop voltage on or off, on after boot.
* @param  : enable True to write the voltage at the angle the rotor will have reached.
* @return : None
* @note   : Main loop, in IDLE.
**/
void motorFocSetAngleLead(bool enable) {
    gMotorFocAngleLeadOn = enable;
}

/**
* @brief  : Tell whether the feedforward is on.
* @param  : None
* @return : True when it is added.
**/
bool motorFocIsFeedForwardOn(void) {
    return gMotorFocFeedForwardOn;
}

/**
* @brief  : Tell whether the angle lead is on.
* @param  : None
* @return : True when the voltage leads the measured angle.
**/
bool motorFocIsAngleLeadOn(void) {
    return gMotorFocAngleLeadOn;
}

/**
* @brief  : Take the gains, the voltage limit and the measuring frame of a new run.
* @param  : current Current-loop arguments, all zero for the voltage modes.
* @param  : commandFrame True to measure id and iq at the commanded angle.
* @return : None
* @note   : JEOS only, when a start is taken. The frame stays in effect in IDLE after the run.
**/
void motorFocConfigure(const stMotorCtrlCurrentArgs *current, bool commandFrame) {
    gMotorFoc.pi.d.kp = current->kp;
    gMotorFoc.pi.d.kiTs = current->kiTs;
    gMotorFoc.pi.q = gMotorFoc.pi.d;    /* motorFocStart() clears both integrators */
    gMotorFoc.limitV = current->limitV;
    gMotorFoc.commandFrame = commandFrame;
}

/**
* @brief  : Clear the integrators and set the angle of the first beat.
* @param  : theta d axis of the first beat in rad, for the command-angle modes.
* @return : None
* @note   : JEOS only, at RUN entry. The next beat measures before it writes a vector, so
*           it needs the coming angle, not the one left by the last run.
**/
void motorFocStart(float theta) {
    (void)focPiDqReset(&gMotorFoc.pi);
    gMotorFoc.frameTheta = theta;
}

/**
* @brief  : Set the command angle the next sample is measured at.
* @param  : theta Angle in rad.
* @return : None
* @note   : JEOS only, after the vector is written. Without it the angle just written counts.
**/
void motorFocSetFrame(float theta) {
    gMotorFoc.frameTheta = theta;
}

/**
* @brief  : Turn the three phase currents of this beat into id and iq.
* @param  : sample This beat, with currents and thetaE filled in.
* @return : None
* @note   : JEOS only, every beat, before the state machine, so a trip records them.
*           The angle belongs to the sampling instant. The command-angle modes (see the
*           table in motormode.c) use the angle the previous beat left for this one. Every
*           other mode uses the rotor angle and reports zero without a valid one.
**/
void motorFocMeasure(stMotorCtrlSample *sample) {
    const bool lCommandFrame = gMotorFoc.commandFrame;
    stFocMathAlphaBeta lCurrent;
    float lSin;
    float lCos;

    sample->currentDq = (stFocMathDq){0.0f, 0.0f};
    if (!lCommandFrame && !sample->thetaEValid) {
        return;
    }
    bspCordicSinCos(lCommandFrame ? gMotorFoc.frameTheta : sample->thetaE, &lSin, &lCos);
    /* Both can only fail on a NULL output. */
    (void)focMathClarke3(sample->current.a, sample->current.b, sample->current.c, &lCurrent);
    (void)focMathParkSinCos(lCurrent.alpha, lCurrent.beta, lSin, lCos, &sample->currentDq);
}

/**
* @brief  : Apply a d/q voltage at the requested electrical angle.
* @param  : sample Converted measurements and command channels for this beat.
* @param  : theta Electrical angle in rad.
* @param  : ud Voltage in V along that angle.
* @param  : uq Voltage in V, 90 electrical degrees ahead of it.
* @return : MOTORCTRL_BEAT_OK after writing all three duties, else MOTORCTRL_FAULT_FOC.
* @note   : JEOS only, in RUN. All modes use the measured bus voltage.
**/
uint32_t motorFocApply(stMotorCtrlSample *sample, float theta, float ud, float uq) {
    stFocMathAlphaBeta lVoltage;
    stFocMathAbc lDuty;
    float lSin;
    float lCos;

    bspCordicSinCos(theta, &lSin, &lCos);
    if ((focMathInvParkSinCos(ud, uq, lSin, lCos, &lVoltage) != FOCMATH_OK) ||
        (focMathSvpwm(lVoltage.alpha, lVoltage.beta, sample->vbus, &lDuty) != FOCMATH_OK)) {
        return MOTORCTRL_FAULT_FOC;
    }
    bspPwmSetDuty(lDuty.a, lDuty.b, lDuty.c);
    motorTimingRecordWrite(TIM1->CNT, TIM1->CR1 & TIM_CR1_DIR);
    gMotorFoc.frameTheta = theta;
    sample->theta = theta;
    sample->ud = ud;
    sample->uq = uq;
    return MOTORCTRL_BEAT_OK;
}

/**
* @brief  : Run both current axes for one beat and write the resulting vector.
* @param  : sample This beat, with currentDq measured at theta.
* @param  : theta Angle of the d axis in rad.
* @param  : omegaE Speed of that axis in rad/s: rotor or commanded, 0 for a fixed angle.
* @param  : ref Current references in A.
* @return : MOTORCTRL_BEAT_OK after writing the duties, else MOTORCTRL_FAULT_FOC.
* @note   : JEOS only, in RUN. The feedforward takes the references: they carry no
*           measurement noise and close no second loop. The speed lags by 2 ms, the
*           integrators supply the rest. The voltage acts 50 us after the sample, so
*           its angle leads theta by the turn of the axis in that time, 1.8 degrees at
*           100 electrical Hz. The currents stay at theta.
**/
uint32_t motorFocRegulate(stMotorCtrlSample *sample, float theta, float omegaE, const stFocMathDq *ref) {
    stFocMathDq lFeedForward = {0.0f, 0.0f};
    stFocMathDq lVoltage;
    float lVoltageTheta = theta;

    if (gMotorFocFeedForwardOn &&
        (focPiDqFeedForward(omegaE, ref, MOTORCTRL_MOTOR_LS_H, MOTORCTRL_MOTOR_FLUX_WB, &lFeedForward) != FOCPI_OK)) {
        return MOTORCTRL_FAULT_FOC;
    }
    if (focPiDqStep(&gMotorFoc.pi, ref, &sample->currentDq, &lFeedForward, gMotorFoc.limitV, &lVoltage) != FOCPI_OK) {
        return MOTORCTRL_FAULT_FOC;
    }
    if (gMotorFocAngleLeadOn &&
        (focMathLeadAngle(theta, omegaE, MOTORCTRL_VOLTAGE_DELAY_S, &lVoltageTheta) != FOCMATH_OK)) {
        return MOTORCTRL_FAULT_FOC;
    }
    return motorFocApply(sample, lVoltageTheta, lVoltage.d, lVoltage.q);
}

/**
* @brief  : The same at a fixed angle, but with a plain d integrator that never stops.
* @param  : sample This beat, with currentDq measured at theta.
* @param  : theta Angle of the d axis in rad.
* @param  : ref Current references in A.
* @return : MOTORCTRL_BEAT_OK after writing the duties, else MOTORCTRL_FAULT_FOC.
* @note   : JEOS only, in RUN, for the anti-windup test: it puts back what focPiStep() held.
**/
uint32_t motorFocRegulateWindup(stMotorCtrlSample *sample, float theta, const stFocMathDq *ref) {
    const float lIntegral = gMotorFoc.pi.d.integral;
    const uint32_t lOutcome = motorFocRegulate(sample, theta, 0.0f, ref);

    if (lOutcome == MOTORCTRL_BEAT_OK) {
        gMotorFoc.pi.d.integral = lIntegral + (gMotorFoc.pi.d.kiTs * (ref->d - sample->currentDq.d));
    }
    return lOutcome;
}

/**************************End of file********************************/
