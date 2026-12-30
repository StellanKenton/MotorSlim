/************************************************************************************
* @file     : motormode.c
* @brief    : What RUN does: one row per mode.
* @details  : See motormode.h. JEOS owns everything here but the count of missed captures,
*             which the main loop reads. No function changes the state: each beat returns
*             its outcome and motorctrl.c acts on it.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motormode.h"

#include <math.h>
#include <stddef.h>

#include "motoralign.h"
#include "motorfoc.h"
#include "motorscope.h"
#include "motorservo.h"
#include "scope.h"

_Static_assert((BSPPWM_PERIOD_HZ % MOTORCTRL_MILLIHZ_PER_HZ) == 0U, "SPIN needs integer counts per mHz");
_Static_assert(2ULL * BSPPWM_PERIOD_HZ * BSPPWM_PERIOD_HZ <= INT32_MAX, "SPIN phase must fit int32_t");

static uint32_t motorModeZero(stMotorCtrlSample *sample);
static uint32_t motorModeHold(stMotorCtrlSample *sample);
static uint32_t motorModeVoltageStep(stMotorCtrlSample *sample);
static uint32_t motorModeSpin(stMotorCtrlSample *sample);
static uint32_t motorModeCurrentStep(stMotorCtrlSample *sample);
static uint32_t motorModeTorque(stMotorCtrlSample *sample);
static uint32_t motorModeCurrentSpin(stMotorCtrlSample *sample);

/* Frame: true = id and iq along the commanded angle, false = along the rotor. */
static const stMotorMode gMotorModeTable[eMOTORCTRL_MODE_COUNT] = {
    /*                               prepare            run                   command frame */
    [eMOTORCTRL_MODE_OFFSET]       = {NULL,              NULL,                 false},
    [eMOTORCTRL_MODE_ZERO]         = {NULL,              motorModeZero,        false},
    [eMOTORCTRL_MODE_HOLD]         = {NULL,              motorModeHold,        true},
    [eMOTORCTRL_MODE_VOLTAGE_STEP] = {NULL,              motorModeVoltageStep, true},
    [eMOTORCTRL_MODE_SPIN]         = {NULL,              motorModeSpin,        false},
    [eMOTORCTRL_MODE_ALIGN]        = {motorAlignPrepare, motorAlignRun,        true},
    [eMOTORCTRL_MODE_CURRENT_STEP] = {NULL,              motorModeCurrentStep, true},
    [eMOTORCTRL_MODE_IQ_STEP]      = {NULL,              motorModeCurrentStep, false},
    [eMOTORCTRL_MODE_TORQUE]       = {NULL,              motorModeTorque,      false},
    [eMOTORCTRL_MODE_CURRENT_SPIN] = {NULL,              motorModeCurrentSpin, true},
    [eMOTORCTRL_MODE_SPEED]        = {motorServoPrepare, motorServoRun,        false},
    [eMOTORCTRL_MODE_POSITION]     = {motorServoPrepare, motorServoRun,        false},
};

static stMotorModeRun gMotorMode;                       /* JEOS only */
static volatile uint32_t gMotorModeCaptureMisses;       /* JEOS counts, main logs */

/**
* @brief  : Take the arguments of a new run and hand them to the layers below.
* @param  : args Posted arguments, mode already checked.
* @return : None
* @note   : JEOS only, in IDLE. The main loop cannot change args before the run ends.
**/
void motorModeConfigure(const volatile stMotorCtrlArgs *args) {
    gMotorMode.args = *args;
    gMotorMode.mode = gMotorModeTable[gMotorMode.args.mode];
    motorFocConfigure(&gMotorMode.args.current, gMotorMode.mode.commandFrame);
    motorServoConfigure(&gMotorMode.args.servo, gMotorMode.args.mode == eMOTORCTRL_MODE_POSITION);
}

/**
* @brief  : Tell whether this run turns the outputs on.
* @param  : None
* @return : False for OFFSET, which ends after CALIB.
* @note   : JEOS only.
**/
bool motorModeHasRun(void) {
    return gMotorMode.mode.run != NULL;
}

/**
* @brief  : One beat of CALIB or CHARGE.
* @param  : sample This beat.
* @return : MOTORCTRL_BEAT_* or fault bits.
* @note   : JEOS only.
**/
uint32_t motorModePrepare(stMotorCtrlSample *sample) {
    return (gMotorMode.mode.prepare != NULL) ? gMotorMode.mode.prepare(sample) : MOTORCTRL_BEAT_OK;
}

/**
* @brief  : Start every counter, ramp and integrator from zero.
* @param  : None
* @return : None
* @note   : JEOS only, at RUN entry.
**/
void motorModeStart(void) {
    gMotorMode.ticks = 0U;
    gMotorMode.lostTicks = 0U;
    gMotorMode.theta = gMotorMode.args.theta;
    gMotorMode.spinStep = 0;
    gMotorMode.spinPhase = 0;
    motorFocStart(gMotorMode.args.theta);
    motorAlignStart();
    motorServoStart();
}

/**
* @brief  : One beat of RUN.
* @param  : sample This beat; the command channels are filled in for the scope.
* @return : MOTORCTRL_BEAT_* or fault bits.
* @note   : JEOS only.
**/
uint32_t motorModeRun(stMotorCtrlSample *sample) {
    return (gMotorMode.mode.run != NULL) ? gMotorMode.mode.run(sample) : MOTORCTRL_FAULT_STATE;
}

/**
* @brief  : Captures of HOLD and the steps that found the scope busy.
* @param  : None
* @return : Count since boot.
* @note   : Main loop: a single aligned word.
**/
uint32_t motorModeGetCaptureMisses(void) {
    return gMotorModeCaptureMisses;
}

/**
* @brief  : Finish a beat of HOLD or a step: trigger the capture if it is due, count the write.
* @param  : outcome Result of the voltage write.
* @param  : captureTick Beat that triggers the capture.
* @return : outcome
* @note   : JEOS only. The sample of that beat was taken before the new voltage reaches the
*           valley, 25 us later: it is the last one before the step.
**/
static uint32_t motorModeEndBeat(uint32_t outcome, uint32_t captureTick) {
    if (outcome == MOTORCTRL_BEAT_OK) {
        if ((gMotorMode.ticks == captureTick) && (motorScopeTriggerNow() != SCOPE_OK)) {
            /* Never move the trigger to a later beat if the capture was busy. */
            gMotorModeCaptureMisses++;
        }
        gMotorMode.ticks++;
    }
    return outcome;
}

/**
* @brief  : Keep the zero duty preloaded at CALIB entry: all low sides on, zero voltage.
* @param  : sample Not used.
* @return : MOTORCTRL_BEAT_OK, until STOP.
* @note   : JEOS only, in RUN. Writes no duty.
**/
static uint32_t motorModeZero(stMotorCtrlSample *sample) {
    (void)sample;
    return MOTORCTRL_BEAT_OK;
}

/**
* @brief  : Output one voltage vector for the hold time.
* @param  : sample This beat.
* @return : MOTORCTRL_BEAT_DONE one full PWM period after the last commanded beat.
* @note   : JEOS only, in RUN. The first write triggers the capture.
**/
static uint32_t motorModeHold(stMotorCtrlSample *sample) {
    if (gMotorMode.ticks >= (MOTORCTRL_HOLD_SECONDS * BSPPWM_PERIOD_HZ)) {
        return MOTORCTRL_BEAT_DONE;
    }
    return motorModeEndBeat(motorFocApply(sample, gMotorMode.args.theta, gMotorMode.args.ud, MOTORCTRL_OPEN_LOOP_UQ_V), 0U);
}

/**
* @brief  : Output the first voltage, then the second, along theta = 0.
* @param  : sample This beat.
* @return : MOTORCTRL_BEAT_DONE after both.
* @note   : JEOS only, in RUN. The first write of the second voltage triggers the capture.
**/
static uint32_t motorModeVoltageStep(stMotorCtrlSample *sample) {
    const float lUd = (gMotorMode.ticks >= MOTORCTRL_STEP_TICKS) ? gMotorMode.args.udStep : gMotorMode.args.ud;

    if (gMotorMode.ticks >= (2U * MOTORCTRL_STEP_TICKS)) {
        return MOTORCTRL_BEAT_DONE;
    }
    return motorModeEndBeat(motorFocApply(sample, gMotorMode.args.theta, lUd, MOTORCTRL_OPEN_LOOP_UQ_V), MOTORCTRL_STEP_TICKS);
}

/**
* @brief  : Regulate one current axis to the first, then the second reference, the other to zero.
* @param  : sample This beat, with currentDq measured at the angle used here.
* @return : MOTORCTRL_BEAT_DONE after both, MOTORCTRL_FAULT_ENCODER without a rotor angle.
* @note   : JEOS only, in RUN. CURRENT_STEP drives id at theta = 0 and makes no torque.
*           IQ_STEP drives iq at the rotor angle and makes torque: hold the rotor, a
*           released one ends in an overspeed trip.
*           The first beat that uses the second reference triggers the capture.
**/
static uint32_t motorModeCurrentStep(stMotorCtrlSample *sample) {
    const stMotorCtrlCurrentArgs *const lArgs = &gMotorMode.args.current;
    const float lAmp = (gMotorMode.ticks >= MOTORCTRL_STEP_TICKS) ? lArgs->toA : lArgs->fromA;
    stFocMathDq lRef = {0.0f, 0.0f};
    uint32_t lOutcome;

    if (gMotorMode.ticks >= (2U * MOTORCTRL_STEP_TICKS)) {
        return MOTORCTRL_BEAT_DONE;
    }
    if (gMotorMode.args.mode == eMOTORCTRL_MODE_IQ_STEP) {
        if (!sample->thetaEValid) {
            return MOTORCTRL_FAULT_ENCODER;
        }
        lRef.q = lAmp;
        lOutcome = motorFocRegulate(sample, sample->thetaE, sample->omegaE, &lRef);
    } else {
        lRef.d = lAmp;
        lOutcome = lArgs->noAntiWindup ? motorFocRegulateWindup(sample, gMotorMode.args.theta, &lRef)
                                       : motorFocRegulate(sample, gMotorMode.args.theta, 0.0f, &lRef);
    }
    return motorModeEndBeat(lOutcome, MOTORCTRL_STEP_TICKS);
}

/**
* @brief  : Keep iq constant at the rotor angle, id at zero.
* @param  : sample This beat, with currentDq measured at the rotor angle.
* @return : MOTORCTRL_BEAT_DONE after MOTORCTRL_TORQUE_SECONDS, MOTORCTRL_FAULT_ENCODER
*           without a rotor angle.
* @note   : JEOS only, in RUN. A free rotor accelerates until the overspeed trip, which the
*           state machine checks before this runs. The speed reads zero without a valid
*           angle, so the overspeed check would miss that: hence the trip here. No capture,
*           so a trip finds the scope free.
**/
static uint32_t motorModeTorque(stMotorCtrlSample *sample) {
    const stFocMathDq lRef = {0.0f, gMotorMode.args.current.fromA};

    if (gMotorMode.ticks >= (MOTORCTRL_TORQUE_SECONDS * BSPPWM_PERIOD_HZ)) {
        return MOTORCTRL_BEAT_DONE;
    }
    if (!sample->thetaEValid) {
        return MOTORCTRL_FAULT_ENCODER;
    }
    gMotorMode.ticks++;
    return motorFocRegulate(sample, sample->thetaE, sample->omegaE, &lRef);
}

/**
* @brief  : Move the commanded frequency towards its target and the commanded angle by one beat.
* @param  : None
* @return : New electrical angle in rad, in [0, 2 pi).
* @note   : JEOS only. The target is less than half a turn per beat, so one correction
*           wraps either direction. Only the final angle uses float.
**/
static float motorModeSpinAdvance(void) {
    const int32_t lDelta = gMotorMode.args.spinStep - gMotorMode.spinStep;
    float lTheta;

    if (lDelta > MOTORCTRL_SPIN_RAMP_HZ_S) {
        gMotorMode.spinStep += MOTORCTRL_SPIN_RAMP_HZ_S;
    } else if (lDelta < -MOTORCTRL_SPIN_RAMP_HZ_S) {
        gMotorMode.spinStep -= MOTORCTRL_SPIN_RAMP_HZ_S;
    } else {
        gMotorMode.spinStep = gMotorMode.args.spinStep;
    }
    gMotorMode.spinPhase += gMotorMode.spinStep;
    if (gMotorMode.spinPhase >= MOTORCTRL_SPIN_TURN) {
        gMotorMode.spinPhase -= MOTORCTRL_SPIN_TURN;
    } else if (gMotorMode.spinPhase < 0) {
        gMotorMode.spinPhase += MOTORCTRL_SPIN_TURN;
    }
    lTheta = (float)gMotorMode.spinPhase * (MOTORCTRL_TWO_PI / (float)MOTORCTRL_SPIN_TURN);
    /* A phase just below one turn can round to 2*pi in single precision. */
    return (lTheta < MOTORCTRL_TWO_PI) ? lTheta : 0.0f;
}

/**
* @brief  : Ramp the open-loop voltage vector to the target frequency and keep it turning.
* @param  : sample This beat, including measured VBUS.
* @return : MOTORCTRL_BEAT_OK, until STOP.
* @note   : JEOS only, in RUN. V/F: the voltage follows the present frequency, not the
*           target, and its magnitude only; the sign of the step alone sets the direction.
**/
static uint32_t motorModeSpin(stMotorCtrlSample *sample) {
    const float lTheta = motorModeSpinAdvance();
    const int32_t lStep = (gMotorMode.spinStep < 0) ? -gMotorMode.spinStep : gMotorMode.spinStep;

    return motorFocApply(sample, lTheta, MOTORCTRL_OPEN_LOOP_UD_V + (gMotorMode.args.spinSlope * (float)lStep), MOTORCTRL_OPEN_LOOP_UQ_V);
}

/**
* @brief  : I/F: keep a constant id at the commanded angle and turn that angle.
* @param  : sample This beat, with currentDq measured at the commanded angle.
* @return : MOTORCTRL_BEAT_OK until STOP, MOTORCTRL_FAULT_SYNC when the rotor is lost,
*           MOTORCTRL_FAULT_ENCODER without a rotor angle.
* @note   : JEOS only, in RUN. Hold at +90 degrees, then at 0, then ramp: a rotor that
*           happens to rest opposite to one angle feels no torque there, the other one
*           moves it. The loop uses the commanded angle and speed only. The sensor just
*           watches: beyond 90 degrees the pull gets weaker, so a rotor that stays there
*           for MOTORCTRL_IF_LOST_TICKS trips. The fault record holds the commanded angle
*           in theta.
**/
static uint32_t motorModeCurrentSpin(stMotorCtrlSample *sample) {
    const uint32_t lPreTicks = MOTORCTRL_IF_PRE_MS * MOTORCTRL_TICKS_PER_MS;
    const uint32_t lRampTicks = lPreTicks + (MOTORCTRL_IF_SETTLE_MS * MOTORCTRL_TICKS_PER_MS);
    const stFocMathDq lRef = {gMotorMode.args.current.fromA, 0.0f};
    const float lTheta = gMotorMode.theta;
    const float lOmegaE = (float)gMotorMode.spinStep * (MOTORCTRL_TWO_PI / (float)BSPPWM_PERIOD_HZ);
    uint32_t lOutcome;

    if (!sample->thetaEValid) {
        return MOTORCTRL_FAULT_ENCODER;
    }
    if (gMotorMode.ticks >= lRampTicks) {
        const float lLag = fabsf(lTheta - sample->thetaE);      /* Both in [0, 2 pi) */
        const bool lLost = (lLag > MOTORCTRL_IF_LOST_RAD) && (lLag < (MOTORCTRL_TWO_PI - MOTORCTRL_IF_LOST_RAD));

        gMotorMode.lostTicks = lLost ? (gMotorMode.lostTicks + 1U) : 0U;
        if (gMotorMode.lostTicks >= MOTORCTRL_IF_LOST_TICKS) {
            sample->theta = lTheta;
            return MOTORCTRL_FAULT_SYNC;
        }
    }
    lOutcome = motorFocRegulate(sample, lTheta, lOmegaE, &lRef);
    if (lOutcome != MOTORCTRL_BEAT_OK) {
        return lOutcome;
    }
    /* Command angle of the next sample, for motorFocMeasure() and the next beat. */
    if (gMotorMode.ticks < lRampTicks) {
        gMotorMode.ticks++;
    }
    if (gMotorMode.ticks >= lRampTicks) {
        gMotorMode.theta = motorModeSpinAdvance();
    } else {
        gMotorMode.theta = (gMotorMode.ticks < lPreTicks) ? gMotorMode.args.theta : 0.0f;
    }
    motorFocSetFrame(gMotorMode.theta);
    return MOTORCTRL_BEAT_OK;
}

/**************************End of file********************************/
