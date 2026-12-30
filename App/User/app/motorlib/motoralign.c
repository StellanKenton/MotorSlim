/************************************************************************************
* @file     : motoralign.c
* @brief    : ALIGN: check of the electrical zero.
* @details  : See motoralign.h. JEOS owns the window and the result; the main loop copies the
*             result with IRQs masked.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motoralign.h"

#include <stddef.h>
#include "stm32g4xx.h"

#include "bsptick.h"
#include "motorangle.h"
#include "motorfoc.h"

_Static_assert((BSPPWM_PERIOD_HZ % MOTORCTRL_MS_PER_S) == 0U, "ALIGN needs integer beats per ms");
_Static_assert((MOTORCTRL_ALIGN_UD_MV > 0L) && (MOTORCTRL_ALIGN_UD_MV <= MOTORCTRL_HOLD_UD_MAX_MV),
               "ALIGN voltage outside the HOLD range");

static stMotorAlign gMotorAlign;                        /* JEOS only */
static volatile stMotorAlignResult gMotorAlignResult;   /* JEOS writes, main reads */

/**
* @brief  : Copy the result of the last attempt.
* @param  : result Destination.
* @return : None
* @note   : Main loop only. Mask JEOS for the multi-field copy.
**/
void motorAlignGetResult(stMotorAlignResult *result) {
    const uint32_t lPrimask = __get_PRIMASK();

    if (result == NULL) {
        return;
    }
    __disable_irq();
    *result = gMotorAlignResult;
    __set_PRIMASK(lPrimask);
}

/**
* @brief  : Signed shortest way from one raw angle to another.
* @param  : to   Later 12-bit angle.
* @param  : from Earlier 12-bit angle.
* @return : Counts in [-2048, 2048), correct across 4095 to 0 below half a turn.
**/
static inline int32_t motorAlignRawDelta(uint16_t to, uint16_t from) {
    const int32_t lDelta = (int32_t)(((uint32_t)to - (uint32_t)from) & AS5600_ANGLE_MASK);

    return (lDelta >= (int32_t)(AS5600_COUNTS_PER_REV / 2U)) ? (lDelta - (int32_t)AS5600_COUNTS_PER_REV) : lDelta;
}

/**
* @brief  : Slide the window by one new read; publish the measured zero once settled in the right place.
* @param  : raw Latest 12-bit mechanical angle.
* @return : MOTORCTRL_OK when published, MOTORALIGN_PENDING while not settled,
*           MOTORCTRL_ERR_ALIGN_MOVE if settled without following the vector.
* @note   : JEOS only. Unwrap around the newest sample before both range and mean.
*           A rejected window keeps its newest samples for the next attempt.
**/
static int8_t motorAlignPush(uint16_t raw) {
    const int32_t lTurn = (int32_t)(AS5600_COUNTS_PER_REV * MOTORCTRL_ALIGN_WINDOW);
    int32_t lMin = 0;
    int32_t lMax = 0;
    int32_t lSum = 0;
    int32_t lMove;
    int32_t lPhase;

    gMotorAlign.raw[gMotorAlign.next] = raw;
    gMotorAlign.next = (gMotorAlign.next + 1U) % MOTORCTRL_ALIGN_WINDOW;
    if (gMotorAlign.count < MOTORCTRL_ALIGN_WINDOW) {
        gMotorAlign.count++;
    }
    if (gMotorAlign.count < MOTORCTRL_ALIGN_WINDOW) {
        return MOTORALIGN_PENDING;
    }
    for (uint32_t lIndex = 0U; lIndex < MOTORCTRL_ALIGN_WINDOW; lIndex++) {
        const int32_t lDelta = motorAlignRawDelta(gMotorAlign.raw[lIndex], raw);

        if (lDelta < lMin) {
            lMin = lDelta;
        }
        if (lDelta > lMax) {
            lMax = lDelta;
        }
        if ((lMax - lMin) > MOTORCTRL_ALIGN_SPAN) {
            return MOTORALIGN_PENDING;
        }
        lSum += (int32_t)raw + lDelta;
    }

    /* A still rotor alone proves nothing: it may be unplugged, blocked or turning the
       wrong way. The electrical angle must have dropped by a quarter turn. */
    lMove = -MOTORCTRL_ENCODER_DIR * motorAlignRawDelta(raw, gMotorAlign.startRaw);
    gMotorAlignResult.move = lMove;
    if ((lMove < MOTORCTRL_ALIGN_MOVE_MIN) || (lMove > MOTORCTRL_ALIGN_MOVE_MAX)) {
        return MOTORCTRL_ERR_ALIGN_MOVE;
    }

    /* Keep fractions of a count: one turn in sum units is 4096 * window.
       Feedback convention: wrap(direction * polePairs * thetaM - elecOffset). */
    lPhase = (MOTORCTRL_ENCODER_DIR * MOTORCTRL_POLE_PAIRS * lSum) % lTurn;
    if (lPhase < 0) {
        lPhase += lTurn;
    }
    gMotorAlignResult.zero = (float)lPhase * (MOTORCTRL_TWO_PI / (float)lTurn);
    gMotorAlignResult.valid = true;
    return MOTORCTRL_OK;
}

/**
* @brief  : Queue the result for the main loop and end the run.
* @param  : result MOTORCTRL_OK or the reason for aborting.
* @return : MOTORCTRL_BEAT_DONE, which turns off the outputs.
* @note   : JEOS only. Failed attempts leave the last measured zero unchanged.
**/
static uint32_t motorAlignFinish(int8_t result) {
    gMotorAlignResult.result = result;
    gMotorAlignResult.count++;
    return MOTORCTRL_BEAT_DONE;
}

/**
* @brief  : Prepare a new attempt.
* @param  : None
* @return : None
* @note   : JEOS only, at RUN entry. The window itself starts after the zero-angle wait.
**/
void motorAlignStart(void) {
    gMotorAlign.ticks = 0U;
}

/**
* @brief  : Give up before the bridge turns on if the sensor is gone.
* @param  : sample Not used.
* @return : MOTORCTRL_BEAT_OK or MOTORCTRL_BEAT_DONE.
* @note   : JEOS only, every beat of CALIB and CHARGE.
**/
uint32_t motorAlignPrepare(stMotorCtrlSample *sample) {
    (void)sample;
    return motorAngleIsFresh() ? MOTORCTRL_BEAT_OK : motorAlignFinish(MOTORCTRL_ERR_ENCODER);
}

/**
* @brief  : Pre-align at +90 electrical degrees, then hold zero until settled.
* @param  : sample This JEOS beat, including measured VBUS.
* @return : MOTORCTRL_BEAT_OK, MOTORCTRL_BEAT_DONE with a result, or MOTORCTRL_FAULT_FOC.
* @note   : JEOS only, in RUN. Count the PWM writes across both phases. Gate the window by
*           read time as well as sequence so an in-flight old read cannot enter it.
**/
uint32_t motorAlignRun(stMotorCtrlSample *sample) {
    const uint32_t lPreTicks = MOTORCTRL_ALIGN_PRE_MS * MOTORCTRL_TICKS_PER_MS;
    const uint32_t lWaitTicks = lPreTicks + MOTORCTRL_ALIGN_SETTLE_MS * MOTORCTRL_TICKS_PER_MS;
    const float lTheta = (gMotorAlign.ticks < lPreTicks) ? MOTORCTRL_QUARTER_TURN : 0.0f;
    const float lUd = (float)MOTORCTRL_ALIGN_UD_MV / (float)MOTORCTRL_MV_PER_V;
    stAs5600Sample lAngle;
    uint32_t lOutcome;

    if (gMotorAlign.ticks >= MOTORCTRL_ALIGN_TIMEOUT_MS * MOTORCTRL_TICKS_PER_MS) {
        return motorAlignFinish(MOTORCTRL_ERR_ALIGN_TIMEOUT);
    }
    if (!motorAngleRead(&lAngle)) {
        return motorAlignFinish(MOTORCTRL_ERR_ENCODER);
    }
    if (gMotorAlign.ticks == lPreTicks) {
        gMotorAlign.startRaw = lAngle.raw;      /* Still at +90: the zero vector loads after this beat */
    }
    if (gMotorAlign.ticks == lWaitTicks) {
        gMotorAlign.sinceCycles = bspTickGetCycles();
        gMotorAlign.sequence = lAngle.sequence;
        gMotorAlign.count = 0U;
        gMotorAlign.next = 0U;
    } else if ((gMotorAlign.ticks > lWaitTicks) && (lAngle.sequence != gMotorAlign.sequence)) {
        if ((lAngle.sequence - gMotorAlign.sequence) != 1U) {
            gMotorAlign.count = 0U;
        }
        gMotorAlign.sequence = lAngle.sequence;
        if ((lAngle.cycles - gMotorAlign.sinceCycles) <= (uint32_t)INT32_MAX) {
            const int8_t lResult = motorAlignPush(lAngle.raw);

            if (lResult != MOTORALIGN_PENDING) {
                return motorAlignFinish(lResult);
            }
        }
    }
    lOutcome = motorFocApply(sample, lTheta, lUd, MOTORCTRL_OPEN_LOOP_UQ_V);
    if (lOutcome == MOTORCTRL_BEAT_OK) {
        gMotorAlign.ticks++;
    }
    return lOutcome;
}

/**************************End of file********************************/
