/************************************************************************************
* @file     : motorreport.c
* @brief    : Log what the motor control did: state, trips and replies of JEOS.
* @details  : See motorreport.h. Each function takes consistent copies first and logs from them.
* @author   : Stellan
* @date     : 2026-12-30
* @version  :
* @copyright: Copyright (c) 2026 Stellan. All rights reserved.
***********************************************************************************/
#include "motorreport.h"

#include <math.h>
#include <stdbool.h>

#include "log.h"
#include "motoralign.h"
#include "motorctrl.h"
#include "motorfoc.h"
#include "motormode.h"
#include "motorprotect.h"
#include "motorservo.h"
#include "scope.h"

static const char *const gMotorReportTag = "motorctrl";     /* The state machine it speaks for */
static stMotorReportSeen gMotorReportSeen;

/**
* @brief  : Tell whether there is something new, and remember it as logged.
* @param  : seen Count already logged.
* @param  : count Present count.
* @return : True once per change.
**/
static bool motorReportIsNew(uint32_t *seen, uint32_t count) {
    const bool lNew = (*seen != count);

    *seen = count;
    return lNew;
}

/**
* @brief  : Compare the zero measured by the last good ALIGN with the fixed one in use.
* @param  : align Result of the last attempt.
* @return : None
**/
static void motorReportZero(const stMotorAlignResult *align) {
    const long lTurn = (long)MOTORCTRL_MDEG_PER_TURN;
    const long lZero = (long)(align->zero * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI) + 0.5f);
    long lDiff = lZero - MOTORCTRL_ELEC_ZERO_MDEG;

    if (!align->valid) {
        LOG_I(gMotorReportTag, "electrical zero %ld mdeg (fixed), no align check since boot", MOTORCTRL_ELEC_ZERO_MDEG);
        return;
    }
    if (lDiff > (lTurn / 2L)) {
        lDiff -= lTurn;
    }
    LOG_I(gMotorReportTag, "electrical zero %ld mdeg (fixed), align check %ld mdeg, difference %ld mdeg",
          MOTORCTRL_ELEC_ZERO_MDEG, lZero, lDiff);
    if ((lDiff > MOTORCTRL_ALIGN_DIFF_MDEG) || (lDiff < -MOTORCTRL_ALIGN_DIFF_MDEG)) {
        LOG_W(gMotorReportTag, "align check: zero is off, check the motor and the magnet before motor iq");
    }
}

/**
* @brief  : Log the outcome of an ALIGN run.
* @param  : align Result of the last attempt.
* @return : None
**/
static void motorReportAlign(const stMotorAlignResult *align) {
    switch (align->result) {
    case MOTORCTRL_OK:
        motorReportZero(align);
        LOG_I(gMotorReportTag, "align: rotor moved %ld counts from +90 to 0 degrees", (long)align->move);
        break;
    case MOTORCTRL_ERR_ALIGN_TIMEOUT:
        LOG_W(gMotorReportTag, "align timed out after %u ms", MOTORCTRL_ALIGN_TIMEOUT_MS);
        break;
    case MOTORCTRL_ERR_ALIGN_MOVE:
        LOG_W(gMotorReportTag, "align failed: rotor moved %ld counts, expected %ld to %ld",
              (long)align->move, (long)MOTORCTRL_ALIGN_MOVE_MIN, (long)MOTORCTRL_ALIGN_MOVE_MAX);
        break;
    default:
        LOG_W(gMotorReportTag, "align aborted: AS5600 offline or stale");
        break;
    }
}

/**
* @brief  : Log target and measurement of the running speed or position loop.
* @param  : mode Mode in RUN, others log nothing.
* @return : None
**/
static void motorReportServo(eMotorCtrlMode mode) {
    const float lRpm = MOTORCTRL_SECONDS_PER_MIN / MOTORCTRL_TWO_PI;
    const float lMdeg = MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI;
    stMotorServoStatus lServo;

    motorServoGetStatus(&lServo);
    if (mode == eMOTORCTRL_MODE_SPEED) {
        LOG_I(gMotorReportTag, "speed target=%ld command=%ld measured=%ld rpm, iq reference=%ld mA",
              lroundf(lServo.target * lRpm), lroundf(lServo.command * lRpm),
              lroundf(lServo.speed * lRpm), lroundf(lServo.iqRef * (float)MOTORCTRL_MA_PER_A));
    } else if (mode == eMOTORCTRL_MODE_POSITION) {
        LOG_I(gMotorReportTag, "position target=%ld plan=%ld measured=%ld mdeg, iq reference=%ld mA",
              lroundf(lServo.target * lMdeg), lroundf(lServo.plan * lMdeg),
              lroundf(lServo.angle * lMdeg), lroundf(lServo.iqRef * (float)MOTORCTRL_MA_PER_A));
    } else {
        /* No outer loop */
    }
}

/**
* @brief  : Log the record of the last trip.
* @param  : fault Record, mask 0 logs nothing.
* @return : None
**/
static void motorReportFault(const stMotorCtrlFault *fault) {
    const stMotorCtrlSample *const lSample = &fault->sample;

    if (fault->mask == 0U) {
        return;
    }
    LOG_I(gMotorReportTag, "last trip=0x%02lX VBUS=%lu mV capture=%s (%d)",
          (unsigned long)fault->mask, (unsigned long)(lSample->vbus * MOTORCTRL_MV_PER_V),
          (fault->captureResult == SCOPE_OK) ? "triggered" : "rejected", fault->captureResult);
    if (lSample->currentValid) {
        LOG_I(gMotorReportTag, "trip U=%ld V=%ld W=%ld mA",
              (long)(lSample->current.a * MOTORCTRL_MA_PER_A),
              (long)(lSample->current.b * MOTORCTRL_MA_PER_A),
              (long)(lSample->current.c * MOTORCTRL_MA_PER_A));
    } else {
        LOG_I(gMotorReportTag, "trip before offset: raw U=%u V=%u W=%u",
              (unsigned int)lSample->raw.u, (unsigned int)lSample->raw.v, (unsigned int)lSample->raw.w);
    }
    if ((fault->mask & MOTORCTRL_FAULT_SYNC) != 0U) {
        LOG_I(gMotorReportTag, "trip lost step: command %ld, rotor %ld electrical mdeg",
              (long)(lSample->theta * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI)),
              (long)(lSample->thetaE * (MOTORCTRL_MDEG_PER_TURN / MOTORCTRL_TWO_PI)));
    }
    if ((fault->mask & MOTORCTRL_FAULT_OVERSPEED) != 0U) {
        LOG_I(gMotorReportTag, "trip speed %ld electrical mHz, limit %ld",
              (long)(lSample->omegaE * ((float)MOTORCTRL_MILLIHZ_PER_HZ / MOTORCTRL_TWO_PI)),
              (long)(MOTORPROTECT_OVERSPEED_HZ * (float)MOTORCTRL_MILLIHZ_PER_HZ));
    }
}

/**
* @brief  : Print live state and the last trip even after a successful clear.
* @param  : None
* @return : None
* @note   : Main loop only.
**/
void motorReportState(void) {
    static const char *const lNames[] = {"IDLE", "CALIB", "CHARGE", "RUN", "FAULT"};
    const stMotorServoLimit lLimit = motorServoGetLimit();
    stMotorCtrlStatus lStatus;
    stMotorAlignResult lAlign;

    motorCtrlGetStatus(&lStatus);
    motorAlignGetResult(&lAlign);
    if ((uint32_t)lStatus.state >= (sizeof(lNames) / sizeof(lNames[0]))) {
        LOG_E(gMotorReportTag, "invalid motor state %lu", (unsigned long)lStatus.state);
    } else {
        LOG_I(gMotorReportTag, "state=%s fault=0x%02lX feedforward=%s lead=%s", lNames[lStatus.state],
              (unsigned long)((lStatus.state == eMOTORCTRL_FAULT) ? lStatus.fault.mask : 0U),
              motorFocIsFeedForwardOn() ? "on" : "off", motorFocIsAngleLeadOn() ? "on" : "off");
        LOG_I(gMotorReportTag, "speed loop: iq limit %ld mA, ramp %ld rpm/s", (long)lLimit.milliAmp, (long)lLimit.rampRpmPerS);
    }
    if (lStatus.state == eMOTORCTRL_RUN) {
        motorReportServo(lStatus.mode);
    }
    motorReportZero(&lAlign);
    motorReportFault(&lStatus.fault);
}

/**
* @brief  : Describe all instantaneous limits that blocked a request.
* @param  : what Text in front of each reason.
* @param  : mask JEOS decision for this request, zero prints nothing.
* @return : None
* @note   : Fixed point, because LOG_* has no %f.
**/
static void motorReportLimits(const char *what, uint32_t mask) {
    if ((mask & MOTORCTRL_FAULT_OC_MASK) != 0U) {
        LOG_W(gMotorReportTag, "%s:%s%s%s overcurrent > %lu mA", what,
              ((mask & MOTORCTRL_FAULT_OC_U) != 0U) ? " U" : "",
              ((mask & MOTORCTRL_FAULT_OC_V) != 0U) ? " V" : "",
              ((mask & MOTORCTRL_FAULT_OC_W) != 0U) ? " W" : "",
              (unsigned long)(MOTORPROTECT_OC_A * MOTORCTRL_MA_PER_A + 0.5f));
    }
    if ((mask & (MOTORCTRL_FAULT_UV | MOTORCTRL_FAULT_OV)) != 0U) {
        const bool lLow = (mask & MOTORCTRL_FAULT_UV) != 0U;
        const float lLimit = lLow ? MOTORPROTECT_UV_V : MOTORPROTECT_OV_V;
        const unsigned long lMv = (unsigned long)(lLimit * MOTORCTRL_MV_PER_V + 0.5f);

        LOG_W(gMotorReportTag, "%s: VBUS %c %lu.%03lu V", what, lLow ? '<' : '>',
              lMv / MOTORCTRL_MV_PER_V, lMv % MOTORCTRL_MV_PER_V);
    }
    if ((mask & MOTORCTRL_FAULT_OVERSPEED) != 0U) {
        LOG_W(gMotorReportTag, "%s: rotor still above %lu electrical Hz", what, (unsigned long)MOTORPROTECT_OVERSPEED_HZ);
    }
}

/**
* @brief  : Log every reply JEOS has given since the last call.
* @param  : None
* @return : None
* @note   : Main loop only, every system task period. A successful clear may already have
*           been followed by a new trip.
**/
void motorReportRun(void) {
    const uint32_t lCaptureMisses = motorModeGetCaptureMisses();
    stMotorCtrlStatus lStatus;
    stMotorAlignResult lAlign;

    motorCtrlGetStatus(&lStatus);
    motorAlignGetResult(&lAlign);
    if (motorReportIsNew(&gMotorReportSeen.aligns, lAlign.count)) {
        motorReportAlign(&lAlign);
    }
    if (motorReportIsNew(&gMotorReportSeen.clears, lStatus.replies.clearCount)) {
        if (lStatus.replies.clearBlocked == 0U) {
            LOG_I(gMotorReportTag, "fault cleared to IDLE");
        }
        motorReportLimits("clear rejected", lStatus.replies.clearBlocked);
    }
    if (motorReportIsNew(&gMotorReportSeen.preps, lStatus.replies.prepCount)) {
        LOG_W(gMotorReportTag, "start given up after %u ms, back to IDLE", MOTORCTRL_PREP_TIMEOUT_MS);
        motorReportLimits("start given up", lStatus.replies.prepBlocked);
    }
    if (motorReportIsNew(&gMotorReportSeen.captureMisses, lCaptureMisses)) {
        LOG_W(gMotorReportTag, "hold or step capture rejected: scope busy or unavailable");
    }
    if (motorReportIsNew(&gMotorReportSeen.trips, lStatus.replies.tripCount)) {
        motorReportState();
    }
}

/**************************End of file********************************/
